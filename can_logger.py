#!/usr/bin/env python3
"""
Mazda MX-5 ND-2 HS-CAN & GPS Track Telemetry Logger (MoTeC i2 Pro Ready)
========================================================================
Upgrades PiDAQ from 3-4 Hz OBD-II polling to direct HS-CAN chassis logging:
  - Steering Wheel Angle & Rate (0x086)
  - Brake Master Cylinder Pressure & Brake Switch (0x078)
  - Engine RPM, Vehicle Speed, Accelerator Pedal Position (0x202)
  - 4 Individual Wheel Speeds FL/FR/RL/RR + Lockup & Rear Slip (0x215 / 0x4B0)
  - DSC Lateral G, Longitudinal G, Yaw Rate (0x078 / 0x079, with GPS fallback)
  - Calculated ND-2 6MT Gear (exact 6MT + 2.866 final drive ratios)
  - Coolant Temp (0x420) + interleaved slow OBD-II health (IAT, Fuel, Load, Volts)
  - GP-20UP GPS coordinates, speed, heading, satellites & S/F lap beacon detection
  - Embedded Live Cockpit Web Server (port 8080), GoPro sync, and auto `.ld`/`.ldx` export

Works TODAY with the OBDMONSTER MS-327 (B083FML519) via filtered ELM327 HS-CAN capture,
and upgrades seamlessly to 50-100 Hz lossless SocketCAN (`--backend socketcan --iface can0`)
or offline candump replay (`--backend replay --replay-file logs/...raw.log`).
"""

import argparse
import json
import math
import os
import signal
import socket
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

from can_backends import (
    CANBackendBase,
    ELM327FilteredBackend,
    ReplayBackend,
    SocketCANBackend,
)
from nd2_dbc import ND2CANDecoder, ND2Calibration
from tracks import TrackDetector, haversine_distance

try:
    import serial
except ImportError:
    serial = None

try:
    sys.path.append(str(Path(__file__).parent))
    import telemetry_server
    HAS_WEB_SERVER = True
except Exception:
    HAS_WEB_SERVER = False

try:
    from gopro_controller import GoProController
    gopro = GoProController()
except Exception:
    gopro = None


# --- Track & Vehicle Defaults ---
VENUE_NAME = "Streets of Willow"
VEHICLE_NAME = "Mazda MX-5 ND2"
DRIVER_NAME = "Will Nunez"

GATE_LAT = 34.872250
GATE_LON = -118.263889
GATE_RADIUS_METERS = 18.0
MIN_LAP_TIME_SEC = 45.0

GPS_PORT = "/dev/serial0"
GPS_BAUD = 9600
UDP_PORT = 10000

CSV_COLUMNS = [
    ("Time", "s"),
    ("Engine RPM", "rpm"),
    ("Ground Speed", "km/h"),
    ("Throttle Pos", "%"),
    ("Brake Pressure", "%"),
    ("Brake Pressure Raw", "cnt"),
    ("Brake Switch", ""),
    ("Steering Angle", "deg"),
    ("Steering Rate", "deg/s"),
    ("Gear", ""),
    ("G Force Lat", "G"),
    ("G Force Long", "G"),
    ("Resultant G", "G"),
    ("Yaw Rate", "deg/s"),
    ("Wheel Speed FL", "km/h"),
    ("Wheel Speed FR", "km/h"),
    ("Wheel Speed RL", "km/h"),
    ("Wheel Speed RR", "km/h"),
    ("Front Brake Slip", "%"),
    ("Rear Drive Slip", "%"),
    ("Coast Flag", ""),
    ("Brake Throttle Overlap", ""),
    ("Coolant Temp", "C"),
    ("Engine Load", "%"),
    ("Intake Temp", "C"),
    ("Battery Volt", "V"),
    ("Timing Adv", "deg"),
    ("Fuel Level", "%"),
    ("Throttle Blade", "%"),
    ("Manifold Pressure", "kPa"),
    ("MAF Air Flow", "g/s"),
    ("Short Fuel Trim", "%"),
    ("Long Fuel Trim", "%"),
    ("Commanded Lambda", ""),
    ("Catalyst Temp", "C"),
    ("Ambient Temp", "C"),
    ("Baro Pressure", "kPa"),
    ("Oil Temp", "C"),
    ("GPS Speed", "km/h"),
    ("GPS Lat", "deg"),
    ("GPS Long", "deg"),
    ("GPS Altitude", "m"),
    ("GPS Heading", "deg"),
    ("Satellites", ""),
    ("Lap", ""),
    ("Lap Time", "s"),
    ("Lap Distance", "m"),
    ("Beacon", ""),
]

RUNNING = True


def _handle_exit(sig, frame):
    global RUNNING
    print("\n[*] Stopping CAN logger cleanly...")
    RUNNING = False


signal.signal(signal.SIGINT, _handle_exit)
signal.signal(signal.SIGTERM, _handle_exit)


def parse_nmea_coord(raw_val: str, direction: str) -> float:
    if not raw_val:
        return 0.0
    try:
        dot = raw_val.find(".")
        if dot < 2:
            return 0.0
        deg = float(raw_val[:dot - 2])
        mins = float(raw_val[dot - 2:])
        dec = deg + (mins / 60.0)
        return -dec if direction in ("S", "W") else dec
    except Exception:
        return 0.0


class GPSReceiver(threading.Thread):
    def __init__(self, port: str = GPS_PORT, baud: int = GPS_BAUD):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.lat = 0.0
        self.lon = 0.0
        self.speed_kmh = 0.0
        self.altitude = 0.0
        self.heading = 0.0
        self.sats = 0
        self.fix_valid = False
        self.last_update = 0.0

    def run(self) -> None:
        if serial is None:
            return
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.5)
        except Exception as exc:
            print(f"[!] GPS unavailable on {self.port}: {exc}")
            return

        while RUNNING:
            try:
                line = ser.readline().decode("ascii", errors="ignore").strip()
                if line.startswith("$GPRMC") or line.startswith("$GNRMC"):
                    parts = line.split(",")
                    if len(parts) > 7 and parts[2] == "A":
                        self.fix_valid = True
                        self.lat = parse_nmea_coord(parts[3], parts[4])
                        self.lon = parse_nmea_coord(parts[5], parts[6])
                        knots = float(parts[7]) if parts[7] else 0.0
                        self.speed_kmh = knots * 1.852
                        self.heading = float(parts[8]) if len(parts) > 8 and parts[8] else 0.0
                        self.last_update = time.time()
                elif line.startswith("$GPGGA") or line.startswith("$GNGGA"):
                    parts = line.split(",")
                    if len(parts) > 9:
                        self.sats = int(parts[7]) if parts[7] else 0
                        self.altitude = float(parts[9]) if parts[9] else 0.0
                        fix_q = int(parts[6]) if parts[6] else 0
                        self.fix_valid = fix_q > 0
                        self.last_update = time.time()
            except Exception:
                time.sleep(0.01)
        ser.close()


def _trigger_gopro_async(start: bool, on_sync=None) -> None:
    if not gopro:
        return

    def _run():
        if start:
            sync_ts = gopro.start_recording()
            if sync_ts is not None and on_sync:
                try:
                    on_sync(sync_ts)
                except Exception:
                    pass
        else:
            gopro.stop_recording()

    threading.Thread(target=_run, daemon=True).start()


class CANSessionManager:
    """Crash-resilient MoTeC CSV + optional raw candump logger with auto `.ld`/`.ldx` export."""

    def __init__(
        self,
        logs_dir: Path,
        sample_rate_hz: int = 20,
        log_raw_can: bool = False,
        auto_export_ld: bool = True,
        venue: str = VENUE_NAME,
    ):
        self.logs_dir = Path(logs_dir)
        self.logs_dir.mkdir(parents=True, exist_ok=True)
        self.sample_rate_hz = sample_rate_hz
        self.log_raw_can = log_raw_can
        self.auto_export_ld = auto_export_ld
        self.venue = venue

        self.is_recording = False
        self.csv_file = None
        self.raw_file = None
        self.csv_path: Optional[Path] = None
        self.meta_path: Optional[Path] = None
        self.session_start_time: Optional[float] = None
        self.gopro_sync_offset_s: Optional[float] = None
        self.gopro_sync_wall_iso: Optional[str] = None
        self.record_count = 0
        self._last_fsync = 0.0
        self.lock = threading.Lock()

    def _write_meta_locked(self) -> None:
        if not self.meta_path:
            return
        payload = {"venue": self.venue}
        if self.gopro_sync_offset_s is not None:
            payload["gopro_sync_offset_s"] = round(self.gopro_sync_offset_s, 6)
        if self.gopro_sync_wall_iso:
            payload["gopro_sync_wall_iso"] = self.gopro_sync_wall_iso
        try:
            self.meta_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        except OSError:
            pass

    def set_venue(self, venue: str) -> None:
        with self.lock:
            if venue and venue != self.venue:
                self.venue = venue
                if self.is_recording:
                    self._write_meta_locked()

    def record_gopro_sync(self, sync_wall_ts: float) -> Optional[float]:
        with self.lock:
            if not self.is_recording or self.session_start_time is None:
                return None
            self.gopro_sync_offset_s = max(0.0, sync_wall_ts - self.session_start_time)
            self.gopro_sync_wall_iso = datetime.fromtimestamp(sync_wall_ts).isoformat(timespec="milliseconds")
            self._write_meta_locked()
            print(f"[+] GoPro sync offset captured: +{self.gopro_sync_offset_s:.3f}s")
            return self.gopro_sync_offset_s

    def flush_now(self) -> None:
        """Immediately flush and fsync active CSV + raw log (e.g. before USB reconnect)."""
        with self.lock:
            if self.csv_file:
                try:
                    self.csv_file.flush()
                    os.fsync(self.csv_file.fileno())
                except OSError:
                    pass
            if self.raw_file:
                try:
                    self.raw_file.flush()
                    os.fsync(self.raw_file.fileno())
                except OSError:
                    pass

    def start_session(self) -> bool:
        with self.lock:
            if self.is_recording:
                return True
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.csv_path = self.logs_dir / f"session_{ts}_hscan_motec.csv"
            self.meta_path = self.logs_dir / f"session_{ts}_meta.json"
            self.gopro_sync_offset_s = None
            self.gopro_sync_wall_iso = None
            try:
                self.csv_file = open(self.csv_path, "w", encoding="utf-8")
                f = self.csv_file
                f.write('"Format","MoTeC CSV File"\n')
                f.write(f'"Venue","{self.venue}"\n')
                f.write(f'"Vehicle","{VEHICLE_NAME}"\n')
                f.write(f'"Driver","{DRIVER_NAME}"\n')
                f.write('"Device","PiDAQ HS-CAN + GPS"\n')
                f.write('"Comment","ND-2 HS-CAN Driver Telemetry"\n')
                f.write(f'"Log Date","{datetime.now().strftime("%d/%m/%Y")}"\n')
                f.write(f'"Log Time","{datetime.now().strftime("%H:%M:%S")}"\n')
                f.write(f'"Sample Rate","{self.sample_rate_hz}"\n')
                f.write('"Range","All"\n\n')
                f.write(",".join(f'"{name}"' for name, _ in CSV_COLUMNS) + "\n")
                f.write(",".join(f'"{unit}"' for _, unit in CSV_COLUMNS) + "\n")
                f.flush()

                if self.log_raw_can:
                    raw_path = self.logs_dir / f"session_{ts}_raw.log"
                    self.raw_file = open(raw_path, "w", encoding="utf-8")

                self.session_start_time = time.time()
                self._last_fsync = time.monotonic()
                self.record_count = 0
                self.is_recording = True
                print(f"\n[+] NEW HS-CAN DAQ SESSION: {self.csv_path.name}")
                _trigger_gopro_async(start=True, on_sync=self.record_gopro_sync)
                return True
            except Exception as exc:
                print(f"[-] Failed to start session: {exc}")
                return False

    def stop_session(self, wait_for_export: bool = False) -> bool:
        saved_path = None
        venue_snap = self.venue
        gopro_offset_snap = self.gopro_sync_offset_s
        gopro_wall_snap = self.gopro_sync_wall_iso
        with self.lock:
            if not self.is_recording:
                return False
            self.is_recording = False
            if self.csv_file:
                try:
                    self.csv_file.flush()
                    os.fsync(self.csv_file.fileno())
                    self.csv_file.close()
                except Exception:
                    pass
                saved_path = self.csv_path
                self.csv_file = None
            if self.raw_file:
                try:
                    self.raw_file.flush()
                    os.fsync(self.raw_file.fileno())
                    self.raw_file.close()
                except Exception:
                    pass
                self.raw_file = None
            print(f"\n[-] SESSION STOPPED: {saved_path.name if saved_path else ''} ({self.record_count} rows)")
            _trigger_gopro_async(start=False)

        if saved_path and self.auto_export_ld and self.record_count > 1:
            def _export(p: Path):
                try:
                    import convert_csv_to_ld
                    convert_csv_to_ld.convert_csv_to_motec_ld(
                        p,
                        target_hz=self.sample_rate_hz,
                        venue_override=venue_snap,
                        gopro_sync_offset_s=gopro_offset_snap,
                        gopro_sync_wall_iso=gopro_wall_snap,
                    )
                except Exception as exc:
                    print(f"[-] MoTeC .ld export error: {exc}")

            if wait_for_export:
                _export(saved_path)
            else:
                threading.Thread(target=_export, args=(saved_path,), daemon=True).start()
        return False

    def toggle(self) -> bool:
        return self.stop_session() if self.is_recording else self.start_session()

    def write_raw_frame(self, ts: float, iface: str, arb_id: int, data: bytes) -> None:
        with self.lock:
            if self.is_recording and self.raw_file:
                self.raw_file.write(f"({ts:.6f}) {iface} {arb_id:03X}#{data.hex().upper()}\n")

    def write_row(self, row_str: str) -> None:
        with self.lock:
            if self.is_recording and self.csv_file:
                self.csv_file.write(row_str)
                self.csv_file.flush()
                self.record_count += 1
                # Periodic fsync every 0.5s: 12V power-cut safe without MicroSD stalls
                now_m = time.monotonic()
                if now_m - self._last_fsync >= 0.5:
                    try:
                        os.fsync(self.csv_file.fileno())
                    except OSError:
                        pass
                    if self.raw_file:
                        try:
                            self.raw_file.flush()
                            os.fsync(self.raw_file.fileno())
                        except OSError:
                            pass
                    self._last_fsync = now_m


def build_backend(args: argparse.Namespace) -> CANBackendBase:
    if args.backend == "socketcan":
        return SocketCANBackend(interface=args.iface, bus=args.bus)
    if args.backend == "replay":
        if not args.replay_file:
            raise ValueError("--replay-file is required when --backend replay is used.")
        return ReplayBackend(Path(args.replay_file), realtime=args.realtime, bus=args.bus)
    return ELM327FilteredBackend(
        port=args.port,
        baud=args.baud,
        bus=args.bus,
        try_baud_boost=not args.no_boost,
    )


def run_logger(args: argparse.Namespace) -> Optional[Path]:
    global RUNNING
    RUNNING = True

    logs_dir = Path(args.logs_dir)
    target_hz = args.hz
    if target_hz is None:
        target_hz = 50 if args.backend in ("socketcan", "replay") else 20

    session_mgr = CANSessionManager(
        logs_dir=logs_dir,
        sample_rate_hz=target_hz,
        log_raw_can=args.raw_can,
        auto_export_ld=not args.no_export,
        venue=args.venue,
    )

    backend = build_backend(args)
    decoder = ND2CANDecoder(ND2Calibration.load())

    gps = GPSReceiver()
    if not args.no_gps and args.backend != "replay":
        gps.start()

    if HAS_WEB_SERVER and not args.no_web:
        telemetry_server.register_record_callback(session_mgr.toggle)
        threading.Thread(
            target=telemetry_server.run_server,
            kwargs={"port": args.web_port, "simulate": False},
            daemon=True,
        ).start()

    udp_sock = None
    if args.backend != "replay":
        try:
            udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except Exception:
            udp_sock = None

    print("=" * 74)
    print("   WILL NUNEZ RACING // ND-2 HS-CAN TRACK LOGGER (MoTeC i2 Pro READY)")
    print("=" * 74)
    print(f"[*] Backend:        {backend.name} | Bus: {args.bus.upper()}-CAN | Target: {target_hz} Hz")
    print(f"[*] Venue:          {args.venue}")
    print(f"[*] Logs Directory: {logs_dir}")
    print("=" * 74)

    def _dbg_log(msg: str) -> None:
        if HAS_WEB_SERVER and not args.no_web:
            telemetry_server.push_debug_log(msg)

    if HAS_WEB_SERVER and not args.no_web:
        with telemetry_server.telemetry_lock:
            telemetry_server.debug_state.update({
                "backend": backend.name,
                "bus": args.bus,
                "port": args.port if args.backend == "elm327" else args.iface,
                "can_connected": False,
                "can_status": "Connecting...",
                "last_error": "",
                "detected_track": args.venue,
                "usb_reconnects": 0,
            })
        _dbg_log(f"[*] Starting PiDAQ ({backend.name}, {args.bus.upper()}-CAN, target {target_hz} Hz)")

    # Background backfill: auto-convert any orphaned CSVs left behind by a 12V power cut or crash
    if args.backend != "replay" and not args.no_export:
        def _backfill_orphans() -> None:
            try:
                import convert_csv_to_ld
                created = convert_csv_to_ld.convert_orphaned_csvs(logs_dir)
                for p in created:
                    _dbg_log(f"[+] Backfilled orphaned session: {p.name}")
            except Exception as exc:
                _dbg_log(f"[-] Orphan backfill error: {exc}")

        threading.Thread(target=_backfill_orphans, daemon=True).start()

    track_detector = TrackDetector(
        forced_track_id=getattr(args, "track", "auto"),
        fallback_venue=args.venue,
    )
    session_mgr.set_venue(track_detector.venue_name)

    # Keep HTTP debug/cockpit dashboard alive while waiting for USB CAN cable / ignition
    if args.backend == "replay":
        backend.connect()
    else:
        while RUNNING:
            try:
                backend.connect()
                break
            except Exception as exc:
                err_str = str(exc)
                print(f"[-] CAN connect waiting: {err_str}")
                if HAS_WEB_SERVER and not args.no_web:
                    gps_alive = (time.time() - gps.last_update) < 3.5
                    with telemetry_server.telemetry_lock:
                        telemetry_server.debug_state.update({
                            "can_connected": False,
                            "can_status": "Waiting for CAN adapter...",
                            "last_error": err_str,
                        })
                        telemetry_server.latest_telemetry.update({
                            "timestamp": time.time(),
                            "is_recording": False,
                            "gps_fix": gps.fix_valid and gps_alive,
                            "gps_alive": gps_alive,
                            "sats": gps.sats,
                            "lat": round(gps.lat, 7),
                            "lon": round(gps.lon, 7),
                            "alt": round(gps.altitude, 1),
                            "gps_speed": round(gps.speed_kmh * 0.621371, 1),
                            "heading": round(gps.heading, 1),
                        })
                    _dbg_log(f"[-] {err_str}")
                for _ in range(25):
                    if not RUNNING:
                        break
                    time.sleep(0.1)
        if not RUNNING:
            return None

    if HAS_WEB_SERVER and not args.no_web:
        chip = getattr(backend, "chip_id", backend.name)
        baud = getattr(backend, "active_baud", 0)
        with telemetry_server.telemetry_lock:
            telemetry_server.debug_state.update({
                "can_connected": True,
                "can_status": f"Connected ({args.bus.upper()}-CAN)",
                "chip_id": chip,
                "uart_baud": baud,
                "last_error": "",
            })
        _dbg_log(f"[+] Connected {chip} on {args.port if args.backend == 'elm327' else args.iface} @ {baud} baud")

    session_mgr.start_session()
    if session_mgr.csv_path:
        _dbg_log(f"[+] Recording session: {session_mgr.csv_path.name}")

    can_frame_stats = {}
    loop_rate_window = []
    usb_reconnects = 0

    current_lap = 1
    lap_start_time = time.time()
    best_lap_time = 0.0
    total_lap_distance = 0.0
    peak_lat_g = 0.0

    last_speed_mps = 0.0
    last_heading = 0.0
    last_loop_time = time.time()
    replay_t0: Optional[float] = None
    min_row_dt = 1.0 / max(1, target_hz)
    last_row_ts = 0.0
    loop_count = 0

    def _recover_can_connection(exc: Exception) -> bool:
        """Gracefully reconnect USB/CAN adapter mid-drive without splitting the session."""
        nonlocal usb_reconnects
        err_str = str(exc)
        print(f"\n[!] CAN I/O glitch ({err_str}) — flushing & attempting graceful reconnect...")
        session_mgr.flush_now()
        try:
            backend.close()
        except Exception:
            pass
        if HAS_WEB_SERVER and not args.no_web:
            with telemetry_server.telemetry_lock:
                telemetry_server.debug_state.update({
                    "can_connected": False,
                    "can_status": "Reconnecting after USB glitch...",
                    "last_error": err_str,
                })
            _dbg_log(f"[!] CAN I/O error: {err_str} (reconnecting...)")

        while RUNNING:
            for _ in range(15):
                if not RUNNING:
                    return False
                time.sleep(0.1)
            try:
                backend.connect()
                usb_reconnects += 1
                chip = getattr(backend, "chip_id", backend.name)
                baud = getattr(backend, "active_baud", 0)
                print(f"\n[+] Reconnected {chip} @ {baud} baud (recovery #{usb_reconnects}) — continuing session!")
                if HAS_WEB_SERVER and not args.no_web:
                    with telemetry_server.telemetry_lock:
                        telemetry_server.debug_state.update({
                            "can_connected": True,
                            "can_status": f"Connected ({args.bus.upper()}-CAN)",
                            "chip_id": chip,
                            "uart_baud": baud,
                            "last_error": "",
                            "usb_reconnects": usb_reconnects,
                        })
                    _dbg_log(f"[+] Reconnected {chip} @ {baud} baud (recovery #{usb_reconnects})")
                return True
            except Exception as rec_exc:
                if HAS_WEB_SERVER and not args.no_web:
                    with telemetry_server.telemetry_lock:
                        telemetry_server.debug_state["last_error"] = str(rec_exc)
        return False

    try:
        while RUNNING:
            try:
                frames = backend.read_frames(timeout=min(0.025, min_row_dt))
            except Exception as io_exc:
                if args.backend == "replay":
                    raise
                if not _recover_can_connection(io_exc):
                    break
                continue
            if isinstance(backend, ReplayBackend) and backend.done and not frames:
                break

            frame_ts = time.time()
            for f in frames:
                decoder.decode_frame(f.arb_id, f.data, f.timestamp)
                frame_ts = f.timestamp
                if HAS_WEB_SERVER and not args.no_web:
                    id_key = f"0x{f.arb_id:03X}"
                    st_f = can_frame_stats.get(id_key)
                    if st_f is None:
                        st_f = {"count": 0, "first_ts": f.timestamp, "last_ts": f.timestamp, "hex": ""}
                        can_frame_stats[id_key] = st_f
                    st_f["count"] += 1
                    st_f["last_ts"] = f.timestamp
                    st_f["hex"] = f.data.hex(" ").upper()
                if args.raw_can:
                    session_mgr.write_raw_frame(f.timestamp, backend.name, f.arb_id, f.data)

            # Optional slow OBD health poll on ELM327 (IAT, Fuel, Load, Volts, etc.)
            try:
                slow_vals = backend.query_obd_slow()
            except Exception as io_exc:
                if args.backend == "replay":
                    raise
                if not _recover_can_connection(io_exc):
                    break
                continue
            if slow_vals:
                st = decoder.state
                for k, v in slow_vals.items():
                    setattr(st, k, v)

            # In replay mode, use log timestamps so MoTeC timing matches original recording
            if isinstance(backend, ReplayBackend):
                if replay_t0 is None:
                    replay_t0 = frame_ts
                now = frame_ts
                sess_dur = max(0.0, now - replay_t0)
            else:
                now = time.time()
                sess_dur = (
                    (now - session_mgr.session_start_time)
                    if (session_mgr.is_recording and session_mgr.session_start_time)
                    else 0.0
                )

            # Throttle CSV rows to target_hz so SocketCAN/Replay produces clean uniform density
            if last_row_ts > 0.0 and (now - last_row_ts) < (min_row_dt * 0.85):
                continue

            dt = max(0.001, now - last_loop_time)
            last_loop_time = now
            last_row_ts = now

            s = decoder.state
            wheel_speed = s.average_wheel_speed_kmh()
            effective_speed = wheel_speed if wheel_speed > 0.5 else (gps.speed_kmh if gps.fix_valid else s.can_speed_kmh)
            speed_mps = effective_speed * (1000.0 / 3600.0)
            total_lap_distance += speed_mps * dt
            current_lap_time = sess_dur if isinstance(backend, ReplayBackend) else (now - lap_start_time)

            # Fallback G-forces if CAN DSC IMU (0x078/0x079) hasn't been seen yet
            if not s.has_can_imu:
                accel_mps2 = (speed_mps - last_speed_mps) / dt
                s.long_g = max(-1.8, min(1.8, accel_mps2 / 9.80665))
                if gps.fix_valid and gps.speed_kmh > 8.0:
                    d_head = gps.heading - last_heading
                    if d_head > 180.0:
                        d_head -= 360.0
                    elif d_head < -180.0:
                        d_head += 360.0
                    s.lat_g = max(-1.8, min(1.8, (speed_mps * math.radians(d_head / dt)) / 9.80665))
                    last_heading = gps.heading
                s.resultant_g = math.hypot(s.lat_g, s.long_g)
            last_speed_mps = speed_mps

            if abs(s.lat_g) > peak_lat_g:
                peak_lat_g = abs(s.lat_g)

            # Multi-Track Auto-Detection & Start/Finish Gate Beacon
            beacon = 0
            if gps.fix_valid and (gps.lat != 0.0 or gps.lon != 0.0):
                beacon, _, venue_changed = track_detector.update(
                    lat=gps.lat,
                    lon=gps.lon,
                    current_lap_time=current_lap_time,
                    heading_deg=gps.heading,
                    speed_kmh=gps.speed_kmh,
                )
                if venue_changed:
                    session_mgr.set_venue(track_detector.venue_name)
                    print(f"\n[+] Track auto-detected: {track_detector.venue_name}")
                    _dbg_log(f"[+] Track auto-detected: {track_detector.venue_name}")
                if beacon:
                    if best_lap_time == 0.0 or current_lap_time < best_lap_time:
                        best_lap_time = current_lap_time
                    print(f"\n[🏁] LAP {current_lap} COMPLETE ({track_detector.venue_name}): {current_lap_time:.2f}s (Best: {best_lap_time:.2f}s)")
                    _dbg_log(f"[+] Lap {current_lap} complete: {current_lap_time:.2f}s ({track_detector.venue_name})")
                    lap_start_time = now
                    total_lap_distance = 0.0
                    current_lap += 1

            if session_mgr.is_recording:
                coast_flag = 1 if (effective_speed > 10.0 and s.throttle_pct < 5.0 and s.brake_pressure_pct < 2.0) else 0
                overlap_flag = 1 if (s.throttle_pct > 5.0 and s.brake_pressure_pct > 2.0) else 0
                row = (
                    f"{sess_dur:.4f},{s.rpm:.1f},{effective_speed:.2f},{s.throttle_pct:.1f},"
                    f"{s.brake_pressure_pct:.1f},{s.brake_pressure_raw},{s.brake_switch},"
                    f"{s.steering_deg:.2f},{s.steering_rate_dps:.1f},{s.gear},"
                    f"{s.lat_g:.3f},{s.long_g:.3f},{s.resultant_g:.3f},{s.yaw_rate_dps:.2f},"
                    f"{s.wheel_fl_kmh:.2f},{s.wheel_fr_kmh:.2f},{s.wheel_rl_kmh:.2f},{s.wheel_rr_kmh:.2f},"
                    f"{s.front_brake_slip_pct:.1f},{s.rear_drive_slip_pct:.1f},"
                    f"{coast_flag},{overlap_flag},"
                    f"{s.coolant_c:.1f},{s.engine_load_pct:.1f},{s.intake_temp_c:.1f},"
                    f"{s.battery_v:.2f},{s.timing_adv_deg:.1f},{s.fuel_level_pct:.1f},"
                    f"{s.throttle_blade_pct:.1f},{s.map_kpa:.1f},{s.maf_gps:.2f},"
                    f"{s.stft_b1_pct:.2f},{s.ltft_b1_pct:.2f},{s.lambda_cmd:.4f},"
                    f"{s.cat_temp_c:.1f},{s.ambient_temp_c:.1f},{s.baro_kpa:.1f},{s.oil_temp_c:.1f},"
                    f"{gps.speed_kmh:.2f},{gps.lat:.7f},{gps.lon:.7f},{gps.altitude:.1f},"
                    f"{gps.heading:.1f},{gps.sats},{current_lap},{current_lap_time:.2f},"
                    f"{total_lap_distance:.1f},{beacon}\n"
                )
                session_mgr.write_row(row)

            # Live Web Cockpit Dashboard Update
            if HAS_WEB_SERVER and not args.no_web:
                gps_alive = (time.time() - gps.last_update) < 3.5
                m_s, s_s = int(sess_dur // 60), int(sess_dur % 60)
                coast_flag_live = 1 if (effective_speed > 10.0 and s.throttle_pct < 5.0 and s.brake_pressure_pct < 2.0) else 0
                overlap_flag_live = 1 if (s.throttle_pct > 5.0 and s.brake_pressure_pct > 2.0) else 0
                now_mono = time.monotonic()
                loop_rate_window.append(now_mono)
                while len(loop_rate_window) > 60 or (loop_rate_window and now_mono - loop_rate_window[0] > 3.0):
                    loop_rate_window.pop(0)
                live_hz = (len(loop_rate_window) - 1) / max(0.2, loop_rate_window[-1] - loop_rate_window[0]) if len(loop_rate_window) >= 2 else 0.0
                try:
                    csv_sz = session_mgr.csv_path.stat().st_size if (session_mgr.csv_path and session_mgr.csv_path.exists()) else 0
                    raw_p = (
                        session_mgr.logs_dir / session_mgr.csv_path.name.replace("_hscan_motec.csv", "_raw.log")
                        if session_mgr.csv_path
                        else None
                    )
                    raw_sz = raw_p.stat().st_size if (raw_p and raw_p.exists()) else 0
                    snap_frames = {}
                    now_wall = time.time()
                    for k_id, st_f in can_frame_stats.items():
                        span = max(0.5, st_f["last_ts"] - st_f["first_ts"])
                        snap_frames[k_id] = {
                            "count": st_f["count"],
                            "hz": round(st_f["count"] / span, 1) if st_f["count"] > 1 else 0.0,
                            "hex": st_f["hex"],
                            "age_s": round(max(0.0, now_wall - st_f["last_ts"]), 1),
                        }
                    with telemetry_server.telemetry_lock:
                        telemetry_server.latest_telemetry.update({
                            "timestamp": now,
                            "rpm": s.rpm,
                            "speed": round(effective_speed * 0.621371, 1),
                            "speed_kmh": round(effective_speed, 1),
                            "throttle": round(s.throttle_pct, 1),
                            "throttle_blade": round(s.throttle_blade_pct, 1),
                            "engine_load": round(s.engine_load_pct, 1),
                            "brake_pressure": round(s.brake_pressure_pct, 1),
                            "brake_raw": int(s.brake_pressure_raw),
                            "brake_switch": s.brake_switch,
                            "steering": round(s.steering_deg, 1),
                            "steering_rate": round(s.steering_rate_dps, 1),
                            "gear": s.gear,
                            "fl": round(s.wheel_fl_kmh, 1),
                            "fr": round(s.wheel_fr_kmh, 1),
                            "rl": round(s.wheel_rl_kmh, 1),
                            "rr": round(s.wheel_rr_kmh, 1),
                            "front_brake_slip": round(s.front_brake_slip_pct, 1),
                            "rear_drive_slip": round(s.rear_drive_slip_pct, 1),
                            "coast_flag": coast_flag_live,
                            "brake_throttle_overlap": overlap_flag_live,
                            "lat_g": round(s.lat_g, 2),
                            "long_g": round(s.long_g, 2),
                            "resultant_g": round(s.resultant_g, 2),
                            "peak_lat_g": round(peak_lat_g, 2),
                            "yaw": round(s.yaw_rate_dps, 1),
                            "coolant_temp": round(s.coolant_c, 1),
                            "oil_temp": round(s.oil_temp_c, 1),
                            "intake_temp": round(s.intake_temp_c, 1),
                            "ambient_temp": round(s.ambient_temp_c, 1),
                            "cat_temp": round(s.cat_temp_c, 1),
                            "map_kpa": round(s.map_kpa, 1),
                            "maf_gps": round(s.maf_gps, 2),
                            "baro_kpa": round(s.baro_kpa, 1),
                            "stft_b1": round(s.stft_b1_pct, 2),
                            "ltft_b1": round(s.ltft_b1_pct, 2),
                            "lambda_cmd": round(s.lambda_cmd, 4),
                            "timing_adv": round(s.timing_adv_deg, 1),
                            "fuel_level": round(s.fuel_level_pct, 1),
                            "battery_v": round(s.battery_v, 2),
                            "lap": current_lap,
                            "lap_time": round(current_lap_time, 2),
                            "best_lap": round(best_lap_time, 2),
                            "delta": round(current_lap_time - best_lap_time, 2) if best_lap_time > 0 else 0.0,
                            "gps_fix": gps.fix_valid and gps_alive,
                            "gps_alive": gps_alive,
                            "sats": gps.sats,
                            "lat": round(gps.lat, 7),
                            "lon": round(gps.lon, 7),
                            "alt": round(gps.altitude, 1),
                            "gps_speed": round(gps.speed_kmh * 0.621371, 1),
                            "heading": round(gps.heading, 1),
                            "is_recording": session_mgr.is_recording,
                            "session_name": session_mgr.csv_path.name if session_mgr.csv_path else "",
                            "session_time": f"{m_s:02d}:{s_s:02d}",
                            "session_records": session_mgr.record_count,
                            "gopro_recording": gopro.is_recording if gopro else False,
                            "gopro_connected": gopro.is_connected if gopro else False,
                        })
                        telemetry_server.debug_state.update({
                            "loop_hz": round(live_hz, 1),
                            "overflow_count": getattr(backend, "overflow_count", 0),
                            "csv_file": session_mgr.csv_path.name if session_mgr.csv_path else "",
                            "csv_bytes": csv_sz,
                            "raw_file": raw_p.name if (raw_p and raw_p.exists()) else "",
                            "raw_bytes": raw_sz,
                            "can_frames": snap_frames,
                            "obd_disabled": sorted(getattr(backend, "_obd_disabled", set())),
                            "detected_track": track_detector.venue_name,
                            "usb_reconnects": usb_reconnects,
                            "gopro_sync_offset_s": session_mgr.gopro_sync_offset_s,
                        })
                except Exception:
                    pass

            if udp_sock and (loop_count % 2 == 0):
                try:
                    pkt = json.dumps({
                        "rpm": round(s.rpm, 1),
                        "speed_kmh": round(effective_speed, 1),
                        "speed_mph": round(effective_speed * 0.621371, 1),
                        "throttle": round(s.throttle_pct, 1),
                        "brake": round(s.brake_pressure_pct, 1),
                        "steering": round(s.steering_deg, 1),
                        "gear": s.gear,
                        "coolant": round(s.coolant_c, 1),
                        "volts": round(s.battery_v, 2),
                        "lap": current_lap,
                        "lap_time": round(current_lap_time, 2),
                        "best_lap": round(best_lap_time, 2),
                        "sats": gps.sats,
                        "beacon": beacon,
                    }).encode("utf-8")
                    udp_sock.sendto(pkt, ("<broadcast>", UDP_PORT))
                except Exception:
                    pass

            loop_count += 1
            if not args.quiet and (loop_count % 5 == 0):
                rec_tag = "REC" if session_mgr.is_recording else "STBY"
                print(
                    f"{sess_dur:6.1f}s G{s.gear} RPM:{s.rpm:4.0f} SPD:{effective_speed:5.1f} "
                    f"TPS:{s.throttle_pct:4.0f}% BRK:{s.brake_pressure_pct:4.0f}% "
                    f"STR:{s.steering_deg:+6.1f}° LAT:{s.lat_g:+.2f}G [{rec_tag}]",
                    end="\r",
                )
    finally:
        saved_csv = session_mgr.csv_path
        session_mgr.stop_session(wait_for_export=True)
        backend.close()
        if udp_sock:
            udp_sock.close()

    return saved_csv


def main() -> None:
    parser = argparse.ArgumentParser(description="Mazda MX-5 ND-2 HS-CAN Track Telemetry Logger")
    parser.add_argument("--backend", choices=["elm327", "socketcan", "replay"], default="elm327")
    parser.add_argument("--bus", choices=["hs", "ms"], default="hs")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial port for elm327 backend")
    parser.add_argument("--baud", type=int, default=38400, help="Initial baud for elm327 backend")
    parser.add_argument("--no-boost", action="store_true", help="Disable ATBRD UART baud boost")
    parser.add_argument("--iface", default="can0", help="Linux SocketCAN interface (socketcan backend)")
    parser.add_argument("--replay-file", default=None, help="candump .log file for replay backend")
    parser.add_argument("--realtime", action="store_true", help="Pace replay at real wall-clock speed")
    parser.add_argument("--hz", type=int, default=None, help="Logging & MoTeC export sample rate (Hz)")
    parser.add_argument("--logs-dir", default=str(Path(__file__).parent / "logs"), help="Output logs directory")
    parser.add_argument("--venue", default=VENUE_NAME, help="Fallback track venue name for MoTeC metadata")
    parser.add_argument("--track", default="auto", help="Track ID from tracks.json or 'auto' for GPS proximity detection")
    parser.add_argument("--raw-can", action="store_true", help="Also record raw candump .log alongside CSV")
    parser.add_argument("--no-web", action="store_true", help="Disable embedded HTTP cockpit dashboard")
    parser.add_argument("--web-port", type=int, default=8080, help="HTTP cockpit dashboard port")
    parser.add_argument("--no-gps", action="store_true", help="Disable serial GPS receiver")
    parser.add_argument("--no-export", action="store_true", help="Skip auto .ld/.ldx conversion on stop")
    parser.add_argument("--quiet", action="store_true", help="Suppress live console ticker")
    args = parser.parse_args()
    run_logger(args)


if __name__ == "__main__":
    main()
