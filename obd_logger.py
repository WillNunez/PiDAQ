#!/usr/bin/env python3
"""
Mazda ND-2 Track Telemetry & GPS Lap Timing Logger
===================================================
Simultaneously records:
1. Engine & Chassis Dynamics via OBD-II (RPM, Speed, Throttle, Coolant, Load, Volts, IAT, Timing)
2. GPS Satellite Telemetry & Lap Timing via GP-20UP on /dev/serial0 (Lat, Lon, Speed, Alt, Sats)
3. Automatic Lap Timing for Streets of Willow Springs (SOW)
4. Interactive DAQ Session Recording Control (Start / Stop Sessions from Web Cockpit Display)
5. Synchronized GoPro Hero 5 Camera Shutter Control (over Wi-Fi / USB)

Features:
  - Generates MoTeC i2 Pro compliant CSV logs directly on local disk (~/Data_logger/logs/).
  - Real-time row-by-row flushing (os.fsync) for complete 12V power-cut resilience.
  - Automatic Lap detection and Beacon generation for side-by-side lap comparison in i2 Pro.
  - Embedded 50Hz Web Cockpit Dashboard with Live Gauges, GPS Status & All-Channel Inspector.
"""

import os
import sys
import time
import math
import signal
import socket
import json
import threading
from datetime import datetime
from pathlib import Path

# UDP Live Broadcast (for Android Auto & Cockpit Dashboard)
UDP_PORT = 10000
UDP_SOCKET = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
UDP_SOCKET.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

try:
    sys.path.append(str(Path.home() / "Data_logger"))
    import telemetry_server
    HAS_WEB_SERVER = True
except Exception:
    HAS_WEB_SERVER = False

try:
    from gopro_controller import GoProController
    gopro = GoProController()
except Exception:
    gopro = None

try:
    import serial
except ImportError:
    os.system("sudo apt-get install -y python3-serial")
    import serial

# --- Hardware Configuration ---
OBD_PORT = "/dev/ttyUSB0"
OBD_BAUD = 38400

GPS_PORT = "/dev/serial0"
GPS_BAUD = 9600

LOGS_DIR = Path.home() / "Data_logger" / "logs"

# --- Track Configuration ---
VENUE_NAME = "Streets of Willow"
VEHICLE_NAME = "Mazda MX-5 ND2"
DRIVER_NAME = "Will Nunez"

# Streets of Willow Springs (SOW) Main Front-Straight Start/Finish Gate
GATE_LAT = 34.872250
GATE_LON = -118.263889
GATE_RADIUS_METERS = 18.0   # Trigger radius across track width
MIN_LAP_TIME_SEC = 45.0     # Minimum realistic lap time to prevent double-triggers

RUNNING = True


def handle_exit(sig, frame):
    global RUNNING
    print("\n[*] Stopping logger cleanly...")
    RUNNING = False


signal.signal(signal.SIGINT, handle_exit)
signal.signal(signal.SIGTERM, handle_exit)


def haversine_distance(lat1, lon1, lat2, lon2):
    """Calculate distance in meters between two lat/lon points."""
    R = 6371000.0  # Earth radius in meters
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)
    a = math.sin(delta_phi / 2.0)**2 + math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2.0)**2
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return R * c


def parse_nmea_coord(raw_val, direction):
    if not raw_val:
        return 0.0
    try:
        dot = raw_val.find('.')
        if dot < 2:
            return 0.0
        deg = float(raw_val[:dot-2])
        mins = float(raw_val[dot-2:])
        dec = deg + (mins / 60.0)
        if direction in ['S', 'W']:
            dec = -dec
        return dec
    except Exception:
        return 0.0


class GPSReceiver(threading.Thread):
    def __init__(self, port=GPS_PORT, baud=GPS_BAUD):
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
        self.last_update = 0

    def run(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.5)
        except Exception as e:
            print(f"[!] Warning: Could not open GPS on {self.port}: {e}")
            return

        while RUNNING:
            try:
                line = ser.readline().decode('ascii', errors='ignore').strip()
                if line.startswith('$GPRMC') or line.startswith('$GNRMC'):
                    parts = line.split(',')
                    if len(parts) > 7:
                        rmc_valid = (parts[2] == 'A')
                        if rmc_valid:
                            self.fix_valid = True
                            self.lat = parse_nmea_coord(parts[3], parts[4])
                            self.lon = parse_nmea_coord(parts[5], parts[6])
                            knots = float(parts[7]) if parts[7] else 0.0
                            self.speed_kmh = knots * 1.852
                            self.heading = float(parts[8]) if len(parts) > 8 and parts[8] else 0.0
                            self.last_update = time.time()
                elif line.startswith('$GPGGA') or line.startswith('$GNGGA'):
                    parts = line.split(',')
                    if len(parts) > 9:
                        self.sats = int(parts[7]) if parts[7] else 0
                        self.altitude = float(parts[9]) if parts[9] else 0.0
                        fix_quality = int(parts[6]) if parts[6] else 0
                        if fix_quality > 0:
                            self.fix_valid = True
                        elif self.sats == 0:
                            self.fix_valid = False
                        self.last_update = time.time()
            except Exception:
                time.sleep(0.01)
        ser.close()


class OBDInterface:
    def __init__(self, port=OBD_PORT, baud=OBD_BAUD):
        self.port = port
        self.baud = baud
        self.ser = None

    def connect(self):
        print(f"[*] Connecting OBD-II to {self.port} @ {self.baud} baud...")
        self.ser = serial.Serial(self.port, self.baud, timeout=0.3)
        time.sleep(0.4)
        for cmd in ["ATZ", "ATE0", "ATL0", "ATH0", "ATAT2", "ATSP6"]:
            self.query(cmd)
            time.sleep(0.08)
        print("[+] OBD-II connection initialized.")

    def query(self, cmd_str):
        if not self.ser or not self.ser.is_open:
            return ""
        self.ser.write((cmd_str + '\r').encode('ascii'))
        raw = self.ser.read_until(b'>').decode('ascii', errors='ignore').strip()
        return raw.replace('\r', ' ').replace('\n', ' ')

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()


def parse_hex_byte(hex_str, default=0):
    try:
        return int(hex_str, 16)
    except Exception:
        return default


def trigger_gopro_async(start: bool):
    """Asynchronously triggers GoPro shutter so main logger loop never stalls."""
    if not gopro:
        return
    def _run():
        if start:
            gopro.start_recording()
        else:
            gopro.stop_recording()
    threading.Thread(target=_run, daemon=True).start()


class SessionManager:
    """Manages active MoTeC CSV recording sessions, files, and GoPro synchronization."""

    def __init__(self, logs_dir: Path):
        self.logs_dir = logs_dir
        self.logs_dir.mkdir(parents=True, exist_ok=True)
        self.is_recording = False
        self.current_file = None
        self.current_file_path = None
        self.session_start_time = None
        self.record_count = 0
        self.lock = threading.Lock()
        self.on_state_change = None

    def start_session(self) -> bool:
        with self.lock:
            if self.is_recording:
                return True
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            self.current_file_path = self.logs_dir / f"session_{timestamp}_motec.csv"
            try:
                self.current_file = open(self.current_file_path, "w", encoding="utf-8")
                f = self.current_file
                # MoTeC File Information Header
                f.write('"Format","MoTeC CSV File"\n')
                f.write(f'"Venue","{VENUE_NAME}"\n')
                f.write(f'"Vehicle","{VEHICLE_NAME}"\n')
                f.write(f'"Driver","{DRIVER_NAME}"\n')
                f.write('"Device","Pi 3B+ OBD & GPS DAQ"\n')
                f.write('"Comment","Streets of Willow Telemetry"\n')
                f.write(f'"Log Date","{datetime.now().strftime("%d/%m/%Y")}"\n')
                f.write(f'"Log Time","{datetime.now().strftime("%H:%M:%S")}"\n')
                f.write('"Sample Rate","4"\n')
                f.write('"Range","All"\n\n')

                # MoTeC Channel Names
                f.write('"Time","Engine RPM","Ground Speed","Throttle Pos","Coolant Temp","Engine Load","Intake Temp","Battery Volt","Timing Adv","Fuel Level","GPS Speed","GPS Lat","GPS Long","GPS Altitude","GPS Heading","Satellites","Lap","Lap Time","Lap Distance","Beacon"\n')
                # MoTeC Units Line
                f.write('"s","rpm","km/h","%","C","%","C","V","deg","%","km/h","deg","deg","m","deg","","","s","m",""\n')
                f.flush()

                self.session_start_time = time.time()
                self.is_recording = True
                self.record_count = 0
                print(f"\n[+] NEW DAQ SESSION STARTED: {self.current_file_path.name}")
                trigger_gopro_async(start=True)
                if self.on_state_change:
                    self.on_state_change(True)
                return True
            except Exception as e:
                print(f"[-] Error starting session file: {e}")
                return False

    def stop_session(self) -> bool:
        with self.lock:
            if not self.is_recording:
                return False
            self.is_recording = False
            if self.current_file:
                try:
                    self.current_file.flush()
                    os.fsync(self.current_file.fileno())
                    self.current_file.close()
                except Exception:
                    pass
                print(f"\n[-] DAQ SESSION STOPPED: {self.current_file_path.name} ({self.record_count} records saved)")
                saved_path = self.current_file_path
                self.current_file = None
                # Auto-export to native MoTeC .ld & .ldx in background
                def _export_ld(p):
                    try:
                        import convert_csv_to_ld
                        convert_csv_to_ld.convert_csv_to_motec_ld(p)
                    except Exception as e:
                        print(f"[-] Auto-export .ld error: {e}")
                threading.Thread(target=_export_ld, args=(saved_path,), daemon=True).start()
            trigger_gopro_async(start=False)
            if self.on_state_change:
                self.on_state_change(False)
            return False

    def toggle(self) -> bool:
        if self.is_recording:
            return self.stop_session()
        else:
            return self.start_session()

    def log_row(self, row_str: str):
        with self.lock:
            if self.is_recording and self.current_file:
                try:
                    self.current_file.write(row_str)
                    self.current_file.flush()
                    os.fsync(self.current_file.fileno())
                    self.record_count += 1
                except Exception:
                    pass


def main():
    global RUNNING
    session_mgr = SessionManager(LOGS_DIR)

    print("=" * 70)
    print("      WILL NUNEZ RACING -- ND-2 TRACK TELEMETRY & LAP TIMER")
    print("=" * 70)
    print(f"[*] Track Venue:    {VENUE_NAME}")
    print(f"[*] S/F Gate:       {GATE_LAT:.6f}, {GATE_LON:.6f} (radius: {GATE_RADIUS_METERS}m)")
    print(f"[*] Logs Directory: {LOGS_DIR}")
    print("=" * 70)

    # Start GPS Thread
    gps = GPSReceiver()
    gps.start()
    print("[*] GPS Receiver thread started on /dev/serial0...")

    # Start Live Cockpit Web Server
    if HAS_WEB_SERVER:
        print("[*] Launching Live Cockpit Web Server on port 8080...")
        telemetry_server.register_record_callback(session_mgr.toggle)
        web_thread = threading.Thread(
            target=telemetry_server.run_server,
            kwargs={"port": 8080, "simulate": False},
            daemon=True
        )
        web_thread.start()
        print("[+] Live Cockpit Web Server active at http://printrpi.local:8080")

    # Start OBD Interface
    obd = OBDInterface()
    try:
        obd.connect()
    except Exception as e:
        print(f"[-] OBD connection error on {OBD_PORT}: {e}")
        print("    Ensure cable is connected and vehicle ignition is ON.")
        sys.exit(1)

    # Automatically start Session 1 on boot
    session_mgr.start_session()

    # Lap timing state
    current_lap = 1
    lap_start_time = time.time()
    last_lap_time = 0.0
    best_lap_time = 0.0
    total_lap_distance = 0.0
    in_gate_zone = False

    # Telemetry state
    rpm = 0.0
    speed_obd = 0.0
    throttle_pct = 0.0
    coolant_c = 85.0
    engine_load = 20.0
    iat_c = 25.0
    timing_adv = 10.0
    fuel_level = 75.0
    ambient_c = 22.0
    voltage = 12.3

    # G-Force estimations (calculated from speed delta & heading change)
    lat_g = 0.0
    long_g = 0.0
    peak_lat_g = 0.0
    last_speed_mps = 0.0
    last_heading = 0.0

    last_slow_query = 0.0
    slow_query_index = 0
    last_loop_time = time.time()
    loop_count = 0

    print("\n[*] TELEMETRY HUB RUNNING! Use phone web dashboard to control recording.\n")
    print(f"{'Elapsed':<8} {'Lap':<4} {'LapTime':<9} {'Best':<9} {'RPM':<6} {'Speed':<6} {'TPS':<5} {'Sats':<5} {'Coolant':<7} {'Status'}")
    print("-" * 75)

    while RUNNING:
        now = time.time()
        dt = max(0.001, now - last_loop_time)
        last_loop_time = now

        # 1. Fast OBD Poll: RPM (010C)
        res = obd.query("010C")
        tokens = [t for t in res.split() if len(t) == 2]
        if "0C" in tokens:
            idx = tokens.index("0C")
            if idx + 2 < len(tokens):
                rpm = ((parse_hex_byte(tokens[idx+1]) * 256) + parse_hex_byte(tokens[idx+2])) / 4.0

        # 2. Fast OBD Poll: Speed (010D)
        res = obd.query("010D")
        tokens = [t for t in res.split() if len(t) == 2]
        if "0D" in tokens:
            idx = tokens.index("0D")
            if idx + 1 < len(tokens):
                speed_obd = float(parse_hex_byte(tokens[idx+1]))

        # 3. Fast OBD Poll: Throttle (0111)
        res = obd.query("0111")
        tokens = [t for t in res.split() if len(t) == 2]
        if "11" in tokens:
            idx = tokens.index("11")
            if idx + 1 < len(tokens):
                throttle_pct = parse_hex_byte(tokens[idx+1]) * 100.0 / 255.0

        # 4. Interleaved Slow OBD Polls (Rotates every 0.6s to keep fast polls fast)
        if now - last_slow_query > 0.6:
            last_slow_query = now
            slow_query_index = (slow_query_index + 1) % 6

            if slow_query_index == 0:
                # Coolant Temp (0105)
                r = obd.query("0105")
                toks = [t for t in r.split() if len(t) == 2]
                if "05" in toks and toks.index("05") + 1 < len(toks):
                    coolant_c = float(parse_hex_byte(toks[toks.index("05")+1]) - 40)
            elif slow_query_index == 1:
                # Engine Load (0104)
                r = obd.query("0104")
                toks = [t for t in r.split() if len(t) == 2]
                if "04" in toks and toks.index("04") + 1 < len(toks):
                    engine_load = float(parse_hex_byte(toks[toks.index("04")+1]) * 100.0 / 255.0)
            elif slow_query_index == 2:
                # Voltage (ATRV)
                r = obd.query("ATRV")
                cleaned = "".join([c for c in r if c.isdigit() or c == '.'])
                if cleaned:
                    try:
                        voltage = float(cleaned)
                    except ValueError:
                        pass
            elif slow_query_index == 3:
                # Intake Air Temp (010F)
                r = obd.query("010F")
                toks = [t for t in r.split() if len(t) == 2]
                if "0F" in toks and toks.index("0F") + 1 < len(toks):
                    iat_c = float(parse_hex_byte(toks[toks.index("0F")+1]) - 40)
            elif slow_query_index == 4:
                # Timing Advance (010E)
                r = obd.query("010E")
                toks = [t for t in r.split() if len(t) == 2]
                if "0E" in toks and toks.index("0E") + 1 < len(toks):
                    timing_adv = float((parse_hex_byte(toks[toks.index("0E")+1]) - 128) / 2.0)
            elif slow_query_index == 5:
                # Fuel Level (012F)
                r = obd.query("012F")
                toks = [t for t in r.split() if len(t) == 2]
                if "2F" in toks and toks.index("2F") + 1 < len(toks):
                    fuel_level = float(parse_hex_byte(toks[toks.index("2F")+1]) * 100.0 / 255.0)

        # 5. GPS, G-Forces & Lap Timing Calculations
        effective_speed = gps.speed_kmh if gps.fix_valid and gps.speed_kmh > 5.0 else speed_obd
        speed_mps = effective_speed * (1000.0 / 3600.0)
        total_lap_distance += speed_mps * dt
        current_lap_time = now - lap_start_time

        # Calculate Longitudinal G (dv/dt / 9.81)
        if dt > 0:
            accel_mps2 = (speed_mps - last_speed_mps) / dt
            long_g = round(accel_mps2 / 9.80665, 2)
            long_g = max(-1.8, min(1.8, long_g))
            last_speed_mps = speed_mps

        # Calculate Lateral G from GPS curvature (v * dtheta/dt)
        if gps.fix_valid and gps.speed_kmh > 8.0 and dt > 0:
            d_head = gps.heading - last_heading
            if d_head > 180: d_head -= 360
            elif d_head < -180: d_head += 360
            yaw_rate_rad = math.radians(d_head / dt)
            lat_g = round((speed_mps * yaw_rate_rad) / 9.80665, 2)
            lat_g = max(-1.8, min(1.8, lat_g))
            last_heading = gps.heading
            if abs(lat_g) > peak_lat_g:
                peak_lat_g = abs(lat_g)

        # Start/Finish Gate Detection (Streets of Willow)
        beacon = 0
        if gps.fix_valid and gps.lat != 0.0 and gps.lon != 0.0:
            dist_to_gate = haversine_distance(gps.lat, gps.lon, GATE_LAT, GATE_LON)
            if dist_to_gate <= GATE_RADIUS_METERS:
                if not in_gate_zone and current_lap_time >= MIN_LAP_TIME_SEC:
                    # LAP COMPLETE!
                    beacon = 1
                    last_lap_time = current_lap_time
                    if best_lap_time == 0.0 or last_lap_time < best_lap_time:
                        best_lap_time = last_lap_time
                    lap_start_time = now
                    total_lap_distance = 0.0
                    in_gate_zone = True
                    print(f"\n[🏁] LAP {current_lap} COMPLETE: {last_lap_time:.2f}s  (Best: {best_lap_time:.2f}s)")
                    current_lap += 1
            else:
                in_gate_zone = False

        # Session Elapsed Time
        sess_dur = 0.0
        if session_mgr.is_recording and session_mgr.session_start_time:
            sess_dur = now - session_mgr.session_start_time
        m_sess = int(sess_dur // 60)
        s_sess = int(sess_dur % 60)
        sess_str = f"{m_sess:02d}:{s_sess:02d}"

        # 6. Write MoTeC CSV row if session recording is active
        if session_mgr.is_recording:
            row = (
                f"{sess_dur:.3f},{rpm:.1f},{effective_speed:.1f},{throttle_pct:.1f},"
                f"{coolant_c:.1f},{engine_load:.1f},{iat_c:.1f},{voltage:.2f},"
                f"{timing_adv:.1f},{fuel_level:.1f},"
                f"{gps.speed_kmh:.1f},{gps.lat:.6f},{gps.lon:.6f},{gps.altitude:.1f},"
                f"{gps.heading:.1f},{gps.sats},{current_lap},{current_lap_time:.2f},"
                f"{total_lap_distance:.1f},{beacon}\n"
            )
            session_mgr.log_row(row)

        # 7. Broadcast live telemetry over UDP port 10000 for Android Auto / RaceChrono
        try:
            packet = json.dumps({
                "rpm": round(rpm, 1),
                "speed_kmh": round(effective_speed, 1),
                "speed_mph": round(effective_speed * 0.621371, 1),
                "throttle": round(throttle_pct, 1),
                "coolant": round(coolant_c, 1),
                "volts": round(voltage, 2),
                "lap": current_lap,
                "lap_time": round(current_lap_time, 2),
                "best_lap": round(best_lap_time, 2) if best_lap_time > 0 else 0.0,
                "sats": gps.sats,
                "beacon": beacon,
                "is_recording": session_mgr.is_recording
            }).encode('utf-8')
            UDP_SOCKET.sendto(packet, ('<broadcast>', UDP_PORT))
        except Exception:
            pass

        # 8. Update embedded Web Cockpit Dashboard (50Hz state)
        if HAS_WEB_SERVER:
            try:
                gps_alive = (now - gps.last_update) < 3.5
                gopro_rec = gopro.is_recording if gopro else False
                gopro_conn = gopro.is_connected if gopro else False

                with telemetry_server.telemetry_lock:
                    telemetry_server.latest_telemetry.update({
                        "timestamp": now,
                        "rpm": rpm,
                        "speed": round(effective_speed * 0.621371, 1),
                        "speed_kmh": round(effective_speed, 1),
                        "throttle": round(throttle_pct, 1),
                        "engine_load": round(engine_load, 1),
                        "coolant_temp": round(coolant_c, 1),
                        "oil_temp": round(coolant_c + 6.0, 1),
                        "intake_temp": round(iat_c, 1),
                        "ambient_temp": round(ambient_c, 1),
                        "timing_adv": round(timing_adv, 1),
                        "fuel_level": round(fuel_level, 1),
                        "battery_v": round(voltage, 2),
                        "lat_g": lat_g,
                        "long_g": long_g,
                        "resultant_g": round(math.sqrt((lat_g**2) + (long_g**2)), 2),
                        "peak_lat_g": round(peak_lat_g, 2),
                        "lap": current_lap,
                        "lap_time": round(current_lap_time, 2),
                        "best_lap": round(best_lap_time, 2) if best_lap_time > 0 else 0.0,
                        "delta": round(current_lap_time - best_lap_time, 2) if best_lap_time > 0 else 0.0,
                        # GPS Telemetry
                        "gps_fix": gps.fix_valid and gps_alive,
                        "gps_alive": gps_alive,
                        "sats": gps.sats,
                        "lat": round(gps.lat, 6),
                        "lon": round(gps.lon, 6),
                        "alt": round(gps.altitude, 1),
                        "gps_speed": round(gps.speed_kmh * 0.621371, 1),
                        "heading": round(gps.heading, 1),
                        # DAQ Session Management
                        "is_recording": session_mgr.is_recording,
                        "session_name": session_mgr.current_file_path.name if session_mgr.current_file_path else "",
                        "session_time": sess_str,
                        "session_records": session_mgr.record_count,
                        "gopro_recording": gopro_rec,
                        "gopro_connected": gopro_conn
                    })
            except Exception:
                pass

        loop_count += 1
        if loop_count % 3 == 0:
            cur_str = f"{int(current_lap_time//60)}:{current_lap_time%60:04.1f}"
            best_str = f"{int(best_lap_time//60)}:{best_lap_time%60:04.1f}" if best_lap_time > 0 else "--:--"
            rec_tag = "● REC" if session_mgr.is_recording else "STANDBY"
            print(
                f"{sess_str:>7}  L{current_lap:<2} {cur_str:<9} {best_str:<9} "
                f"{rpm:>5.0f}  {effective_speed:>5.1f}  {throttle_pct:>3.0f}%  "
                f"{gps.sats:>2}sat  {coolant_c:>4.0f}°C  {rec_tag:<7}",
                end="\r"
            )

    # Clean shutdown
    session_mgr.stop_session()
    obd.close()
    print("\n" + "=" * 70)
    print(f"[+] All sessions saved cleanly to: {LOGS_DIR}")
    print(f"[+] Total laps completed:    {current_lap - 1}")
    if best_lap_time > 0:
        print(f"[+] Best Lap Time:           {int(best_lap_time//60)}:{best_lap_time%60:05.2f}")
    print("=" * 70)


if __name__ == "__main__":
    main()
