#!/usr/bin/env python3
"""
PiDAQ Live Terminal Debugger & Telemetry Monitor
================================================
Read-only live terminal dashboard for verifying that `nd2_logger.service`
(running `can_logger.py --raw-can`) is connected and outputting valid data.

Does NOT open `/dev/ttyUSB0` or `/dev/serial0` — completely safe to run while
logging in the car over Ethernet (`printrpi.local` / `169.254.x.x`) or Wi-Fi.

Usage:
  pidaq-debug                   # Live 4 Hz terminal dashboard (Ctrl+C to exit)
  python3 monitor_live.py       # Same, from repo directory
  python3 monitor_live.py --once  # Print one snapshot and exit
"""

import argparse
import glob
import os
import re
import socket
import subprocess
import sys
import time
from collections import deque
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# ANSI color helpers
RESET = "\033[0m"
BOLD = "\033[1m"
DIM = "\033[2m"
RED = "\033[31m"
GREEN = "\033[32m"
YELLOW = "\033[33m"
CYAN = "\033[36m"
WHITE = "\033[37m"

CAN_LABELS = {
    0x202: "Powertrain (RPM/Spd/Pedal)",
    0x086: "Steering Angle (EPS)",
    0x078: "Brake Press + LongG/Yaw",
    0x079: "Lateral G (DSC IMU)",
    0x215: "4-Wheel Speeds (ND2)",
    0x4B0: "4-Wheel Speeds (Alt)",
    0x420: "Coolant / Status",
}

_CANDUMP_RE = re.compile(r"^\(([\d.]+)\)\s+\S+\s+([0-9A-Fa-f]+)#([0-9A-Fa-f]*)$")


def _fmt_size(n_bytes: int) -> str:
    if n_bytes < 1024:
        return f"{n_bytes} B"
    if n_bytes < 1024 * 1024:
        return f"{n_bytes / 1024:.1f} KB"
    return f"{n_bytes / (1024 * 1024):.2f} MB"


def _run_cmd(cmd: List[str], timeout: float = 1.5) -> str:
    try:
        out = subprocess.check_output(cmd, stderr=subprocess.STDOUT, timeout=timeout)
        return out.decode("utf-8", errors="ignore").strip()
    except subprocess.CalledProcessError as exc:
        return (exc.output or b"").decode("utf-8", errors="ignore").strip()
    except Exception:
        return ""


def get_service_state() -> Tuple[str, str]:
    state = _run_cmd(["systemctl", "is-active", "nd2_logger.service"])
    if not state:
        state = "unknown"
    if state == "active":
        return state, f"{GREEN}{BOLD}ACTIVE{RESET}"
    if state in ("activating", "reloading"):
        return state, f"{YELLOW}{BOLD}WAITING / RETRYING{RESET}"
    return state, f"{RED}{BOLD}{state.upper()}{RESET}"


def get_journal_tail(lines: int = 5) -> List[str]:
    raw = _run_cmd(
        ["journalctl", "-u", "nd2_logger.service", "-n", str(lines), "--no-pager", "-o", "short"],
        timeout=2.0,
    )
    if not raw:
        return ["(no journalctl output available)"]
    out = []
    for line in raw.splitlines()[-lines:]:
        # Trim hostname prefix to fit cleanly in 100-col terminal
        m = re.match(r"^(\S+\s+\d+\s+\d+:\d+:\d+)\s+\S+\s+(.*)$", line)
        if m:
            line = f"{m.group(1)} | {m.group(2)}"
        out.append(line[:112])
    return out


def get_pi_ips() -> List[str]:
    raw = _run_cmd(["hostname", "-I"])
    ips = [tok for tok in raw.split() if "." in tok]
    if not ips:
        try:
            ips = [socket.gethostbyname(socket.gethostname())]
        except Exception:
            ips = ["127.0.0.1"]
    return ips


def find_latest_session(logs_dir: Path) -> Tuple[Optional[Path], Optional[Path]]:
    if not logs_dir.exists():
        return None, None
    csvs = sorted(
        logs_dir.glob("session_*_hscan_motec.csv"),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    if not csvs:
        csvs = sorted(
            logs_dir.glob("session_*_motec.csv"),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
    if not csvs:
        return None, None

    latest_csv = csvs[0]
    stem = latest_csv.name
    m = re.match(r"^(session_\d{8}_\d{6})", stem)
    raw_log = (logs_dir / f"{m.group(1)}_raw.log") if m else None
    if raw_log and not raw_log.exists():
        raw_log = None
    return latest_csv, raw_log


class SessionTailer:
    """Incrementally tails the active MoTeC CSV and raw candump log."""

    def __init__(self) -> None:
        self.csv_path: Optional[Path] = None
        self.csv_pos: int = 0
        self.headers: List[str] = []
        self.latest_row: Dict[str, float] = {}
        self.row_count: int = 0
        self.row_times: deque = deque(maxlen=120)
        self.last_csv_update: float = 0.0

        self.raw_path: Optional[Path] = None
        self.raw_pos: int = 0
        self.can_counts: Dict[int, int] = {}
        self.can_latest_hex: Dict[int, str] = {}
        self.can_recent_ts: Dict[int, deque] = {}
        self.last_raw_update: float = 0.0

    def attach(self, csv_path: Optional[Path], raw_path: Optional[Path]) -> None:
        if csv_path != self.csv_path:
            self.csv_path = csv_path
            self.csv_pos = 0
            self.headers = []
            self.latest_row = {}
            self.row_count = 0
            self.row_times.clear()
            self.last_csv_update = 0.0
            if csv_path and csv_path.exists():
                self._bootstrap_csv(csv_path)

        if raw_path != self.raw_path:
            self.raw_path = raw_path
            self.raw_pos = 0
            self.can_counts.clear()
            self.can_latest_hex.clear()
            self.can_recent_ts.clear()
            self.last_raw_update = 0.0
            if raw_path and raw_path.exists():
                self._bootstrap_raw(raw_path)

    def _bootstrap_csv(self, path: Path) -> None:
        try:
            with open(path, "r", encoding="utf-8", errors="ignore") as f:
                lines = f.readlines()
                self.csv_pos = f.tell()
            header_idx = -1
            for i, line in enumerate(lines[:30]):
                if line.startswith('"Time"') or line.startswith("Time,"):
                    header_idx = i
                    self.headers = [c.strip().strip('"') for c in line.strip().split(",")]
                    break
            if header_idx >= 0 and self.headers:
                data_lines = [l.strip() for l in lines[header_idx + 2 :] if l.strip()]
                self.row_count = len(data_lines)
                if data_lines:
                    self._parse_csv_line(data_lines[-1], record_rate=False)
                    self.last_csv_update = path.stat().st_mtime
        except Exception:
            pass

    def _bootstrap_raw(self, path: Path) -> None:
        try:
            size = path.stat().st_size
            with open(path, "r", encoding="utf-8", errors="ignore") as f:
                # Read up to last 256 KB on startup for instant table population
                if size > 262144:
                    f.seek(size - 262144)
                    f.readline()
                for line in f:
                    self._parse_raw_line(line, record_rate=False)
                self.raw_pos = f.tell()
            self.last_raw_update = path.stat().st_mtime
        except Exception:
            pass

    def _parse_csv_line(self, line: str, record_rate: bool = True) -> None:
        if not self.headers:
            return
        parts = line.split(",")
        if len(parts) < len(self.headers):
            return
        row: Dict[str, float] = {}
        for col, val in zip(self.headers, parts):
            try:
                row[col] = float(val.strip().strip('"'))
            except ValueError:
                row[col] = 0.0
        self.latest_row = row
        if record_rate:
            now = time.monotonic()
            self.row_count += 1
            self.row_times.append(now)
            self.last_csv_update = time.time()

    def _parse_raw_line(self, line: str, record_rate: bool = True) -> None:
        m = _CANDUMP_RE.match(line.strip())
        if not m:
            return
        arb_id = int(m.group(2), 16)
        payload = m.group(3).upper()
        spaced = " ".join(payload[i : i + 2] for i in range(0, len(payload), 2))
        self.can_counts[arb_id] = self.can_counts.get(arb_id, 0) + 1
        self.can_latest_hex[arb_id] = spaced
        if record_rate:
            now = time.monotonic()
            dq = self.can_recent_ts.setdefault(arb_id, deque(maxlen=100))
            dq.append(now)
            self.last_raw_update = time.time()

    def poll(self) -> None:
        if self.csv_path and self.csv_path.exists():
            try:
                size = self.csv_path.stat().st_size
                if size < self.csv_pos:
                    self.csv_pos = 0
                with open(self.csv_path, "r", encoding="utf-8", errors="ignore") as f:
                    f.seek(self.csv_pos)
                    for line in f:
                        s = line.strip()
                        if not s:
                            continue
                        if not self.headers and (s.startswith('"Time"') or s.startswith("Time,")):
                            self.headers = [c.strip().strip('"') for c in s.split(",")]
                            continue
                        if s.startswith('"'):
                            continue
                        self._parse_csv_line(s, record_rate=True)
                    self.csv_pos = f.tell()
            except Exception:
                pass

        if self.raw_path and self.raw_path.exists():
            try:
                size = self.raw_path.stat().st_size
                if size < self.raw_pos:
                    self.raw_pos = 0
                with open(self.raw_path, "r", encoding="utf-8", errors="ignore") as f:
                    f.seek(self.raw_pos)
                    for line in f:
                        self._parse_raw_line(line, record_rate=True)
                    self.raw_pos = f.tell()
            except Exception:
                pass

    def live_csv_hz(self) -> float:
        now = time.monotonic()
        recent = [t for t in self.row_times if now - t <= 3.0]
        if len(recent) < 2:
            return 0.0
        span = max(0.25, recent[-1] - recent[0])
        return (len(recent) - 1) / span

    def live_can_hz(self, arb_id: int) -> float:
        dq = self.can_recent_ts.get(arb_id)
        if not dq:
            return 0.0
        now = time.monotonic()
        recent = [t for t in dq if now - t <= 3.0]
        if len(recent) < 2:
            return 0.0
        span = max(0.25, recent[-1] - recent[0])
        return (len(recent) - 1) / span


def render_dashboard(
    tailer: SessionTailer,
    logs_dir: Path,
    svc_state: str,
    svc_badge: str,
    journal_lines: List[str],
    ips: List[str],
) -> str:
    now = time.time()
    usb_ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    usb_badge = (
        f"{GREEN}{BOLD}{', '.join(usb_ports)}{RESET}"
        if usb_ports
        else f"{RED}{BOLD}NOT DETECTED (/dev/ttyUSB0 missing){RESET}"
    )
    gps_exists = os.path.exists("/dev/serial0")
    gps_dev_badge = f"{GREEN}/dev/serial0{RESET}" if gps_exists else f"{YELLOW}missing{RESET}"

    csv_age = (now - tailer.last_csv_update) if tailer.last_csv_update else 9999.0
    is_live = csv_age < 3.0
    stream_badge = (
        f"{GREEN}{BOLD}LIVE ({tailer.live_csv_hz():.1f} Hz){RESET}"
        if is_live
        else (f"{YELLOW}STALE ({int(csv_age)}s ago){RESET}" if tailer.csv_path else f"{YELLOW}NO SESSION YET{RESET}")
    )

    r = tailer.latest_row
    def g(col: str, default: float = 0.0) -> float:
        return r.get(col, default)

    web_urls = " | ".join(f"http://{ip}:8080/channels" for ip in ips[:2])
    lines: List[str] = []
    lines.append(f"{CYAN}{BOLD}===================================================================================================={RESET}")
    lines.append(f"{CYAN}{BOLD}  WILL NUNEZ RACING // PiDAQ LIVE DEBUG TERMINAL   {RESET}{DIM}(Ctrl+C to exit — logger keeps running){RESET}")
    lines.append(f"{CYAN}{BOLD}===================================================================================================={RESET}")
    lines.append(
        f"  Service: {svc_badge}   |  USB CAN: {usb_badge}   |  GPS UART: {gps_dev_badge}"
    )
    lines.append(f"  Data:    {stream_badge}   |  Web UI:  {CYAN}{web_urls}{RESET}")

    if tailer.csv_path and tailer.csv_path.exists():
        csv_sz = _fmt_size(tailer.csv_path.stat().st_size)
        raw_sz = _fmt_size(tailer.raw_path.stat().st_size) if (tailer.raw_path and tailer.raw_path.exists()) else "n/a"
        lines.append(
            f"  Session: {BOLD}{tailer.csv_path.name}{RESET}  "
            f"({tailer.row_count} rows, t={g('Time'):.1f}s, CSV={csv_sz}, RAW={raw_sz})"
        )
    else:
        lines.append(f"  Session: {YELLOW}Waiting for first HS-CAN session in {logs_dir}{RESET}")

    # Panel 1: Driver Controls & Chassis
    lines.append(f"\n{BOLD}[ DRIVER CONTROLS & CHASSIS DYNAMICS (HS-CAN) ]{RESET}")
    lines.append(
        f"  RPM: {BOLD}{g('Engine RPM'):6.0f}{RESET}   "
        f"Speed: {BOLD}{g('Ground Speed'):5.1f} km/h{RESET} ({g('Ground Speed') * 0.621371:4.1f} mph)   "
        f"Gear: {BOLD}{int(g('Gear'))}{RESET}   "
        f"Pedal: {BOLD}{g('Throttle Pos'):5.1f}%{RESET}   "
        f"Blade: {g('Throttle Blade'):5.1f}%"
    )
    lines.append(
        f"  Brake: {BOLD}{g('Brake Pressure'):5.1f}%{RESET} (raw={int(g('Brake Pressure Raw')):<4d} sw={int(g('Brake Switch'))})   "
        f"Steer: {BOLD}{g('Steering Angle'):+6.1f} deg{RESET} ({g('Steering Rate'):+6.1f} d/s)   "
        f"Coast: {int(g('Coast Flag'))}  Overlap: {int(g('Brake Throttle Overlap'))}"
    )
    lines.append(
        f"  G-Force: Lat {BOLD}{g('G Force Lat'):+5.2f}G{RESET}  "
        f"Long {BOLD}{g('G Force Long'):+5.2f}G{RESET}  "
        f"Res {g('Resultant G'):4.2f}G   "
        f"Yaw: {g('Yaw Rate'):+6.1f} deg/s"
    )
    lines.append(
        f"  Wheels (km/h): FL {g('Wheel Speed FL'):5.1f}  FR {g('Wheel Speed FR'):5.1f}  "
        f"RL {g('Wheel Speed RL'):5.1f}  RR {g('Wheel Speed RR'):5.1f}   "
        f"Lockup: {g('Front Brake Slip'):4.1f}%  Spin: {g('Rear Drive Slip'):4.1f}%"
    )

    # Panel 2: Engine Health (OBD-II) & GPS
    lines.append(f"\n{BOLD}[ ENGINE HEALTH (OBD-II SLOW ROTATION) & GPS ]{RESET}")
    lines.append(
        f"  ECT: {g('Coolant Temp'):5.1f}C   IAT: {g('Intake Temp'):5.1f}C   "
        f"Oil: {g('Oil Temp'):5.1f}C   Cat: {g('Catalyst Temp'):5.1f}C   "
        f"Amb: {g('Ambient Temp'):4.1f}C   Batt: {g('Battery Volt'):5.2f}V"
    )
    lines.append(
        f"  Load: {g('Engine Load'):4.1f}%   MAP: {g('Manifold Pressure'):5.1f} kPa   "
        f"MAF: {g('MAF Air Flow'):5.2f} g/s   Tim: {g('Timing Adv'):+5.1f}d   "
        f"STFT/LTFT: {g('Short Fuel Trim'):+5.1f}/{g('Long Fuel Trim'):+5.1f}%   "
        f"Lam: {g('Commanded Lambda'):5.3f}   Fuel: {g('Fuel Level'):4.1f}%"
    )
    sats = int(g("Satellites"))
    gps_color = GREEN if sats >= 4 else YELLOW
    lines.append(
        f"  GPS: {gps_color}{sats} sats{RESET}   Spd: {g('GPS Speed'):5.1f} km/h   "
        f"Lat/Lon: {g('GPS Lat'):.6f}, {g('GPS Long'):.6f}   "
        f"Alt: {g('GPS Altitude'):5.1f}m   Hdg: {g('GPS Heading'):5.1f}d   "
        f"Lap {int(g('Lap'))} ({g('Lap Time'):.1f}s)"
    )

    # Panel 3: Raw CAN Frame Activity
    lines.append(f"\n{BOLD}[ RAW CAN FRAMES CAPTURED (from _raw.log) ]{RESET}")
    if tailer.can_counts:
        lines.append(f"  {'ID':<7} {'Frames':<9} {'Live Hz':<9} {'Latest Payload (Hex)':<26} {'Signal Role'}")
        lines.append("  " + "-" * 86)
        for arb_id in sorted(tailer.can_counts.keys()):
            cnt = tailer.can_counts[arb_id]
            hz = tailer.live_can_hz(arb_id)
            hx = tailer.can_latest_hex.get(arb_id, "")
            role = CAN_LABELS.get(arb_id, "Other")
            lines.append(f"  0x{arb_id:03X}   {cnt:<9d} {hz:<9.1f} {hx:<26} {role}")
    else:
        lines.append(f"  {YELLOW}(no raw CAN frames in latest session yet){RESET}")

    # Panel 4: Systemd Journal
    lines.append(f"\n{BOLD}[ RECENT SERVICE LOGS (nd2_logger.service) ]{RESET}")
    for jl in journal_lines:
        col = RED if ("Error" in jl or "FAILURE" in jl or "[-]" in jl) else (GREEN if "[+]" in jl else DIM)
        lines.append(f"  {col}{jl}{RESET}")

    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="PiDAQ Live Terminal Debugger")
    parser.add_argument(
        "--logs-dir",
        default=str(Path(__file__).resolve().parent / "logs"),
        help="Path to PiDAQ logs directory",
    )
    parser.add_argument("--interval", type=float, default=0.25, help="Refresh interval in seconds")
    parser.add_argument("--once", action="store_true", help="Print a single snapshot and exit")
    args = parser.parse_args()

    logs_dir = Path(args.logs_dir)
    tailer = SessionTailer()

    last_sys_poll = 0.0
    svc_state, svc_badge = ("unknown", "UNKNOWN")
    journal_lines: List[str] = []
    ips = get_pi_ips()

    try:
        while True:
            now = time.monotonic()
            csv_path, raw_path = find_latest_session(logs_dir)
            tailer.attach(csv_path, raw_path)
            tailer.poll()

            if now - last_sys_poll >= 2.0 or args.once:
                svc_state, svc_badge = get_service_state()
                journal_lines = get_journal_tail(5)
                ips = get_pi_ips()
                last_sys_poll = now

            frame = render_dashboard(tailer, logs_dir, svc_state, svc_badge, journal_lines, ips)
            if args.once:
                print(frame)
                return

            # Clear screen cleanly without scrollback flicker
            sys.stdout.write("\033[H\033[J" + frame + "\n")
            sys.stdout.flush()
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print(f"\n{CYAN}[*] Exited live debugger (nd2_logger.service continues running).{RESET}")


if __name__ == "__main__":
    main()
