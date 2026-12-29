#!/usr/bin/env python3
"""
Mazda MX-5 ND-2 Driveway CAN Probe & Calibration Utility
========================================================
Run this on the Raspberry Pi (or laptop) with your OBDMONSTER MS-327 (B083FML519)
plugged into the ND-2 OBD-II port and ignition ON (or engine idling).

What it does:
  1. Auto-detects serial port & tests ELM327 ATBRD UART baud boosting (up to 500k).
  2. Probes all ND-2 HS-CAN driver-coaching IDs (0x202, 0x086, 0x078, 0x079,
     0x215, 0x4B0, 0x420) and prints raw hex + decoded values.
  3. Measures achieved sampling rate (Hz) and overflow count.
  4. Optional `--calibrate`: captures stationary zero-offsets (straight steering,
     foot off brake, level ground) and writes `nd2_calibration.json`.
  5. Optional `--bus ms`: flips to 125 kbps MS-CAN (remember to flip the physical
     switch on the OBDMONSTER cable to MS-CAN!) and lists discovered MS-CAN IDs.

Examples:
  python3 probe_nd2_can.py                     # Probe HS-CAN + 10s live stream
  python3 probe_nd2_can.py --calibrate         # Save steering/brake/IMU zero-offsets
  python3 probe_nd2_can.py --bus ms --scan 6   # Scan MS-CAN IDs (switch on MS!)
"""

import argparse
import glob
import sys
import time
from collections import Counter
from pathlib import Path
from typing import Dict, List, Optional

try:
    import serial.tools.list_ports
except ImportError:
    serial = None

from can_backends import ELM327FilteredBackend
from nd2_dbc import (
    ID_BRAKE_IMU,
    ID_COOLANT,
    ID_LAT_IMU,
    ID_POWERTRAIN,
    ID_STEERING,
    ID_WHEEL_SPEEDS,
    ID_WHEEL_SPEEDS_ALT,
    ND2CANDecoder,
    ND2Calibration,
    parse_elm_can_line,
)

PROBE_DESCRIPTIONS = {
    ID_POWERTRAIN: "Powertrain (RPM, Speed, Accel Pedal)",
    ID_STEERING: "EPS Steering Wheel Angle",
    ID_BRAKE_IMU: "DSC Brake Pressure + Long G / Yaw",
    ID_LAT_IMU: "DSC Lateral G / Yaw",
    ID_WHEEL_SPEEDS: "ABS 4-Wheel Speeds (ND2 primary)",
    ID_WHEEL_SPEEDS_ALT: "ABS 4-Wheel Speeds (legacy/alt)",
    ID_COOLANT: "Coolant Temp (ECT)",
}


def auto_detect_port() -> Optional[str]:
    if serial is not None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        if ports:
            return ports[0]
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


def scan_mscan_passive(backend: ELM327FilteredBackend, duration_s: float = 5.0) -> None:
    """
    Passive 125 kbps MS-CAN ID discovery scan (physical toggle switch must be on MS-CAN).
    125 kbps is 4x slower than HS-CAN, so brief unfiltered ATMA captures are practical.
    """
    print(f"\n[*] Scanning MS-CAN (125 kbps) for {duration_s:.1f}s... (ensure physical switch is on MS-CAN)")
    backend._send_at("ATCRA", 0.1)
    backend.ser.reset_input_buffer()
    backend.ser.write(b"ATMA\r")

    counts: Counter = Counter()
    samples: Dict[int, bytes] = {}
    overflows = 0
    buf = bytearray()
    start = time.monotonic()

    while time.monotonic() - start < duration_s:
        waiting = backend.ser.in_waiting
        if waiting:
            buf.extend(backend.ser.read(waiting))
            if b"\r" in buf or b"\n" in buf:
                parts = buf.replace(b"\n", b"\r").split(b"\r")
                buf = bytearray(parts[-1])
                for raw in parts[:-1]:
                    line = raw.decode("ascii", errors="ignore")
                    if "BUFFER FULL" in line:
                        overflows += 1
                        backend.ser.write(b"ATMA\r")
                        continue
                    parsed = parse_elm_can_line(line)
                    if parsed:
                        arb_id, payload = parsed
                        counts[arb_id] += 1
                        samples[arb_id] = payload
        else:
            time.sleep(0.002)

    backend.ser.write(b"\r")
    time.sleep(0.15)
    backend.ser.reset_input_buffer()

    print(f"\n[+] Discovered {len(counts)} unique MS-CAN IDs (overflows: {overflows}):")
    print(f"{'CAN ID':<10} {'Frames':<10} {'Est Hz':<10} {'Sample Payload (Hex)'}")
    print("-" * 60)
    for arb_id, cnt in counts.most_common():
        hz = cnt / max(0.1, duration_s)
        hex_data = samples[arb_id].hex(" ").upper()
        print(f"0x{arb_id:03X}      {cnt:<10} {hz:<10.1f} {hex_data}")


def probe_hscan_ids(backend: ELM327FilteredBackend, decoder: ND2CANDecoder) -> List[int]:
    """Probe each expected ND-2 HS-CAN arbitration ID individually."""
    print("\n[*] Probing ND-2 HS-CAN Arbitration IDs (ignition must be ON/RUN)...")
    print(f"{'ID':<8} {'Status':<10} {'Raw Hex':<26} {'Role'}")
    print("-" * 78)

    found_ids: List[int] = []
    for arb_id, desc in PROBE_DESCRIPTIONS.items():
        frame = None
        for _ in range(3):
            frame = backend.capture_single_id(arb_id, timeout_s=0.12)
            if frame:
                break
        if frame:
            found_ids.append(arb_id)
            decoder.decode_frame(frame.arb_id, frame.data, frame.timestamp)
            hex_str = frame.data.hex(" ").upper()
            print(f"0x{arb_id:03X}    FOUND      {hex_str:<26} {desc}")
        else:
            print(f"0x{arb_id:03X}    --         {'(no frame seen)':<26} {desc}")

    return found_ids


def run_calibration(backend: ELM327FilteredBackend, found_ids: List[int], out_path: Path) -> None:
    """Capture stationary zero-offsets for steering, brake pressure, and DSC IMU."""
    print("\n" + "=" * 70)
    print("  STATIONARY ZERO-OFFSET CALIBRATION")
    print("  Keep car parked on level ground, steering STRAIGHT, foot OFF brake.")
    print("=" * 70)

    cal = ND2Calibration.load()
    dec = ND2CANDecoder(cal)

    steer_samples: List[int] = []
    brake_samples: List[int] = []
    long_samples: List[float] = []
    lat_samples: List[float] = []
    yaw_samples: List[float] = []

    for i in range(20):
        for arb_id in (ID_STEERING, ID_BRAKE_IMU, ID_LAT_IMU):
            if arb_id not in found_ids:
                continue
            f = backend.capture_single_id(arb_id, timeout_s=0.08)
            if not f:
                continue
            dec.decode_frame(f.arb_id, f.data, f.timestamp)
            if arb_id == ID_STEERING:
                steer_samples.append(dec.state.steering_raw)
            elif arb_id == ID_BRAKE_IMU:
                brake_samples.append(dec.state.brake_pressure_raw)
                if dec.state.has_can_imu:
                    long_samples.append(dec.state.long_g)
                yaw_samples.append(dec.state.yaw_rate_dps)
            elif arb_id == ID_LAT_IMU and dec.state.has_can_imu:
                lat_samples.append(dec.state.lat_g)
        print(f"    Sampling zero baseline... {i + 1}/20", end="\r")

    print()
    if steer_samples:
        cal.steer_zero_raw = round(sum(steer_samples) / len(steer_samples), 1)
        print(f"[+] Steering zero raw:  {cal.steer_zero_raw}")
    if brake_samples:
        cal.brake_zero_raw = round(sum(brake_samples) / len(brake_samples), 1)
        print(f"[+] Brake zero raw:     {cal.brake_zero_raw}")
    if long_samples:
        cal.long_g_zero_bias = round(cal.long_g_zero_bias + sum(long_samples) / len(long_samples), 4)
        print(f"[+] Long G zero bias:   {cal.long_g_zero_bias:+.4f} G")
    if lat_samples:
        cal.lat_g_zero_bias = round(cal.lat_g_zero_bias + sum(lat_samples) / len(lat_samples), 4)
        print(f"[+] Lat G zero bias:    {cal.lat_g_zero_bias:+.4f} G")
    if yaw_samples:
        cal.yaw_zero_bias = round(cal.yaw_zero_bias + sum(yaw_samples) / len(yaw_samples), 3)
        print(f"[+] Yaw zero bias:      {cal.yaw_zero_bias:+.3f} deg/s")

    cal.save(out_path)
    print(f"[+] Saved calibration to: {out_path}")


def run_live_monitor(backend: ELM327FilteredBackend, found_ids: List[int], duration_s: float) -> None:
    """Stream decoded driver-coaching channels live so you can test wheel, brake, throttle."""
    dec = ND2CANDecoder()

    # Configure backend with ONLY the IDs actually present on this car for max Hz
    fast = [i for i in (ID_POWERTRAIN, ID_STEERING, ID_BRAKE_IMU, ID_WHEEL_SPEEDS, ID_WHEEL_SPEEDS_ALT) if i in found_ids]
    if ID_WHEEL_SPEEDS in fast and ID_WHEEL_SPEEDS_ALT in fast:
        fast.remove(ID_WHEEL_SPEEDS_ALT)
    backend.fast_ids = fast
    backend.medium_ids = [i for i in (ID_LAT_IMU,) if i in found_ids]
    backend.slow_ids = [i for i in (ID_COOLANT,) if i in found_ids]

    print(f"\n[*] Live HS-CAN stream for {duration_s:.0f}s (turn steering wheel, press brake, blip throttle)...")
    print(f"{'Hz':<6} {'RPM':<6} {'TPS%':<6} {'Steer':<8} {'Brake%':<8} {'BrkRaw':<7} {'FL/FR/RL/RR (km/h)':<24} {'LatG':<6} {'LngG':<6} {'ECT':<5}")
    print("-" * 100)

    start = time.monotonic()
    ticks = 0
    total_frames = 0

    try:
        while time.monotonic() - start < duration_s:
            frames = backend.read_frames()
            for f in frames:
                dec.decode_frame(f.arb_id, f.data, f.timestamp)
            ticks += 1
            total_frames += len(frames)
            elapsed = max(0.05, time.monotonic() - start)
            hz = ticks / elapsed
            s = dec.state
            ws = f"{s.wheel_fl_kmh:4.1f}/{s.wheel_fr_kmh:4.1f}/{s.wheel_rl_kmh:4.1f}/{s.wheel_rr_kmh:4.1f}"
            print(
                f"{hz:5.1f}  {s.rpm:5.0f}  {s.throttle_pct:5.1f}  {s.steering_deg:+6.1f}°  "
                f"{s.brake_pressure_pct:6.1f}%  {s.brake_pressure_raw:<6d}  {ws:<24} "
                f"{s.lat_g:+5.2f}  {s.long_g:+5.2f}  {s.coolant_c:4.0f}C",
                end="\r",
            )
    except KeyboardInterrupt:
        pass

    elapsed = max(0.05, time.monotonic() - start)
    print("\n" + "-" * 100)
    print(f"[+] Achieved full-set sample rate: {ticks / elapsed:.1f} Hz ({total_frames / elapsed:.1f} CAN frames/sec)")
    print(f"[+] UART speed: {backend.active_baud} baud | Buffer overflows: {backend.overflow_count}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Mazda MX-5 ND-2 CAN Bus Probe & Calibration Tool")
    parser.add_argument("--port", default=None, help="Serial port (default: auto-detect, e.g. /dev/ttyUSB0 or COM3)")
    parser.add_argument("--baud", type=int, default=38400, help="Initial serial baud rate (default: 38400)")
    parser.add_argument("--bus", choices=["hs", "ms"], default="hs", help="CAN bus: hs (500k) or ms (125k)")
    parser.add_argument("--no-boost", action="store_true", help="Disable ATBRD UART baud boosting")
    parser.add_argument("--duration", type=float, default=12.0, help="Live monitor duration in seconds (default: 12)")
    parser.add_argument("--scan", type=float, default=5.0, help="MS-CAN passive scan duration in seconds (default: 5)")
    parser.add_argument("--calibrate", action="store_true", help="Run stationary zero-offset calibration and save JSON")
    args = parser.parse_args()

    port = args.port or auto_detect_port()
    if not port:
        print("[-] No serial port detected. Plug in your OBDMONSTER MS-327 USB cable and retry.")
        sys.exit(1)

    print("=" * 70)
    print("   WILL NUNEZ RACING // MAZDA ND-2 CAN PROBE (OBDMONSTER MS-327)")
    print("=" * 70)
    print(f"[*] Port: {port} | Bus: {args.bus.upper()}-CAN ({'500 kbps' if args.bus == 'hs' else '125 kbps'})")

    backend = ELM327FilteredBackend(
        port=port,
        baud=args.baud,
        bus=args.bus,
        try_baud_boost=not args.no_boost,
    )
    try:
        backend.connect()
    except Exception as exc:
        print(f"[-] Connection failed: {exc}")
        sys.exit(1)

    try:
        if args.bus == "ms":
            scan_mscan_passive(backend, duration_s=args.scan)
            return

        dec = ND2CANDecoder()
        found_ids = probe_hscan_ids(backend, dec)
        if not found_ids:
            print("\n[-] No ND-2 HS-CAN frames detected.")
            print("    Checklist:")
            print("    1. Verify the physical switch on the OBDMONSTER cable is set to HS-CAN.")
            print("    2. Turn car ignition to ON / RUN (not ACC).")
            return

        if args.calibrate:
            cal_path = Path(__file__).parent / "nd2_calibration.json"
            run_calibration(backend, found_ids, cal_path)

        if args.duration > 0:
            run_live_monitor(backend, found_ids, duration_s=args.duration)
    finally:
        backend.close()


if __name__ == "__main__":
    main()
