#!/usr/bin/env python3
"""
Will Nunez Racing - Real-Time HS-CAN & GPS Track Instrument Cluster
Modeled after Cadillac Racing / Cosworth CCW Mk2 Prototype Steering Wheel Display.
Features:
- Extra-Large Shift Lights (7500 Redline: Red @ 7000, Flashing Blue @ 7500)
- Big Lap Time & iRacing-Style Live Delta Bar (Green for gaining, Red for losing)
- 2D G-G Grip Circle (Friction Circle) with Big Resultant G Readout
- Throttle & Brake Vertical Bar Charts (Pedal Dynamics)
- Vehicle Health Monitor: Coolant Temp (ECT), Intake Air Temp (IAT), Battery V, Fuel Level
- Speed, Jumbo Gear Numeral
- Live GPS Satellite Lock & Satellite Count Status
- Interactive DAQ Session Recording Control (Start / Stop MoTeC Logging with 1 tap)
- Dedicated All-Channels Live OBD-II & Telemetry Diagnostic Inspector Page (/channels)
- MoTeC i2 Pro Ethernet DAQ Offload API & Web Portal (/motec)
"""

import os
import sys
import time
import math
import json
import socket
import shutil
import threading
from datetime import datetime
import io
import zipfile
from pathlib import Path
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse

# Global state shared with logger / simulator
latest_telemetry = {
    "timestamp": time.time(),
    "rpm": 0.0,
    "speed": 0.0,
    "speed_kmh": 0.0,
    "throttle": 0.0,
    "engine_load": 0.0,
    "brake_pressure": 0.0,
    "brake_switch": 0,
    "steering": 0.0,
    "gear": "N",
    "fl": 0.0,
    "fr": 0.0,
    "rl": 0.0,
    "rr": 0.0,
    "lat_g": 0.0,
    "long_g": 0.0,
    "resultant_g": 0.0,
    "peak_lat_g": 0.0,
    "yaw": 0.0,
    "coolant_temp": 88.0,
    "oil_temp": 94.0,
    "intake_temp": 28.0,
    "ambient_temp": 22.0,
    "timing_adv": 10.0,
    "fuel_level": 75.0,
    "battery_v": 13.5,
    "lap": 1,
    "lap_time": 0.0,
    "best_lap": 0.0,
    "delta": 0.0,
    "session_sec": 0,
    # GPS Telemetry
    "gps_fix": False,
    "gps_alive": False,
    "sats": 0,
    "lat": 0.0,
    "lon": 0.0,
    "alt": 0.0,
    "gps_speed": 0.0,
    "heading": 0.0,
    # DAQ Session Management
    "is_recording": True,
    "session_name": "",
    "session_time": "00:00",
    "session_records": 0,
    # GoPro Camera Status
    "gopro_recording": False,
    "gopro_connected": False,
    # Extended OBD-II & Driver Coaching Channels
    "brake_raw": 0,
    "steering_rate": 0.0,
    "front_brake_slip": 0.0,
    "rear_drive_slip": 0.0,
    "coast_flag": 0,
    "brake_throttle_overlap": 0,
    "throttle_blade": 0.0,
    "map_kpa": 0.0,
    "maf_gps": 0.0,
    "stft_b1": 0.0,
    "ltft_b1": 0.0,
    "lambda_cmd": 1.0,
    "cat_temp": 0.0,
    "baro_kpa": 101.0,
}

# Live diagnostics & raw CAN inspector state for /debug and /api/debug
debug_state = {
    "started_at": time.time(),
    "backend": "unknown",
    "bus": "hs",
    "port": "/dev/ttyUSB0",
    "can_connected": False,
    "can_status": "Initializing...",
    "chip_id": "",
    "uart_baud": 0,
    "overflow_count": 0,
    "loop_hz": 0.0,
    "last_error": "",
    "csv_file": "",
    "csv_bytes": 0,
    "raw_file": "",
    "raw_bytes": 0,
    "can_frames": {},
    "obd_disabled": [],
    "detected_track": "Streets of Willow",
    "usb_reconnects": 0,
    "gopro_sync_offset_s": None,
    "log_lines": [],
}

telemetry_lock = threading.Lock()
record_toggle_callback = None


def push_debug_log(msg: str) -> None:
    ts = datetime.now().strftime("%H:%M:%S")
    entry = f"[{ts}] {msg}"
    with telemetry_lock:
        logs = debug_state["log_lines"]
        logs.append(entry)
        if len(logs) > 80:
            del logs[:-80]


def register_record_callback(cb):
    global record_toggle_callback
    record_toggle_callback = cb


# RaceChrono DIY CAN Broadcast Configuration
RACECHRONO_PORT = 10000
racechrono_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
racechrono_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)


def get_motec_sessions():
    paths_to_check = [
        Path("/home/will_nunez/Data_logger/logs"),
        Path("/media/usb/logs"),
        Path("/media/usb"),
        Path("./logs"),
        Path(".")
    ]
    files = []
    seen = set()
    for d in paths_to_check:
        if d.exists():
            candidates = list(d.glob("*.csv")) + list(d.glob("*.ld*"))
            for p in sorted(candidates, key=lambda x: x.stat().st_mtime, reverse=True):
                if p.name not in seen and p.suffix.lower() in [".csv", ".ld", ".ldx"]:
                    seen.add(p.name)
                    st = p.stat()
                    if p.suffix.lower() == ".csv":
                        t_name = "MoTeC CSV Log (.csv)"
                    elif p.suffix.lower() == ".ld":
                        t_name = "MoTeC Log (.ld)"
                    else:
                        t_name = "MoTeC Beacons (.ldx)"

                    files.append({
                        "filename": p.name,
                        "path": str(p),
                        "size": st.st_size,
                        "size_str": f"{st.st_size / 1024:.1f} KB" if st.st_size < 1048576 else f"{st.st_size / 1048576:.2f} MB",
                        "mtime": st.st_mtime,
                        "date": datetime.fromtimestamp(st.st_mtime).strftime("%Y-%m-%d %H:%M:%S"),
                        "type": t_name
                    })
    return files


HTML_DASHBOARD = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
  <title>Will Nunez Racing // ND-2 Cockpit</title>
  <style>
    :root {
      --bg: #000000;
      --card-bg: #07090e;
      --border-white: #ffffff;
      --border-purple: #c026d3;
      --border-red: #ef4444;
      --border-blue: #2563eb;
      --border-amber: #eab308;
      --border-cyan: #06b6d4;
      --border-green: #22c55e;
      --text: #ffffff;
      --text-muted: #94a3b8;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: "Consolas", "Courier New", "Roboto Mono", -apple-system, sans-serif; }
    body {
      background: var(--bg);
      color: var(--text);
      overflow: hidden;
      height: 100vh;
      width: 100vw;
      display: flex;
      flex-direction: column;
      user-select: none;
      -webkit-user-select: none;
      touch-action: manipulation;
    }

    /* Extra-Large Shift Lights Bar */
    .shift-header {
      background: #000;
      padding: clamp(3px, 0.7vh, 6px) clamp(6px, 1.2vw, 10px) 2px clamp(6px, 1.2vw, 10px);
      display: flex;
      flex-direction: column;
      gap: 3px;
      flex-shrink: 0;
    }
    .shift-bar {
      display: flex;
      height: clamp(16px, 3.2vh, 26px);
      gap: clamp(3px, 0.6vw, 6px);
      background: #0a0d14;
      padding: 2px 5px;
      border-radius: 5px;
      border: 1px solid #222938;
      box-shadow: inset 0 2px 6px rgba(0,0,0,0.8);
    }
    .shift-led {
      flex: 1;
      border-radius: 4px;
      background: #151922;
      border: 1px solid rgba(255,255,255,0.04);
      transition: background 0.03s linear, box-shadow 0.03s linear;
    }
    .shift-led.green.active { background: #00e676; box-shadow: 0 0 14px #00e676, inset 0 0 4px #fff; }
    .shift-led.amber.active { background: #ffab00; box-shadow: 0 0 16px #ffab00, inset 0 0 4px #fff; }
    .shift-led.red.active   { background: #ff1744; box-shadow: 0 0 20px #ff1744, inset 0 0 5px #fff; }

    /* Flash All Blue at 7500 Redline */
    .shift-bar.flash-blue .shift-led {
      background: #00e5ff !important;
      box-shadow: 0 0 26px #00e5ff, inset 0 0 8px #ffffff !important;
      animation: strobe 0.08s infinite alternate;
    }
    @keyframes strobe {
      0% { opacity: 1; filter: brightness(1.4); }
      100% { opacity: 0.2; filter: brightness(0.6); }
    }

    /* Dynamic RPM Progress Bar */
    .rpm-bar-wrap {
      width: 100%;
      height: clamp(3px, 0.6vh, 4px);
      background: #111;
      border-radius: 2px;
      overflow: hidden;
      flex-shrink: 0;
    }
    .rpm-bar-fill {
      height: 100%;
      width: 0%;
      background: #00e676;
      transition: width 0.04s linear, background 0.05s ease;
    }
    .rpm-bar-fill.red  { background: #ff1744; box-shadow: 0 0 8px #ff1744; }
    .rpm-bar-fill.blue { background: #00e5ff; box-shadow: 0 0 12px #00e5ff; }

    /* Top Motorsport Branding Bar */
    .brand-bar {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding: clamp(2px, 0.5vh, 4px) clamp(6px, 1.2vw, 12px);
      background: #000;
      border-bottom: 1px solid #1c202a;
      flex-shrink: 0;
      gap: 4px;
    }
    .brand-left {
      display: flex;
      align-items: center;
      gap: clamp(6px, 1vw, 10px);
    }
    .v-badge {
      display: flex;
      align-items: center;
      gap: 3px;
    }
    .v-stripe { width: 5px; height: clamp(10px, 2vh, 14px); transform: skewX(-24deg); }
    .v-red { background: #ff1744; }
    .v-white { background: #ffffff; }
    .v-blue { background: #00b0ff; }
    .brand-title {
      font-size: clamp(10px, 1.3vw, 13px);
      font-weight: 900;
      letter-spacing: 1.2px;
      color: #ffffff;
      text-transform: uppercase;
    }
    .brand-sub {
      font-size: clamp(8px, 1vw, 10px);
      font-weight: 700;
      color: var(--text-muted);
      letter-spacing: 0.8px;
    }
    .brand-badges {
      display: flex;
      align-items: center;
      gap: clamp(3px, 0.6vw, 6px);
      flex-wrap: wrap;
    }
    .race-badge {
      border: 1px solid #3b82f6;
      border-radius: 3px;
      padding: clamp(1px, 0.3vh, 2px) clamp(4px, 0.8vw, 7px);
      font-size: clamp(8px, 1.2vh, 10px);
      font-weight: 800;
      color: #ffffff;
      background: #0f172a;
      display: inline-flex;
      align-items: center;
      text-decoration: none;
      white-space: nowrap;
    }
    .race-badge.rec {
      border-color: #ff1744;
      background: #2b0c10;
      color: #ff5252;
    }
    .race-badge.rec.active {
      background: #ff1744;
      color: #ffffff;
      box-shadow: 0 0 10px #ff1744;
      animation: blink 0.8s infinite;
    }
    @keyframes blink { 50% { opacity: 0.4; } }

    /* Main LMDh Cockpit Grid */
    .cockpit-grid {
      display: grid;
      grid-template-columns: minmax(170px, 1.15fr) minmax(210px, 1.7fr) minmax(170px, 1.15fr);
      gap: clamp(4px, 1vh, 8px);
      padding: clamp(3px, 0.7vh, 6px) clamp(6px, 1vw, 10px);
      flex: 1;
      min-height: 0;
      overflow: hidden;
    }

    .dash-box {
      background: var(--card-bg);
      border: 2px solid;
      border-radius: 4px;
      display: flex;
      flex-direction: column;
      overflow: hidden;
      position: relative;
      min-height: 0;
    }
    .box-header {
      font-size: clamp(8px, 1.2vh, 10px);
      font-weight: 800;
      letter-spacing: 0.8px;
      text-transform: uppercase;
      padding: clamp(2px, 0.4vh, 3px) clamp(4px, 0.8vw, 6px);
      display: flex;
      justify-content: space-between;
      align-items: center;
      flex-shrink: 0;
    }
    .box-white  { border-color: var(--border-white); }
    .box-white .box-header { background: #222; color: #fff; }
    .box-purple { border-color: var(--border-purple); }
    .box-purple .box-header { background: #3b0764; color: #f5d0fe; }
    .box-red    { border-color: var(--border-red); }
    .box-red .box-header { background: #450a0a; color: #fecaca; }
    .box-blue   { border-color: var(--border-blue); }
    .box-blue .box-header { background: #172554; color: #bfdbfe; }
    .box-green  { border-color: var(--border-green); }
    .box-green .box-header { background: #052e16; color: #bbf7d0; }

    .col-flex {
      display: flex;
      flex-direction: column;
      gap: clamp(3px, 0.8vh, 6px);
      height: 100%;
      min-height: 0;
    }

    /* 2D G-G Grip Circle */
    .gg-diagram-wrap {
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      flex: 1;
      padding: clamp(2px, 0.4vh, 4px);
      min-height: 0;
    }
    .resultant-wrap {
      text-align: center;
      margin-bottom: 1px;
      flex-shrink: 0;
    }
    .resultant-lbl {
      font-size: clamp(6.5px, 1.1vh, 8px);
      font-weight: 800;
      color: var(--text-muted);
      letter-spacing: 0.8px;
    }
    .resultant-num {
      font-size: clamp(18px, 4vh, 32px);
      font-weight: 900;
      line-height: 1;
      color: #ffffff;
      text-shadow: 0 0 15px rgba(0, 229, 255, 0.4);
    }
    .grip-circle {
      width: clamp(65px, 15vh, 115px);
      height: clamp(65px, 15vh, 115px);
      border-radius: 50%;
      border: 2px solid rgba(255,255,255,0.4);
      position: relative;
      background: radial-gradient(circle, rgba(0,229,255,0.06) 0%, rgba(0,0,0,0.8) 75%);
      box-shadow: inset 0 0 15px rgba(0,0,0,0.9);
      flex-shrink: 0;
    }
    .grip-ring-1 {
      position: absolute;
      top: 16.6%; left: 16.6%; width: 66.8%; height: 66.8%;
      border-radius: 50%;
      border: 1px dashed rgba(255,255,255,0.25);
    }
    .grip-ring-05 {
      position: absolute;
      top: 33.3%; left: 33.3%; width: 33.4%; height: 33.4%;
      border-radius: 50%;
      border: 1px dotted rgba(255,255,255,0.18);
    }
    .grip-cross-h, .grip-cross-v {
      position: absolute;
      background: rgba(255,255,255,0.18);
    }
    .grip-cross-h { top: 50%; left: 0; right: 0; height: 1px; }
    .grip-cross-v { left: 50%; top: 0; bottom: 0; width: 1px; }
    .grip-dot {
      width: 10px;
      height: 10px;
      border-radius: 50%;
      background: #00e5ff;
      box-shadow: 0 0 10px #00e5ff, 0 0 4px #fff;
      position: absolute;
      top: 50%;
      left: 50%;
      transform: translate(-50%, -50%);
      transition: top 0.05s ease-out, left 0.05s ease-out;
    }
    .grip-footer {
      display: flex;
      justify-content: space-around;
      width: 100%;
      margin-top: 2px;
      font-size: clamp(8px, 1.4vh, 11px);
      font-weight: 800;
      color: var(--text-muted);
      flex-shrink: 0;
    }

    /* CENTER COLUMN */
    .center-col {
      display: flex;
      flex-direction: column;
      justify-content: space-between;
      height: 100%;
      min-height: 0;
      gap: clamp(3px, 0.7vh, 6px);
    }
    .laptime-wrap {
      text-align: center;
      background: #080a10;
      border: 2px solid #3b82f6;
      border-radius: 5px;
      padding: clamp(2px, 0.4vh, 4px) clamp(6px, 1.2vw, 10px);
      flex-shrink: 0;
    }
    .laptime-lbl {
      font-size: clamp(7px, 1.2vh, 9px);
      font-weight: 800;
      letter-spacing: 1.2px;
      color: #94a3b8;
    }
    .laptime-num {
      font-size: clamp(20px, 5vh, 38px);
      font-weight: 900;
      color: #ffffff;
      letter-spacing: 1.5px;
      line-height: 1.05;
      text-shadow: 0 0 16px rgba(255,255,255,0.25);
    }
    .delta-container {
      background: #07090e;
      border: 1px solid #1e293b;
      border-radius: 4px;
      padding: clamp(2px, 0.4vh, 4px) clamp(4px, 1vw, 8px);
      flex-shrink: 0;
    }
    .delta-header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 1px;
    }
    .delta-tag {
      font-size: clamp(7px, 1.1vh, 9px);
      font-weight: 800;
      letter-spacing: 0.8px;
      color: var(--text-muted);
    }
    .delta-val {
      font-size: clamp(11px, 2.2vh, 17px);
      font-weight: 900;
      letter-spacing: 0.5px;
    }
    .delta-val.gaining { color: #00e676; text-shadow: 0 0 10px #00e676; }
    .delta-val.losing  { color: #ff1744; text-shadow: 0 0 10px #ff1744; }
    .delta-bar-track {
      width: 100%;
      height: clamp(8px, 1.6vh, 12px);
      background: #111624;
      border-radius: 2px;
      position: relative;
      overflow: hidden;
      display: flex;
    }
    .delta-center-line {
      position: absolute;
      left: 50%;
      top: 0;
      bottom: 0;
      width: 2px;
      background: #ffffff;
      z-index: 3;
      transform: translateX(-50%);
    }
    .delta-fill-left {
      position: absolute;
      right: 50%;
      top: 0;
      bottom: 0;
      background: linear-gradient(to left, #00c853, #00e676);
      box-shadow: 0 0 10px #00e676;
      width: 0%;
      transition: width 0.05s ease;
    }
    .delta-fill-right {
      position: absolute;
      left: 50%;
      top: 0;
      bottom: 0;
      background: linear-gradient(to right, #d50000, #ff1744);
      box-shadow: 0 0 10px #ff1744;
      width: 0%;
      transition: width 0.05s ease;
    }
    .delta-ticks {
      display: flex;
      justify-content: space-between;
      font-size: clamp(6.5px, 1vh, 8px);
      font-weight: 700;
      color: #64748b;
      margin-top: 1px;
    }

    /* Giant Gear & Speedometer Row */
    .gear-speed-row {
      display: flex;
      align-items: center;
      justify-content: space-around;
      background: #05070c;
      border: 2px solid #222938;
      border-radius: 6px;
      padding: clamp(3px, 0.7vh, 6px) clamp(6px, 1.2vw, 12px);
      flex: 1.2;
      min-height: 0;
    }
    .gear-jumbo {
      font-size: clamp(48px, 13vh, 105px);
      font-weight: 900;
      line-height: 0.85;
      color: #ffab00;
      text-shadow: 0 0 25px rgba(255, 171, 0, 0.4);
      min-width: clamp(40px, 9vw, 85px);
      text-align: center;
    }
    .speed-sub-wrap {
      display: flex;
      flex-direction: column;
      align-items: center;
    }
    .speed-big {
      font-size: clamp(32px, 9.5vh, 72px);
      font-weight: 900;
      line-height: 0.85;
      color: #ffffff;
      letter-spacing: -1.5px;
    }
    .speed-unit-lbl {
      font-size: clamp(9px, 1.8vh, 13px);
      font-weight: 900;
      color: #00e5ff;
      letter-spacing: 1.5px;
      cursor: pointer;
    }
    .rpm-digital {
      font-size: clamp(8.5px, 1.8vh, 13px);
      font-weight: 800;
      color: #94a3b8;
      letter-spacing: 0.8px;
      margin-top: 2px;
    }

    /* PEDALS: THROTTLE & BRAKE VERTICAL BAR CHARTS */
    .pedals-card {
      display: flex;
      gap: clamp(4px, 0.8vw, 8px);
      padding: clamp(3px, 0.5vh, 6px) clamp(4px, 0.8vw, 10px);
      flex: 1;
      min-height: 0;
    }
    .pedal-box {
      flex: 1;
      display: flex;
      flex-direction: column;
      align-items: center;
      background: #0b0e14;
      border: 1px solid #1e293b;
      border-radius: 4px;
      padding: clamp(2px, 0.4vh, 4px) clamp(3px, 0.6vw, 6px);
      min-height: 0;
    }
    .pedal-header-lbl {
      font-size: clamp(7.5px, 1.2vh, 9px);
      font-weight: 900;
      letter-spacing: 0.8px;
      margin-bottom: 1px;
    }
    .pedal-chart-track {
      flex: 1;
      width: 100%;
      background: #141824;
      border-radius: 3px;
      border: 1px solid rgba(255,255,255,0.08);
      position: relative;
      display: flex;
      align-items: flex-end;
      overflow: hidden;
      min-height: clamp(32px, 7vh, 80px);
    }
    .pedal-fill-bar {
      width: 100%;
      height: 0%;
      transition: height 0.04s linear;
    }
    .fill-throt {
      background: linear-gradient(to top, #00c853, #00e676, #00b0ff);
      box-shadow: 0 0 10px rgba(0,230,118,0.5);
    }
    .fill-brake {
      background: linear-gradient(to top, #b71c1c, #ff1744, #ff5252);
      box-shadow: 0 0 10px rgba(255,23,68,0.5);
    }
    .pedal-num-val {
      font-size: clamp(9.5px, 2vh, 15px);
      font-weight: 900;
      margin-top: 2px;
      color: #ffffff;
    }

    /* VEHICLE HEALTH TILE */
    .health-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      grid-template-rows: 1fr 1fr;
      flex: 1;
      min-height: 0;
      border-top: 1px solid rgba(255,255,255,0.12);
    }
    .health-cell {
      padding: clamp(2px, 0.4vh, 4px) clamp(4px, 0.8vw, 8px);
      display: flex;
      flex-direction: column;
      justify-content: center;
      border-right: 1px solid rgba(255,255,255,0.12);
      border-bottom: 1px solid rgba(255,255,255,0.12);
    }
    .health-cell:nth-child(2n) { border-right: none; }
    .health-cell:nth-child(3), .health-cell:nth-child(4) { border-bottom: none; }
    .health-lbl {
      font-size: clamp(6.5px, 1.1vh, 8px);
      font-weight: 800;
      color: var(--text-muted);
      letter-spacing: 0.5px;
      text-transform: uppercase;
    }
    .health-val {
      font-size: clamp(10.5px, 2.3vh, 17px);
      font-weight: 900;
      color: #ffffff;
      margin-top: 1px;
    }

    /* Motorsport Status Strip */
    .motorsport-strip {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: clamp(2px, 0.5vw, 4px);
      flex-shrink: 0;
    }
    .strip-box {
      background: #0f121a;
      border: 1px solid #2d3748;
      border-radius: 3px;
      padding: clamp(2px, 0.4vh, 3px) clamp(2px, 0.4vw, 4px);
      display: flex;
      flex-direction: column;
      align-items: center;
      min-width: 0;
    }
    .strip-tag {
      font-size: clamp(6.5px, 1.1vh, 8px);
      font-weight: 900;
      padding: 1px 3px;
      border-radius: 2px;
      text-transform: uppercase;
      margin-bottom: 1px;
    }
    .tag-green { background: #15803d; color: #fff; }
    .tag-red   { background: #b91c1c; color: #fff; }
    .tag-blue  { background: #1d4ed8; color: #fff; }
    .tag-cyan  { background: #0e7490; color: #fff; }
    .tag-amber { background: #b45309; color: #fff; }
    .strip-val {
      font-size: clamp(8px, 1.6vh, 12px);
      font-weight: 900;
      color: #ffffff;
      white-space: nowrap;
      overflow: hidden;
      text-overflow: ellipsis;
    }

    /* Bottom Tactile Touch Action Bar */
    .touch-dock {
      display: flex;
      gap: clamp(4px, 0.8vw, 8px);
      padding: clamp(3px, 0.6vh, 6px) clamp(6px, 1.2vw, 10px) clamp(3px, 0.8vh, 6px) clamp(6px, 1.2vw, 10px);
      background: #000;
      border-top: 1px solid #1c202a;
      height: clamp(34px, 6.8vh, 50px);
      flex-shrink: 0;
    }
    .tactile-btn {
      flex: 1;
      display: flex;
      align-items: center;
      justify-content: center;
      gap: clamp(3px, 0.5vw, 6px);
      border-radius: clamp(14px, 3vh, 26px);
      background: #0b0e14;
      border: 2px solid;
      color: #ffffff;
      font-size: clamp(8.5px, 1.6vh, 12px);
      font-weight: 900;
      letter-spacing: 0.4px;
      cursor: pointer;
      touch-action: manipulation;
      transition: transform 0.05s ease, background 0.15s ease;
      white-space: nowrap;
      min-width: 0;
      padding: 0 clamp(4px, 0.8vw, 8px);
    }
    .tactile-btn:active { transform: scale(0.96); }

    /* DAQ Session Record Button */
    .btn-daq {
      border-color: #22c55e;
      color: #4ade80;
      background: #052e16;
      box-shadow: 0 0 10px rgba(34,197,94,0.3);
      flex: 1.4;
    }
    .btn-daq.recording {
      border-color: #ff1744;
      background: #450a0a;
      color: #ffffff;
      box-shadow: 0 0 18px rgba(255,23,68,0.5);
      animation: pulse-border 1.5s infinite;
    }
    @keyframes pulse-border {
      0% { box-shadow: 0 0 10px rgba(255,23,68,0.4); }
      50% { box-shadow: 0 0 24px rgba(255,23,68,0.85); }
      100% { box-shadow: 0 0 10px rgba(255,23,68,0.4); }
    }

    .btn-gopro {
      border-color: #38bdf8;
      color: #7dd3fc;
      background: #082f49;
    }
    .btn-gopro.active {
      border-color: #ff1744;
      background: #b91c1c;
      color: #ffffff;
      box-shadow: 0 0 15px #ff1744;
    }
    .btn-zero {
      border-color: #eab308;
      color: #fef08a;
      box-shadow: 0 0 10px rgba(234,179,8,0.2);
    }
    .btn-unit {
      border-color: #06b6d4;
      color: #67e8f9;
      box-shadow: 0 0 10px rgba(6,182,212,0.2);
    }
    .btn-off {
      border-color: #475569;
      color: #94a3b8;
    }
    .btn-off.armed {
      border-color: #ff1744;
      background: #7f1d1d;
      color: #fff;
      box-shadow: 0 0 18px #ff1744;
    }

    /* RESPONSIVE LAYOUT FOR MOBILE / PORTRAIT (e.g. Google Pixel 9 Pro 412x915) */
    @media (orientation: portrait), (max-width: 680px) {
      body {
        overflow-y: auto !important;
        height: auto !important;
        min-height: 100vh;
        min-height: -webkit-fill-available;
      }
      .shift-header {
        padding: 4px 6px;
      }
      .shift-bar {
        height: 20px;
        gap: 3px;
      }
      .brand-bar {
        padding: 4px 8px;
        gap: 6px;
      }
      .brand-left {
        gap: 6px;
      }
      .brand-title {
        font-size: 11px;
      }
      .brand-sub {
        font-size: 8px;
      }
      .brand-badges {
        width: 100%;
        justify-content: space-between;
      }
      .cockpit-grid {
        display: flex !important;
        flex-direction: column !important;
        height: auto !important;
        min-height: auto !important;
        overflow: visible !important;
        gap: 8px;
        padding: 6px;
      }
      .center-col {
        order: 1;
        height: auto !important;
        gap: 6px;
      }
      .gear-speed-row {
        padding: 8px 12px;
        flex: none;
      }
      .gear-jumbo {
        font-size: 82px !important;
        min-width: 70px;
      }
      .speed-big {
        font-size: 60px !important;
      }
      .laptime-num {
        font-size: 32px !important;
      }
      .delta-val {
        font-size: 15px !important;
      }
      .motorsport-strip {
        gap: 4px;
      }
      .strip-box {
        padding: 4px;
      }
      .strip-val {
        font-size: 11px !important;
      }
      /* Left Column (Grip circle & Vehicle Health) */
      .col-flex:nth-child(1) {
        order: 2;
        height: auto !important;
        display: grid;
        grid-template-columns: 1fr 1fr;
        gap: 6px;
      }
      .grip-circle {
        width: 85px !important;
        height: 85px !important;
      }
      .resultant-num {
        font-size: 22px !important;
      }
      /* Right Column (Pedals & Lap Summary) */
      .col-flex:nth-child(3) {
        order: 3;
        height: auto !important;
        display: grid;
        grid-template-columns: 1fr 1fr;
        gap: 6px;
      }
      .pedal-chart-track {
        min-height: 55px !important;
      }
      /* Sticky Bottom Touch Dock in Portrait */
      .touch-dock {
        height: auto !important;
        flex-wrap: wrap !important;
        padding: 8px 6px;
        gap: 6px;
        position: sticky;
        bottom: 0;
        z-index: 99;
        background: rgba(0, 0, 0, 0.94);
        backdrop-filter: blur(10px);
        border-top: 1px solid #222938;
      }
      .tactile-btn {
        flex: 1 1 calc(50% - 6px) !important;
        height: 44px !important;
        font-size: 11px !important;
        border-radius: 8px !important;
      }
      .tactile-btn.btn-daq {
        flex: 1 1 100% !important;
        height: 48px !important;
        font-size: 13px !important;
      }
    }
  </style>
</head>
<body>

  <!-- Shift Lights Bar -->
  <div class="shift-header">
    <div class="shift-bar" id="shiftBar">
      <div class="shift-led green" id="led0"></div>
      <div class="shift-led green" id="led1"></div>
      <div class="shift-led green" id="led2"></div>
      <div class="shift-led green" id="led3"></div>
      <div class="shift-led green" id="led4"></div>
      <div class="shift-led green" id="led5"></div>
      <div class="shift-led amber" id="led6"></div>
      <div class="shift-led amber" id="led7"></div>
      <div class="shift-led amber" id="led8"></div>
      <div class="shift-led amber" id="led9"></div>
      <div class="shift-led amber" id="led10"></div>
      <div class="shift-led red" id="led11"></div>
      <div class="shift-led red" id="led12"></div>
      <div class="shift-led red" id="led13"></div>
      <div class="shift-led red" id="led14"></div>
      <div class="shift-led red" id="led15"></div>
    </div>
    <div class="rpm-bar-wrap">
      <div class="rpm-bar-fill" id="rpmBar"></div>
    </div>
  </div>

  <!-- Top Header Navigation & Status Bar -->
  <div class="brand-bar">
    <div class="brand-left">
      <div class="v-badge">
        <div class="v-stripe v-red"></div>
        <div class="v-stripe v-white"></div>
        <div class="v-stripe v-blue"></div>
      </div>
      <div>
        <div class="brand-title">WILL NUNEZ RACING</div>
        <div class="brand-sub">MAZDA ND-2 MX-5 // HS-CAN 500 KBPS</div>
      </div>
    </div>
    <div class="brand-badges">
      <!-- GPS Status Badge -->
      <div class="race-badge" id="gpsBadge" style="border-color:#eab308; background:#201802; color:#facc15;">
        <span id="gpsDot" style="display:inline-block; width:6px; height:6px; border-radius:50%; background:#facc15; margin-right:4px;"></span>
        <span id="gpsText">GPS: SEARCHING</span>
      </div>
      <!-- DAQ Session Badge -->
      <div class="race-badge rec active" id="daqBadge">
        <span id="daqDot" style="display:inline-block; width:6px; height:6px; border-radius:50%; background:#ff1744; margin-right:4px;"></span>
        <span id="daqText">REC 00:00</span>
      </div>
      <!-- GoPro Status Badge -->
      <div class="race-badge" id="topGoproBadge" style="border-color:#38bdf8; background:#082f49; color:#7dd3fc;">GOPRO STBY</div>
      <!-- Fullscreen Toggle Button -->
      <button class="race-badge" id="btnFullscreen" onclick="toggleFullscreen()" style="background:#1e293b; border-color:#06b6d4; color:#67e8f9; cursor:pointer;">⛶ FULLSCREEN</button>
      <!-- Navigation Links -->
      <a href="/channels" class="race-badge" style="background:#1e293b; border-color:#475569; color:#67e8f9;">📊 ALL CHANNELS</a>
      <a href="/debug" class="race-badge" style="background:#1e293b; border-color:#475569; color:#fbbf24;">🔧 DEBUG</a>
      <a href="/motec" class="race-badge" style="background:#1e293b; border-color:#475569; color:#f8fafc;">📁 MOTEC DAQ</a>
    </div>
  </div>

  <!-- Main Cockpit Screen Grid -->
  <div class="cockpit-grid">

    <!-- LEFT COLUMN: 2D Grip Circle & Vehicle Health -->
    <div class="col-flex">
      <!-- Box 1: 2D G-G Grip Circle -->
      <div class="dash-box box-white" style="flex: 1.2;">
        <div class="box-header">
          <span>GRIP CIRCLE // 2-AXIS IMU</span>
          <span style="color:#00e5ff;">1.5G SCALE</span>
        </div>
        <div class="gg-diagram-wrap">
          <div class="resultant-wrap">
            <div class="resultant-lbl">RESULTANT TOTAL G</div>
            <div class="resultant-num" id="resGVal">0.00 G</div>
          </div>
          <div class="grip-circle">
            <div class="grip-ring-1"></div>
            <div class="grip-ring-05"></div>
            <div class="grip-cross-h"></div>
            <div class="grip-cross-v"></div>
            <div class="grip-dot" id="gripDot"></div>
          </div>
          <div class="grip-footer">
            <span>LAT: <span id="latGVal" style="color:#fff;">+0.00G</span></span>
            <span>LNG: <span id="longGVal" style="color:#fff;">+0.00G</span></span>
          </div>
        </div>
      </div>

      <!-- Box 2: Vehicle Health -->
      <div class="dash-box box-green" style="flex: 1.0;">
        <div class="box-header">
          <span>VEHICLE HEALTH</span>
          <span style="color:#4ade80;">OBD-II</span>
        </div>
        <div class="health-grid">
          <div class="health-cell">
            <span class="health-lbl">COOLANT (ECT)</span>
            <span class="health-val" id="ectVal" style="color:#22c55e;">88&deg;C</span>
          </div>
          <div class="health-cell">
            <span class="health-lbl">INTAKE (IAT)</span>
            <span class="health-val" id="iatVal" style="color:#38bdf8;">28&deg;C</span>
          </div>
          <div class="health-cell">
            <span class="health-lbl">BATTERY</span>
            <span class="health-val" id="battVal" style="color:#facc15;">13.5 V</span>
          </div>
          <div class="health-cell">
            <span class="health-lbl">ENGINE LOAD</span>
            <span class="health-val" id="loadVal">20%</span>
          </div>
        </div>
      </div>
    </div>

    <!-- CENTER COLUMN: Lap Time, iRacing Delta Bar, Speed & Giant Gear -->
    <div class="center-col">
      <div class="laptime-wrap">
        <div class="laptime-lbl">LAP TIME (SOW)</div>
        <div class="laptime-num" id="lapTimeVal">00:00.00</div>
      </div>

      <div class="delta-container">
        <div class="delta-header">
          <span class="delta-tag">LAP DELTA (vs BEST)</span>
          <span class="delta-val gaining" id="deltaVal">0.00 s</span>
        </div>
        <div class="delta-bar-track">
          <div class="delta-center-line"></div>
          <div class="delta-fill-left" id="deltaBarLeft"></div>
          <div class="delta-fill-right" id="deltaBarRight"></div>
        </div>
        <div class="delta-ticks">
          <span>-1.0s</span>
          <span>-0.5s</span>
          <span>0.0</span>
          <span>+0.5s</span>
          <span>+1.0s</span>
        </div>
      </div>

      <div class="gear-speed-row">
        <div class="gear-jumbo" id="gearNum">N</div>
        <div class="speed-sub-wrap">
          <div class="speed-big" id="speedNum">0</div>
          <div class="speed-unit-lbl" id="speedUnitBtn" onclick="toggleUnit()">MPH</div>
          <div class="rpm-digital" id="rpmNum">0 RPM</div>
        </div>
      </div>

      <!-- Bottom Motorsport Status Strip -->
      <div class="motorsport-strip" style="width: 100%;">
        <div class="strip-box">
          <span class="strip-tag tag-cyan">STEER</span>
          <span class="strip-val" id="stripSteer">0.0&deg;</span>
        </div>
        <div class="strip-box">
          <span class="strip-tag tag-amber">PEAK G</span>
          <span class="strip-val" id="peakLatVal">0.00</span>
        </div>
        <div class="strip-box">
          <span class="strip-tag tag-green" id="satsTag">GPS SATS</span>
          <span class="strip-val" id="satsVal">0 SATS</span>
        </div>
        <div class="strip-box">
          <span class="strip-tag tag-red" id="motecTag">DAQ LOG</span>
          <span class="strip-val" id="motecStatusVal">REC</span>
        </div>
      </div>
    </div>

    <!-- RIGHT COLUMN: Throttle & Brake Bar Charts -->
    <div class="col-flex">
      <div class="dash-box box-blue" style="flex: 1.3;">
        <div class="box-header">
          <span>PEDAL DYNAMICS</span>
          <span id="brakeSwTag" style="color:#60a5fa;">STANDBY</span>
        </div>
        <div class="pedals-card">
          <!-- Throttle Bar Chart -->
          <div class="pedal-box">
            <span class="pedal-header-lbl" style="color:#00e676;">THROTTLE</span>
            <div class="pedal-chart-track">
              <div class="pedal-fill-bar fill-throt" id="throtBar"></div>
            </div>
            <span class="pedal-num-val" id="throtNum">0%</span>
          </div>
          <!-- Brake Pressure Bar Chart -->
          <div class="pedal-box">
            <span class="pedal-header-lbl" style="color:#ff1744;">BRAKE</span>
            <div class="pedal-chart-track">
              <div class="pedal-fill-bar fill-brake" id="brakeBar"></div>
            </div>
            <span class="pedal-num-val" id="loadBarNum">0%</span>
          </div>
        </div>
      </div>

      <!-- Box 2: Session Timing Summary -->
      <div class="dash-box box-purple" style="flex: 1.0;">
        <div class="box-header">
          <span>LAP SUMMARY</span>
          <span style="color:#f5d0fe;">SOW GATE</span>
        </div>
        <div class="health-grid">
          <div class="health-cell">
            <span class="health-lbl">CURRENT LAP</span>
            <span class="health-val" id="lapNumVal" style="color:#c084fc;">L1</span>
          </div>
          <div class="health-cell">
            <span class="health-lbl">BEST LAP</span>
            <span class="health-val" id="bestLapVal" style="color:#facc15;">--:--</span>
          </div>
          <div class="health-cell">
            <span class="health-lbl">TIMING ADV</span>
            <span class="health-val" id="timingVal" style="color:#38bdf8;">10.0&deg;</span>
          </div>
          <div class="health-cell">
            <span class="health-lbl">FUEL LEVEL</span>
            <span class="health-val" id="fuelVal">75%</span>
          </div>
        </div>
      </div>
    </div>

  </div>

  <!-- Bottom Backlit Tactile Action Dock -->
  <div class="touch-dock">
    <button class="tactile-btn btn-daq recording" id="btnDaqToggle" onclick="toggleDaqRecording()">
      <span id="btnDaqIcon">⏹</span> <span id="btnDaqText">STOP RECORDING (00:00)</span>
    </button>
    <button class="tactile-btn btn-gopro" id="btnGoPro" onclick="toggleGoPro()">
      <span>📹</span> <span id="btnGoProText">GOPRO</span>
    </button>
    <button class="tactile-btn btn-zero" onclick="zeroG()">
      <span>⚡</span> ZERO G
    </button>
    <button class="tactile-btn btn-unit" onclick="toggleUnit()">
      <span>⇄</span> <span id="btnUnitText">MPH</span>
    </button>
    <button class="tactile-btn btn-off" id="btnShutdown" onclick="requestShutdown()">
      <span>⏻</span> SHUTDOWN
    </button>
  </div>

  <script>
    let useMph = true;
    let peakLatG = 0.0;

    function toggleFullscreen() {
      if (!document.fullscreenElement) {
        document.documentElement.requestFullscreen().catch(err => {
          console.log('Fullscreen request failed:', err);
        });
      } else {
        if (document.exitFullscreen) {
          document.exitFullscreen();
        }
      }
    }
    document.addEventListener('fullscreenchange', () => {
      const btn = document.getElementById('btnFullscreen');
      if (btn) {
        btn.innerHTML = document.fullscreenElement ? '🗗 EXIT FULL' : '⛶ FULLSCREEN';
      }
    });

    function toggleUnit() {
      useMph = !useMph;
      const unit = useMph ? 'MPH' : 'KM/H';
      document.getElementById('speedUnitBtn').innerText = unit;
      document.getElementById('btnUnitText').innerText = unit;
    }

    function toggleDaqRecording() {
      fetch('/api/record/toggle', { method: 'POST' });
    }

    function toggleGoPro() {
      fetch('/api/gopro/toggle', { method: 'POST' });
    }

    function zeroG() {
      fetch('/api/zero_g', { method: 'POST' });
      peakLatG = 0.0;
      document.getElementById('peakLatVal').innerText = '0.00';
    }

    let shutdownArmed = false;
    function requestShutdown() {
      const btn = document.getElementById('btnShutdown');
      if (!shutdownArmed) {
        shutdownArmed = true;
        btn.classList.add('armed');
        btn.innerHTML = '<span>⚠️</span> TAP AGAIN TO SHUT DOWN';
        setTimeout(() => {
          shutdownArmed = false;
          btn.classList.remove('armed');
          btn.innerHTML = '<span>⏻</span> SHUTDOWN';
        }, 4000);
      } else {
        btn.innerHTML = '<span>⏳</span> SHUTTING DOWN...';
        fetch('/api/system/shutdown', { method: 'POST' });
      }
    }

    const evtSource = new EventSource('/stream');
    evtSource.onmessage = function(e) {
      const d = JSON.parse(e.data);

      // Speed & Gear
      const spd = useMph ? (d.speed) : (d.speed_kmh || (d.speed / 0.621371));
      document.getElementById('speedNum').innerText = Math.round(spd);
      document.getElementById('gearNum').innerText = (d.gear > 0) ? d.gear : 'N';
      document.getElementById('rpmNum').innerText = Math.round(d.rpm) + ' RPM';

      // Lap Time & iRacing-Style Delta Bar
      if (d.lap_time !== undefined) {
        const m = Math.floor(d.lap_time / 60);
        const s = (d.lap_time % 60).toFixed(2);
        document.getElementById('lapTimeVal').innerText = 
          (m < 10 ? '0' : '') + m + ':' + (s < 10 ? '0' : '') + s;
      }

      // Delta Bar (-1.0s to +1.0s scale)
      const delta = d.delta !== undefined ? d.delta : 0.0;
      const deltaValElem = document.getElementById('deltaVal');
      const barLeft = document.getElementById('deltaBarLeft');
      const barRight = document.getElementById('deltaBarRight');

      if (delta <= 0) {
        deltaValElem.className = 'delta-val gaining';
        deltaValElem.innerText = delta.toFixed(2) + ' s';
        const pct = Math.min(50, (Math.abs(delta) / 1.0) * 50);
        barLeft.style.width = pct + '%';
        barRight.style.width = '0%';
      } else {
        deltaValElem.className = 'delta-val losing';
        deltaValElem.innerText = '+' + delta.toFixed(2) + ' s';
        const pct = Math.min(50, (delta / 1.0) * 50);
        barRight.style.width = pct + '%';
        barLeft.style.width = '0%';
      }

      // Rev Counter & Shift Lights
      const rpm = d.rpm;
      const shiftBar = document.getElementById('shiftBar');
      const rpmBar = document.getElementById('rpmBar');
      const leds = document.querySelectorAll('.shift-led');

      const pctRpm = Math.min(100, Math.max(0, (rpm / 7500.0) * 100));
      rpmBar.style.width = pctRpm + '%';

      if (rpm >= 7500) {
        shiftBar.className = 'shift-bar flash-blue';
        rpmBar.className = 'rpm-bar-fill blue';
      } else if (rpm >= 7000) {
        shiftBar.className = 'shift-bar';
        rpmBar.className = 'rpm-bar-fill red';
        leds.forEach(led => led.classList.add('active'));
      } else {
        shiftBar.className = 'shift-bar';
        rpmBar.className = 'rpm-bar-fill';
        const thresholds = [
          4500, 4800, 5100, 5400, 5700, 6000,
          6200, 6400, 6600, 6800, 6950,
          7000, 7150, 7250, 7350, 7450
        ];
        leds.forEach((led, idx) => {
          if (rpm >= thresholds[idx]) {
            led.classList.add('active');
          } else {
            led.classList.remove('active');
          }
        });
      }

      // G-G Grip Circle & Resultant G
      const latG = d.lat_g || 0.0;
      const longG = d.long_g || 0.0;
      const resG = d.resultant_g || Math.sqrt((latG * latG) + (longG * longG));
      const resElem = document.getElementById('resGVal');
      resElem.innerText = resG.toFixed(2) + ' G';

      if (resG >= 1.2) {
        resElem.style.color = '#ff1744';
      } else if (resG >= 0.8) {
        resElem.style.color = '#ffab00';
      } else {
        resElem.style.color = '#ffffff';
      }

      const clampLat = Math.max(-1.5, Math.min(1.5, latG));
      const clampLong = Math.max(-1.5, Math.min(1.5, longG));
      const dotX = 50 + (clampLat / 1.5) * 44;
      const dotY = 50 - (clampLong / 1.5) * 44;
      const gripDot = document.getElementById('gripDot');
      gripDot.style.left = dotX + '%';
      gripDot.style.top = dotY + '%';

      document.getElementById('latGVal').innerText = (latG >= 0 ? '+' : '') + latG.toFixed(2) + 'G';
      document.getElementById('longGVal').innerText = (longG >= 0 ? '+' : '') + longG.toFixed(2) + 'G';
      if (Math.abs(latG) > peakLatG) {
        peakLatG = Math.abs(latG);
        document.getElementById('peakLatVal').innerText = peakLatG.toFixed(2);
      }
      document.getElementById('stripSteer').innerText = (d.steering || 0.0).toFixed(1) + '°';

      // Throttle & Brake Pressure Bar Charts (falls back to engine_load if OBD-only)
      const throtPct = Math.min(100, Math.max(0, Math.round(d.throttle)));
      document.getElementById('throtBar').style.height = throtPct + '%';
      document.getElementById('throtNum').innerText = throtPct + '%';

      const brakePct = Math.min(100, Math.max(0, Math.round(d.brake_pressure || 0)));
      document.getElementById('brakeBar').style.height = brakePct + '%';
      document.getElementById('loadBarNum').innerText = brakePct + '%';
      const brkTag = document.getElementById('brakeSwTag');
      if (brkTag) {
        if (d.brake_switch || brakePct >= 2) {
          brkTag.innerText = 'BRAKE ON';
          brkTag.style.color = '#ff1744';
        } else {
          brkTag.innerText = 'ACTIVE';
          brkTag.style.color = '#60a5fa';
        }
      }

      // Vehicle Health (ECT, IAT, Battery, Load)
      if (d.coolant_temp !== undefined) {
        const ect = Math.round(d.coolant_temp);
        const ectElem = document.getElementById('ectVal');
        ectElem.innerText = ect + '°C';
        if (ect >= 105) ectElem.style.color = '#ef4444';
        else if (ect >= 98) ectElem.style.color = '#f59e0b';
        else ectElem.style.color = '#22c55e';
      }
      if (d.intake_temp !== undefined) {
        document.getElementById('iatVal').innerText = Math.round(d.intake_temp) + '°C';
      }
      if (d.battery_v !== undefined) {
        document.getElementById('battVal').innerText = d.battery_v.toFixed(1) + ' V';
      }
      if (d.engine_load !== undefined) {
        document.getElementById('loadVal').innerText = Math.round(d.engine_load) + '%';
      }

      // Lap Summary
      document.getElementById('lapNumVal').innerText = 'L' + (d.lap || 1);
      if (d.best_lap && d.best_lap > 0) {
        const bm = Math.floor(d.best_lap / 60);
        const bs = (d.best_lap % 60).toFixed(2);
        document.getElementById('bestLapVal').innerText = (bm < 10 ? '0' : '') + bm + ':' + (bs < 10 ? '0' : '') + bs;
      }
      if (d.timing_adv !== undefined) {
        document.getElementById('timingVal').innerText = d.timing_adv.toFixed(1) + '°';
      }
      if (d.fuel_level !== undefined) {
        document.getElementById('fuelVal').innerText = Math.round(d.fuel_level) + '%';
      }

      // GPS Status & Satellites
      const sats = (d.sats !== undefined) ? d.sats : 0;
      const gpsFix = !!d.gps_fix;
      const gpsBadge = document.getElementById('gpsBadge');
      const gpsDot = document.getElementById('gpsDot');
      const gpsText = document.getElementById('gpsText');
      const satsVal = document.getElementById('satsVal');
      const satsTag = document.getElementById('satsTag');

      if (satsVal) satsVal.innerText = sats + ' SATS';

      if (gpsBadge && gpsDot && gpsText) {
        if (gpsFix && sats >= 4) {
          gpsBadge.style.borderColor = '#22c55e';
          gpsBadge.style.background = '#052e16';
          gpsBadge.style.color = '#4ade80';
          gpsDot.style.background = '#22c55e';
          gpsDot.style.boxShadow = '0 0 8px #22c55e';
          gpsText.innerText = 'GPS: 3D FIX (' + sats + ')';
          if (satsTag) satsTag.className = 'strip-tag tag-green';
        } else if (sats > 0) {
          gpsBadge.style.borderColor = '#eab308';
          gpsBadge.style.background = '#201802';
          gpsBadge.style.color = '#facc15';
          gpsDot.style.background = '#facc15';
          gpsDot.style.boxShadow = 'none';
          gpsText.innerText = 'GPS: LOCKING (' + sats + ')';
          if (satsTag) satsTag.className = 'strip-tag tag-amber';
        } else {
          gpsBadge.style.borderColor = '#ef4444';
          gpsBadge.style.background = '#2b0c10';
          gpsBadge.style.color = '#f87171';
          gpsDot.style.background = '#ef4444';
          gpsDot.style.boxShadow = 'none';
          gpsText.innerText = 'GPS: SEARCHING';
          if (satsTag) satsTag.className = 'strip-tag tag-red';
        }
      }

      // DAQ Session Recording State
      const isRec = !!d.is_recording;
      const sessTime = d.session_time || '00:00';
      const btnDaq = document.getElementById('btnDaqToggle');
      const btnDaqIcon = document.getElementById('btnDaqIcon');
      const btnDaqText = document.getElementById('btnDaqText');
      const daqBadge = document.getElementById('daqBadge');
      const daqDot = document.getElementById('daqDot');
      const daqText = document.getElementById('daqText');
      const motecTag = document.getElementById('motecTag');
      const motecVal = document.getElementById('motecStatusVal');

      if (btnDaq && btnDaqIcon && btnDaqText) {
        if (isRec) {
          btnDaq.className = 'tactile-btn btn-daq recording';
          btnDaqIcon.innerText = '⏹';
          btnDaqText.innerText = 'STOP REC (' + sessTime + ')';
          if (daqBadge) {
            daqBadge.className = 'race-badge rec active';
            if (daqDot) daqDot.style.display = 'inline-block';
            if (daqText) daqText.innerText = 'REC ' + sessTime;
          }
          if (motecTag) motecTag.className = 'strip-tag tag-red';
          if (motecVal) {
            motecVal.innerText = 'REC';
            motecVal.style.color = '#ff1744';
          }
        } else {
          btnDaq.className = 'tactile-btn btn-daq';
          btnDaqIcon.innerText = '●';
          btnDaqText.innerText = 'START RECORDING';
          if (daqBadge) {
            daqBadge.className = 'race-badge';
            daqBadge.style.borderColor = '#64748b';
            daqBadge.style.background = '#0f172a';
            daqBadge.style.color = '#94a3b8';
            if (daqDot) daqDot.style.display = 'none';
            if (daqText) daqText.innerText = 'STANDBY';
          }
          if (motecTag) motecTag.className = 'strip-tag tag-blue';
          if (motecVal) {
            motecVal.innerText = 'STBY';
            motecVal.style.color = '#94a3b8';
          }
        }
      }

      // GoPro Status & Badges
      const btnGoPro = document.getElementById('btnGoPro');
      const btnGoProText = document.getElementById('btnGoProText');
      const topGoproBadge = document.getElementById('topGoproBadge');
      if (d.gopro_recording) {
        if (btnGoPro) btnGoPro.classList.add('active');
        if (btnGoProText) btnGoProText.innerText = 'GP STOP';
        if (topGoproBadge) {
          topGoproBadge.classList.add('active');
          topGoproBadge.style.borderColor = '#ff1744';
          topGoproBadge.style.background = '#ff1744';
          topGoproBadge.style.color = '#fff';
          topGoproBadge.innerText = 'GOPRO REC';
        }
      } else {
        if (btnGoPro) btnGoPro.classList.remove('active');
        if (btnGoProText) btnGoProText.innerText = 'GOPRO';
        if (topGoproBadge) {
          topGoproBadge.classList.remove('active');
          topGoproBadge.style.borderColor = '#38bdf8';
          topGoproBadge.style.background = '#082f49';
          topGoproBadge.style.color = '#7dd3fc';
          topGoproBadge.innerText = 'GOPRO STBY';
        }
      }
    };
  </script>
</body>
</html>
"""


CHANNELS_HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no, viewport-fit=cover">
  <title>Will Nunez Racing // All OBD-II & Telemetry Channels</title>
  <style>
    :root {
      --bg: #07090e;
      --card-bg: #0e121b;
      --border: #1e2638;
      --text: #ffffff;
      --text-muted: #94a3b8;
      --accent: #2563eb;
      --green: #22c55e;
      --red: #ff1744;
      --amber: #eab308;
      --cyan: #06b6d4;
    }
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: "Consolas", "Courier New", "Roboto Mono", monospace, sans-serif; }
    body {
      background: var(--bg);
      color: var(--text);
      min-height: 100vh;
      display: flex;
      flex-direction: column;
      padding: 12px;
    }
    .header-bar {
      display: flex;
      justify-content: space-between;
      align-items: center;
      padding-bottom: 12px;
      border-bottom: 2px solid var(--accent);
      margin-bottom: 12px;
      flex-wrap: wrap;
      gap: 10px;
    }
    .header-title-wrap {
      display: flex;
      align-items: center;
      gap: 10px;
    }
    .v-stripe { width: 6px; height: 16px; transform: skewX(-24deg); display: inline-block; }
    .v-red { background: #ff1744; }
    .v-white { background: #ffffff; }
    .v-blue { background: #00b0ff; }
    .header-title {
      font-size: 16px;
      font-weight: 900;
      letter-spacing: 1px;
      color: #fff;
      text-transform: uppercase;
    }
    .header-sub {
      font-size: 11px;
      color: var(--text-muted);
      letter-spacing: 0.5px;
    }
    .nav-links {
      display: flex;
      gap: 8px;
      align-items: center;
    }
    .nav-btn {
      display: inline-flex;
      align-items: center;
      gap: 5px;
      padding: 6px 12px;
      border-radius: 4px;
      background: #172554;
      border: 1px solid #2563eb;
      color: #ffffff;
      text-decoration: none;
      font-size: 11px;
      font-weight: 800;
      letter-spacing: 0.5px;
      cursor: pointer;
      transition: background 0.15s ease;
    }
    .nav-btn:hover { background: #1d4ed8; }
    .nav-btn.active { background: #2563eb; border-color: #60a5fa; }
    
    .status-badges {
      display: flex;
      gap: 6px;
      margin-bottom: 12px;
      flex-wrap: wrap;
    }
    .badge {
      font-size: 10px;
      font-weight: 800;
      padding: 3px 8px;
      border-radius: 4px;
      border: 1px solid;
      display: inline-flex;
      align-items: center;
      gap: 4px;
    }
    .badge-green { border-color: var(--green); background: #052e16; color: #4ade80; }
    .badge-amber { border-color: var(--amber); background: #201802; color: #facc15; }
    .badge-red   { border-color: var(--red); background: #450a0a; color: #fca5a5; }
    .badge-blue  { border-color: var(--cyan); background: #082f49; color: #7dd3fc; }
    
    .filter-bar {
      display: flex;
      gap: 8px;
      margin-bottom: 12px;
      align-items: center;
      flex-wrap: wrap;
    }
    .filter-btn {
      padding: 5px 12px;
      border-radius: 4px;
      background: #141926;
      border: 1px solid #273349;
      color: var(--text-muted);
      font-size: 11px;
      font-weight: 800;
      cursor: pointer;
      transition: all 0.15s ease;
    }
    .filter-btn.active {
      background: #2563eb;
      color: #ffffff;
      border-color: #3b82f6;
    }
    .search-box {
      flex: 1;
      min-width: 180px;
      padding: 6px 12px;
      background: #101522;
      border: 1px solid #222d42;
      border-radius: 4px;
      color: #ffffff;
      font-size: 12px;
    }
    .search-box:focus {
      outline: none;
      border-color: #3b82f6;
    }

    .table-container {
      background: var(--card-bg);
      border: 1px solid var(--border);
      border-radius: 6px;
      overflow-x: auto;
      flex: 1;
    }
    table {
      width: 100%;
      border-collapse: collapse;
      text-align: left;
    }
    th {
      background: #111624;
      color: #94a3b8;
      font-size: 10px;
      font-weight: 800;
      letter-spacing: 1px;
      text-transform: uppercase;
      padding: 8px 12px;
      border-bottom: 1px solid var(--border);
      position: sticky;
      top: 0;
    }
    td {
      padding: 8px 12px;
      border-bottom: 1px solid rgba(255,255,255,0.04);
      font-size: 12px;
    }
    tr:hover td {
      background: rgba(255,255,255,0.02);
    }
    .chan-name {
      font-weight: 800;
      color: #ffffff;
      display: flex;
      align-items: center;
      gap: 6px;
    }
    .chan-pid {
      font-size: 10px;
      font-weight: 800;
      padding: 2px 6px;
      border-radius: 3px;
      background: #1e293b;
      color: #94a3b8;
    }
    .chan-val {
      font-size: 15px;
      font-weight: 900;
      color: #00e5ff;
      letter-spacing: 0.5px;
    }
    .chan-unit {
      color: var(--text-muted);
      font-size: 11px;
      margin-left: 3px;
    }
    .chan-range {
      font-size: 11px;
      color: #64748b;
    }
    .chan-desc {
      font-size: 11px;
      color: #94a3b8;
    }
    .cat-tag {
      font-size: 9px;
      font-weight: 800;
      padding: 2px 5px;
      border-radius: 2px;
      text-transform: uppercase;
    }
    .tag-engine  { background: #1e3a5f; color: #60a5fa; }
    .tag-health  { background: #064e3b; color: #34d399; }
    .tag-gps     { background: #581c87; color: #c084fc; }
    .tag-timing  { background: #7c2d12; color: #fb923c; }
    .tag-chassis { background: #374151; color: #d1d5db; }
  </style>
</head>
<body>

  <div class="header-bar">
    <div class="header-title-wrap">
      <div style="display:flex; gap:3px;">
        <div class="v-stripe v-red"></div>
        <div class="v-stripe v-white"></div>
        <div class="v-stripe v-blue"></div>
      </div>
      <div>
        <div class="header-title">ALL OBD-II & SATELLITE TELEMETRY CHANNELS</div>
        <div class="header-sub">MAZDA ND-2 MX-5 // REAL-TIME CHANNEL INSPECTOR</div>
      </div>
    </div>
    <div class="nav-links">
      <a href="/" class="nav-btn">&larr; 🏎 LIVE COCKPIT</a>
      <a href="/debug" class="nav-btn" style="color:#fbbf24;">🔧 DEBUG</a>
      <a href="/motec" class="nav-btn">📁 MOTEC DAQ</a>
    </div>
  </div>

  <div class="status-badges">
    <div class="badge badge-green" id="badgeObd">OBD-II: ACTIVE (38400 baud)</div>
    <div class="badge badge-amber" id="badgeGps">GPS: SEARCHING</div>
    <div class="badge badge-red" id="badgeDaq">DAQ: REC (00:00)</div>
    <div class="badge badge-blue" id="badgeGopro">GOPRO: STANDBY</div>
  </div>

  <div class="filter-bar">
    <button class="filter-btn active" onclick="setFilter('all')">ALL CHANNELS (<span id="countAll">28</span>)</button>
    <button class="filter-btn" onclick="setFilter('engine')">ENGINE DYNAMICS</button>
    <button class="filter-btn" onclick="setFilter('health')">POWERTRAIN HEALTH</button>
    <button class="filter-btn" onclick="setFilter('gps')">GPS SPATIAL</button>
    <button class="filter-btn" onclick="setFilter('timing')">LAP TIMING & DAQ</button>
    <input type="text" class="search-box" id="searchBox" placeholder="Search channels (e.g. RPM, ECT, Lat, 010C)..." oninput="applySearch()">
  </div>

  <div class="table-container">
    <table>
      <thead>
        <tr>
          <th>CATEGORY</th>
          <th>CHANNEL NAME</th>
          <th>PID / SOURCE</th>
          <th>LIVE VALUE</th>
          <th>MIN / MAX (SESSION)</th>
          <th>DESCRIPTION</th>
        </tr>
      </thead>
      <tbody id="channelsBody">
      </tbody>
    </table>
  </div>

  <script>
    const CHANNELS = [
      { id: 'rpm', name: 'Engine Speed', pid: '0x202 / 010C', cat: 'engine', unit: 'RPM', minSeen: Infinity, maxSeen: -Infinity, desc: 'Crankshaft rotational velocity' },
      { id: 'speed', name: 'Vehicle Ground Speed', pid: '0x202 / 010D', cat: 'engine', unit: 'MPH', minSeen: Infinity, maxSeen: -Infinity, desc: 'Chassis road speed from wheel speed sensors' },
      { id: 'throttle', name: 'Throttle / Accel Pedal', pid: '0x202 / 0111', cat: 'engine', unit: '%', minSeen: Infinity, maxSeen: -Infinity, desc: 'Accelerator pedal / throttle angle percentage' },
      { id: 'brake_pressure', name: 'Brake Master Pressure', pid: '0x078 (HS-CAN)', cat: 'engine', unit: '%', minSeen: Infinity, maxSeen: -Infinity, desc: 'Hydraulic brake pressure from DSC module (trail braking)' },
      { id: 'steering', name: 'Steering Wheel Angle', pid: '0x086 (HS-CAN)', cat: 'engine', unit: 'deg', minSeen: Infinity, maxSeen: -Infinity, desc: 'EPS steering wheel angle (+ right, - left)' },
      { id: 'gear', name: 'Current Gear (6MT)', pid: 'CALC-6MT', cat: 'engine', unit: '', minSeen: null, maxSeen: null, desc: 'Calculated ND-2 6MT gear from RPM & wheel speed' },
      { id: 'yaw', name: 'Chassis Yaw Rate', pid: '0x078 (HS-CAN)', cat: 'engine', unit: 'deg/s', minSeen: Infinity, maxSeen: -Infinity, desc: 'DSC gyro vertical-axis yaw rate (oversteer/understeer)' },
      { id: 'fl', name: 'Wheel Speed FL', pid: '0x215 (HS-CAN)', cat: 'engine', unit: 'km/h', minSeen: Infinity, maxSeen: -Infinity, desc: 'Front-Left ABS wheel speed (lockup detection)' },
      { id: 'fr', name: 'Wheel Speed FR', pid: '0x215 (HS-CAN)', cat: 'engine', unit: 'km/h', minSeen: Infinity, maxSeen: -Infinity, desc: 'Front-Right ABS wheel speed (lockup detection)' },
      { id: 'rl', name: 'Wheel Speed RL', pid: '0x215 (HS-CAN)', cat: 'engine', unit: 'km/h', minSeen: Infinity, maxSeen: -Infinity, desc: 'Rear-Left ABS wheel speed (wheelspin detection)' },
      { id: 'rr', name: 'Wheel Speed RR', pid: '0x215 (HS-CAN)', cat: 'engine', unit: 'km/h', minSeen: Infinity, maxSeen: -Infinity, desc: 'Rear-Right ABS wheel speed (wheelspin detection)' },
      { id: 'engine_load', name: 'Calculated Engine Load', pid: '0104', cat: 'engine', unit: '%', minSeen: Infinity, maxSeen: -Infinity, desc: 'Airflow vs peak volumetric efficiency' },
      { id: 'timing_adv', name: 'Ignition Timing Advance', pid: '010E', cat: 'engine', unit: '° BTDC', minSeen: Infinity, maxSeen: -Infinity, desc: 'Spark timing advance relative to Cylinder #1 TDC' },
      { id: 'coolant_temp', name: 'Coolant Temp (ECT)', pid: '0105', cat: 'health', unit: '°C', minSeen: Infinity, maxSeen: -Infinity, desc: 'Cylinder head / block coolant water jacket temp' },
      { id: 'intake_temp', name: 'Intake Air Temp (IAT)', pid: '010F', cat: 'health', unit: '°C', minSeen: Infinity, maxSeen: -Infinity, desc: 'Airbox / MAF intake manifold air temperature' },
      { id: 'ambient_temp', name: 'Ambient Air Temp (AAT)', pid: '0146', cat: 'health', unit: '°C', minSeen: Infinity, maxSeen: -Infinity, desc: 'Outside front-bumper ambient temperature' },
      { id: 'battery_v', name: 'Battery Voltage', pid: 'ATRV', cat: 'health', unit: 'V', minSeen: Infinity, maxSeen: -Infinity, desc: '12V bus voltage measured on OBD Pin 16' },
      { id: 'fuel_level', name: 'Fuel Tank Level Input', pid: '012F', cat: 'health', unit: '%', minSeen: Infinity, maxSeen: -Infinity, desc: 'Fuel tank level sender float percentage' },
      { id: 'sats', name: 'GPS Satellites Tracked', pid: 'NMEA-GGA', cat: 'gps', unit: 'Sats', minSeen: Infinity, maxSeen: -Infinity, desc: 'Active constellation satellites in view' },
      { id: 'gps_speed', name: 'GPS Doppler Ground Speed', pid: 'NMEA-RMC', cat: 'gps', unit: 'MPH', minSeen: Infinity, maxSeen: -Infinity, desc: 'Satellite Doppler ground speed velocity' },
      { id: 'lat', name: 'GPS Latitude', pid: 'NMEA-RMC', cat: 'gps', unit: 'deg', minSeen: null, maxSeen: null, desc: 'WGS84 decimal latitude coordinate' },
      { id: 'lon', name: 'GPS Longitude', pid: 'NMEA-RMC', cat: 'gps', unit: 'deg', minSeen: null, maxSeen: null, desc: 'WGS84 decimal longitude coordinate' },
      { id: 'alt', name: 'GPS Altitude', pid: 'NMEA-GGA', cat: 'gps', unit: 'm', minSeen: Infinity, maxSeen: -Infinity, desc: 'Mean sea level altitude elevation' },
      { id: 'heading', name: 'GPS Heading / Course', pid: 'NMEA-RMC', cat: 'gps', unit: 'deg', minSeen: Infinity, maxSeen: -Infinity, desc: 'Vehicle true ground track direction heading' },
      { id: 'lat_g', name: 'Lateral Accel (Lat G)', pid: 'CALC', cat: 'engine', unit: 'G', minSeen: Infinity, maxSeen: -Infinity, desc: 'Cornering grip acceleration' },
      { id: 'long_g', name: 'Longitudinal Accel (Long G)', pid: 'CALC', cat: 'engine', unit: 'G', minSeen: Infinity, maxSeen: -Infinity, desc: 'Braking (-G) and Acceleration (+G)' },
      { id: 'resultant_g', name: 'Resultant G (Friction Circle)', pid: 'CALC', cat: 'engine', unit: 'G', minSeen: Infinity, maxSeen: -Infinity, desc: 'Total vector magnitude grip: sqrt(Lat^2 + Long^2)' },
      { id: 'peak_lat_g', name: 'Peak Lateral G', pid: 'CALC', cat: 'engine', unit: 'G', minSeen: Infinity, maxSeen: -Infinity, desc: 'Maximum sustained lateral grip achieved this session' },
      { id: 'lap', name: 'Current Lap Number', pid: 'DAQ', cat: 'timing', unit: '', minSeen: null, maxSeen: null, desc: 'Streets of Willow (SOW) auto-detected lap count' },
      { id: 'lap_time', name: 'Current Lap Time', pid: 'DAQ', cat: 'timing', unit: 's', minSeen: null, maxSeen: null, desc: 'Running lap duration timer' },
      { id: 'best_lap', name: 'Session Best Lap Time', pid: 'DAQ', cat: 'timing', unit: 's', minSeen: null, maxSeen: null, desc: 'Fastest recorded lap at Streets of Willow today' },
      { id: 'delta', name: 'Live Lap Delta', pid: 'DAQ', cat: 'timing', unit: 's', minSeen: Infinity, maxSeen: -Infinity, desc: 'Time delta vs session best lap (- is gaining)' },
      { id: 'session_time', name: 'Session Duration', pid: 'DAQ', cat: 'timing', unit: '', minSeen: null, maxSeen: null, desc: 'Elapsed time of active MoTeC CSV recording' },
      { id: 'session_records', name: 'MoTeC CSV Rows Flushed', pid: 'DAQ', cat: 'timing', unit: 'Rows', minSeen: null, maxSeen: null, desc: 'Crash-resilient fsync rows written to MicroSD' }
    ];

    let currentFilter = 'all';
    let searchQuery = '';

    function getCatClass(cat) {
      if (cat === 'engine') return 'tag-engine';
      if (cat === 'health') return 'tag-health';
      if (cat === 'gps') return 'tag-gps';
      if (cat === 'timing') return 'tag-timing';
      return 'tag-chassis';
    }

    function renderTable() {
      const tbody = document.getElementById('channelsBody');
      const filtered = CHANNELS.filter(c => {
        const matchesCat = (currentFilter === 'all') || (c.cat === currentFilter);
        const q = searchQuery.toLowerCase();
        const matchesSearch = !q || c.name.toLowerCase().includes(q) || c.pid.toLowerCase().includes(q) || c.desc.toLowerCase().includes(q);
        return matchesCat && matchesSearch;
      });

      tbody.innerHTML = filtered.map(c => `
        <tr id="row_${c.id}">
          <td><span class="cat-tag ${getCatClass(c.cat)}">${c.cat.toUpperCase()}</span></td>
          <td class="chan-name">${c.name}</td>
          <td><span class="chan-pid">${c.pid}</span></td>
          <td><span class="chan-val" id="val_${c.id}">--</span><span class="chan-unit">${c.unit}</span></td>
          <td class="chan-range" id="range_${c.id}">--</td>
          <td class="chan-desc">${c.desc}</td>
        </tr>
      `).join('');
    }

    function setFilter(cat) {
      currentFilter = cat;
      document.querySelectorAll('.filter-btn').forEach(btn => {
        btn.classList.toggle('active', btn.innerText.toLowerCase().includes(cat));
      });
      renderTable();
    }

    function applySearch() {
      searchQuery = document.getElementById('searchBox').value;
      renderTable();
    }

    renderTable();

    // Stream live values
    const evtSource = new EventSource('/stream');
    evtSource.onmessage = function(e) {
      const d = JSON.parse(e.data);

      CHANNELS.forEach(c => {
        let v = d[c.id];
        if (v === undefined || v === null) return;

        // Formatting
        let formatted = v;
        if (typeof v === 'number') {
          if (c.id === 'lap_time' || c.id === 'best_lap') {
            const m = Math.floor(v / 60);
            const s = (v % 60).toFixed(2);
            formatted = (m < 10 ? '0' : '') + m + ':' + (s < 10 ? '0' : '') + s;
          } else if (c.id === 'rpm' || c.id === 'session_records' || c.id === 'sats') {
            formatted = Math.round(v);
          } else if (c.id === 'lat' || c.id === 'lon') {
            formatted = v.toFixed(6);
          } else {
            formatted = v.toFixed(1);
          }

          // Min/Max tracking
          if (c.minSeen !== null) {
            if (v < c.minSeen) c.minSeen = v;
            if (v > c.maxSeen) c.maxSeen = v;
            const rElem = document.getElementById('range_' + c.id);
            if (rElem && c.minSeen !== Infinity) {
              rElem.innerText = c.minSeen.toFixed(1) + ' / ' + c.maxSeen.toFixed(1);
            }
          }
        }

        const elem = document.getElementById('val_' + c.id);
        if (elem) {
          elem.innerText = formatted;
        }
      });

      // Update Badges
      const gpsFix = d.gps_fix;
      const sats = d.sats || 0;
      const bGps = document.getElementById('badgeGps');
      if (bGps) {
        if (gpsFix && sats >= 4) {
          bGps.className = 'badge badge-green';
          bGps.innerText = 'GPS: 3D FIX (' + sats + ' SATS)';
        } else if (sats > 0) {
          bGps.className = 'badge badge-amber';
          bGps.innerText = 'GPS: LOCKING (' + sats + ' SATS)';
        } else {
          bGps.className = 'badge badge-red';
          bGps.innerText = 'GPS: SEARCHING';
        }
      }

      const bDaq = document.getElementById('badgeDaq');
      if (bDaq) {
        if (d.is_recording) {
          bDaq.className = 'badge badge-red';
          bDaq.innerText = 'DAQ: REC (' + (d.session_time || '00:00') + ')';
        } else {
          bDaq.className = 'badge badge-blue';
          bDaq.innerText = 'DAQ: STANDBY';
        }
      }

      const bGp = document.getElementById('badgeGopro');
      if (bGp) {
        if (d.gopro_recording) {
          bGp.className = 'badge badge-red';
          bGp.innerText = 'GOPRO: RECORDING';
        } else {
          bGp.className = 'badge badge-blue';
          bGp.innerText = 'GOPRO: STANDBY';
        }
      }
    };
  </script>
</body>
</html>
"""


MOTEC_HTML_PORTAL = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <title>MoTeC i2 Pro // Ethernet DAQ Offload</title>
  <style>
    body { background: #0b0e14; color: #f0f3f8; font-family: "Segoe UI", -apple-system, sans-serif; padding: 24px; }
    .header { display: flex; justify-content: space-between; align-items: center; border-bottom: 2px solid #2563eb; padding-bottom: 12px; margin-bottom: 20px; }
    h1 { margin: 0; font-size: 22px; font-weight: 800; letter-spacing: 1px; color: #fff; }
    .status-badge { background: #15803d; color: #fff; padding: 4px 10px; border-radius: 4px; font-size: 12px; font-weight: 700; }
    .card { background: #131722; border: 1px solid #1e293b; border-radius: 8px; padding: 16px; margin-bottom: 20px; }
    table { width: 100%; border-collapse: collapse; margin-top: 10px; }
    th, td { text-align: left; padding: 10px 12px; border-bottom: 1px solid #1e293b; font-size: 13px; }
    th { color: #94a3b8; font-weight: 700; text-transform: uppercase; font-size: 11px; }
    tr:hover { background: rgba(255,255,255,0.03); }
    .btn { display: inline-flex; align-items: center; gap: 6px; padding: 6px 12px; border-radius: 4px; background: #2563eb; color: #fff; text-decoration: none; font-size: 12px; font-weight: 700; border: none; cursor: pointer; }
    .btn:hover { background: #1d4ed8; }
    .btn-zip { background: #059669; }
    .btn-zip:hover { background: #047857; }
    .tag-csv { background: #065f46; color: #6ee7b7; padding: 2px 6px; border-radius: 3px; font-weight: 800; font-size: 11px; }
    .tag-ld { background: #3b0764; color: #f5d0fe; padding: 2px 6px; border-radius: 3px; font-weight: 800; font-size: 11px; }
    .tag-ldx { background: #172554; color: #bfdbfe; padding: 2px 6px; border-radius: 3px; font-weight: 800; font-size: 11px; }
  </style>
</head>
<body>
  <div class="header">
    <div>
      <h1>MOTEC i2 PRO // ETHERNET DAQ OFFLOADER</h1>
      <div style="font-size: 12px; color: #94a3b8; margin-top: 4px;">WILL NUNEZ RACING // ND-2 MAZDA MX-5 // DIRECT ETHERNET & WI-FI LINK</div>
    </div>
    <div style="display:flex; gap:10px; align-items:center;">
      <a href="/" class="btn" style="background:#334155;">&larr; LIVE CLUSTER</a>
      <a href="/channels" class="btn" style="background:#0891b2;">📊 ALL CHANNELS</a>
      <a href="/debug" class="btn" style="background:#d97706;">🔧 DEBUG</a>
      <a href="/api/motec/zip" class="btn btn-zip">&#128229; OFFLOAD ALL (.ZIP)</a>
    </div>
  </div>

  <div class="card">
    <h3 style="margin-top:0; font-size:15px; color:#e2e8f0;">LOGGED SESSIONS AVAILABLE ON DEVICE</h3>
    <table id="sessionTable">
      <thead>
        <tr>
          <th>FORMAT</th>
          <th>FILENAME</th>
          <th>DATE & TIME</th>
          <th>FILE SIZE</th>
          <th>ACTION</th>
        </tr>
      </thead>
      <tbody id="sessionBody">
        <tr><td colspan="5" style="color:#64748b;">Loading sessions from DAQ...</td></tr>
      </tbody>
    </table>
  </div>

  <div class="card" style="border-left: 4px solid #2563eb;">
    <h4 style="margin:0 0 6px 0; color:#fff;">1-Click Auto-Offload & MoTeC Launch</h4>
    <p style="margin:0; font-size:13px; color:#94a3b8;">
      Run <code>Sync_Telemetry.bat</code> on your laptop to automatically pull all sessions into <code>Documents/MoTeC/Logged Data/</code> and open the latest lap directly in MoTeC i2 Pro.
    </p>
  </div>

  <script>
    fetch('/api/motec/sessions')
      .then(res => res.json())
      .then(files => {
        const body = document.getElementById('sessionBody');
        if (files.length === 0) {
          body.innerHTML = '<tr><td colspan="5" style="color:#64748b;">No MoTeC sessions logged yet. Complete a track session to generate files.</td></tr>';
          return;
        }
        body.innerHTML = files.map(f => {
          let tagClass = 'tag-csv';
          let tagLabel = 'CSV';
          if (f.filename.endsWith('.ld')) { tagClass = 'tag-ld'; tagLabel = '.LD'; }
          else if (f.filename.endsWith('.ldx')) { tagClass = 'tag-ldx'; tagLabel = '.LDX'; }
          return `
            <tr>
              <td><span class="${tagClass}">${tagLabel}</span></td>
              <td style="font-weight:700; color:#fff;">${f.filename}</td>
              <td style="color:#cbd5e1;">${f.date}</td>
              <td style="color:#cbd5e1;">${f.size_str}</td>
              <td><a href="/api/motec/download/${encodeURIComponent(f.filename)}" class="btn" download>&#11015; Download</a></td>
            </tr>
          `;
        }).join('');
      });
  </script>
</body>
</html>
"""

DEBUG_HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>PiDAQ // Live CAN &amp; Telemetry Debugger</title>
  <style>
    :root { --bg:#0b0e14; --card:#131722; --bdr:#1e293b; --txt:#e2e8f0; --muted:#94a3b8; --green:#22c55e; --amber:#f59e0b; --red:#ef4444; --cyan:#38bdf8; }
    * { box-sizing: border-box; }
    body { margin:0; padding:18px; background:var(--bg); color:var(--txt); font-family:"Segoe UI",-apple-system,sans-serif; font-size:13px; }
    .topbar { display:flex; justify-content:space-between; align-items:center; flex-wrap:wrap; gap:10px; border-bottom:2px solid #f59e0b; padding-bottom:12px; margin-bottom:16px; }
    h1 { margin:0; font-size:20px; font-weight:800; letter-spacing:0.6px; color:#fff; }
    .sub { font-size:12px; color:var(--muted); margin-top:3px; }
    .nav { display:flex; gap:8px; flex-wrap:wrap; align-items:center; }
    .btn { display:inline-flex; align-items:center; gap:5px; padding:6px 12px; border-radius:5px; background:#334155; color:#fff; text-decoration:none; font-size:12px; font-weight:700; border:none; cursor:pointer; }
    .btn:hover { filter:brightness(1.15); }
    .btn-amber { background:#d97706; }
    .btn-cyan { background:#0891b2; }
    .btn-green { background:#059669; }
    .status-grid { display:grid; grid-template-columns:repeat(auto-fit, minmax(220px, 1fr)); gap:12px; margin-bottom:16px; }
    .stat-card { background:var(--card); border:1px solid var(--bdr); border-radius:8px; padding:12px 14px; }
    .stat-label { font-size:11px; text-transform:uppercase; color:var(--muted); font-weight:700; letter-spacing:0.5px; }
    .stat-val { font-size:17px; font-weight:800; margin-top:4px; color:#fff; word-break:break-word; }
    .stat-sub { font-size:11px; color:var(--muted); margin-top:4px; font-family:Consolas,monospace; }
    .badge { display:inline-block; padding:2px 8px; border-radius:4px; font-size:11px; font-weight:800; letter-spacing:0.4px; }
    .ok { background:#14532d; color:#86efac; }
    .warn { background:#78350f; color:#fde68a; }
    .err { background:#7f1d1d; color:#fca5a5; }
    .card { background:var(--card); border:1px solid var(--bdr); border-radius:8px; padding:14px; margin-bottom:16px; }
    .card h2 { margin:0 0 10px 0; font-size:13px; text-transform:uppercase; letter-spacing:0.6px; color:var(--cyan); display:flex; justify-content:space-between; align-items:center; }
    table { width:100%; border-collapse:collapse; }
    th, td { text-align:left; padding:7px 10px; border-bottom:1px solid #1e293b; }
    th { color:var(--muted); font-size:11px; text-transform:uppercase; font-weight:700; }
    .mono { font-family:Consolas,"SFMono-Regular",monospace; }
    .hex { font-family:Consolas,monospace; color:#a5f3fc; font-weight:700; letter-spacing:0.8px; }
    .chan-grid { display:grid; grid-template-columns:repeat(auto-fit, minmax(280px, 1fr)); gap:14px; margin-bottom:16px; }
    .kv { display:flex; justify-content:space-between; padding:5px 0; border-bottom:1px solid rgba(255,255,255,0.05); }
    .kv:last-child { border-bottom:none; }
    .kv .k { color:var(--muted); }
    .kv .v { font-family:Consolas,monospace; font-weight:700; color:#fff; }
    .console { background:#06080d; border:1px solid #1e293b; border-radius:6px; padding:10px 12px; font-family:Consolas,monospace; font-size:12px; line-height:1.5; max-height:220px; overflow-y:auto; white-space:pre-wrap; color:#cbd5e1; }
    .log-err { color:#fca5a5; }
    .log-ok { color:#86efac; }
    .err-banner { background:#450a0a; border:1px solid #dc2626; color:#fecaca; padding:10px 14px; border-radius:6px; margin-bottom:14px; font-family:Consolas,monospace; font-size:12px; display:none; }
  </style>
</head>
<body>
  <div class="topbar">
    <div>
      <h1>&#128295; PiDAQ LIVE DEBUG &amp; CAN INSPECTOR</h1>
      <div class="sub">WILL NUNEZ RACING // MAZDA MX-5 ND-2 // 47-CHANNEL HS-CAN + OBD-II + GPS MONITOR</div>
    </div>
    <div class="nav">
      <a href="/" class="btn">&larr; LIVE CLUSTER</a>
      <a href="/channels" class="btn btn-cyan">ALL CHANNELS</a>
      <a href="/motec" class="btn btn-green">MOTEC FILES</a>
      <button id="pauseBtn" class="btn btn-amber" onclick="togglePause()">PAUSE</button>
      <button class="btn" onclick="copySnapshot()">COPY JSON</button>
    </div>
  </div>

  <div id="errBanner" class="err-banner"></div>

  <div class="status-grid">
    <div class="stat-card">
      <div class="stat-label">CAN Adapter Link</div>
      <div id="canBadge" class="stat-val"><span class="badge warn">CONNECTING...</span></div>
      <div id="canMeta" class="stat-sub">--</div>
    </div>
    <div class="stat-card">
      <div class="stat-label">Logging &amp; Sample Rate</div>
      <div id="recBadge" class="stat-val">--</div>
      <div id="recMeta" class="stat-sub">--</div>
    </div>
    <div class="stat-card">
      <div class="stat-label">USB &amp; Hardware Ports</div>
      <div id="usbBadge" class="stat-val">--</div>
      <div id="usbMeta" class="stat-sub">--</div>
    </div>
    <div class="stat-card">
      <div class="stat-label">GPS Receiver (/dev/serial0)</div>
      <div id="gpsBadge" class="stat-val">--</div>
      <div id="gpsMeta" class="stat-sub">--</div>
    </div>
  </div>

  <div class="card">
    <h2>
      <span>Raw HS-CAN Arbitration IDs (Live Hex)</span>
      <span id="overflowTag" class="mono" style="font-size:11px; color:#94a3b8;">Overflows: 0</span>
    </h2>
    <table>
      <thead>
        <tr>
          <th>CAN ID</th>
          <th>Status</th>
          <th>Frames</th>
          <th>Est Hz</th>
          <th>Latest Raw Hex</th>
          <th>Signal Role</th>
        </tr>
      </thead>
      <tbody id="canBody">
        <tr><td colspan="6" style="color:#64748b;">Waiting for telemetry...</td></tr>
      </tbody>
    </table>
  </div>

  <div class="chan-grid">
    <div class="card" style="margin-bottom:0;">
      <h2><span>Driver Controls (HS-CAN)</span></h2>
      <div id="chDriver"></div>
    </div>
    <div class="card" style="margin-bottom:0;">
      <h2><span>Chassis &amp; 4-Wheel Speeds</span></h2>
      <div id="chChassis"></div>
    </div>
    <div class="card" style="margin-bottom:0;">
      <h2><span>Engine Health (OBD-II Slow)</span><span id="obdSkipTag" class="mono" style="font-size:10px; color:#94a3b8;"></span></h2>
      <div id="chEngine"></div>
    </div>
    <div class="card" style="margin-bottom:0;">
      <h2><span>GPS &amp; Lap Timing</span></h2>
      <div id="chGps"></div>
    </div>
  </div>

  <div class="card">
    <h2><span>Live Logger Event Console</span><span id="pollClock" class="mono" style="font-size:11px; color:#94a3b8;">--</span></h2>
    <div id="logConsole" class="console">Connecting to /api/debug ...</div>
  </div>

  <script>
    const CAN_ROLES = {
      "0x202": "Powertrain (RPM, Vehicle Speed, Accel Pedal)",
      "0x086": "EPS Steering Wheel Angle",
      "0x078": "DSC Brake Pressure + Long G / Yaw",
      "0x079": "DSC Lateral G",
      "0x215": "ABS 4-Wheel Speeds (ND2 Primary)",
      "0x4B0": "ABS 4-Wheel Speeds (Alt / Legacy)",
      "0x420": "Coolant Temp / Status"
    };
    let paused = false;
    let lastData = null;

    function togglePause() {
      paused = !paused;
      document.getElementById('pauseBtn').textContent = paused ? 'RESUME' : 'PAUSE';
    }

    function copySnapshot() {
      if (!lastData) return;
      navigator.clipboard.writeText(JSON.stringify(lastData, null, 2));
      alert('Copied live debug JSON snapshot to clipboard.');
    }

    function fmtBytes(n) {
      if (!n) return '0 B';
      if (n < 1024) return n + ' B';
      if (n < 1048576) return (n / 1024).toFixed(1) + ' KB';
      return (n / 1048576).toFixed(2) + ' MB';
    }

    function renderKV(elId, rows) {
      document.getElementById(elId).innerHTML = rows.map(([k, v]) =>
        `<div class="kv"><span class="k">${k}</span><span class="v">${v}</span></div>`
      ).join('');
    }

    async function poll() {
      if (paused) return;
      try {
        const res = await fetch('/api/debug', { cache: 'no-store' });
        const data = await res.json();
        lastData = data;
        const t = data.telemetry || {};
        const d = data.debug || {};

        // Error banner
        const eb = document.getElementById('errBanner');
        if (d.last_error && !d.can_connected) {
          eb.style.display = 'block';
          eb.textContent = 'CAN LINK WAITING: ' + d.last_error;
        } else {
          eb.style.display = 'none';
        }

        // Card 1: CAN Link
        document.getElementById('canBadge').innerHTML = d.can_connected
          ? `<span class="badge ok">CONNECTED</span> <span style="font-size:14px;">${(d.bus||'hs').toUpperCase()}-CAN</span>`
          : `<span class="badge warn">WAITING FOR CAR / USB</span>`;
        document.getElementById('canMeta').textContent =
          `${d.chip_id || d.backend || '--'} | ${d.port || '--'} @ ${d.uart_baud || 0} baud`;

        // Card 2: Recording
        document.getElementById('recBadge').innerHTML = t.is_recording
          ? `<span class="badge ok">RECORDING</span> <span class="mono">${(d.loop_hz || 0).toFixed(1)} Hz</span>`
          : `<span class="badge warn">STANDBY</span>`;
        document.getElementById('recMeta').textContent =
          `${d.csv_file || '(no session yet)'} (${t.session_records || 0} rows, CSV ${fmtBytes(d.csv_bytes)}, RAW ${fmtBytes(d.raw_bytes)})`;

        // Card 3: USB ports
        const ports = data.usb_ports || [];
        document.getElementById('usbBadge').innerHTML = ports.length
          ? `<span class="badge ok">${ports.join(', ')}</span>`
          : `<span class="badge err">NO /dev/ttyUSB* FOUND</span>`;
        document.getElementById('usbMeta').textContent =
          `Uptime: ${Math.floor(data.uptime_s || 0)}s | GPS UART: ${data.gps_uart ? 'OK' : 'missing'} | USB Reconnects: ${d.usb_reconnects || 0}`;

        // Card 4: GPS
        const gpsOk = t.gps_fix && t.gps_alive;
        document.getElementById('gpsBadge').innerHTML = gpsOk
          ? `<span class="badge ok">LOCKED (${t.sats || 0} SATS)</span>`
          : (t.gps_alive ? `<span class="badge warn">SEARCHING (${t.sats || 0} SATS)</span>` : `<span class="badge err">NO GPS DATA</span>`);
        document.getElementById('gpsMeta').textContent =
          `${d.detected_track || '--'} | ${(t.lat || 0).toFixed(5)}, ${(t.lon || 0).toFixed(5)}`;

        // CAN Table
        document.getElementById('overflowTag').textContent = `Buffer Overflows: ${d.overflow_count || 0}`;
        const frames = d.can_frames || {};
        const allIds = Array.from(new Set([...Object.keys(CAN_ROLES), ...Object.keys(frames)]));
        document.getElementById('canBody').innerHTML = allIds.map(id => {
          const f = frames[id];
          const live = f && f.age_s !== undefined && f.age_s < 3.0;
          const badge = live ? '<span class="badge ok">LIVE</span>' : (f && f.count > 0 ? '<span class="badge warn">STALE</span>' : '<span class="badge" style="background:#1e293b;color:#64748b;">NONE</span>');
          return `<tr>
            <td class="mono" style="font-weight:800;color:#fff;">${id}</td>
            <td>${badge}</td>
            <td class="mono">${f ? f.count : 0}</td>
            <td class="mono">${f ? (f.hz || 0).toFixed(1) : '0.0'} Hz</td>
            <td class="hex">${f ? f.hex : '--'}</td>
            <td style="color:#cbd5e1;">${CAN_ROLES[id] || 'Discovered CAN ID'}</td>
          </tr>`;
        }).join('');

        // Channel Cards
        renderKV('chDriver', [
          ['Engine RPM', `${(t.rpm || 0).toFixed(0)} rpm`],
          ['Ground Speed', `${(t.speed_kmh || 0).toFixed(1)} km/h (${(t.speed || 0).toFixed(1)} mph)`],
          ['Gear (Calc)', `${t.gear ?? 0}`],
          ['Accel Pedal (0x202)', `${(t.throttle || 0).toFixed(1)} %`],
          ['Throttle Blade (0111)', `${(t.throttle_blade || 0).toFixed(1)} %`],
          ['Brake Pressure', `${(t.brake_pressure || 0).toFixed(1)} % (raw ${t.brake_raw || 0}, sw ${t.brake_switch || 0})`],
          ['Steering Angle', `${(t.steering || 0).toFixed(1)} deg (${(t.steering_rate || 0).toFixed(1)} deg/s)`],
          ['Coast / Overlap', `Coast=${t.coast_flag || 0}  Overlap=${t.brake_throttle_overlap || 0}`],
        ]);

        renderKV('chChassis', [
          ['G Force Lat', `${(t.lat_g || 0).toFixed(2)} G (peak ${(t.peak_lat_g || 0).toFixed(2)} G)`],
          ['G Force Long', `${(t.long_g || 0).toFixed(2)} G`],
          ['Resultant G', `${(t.resultant_g || 0).toFixed(2)} G`],
          ['Yaw Rate', `${(t.yaw || 0).toFixed(1)} deg/s`],
          ['Wheel FL / FR', `${(t.fl || 0).toFixed(1)} / ${(t.fr || 0).toFixed(1)} km/h`],
          ['Wheel RL / RR', `${(t.rl || 0).toFixed(1)} / ${(t.rr || 0).toFixed(1)} km/h`],
          ['Front Lockup Slip', `${(t.front_brake_slip || 0).toFixed(1)} %`],
          ['Rear Drive Slip', `${(t.rear_drive_slip || 0).toFixed(1)} %`],
        ]);

        const skipped = d.obd_disabled || [];
        document.getElementById('obdSkipTag').textContent = skipped.length ? `Auto-skipped: ${skipped.join(',')}` : '';
        renderKV('chEngine', [
          ['Coolant / Oil Temp', `${(t.coolant_temp || 0).toFixed(1)} C / ${(t.oil_temp || 0).toFixed(1)} C`],
          ['Intake / Ambient Temp', `${(t.intake_temp || 0).toFixed(1)} C / ${(t.ambient_temp || 0).toFixed(1)} C`],
          ['Catalyst Temp', `${(t.cat_temp || 0).toFixed(1)} C`],
          ['Engine Load / Timing', `${(t.engine_load || 0).toFixed(1)} % / ${(t.timing_adv || 0).toFixed(1)} deg`],
          ['MAP / Baro Pressure', `${(t.map_kpa || 0).toFixed(1)} / ${(t.baro_kpa || 0).toFixed(1)} kPa`],
          ['MAF Air Flow', `${(t.maf_gps || 0).toFixed(2)} g/s`],
          ['STFT / LTFT / Lambda', `${(t.stft_b1 || 0).toFixed(1)}% / ${(t.ltft_b1 || 0).toFixed(1)}% / ${(t.lambda_cmd || 0).toFixed(3)}`],
          ['Battery / Fuel', `${(t.battery_v || 0).toFixed(2)} V / ${(t.fuel_level || 0).toFixed(1)} %`],
        ]);

        renderKV('chGps', [
          ['Satellites / Fix', `${t.sats || 0} sats (${gpsOk ? 'FIX' : 'NO FIX'})`],
          ['GPS Speed', `${(t.gps_speed || 0).toFixed(1)} mph`],
          ['Latitude', `${(t.lat || 0).toFixed(7)}`],
          ['Longitude', `${(t.lon || 0).toFixed(7)}`],
          ['Altitude / Heading', `${(t.alt || 0).toFixed(1)} m / ${(t.heading || 0).toFixed(1)} deg`],
          ['Lap / Lap Time', `Lap ${t.lap || 1} (${(t.lap_time || 0).toFixed(2)} s)`],
          ['Detected Track', `${d.detected_track || '--'}`],
          ['Session Time', `${t.session_time || '00:00'}`],
          ['GoPro / Sync', `${t.gopro_recording ? 'REC' : (t.gopro_connected ? 'READY' : 'OFFLINE')}${d.gopro_sync_offset_s !== null && d.gopro_sync_offset_s !== undefined ? ' (+' + Number(d.gopro_sync_offset_s).toFixed(2) + 's)' : ''}`],
        ]);

        // Console
        const logs = d.log_lines || [];
        const cons = document.getElementById('logConsole');
        cons.innerHTML = logs.length
          ? logs.map(l => {
              const cls = (l.includes('Error') || l.includes('[-]') || l.includes('failed')) ? 'log-err' : (l.includes('[+]') ? 'log-ok' : '');
              return `<div class="${cls}">${l.replace(/</g,'&lt;')}</div>`;
            }).join('')
          : '(no logger events yet)';
        cons.scrollTop = cons.scrollHeight;
        document.getElementById('pollClock').textContent = 'Updated ' + new Date().toLocaleTimeString();
      } catch (e) {
        document.getElementById('errBanner').style.display = 'block';
        document.getElementById('errBanner').textContent = 'Lost connection to Pi web server: ' + e;
      }
    }

    poll();
    setInterval(poll, 250);
  </script>
</body>
</html>
"""


class TelemetryHandler(BaseHTTPRequestHandler):
    def do_POST(self):
        url = urlparse(self.path)
        if url.path == "/api/record/toggle":
            new_state = False
            if record_toggle_callback:
                try:
                    new_state = record_toggle_callback()
                except Exception as e:
                    print(f"[!] Error in record_toggle_callback: {e}")
            else:
                with telemetry_lock:
                    latest_telemetry["is_recording"] = not latest_telemetry.get("is_recording", False)
                    new_state = latest_telemetry["is_recording"]
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(json.dumps({"is_recording": new_state}).encode("utf-8"))
        elif url.path == "/api/gopro/toggle":
            try:
                from gopro_controller import GoProController
                gp = GoProController()
                if gp.is_recording:
                    gp.stop_recording()
                else:
                    gp.start_recording()
                with telemetry_lock:
                    latest_telemetry["gopro_recording"] = gp.is_recording
            except Exception as e:
                print(f"[!] Touch GoPro trigger: {e}")
            self.send_response(200)
            self.end_headers()
        elif url.path == "/api/zero_g":
            with telemetry_lock:
                latest_telemetry["lat_g"] = 0.0
                latest_telemetry["long_g"] = 0.0
                latest_telemetry["resultant_g"] = 0.0
                latest_telemetry["peak_lat_g"] = 0.0
            self.send_response(200)
            self.end_headers()
        elif url.path == "/api/system/shutdown":
            print("[!] Touch Shutdown requested! Syncing and shutting down...")
            self.send_response(200)
            self.end_headers()
            os.system("sync; sudo shutdown -h now &")
        else:
            self.send_response(404)
            self.end_headers()

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == "/" or url.path == "/index.html":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(HTML_DASHBOARD.encode("utf-8"))
        elif url.path == "/channels" or url.path == "/channels/" or url.path == "/obd":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(CHANNELS_HTML_PAGE.encode("utf-8"))
        elif url.path == "/debug" or url.path == "/debug/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(DEBUG_HTML_PAGE.encode("utf-8"))
        elif url.path == "/api/debug":
            import glob as _glob
            usb_ports = sorted(_glob.glob("/dev/ttyUSB*") + _glob.glob("/dev/ttyACM*"))
            with telemetry_lock:
                payload = json.dumps({
                    "telemetry": dict(latest_telemetry),
                    "debug": dict(debug_state),
                    "usb_ports": usb_ports,
                    "gps_uart": os.path.exists("/dev/serial0"),
                    "uptime_s": round(time.time() - debug_state.get("started_at", time.time()), 1),
                })
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(payload.encode("utf-8"))
        elif url.path == "/motec" or url.path == "/motec/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(MOTEC_HTML_PORTAL.encode("utf-8"))
        elif url.path == "/api/motec/sessions":
            sessions = get_motec_sessions()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(json.dumps(sessions).encode("utf-8"))
        elif url.path.startswith("/api/motec/download/"):
            fname = url.path.replace("/api/motec/download/", "")
            sessions = get_motec_sessions()
            matched = next((s for s in sessions if s["filename"] == fname), None)
            if matched and os.path.exists(matched["path"]):
                self.send_response(200)
                self.send_header("Content-Type", "application/octet-stream")
                self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
                self.send_header("Content-Length", str(matched["size"]))
                self.end_headers()
                with open(matched["path"], "rb") as f:
                    shutil.copyfileobj(f, self.wfile)
            else:
                self.send_response(404)
                self.end_headers()
        elif url.path == "/api/motec/zip":
            sessions = get_motec_sessions()
            zip_buf = io.BytesIO()
            with zipfile.ZipFile(zip_buf, "w", zipfile.ZIP_DEFLATED) as zf:
                for s in sessions:
                    if os.path.exists(s["path"]):
                        zf.write(s["path"], arcname=s["filename"])
            zip_bytes = zip_buf.getvalue()
            self.send_response(200)
            self.send_header("Content-Type", "application/zip")
            self.send_header("Content-Disposition", 'attachment; filename="MoTeC_Sessions_All.zip"')
            self.send_header("Content-Length", str(len(zip_bytes)))
            self.end_headers()
            self.wfile.write(zip_bytes)
        elif url.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()

            while True:
                try:
                    with telemetry_lock:
                        payload = json.dumps(latest_telemetry)
                    self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    time.sleep(0.02)  # 50 Hz
                except (BrokenPipeError, ConnectionResetError):
                    break
        elif url.path == "/api/telemetry":
            with telemetry_lock:
                payload = json.dumps(latest_telemetry)
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(payload.encode("utf-8"))
        else:
            self.send_response(404)
            self.end_headers()

    def log_message(self, format, *args):
        # Silence access logs to keep console clean
        return


def broadcast_racechrono_udp():
    """Broadcasts DIY CAN frames over UDP to RaceChrono on Android Auto."""
    while True:
        with telemetry_lock:
            t = latest_telemetry
        msg = f"$RC2,,{int(t['timestamp']*1000)},202,{int(t['rpm']):04X}{int(t['speed']*100):04X}\n"
        try:
            racechrono_sock.sendto(msg.encode("ascii"), ("<broadcast>", RACECHRONO_PORT))
        except Exception:
            pass
        time.sleep(0.05)  # 20 Hz UDP broadcast


def run_server(port: int = 8080, simulate: bool = False):
    server = ThreadingHTTPServer(("0.0.0.0", port), TelemetryHandler)
    print(f"[+] Will Nunez Racing Telemetry Hub active at: http://localhost:{port} (or http://printrpi.local:{port})")
    
    udp_thread = threading.Thread(target=broadcast_racechrono_udp, daemon=True)
    udp_thread.start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[-] Shutting down Telemetry Server...")
        server.server_close()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Will Nunez Racing Telemetry Hub")
    parser.add_argument("-p", "--port", type=int, default=8080, help="HTTP/Web dashboard port (default: 8080)")
    args = parser.parse_args()
    run_server(args.port)
