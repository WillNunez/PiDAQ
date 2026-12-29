# PiDAQ — Mazda MX-5 ND-2 Track Telemetry & MoTeC i2 Pro DAQ

Raspberry Pi–based motorsport data acquisition system for a **Mazda MX-5 ND-2 (2019–2023)**, featuring **HS-CAN / MS-CAN chassis logging**, GPS lap timing, a live 50 Hz cockpit dashboard, GoPro shutter sync, and native **MoTeC i2 Pro** (`.ld` / `.ldx`) export.

See [RACEDAY_README.md](RACEDAY_README.md) for the trackside setup checklist.

---

## Components

| File / Directory | Purpose |
|---|---|
| `can_logger.py` | **Primary HS-CAN + GPS logger** (Steering Angle, Brake Pressure, 4-Wheel Speeds, DSC Lat/Long G, Yaw Rate, 6MT Gear, RPM, Throttle, Coolant, GPS + MoTeC `.ld`/`.ldx` export) |
| `nd2_dbc.py` | Mazda MX-5 ND-2 HS-CAN decoder (`0x202`, `0x086`, `0x078`, `0x079`, `0x215`/`0x4B0`, `0x420`), 6MT gear estimator, wheel-slip math & calibration loader |
| `can_backends.py` | Pluggable CAN transport: `ELM327FilteredBackend` (for **OBDMONSTER MS-327 / B083FML519**), `SocketCANBackend` (for 100 Hz native `can0`), and `ReplayBackend` |
| `probe_nd2_can.py` | 30-second driveway probe & zero-offset calibration tool for HS-CAN (500 kbps) and MS-CAN (125 kbps) |
| `convert_csv_to_ld.py` & `ldparser.py` | Fixed-rate resampled MoTeC `.ld` binary & `.ldx` lap-beacon exporter (1.1 cm `int32` GPS precision, zero beacon drift) |
| `telemetry_server.py` | Embedded 50 Hz SSE cockpit web dashboard (`/`), all-channel inspector (`/channels`), and MoTeC download portal (`/motec`) |
| `sync_telemetry.py` & `Sync_Telemetry.bat` | One-click Ethernet/HTTP/SCP offload from Pi to laptop & auto-launch in MoTeC i2 Pro |
| `obd_logger.py` | Legacy OBD-II PID fallback logger |
| `gopro_controller.py` | GoPro Hero 5 HTTP shutter sync (copy `gopro_config.example.json` to `gopro_config.json`) |
| `test_can_pipeline.py` | Offline unit & end-to-end replay/MoTeC `.ld` verification test suite |
| `android_app/` | Companion Android Auto telemetry receiver skeleton (`ND2TrackDash`) |

---

## Quick Start — HS-CAN & MS-CAN with OBDMONSTER MS-327 (`B083FML519`)

Your **OBDMONSTER MS-327** is a wired USB ELM327 v1.5 (PIC18F25K80) adapter with a physical **HS-CAN / MS-CAN** toggle switch:
- **HS-CAN (500 kbps, OBD pins 6 & 14):** Carries all driver-coaching channels (Steering Angle, Brake Pressure, 4-Wheel Speeds, DSC IMU G/Yaw, RPM, Accelerator Pedal, Coolant). Keep the physical switch on **HS-CAN** for track sessions.
- **MS-CAN (125 kbps, OBD pins 3 & 11):** Body/cluster/TPMS bus. Flip the physical switch to **MS-CAN** and pass `--bus ms`.

### 1. Driveway Verification & Zero-Offset Calibration (30 seconds)
Plug the cable into the ND-2 OBD-II port, set the physical switch to **HS-CAN**, turn ignition **ON / RUN** (car parked level, steering wheel straight, foot off brake):

```bash
# Probe all ND-2 HS-CAN IDs, test ATBRD baud boost, save nd2_calibration.json, and stream live values
python3 probe_nd2_can.py --calibrate

# (Optional) Flip physical switch to MS-CAN and discover 125 kbps MS-CAN IDs:
python3 probe_nd2_can.py --bus ms --scan 6
```

Verify live while parked:
- Turn steering wheel **right** → `Steer` should read **positive** (flip `steer_sign` to `-1.0` in `nd2_calibration.json` if reversed).
- Press brake pedal firmly → `Brake%` rises cleanly from `0%` toward `100%` (adjust `brake_full_span_raw` if max hard braking stops below/above 100%).

### 2. Run Track Logging
```bash
# Standard track logging with OBDMONSTER MS-327 on HS-CAN:
python3 can_logger.py --backend elm327 --bus hs --port /dev/ttyUSB0 --raw-can

# Future lossless 50-100 Hz upgrade (CANable 2.0 / Innomaker USB2CAN / Waveshare CAN HAT):
python3 can_logger.py --backend socketcan --iface can0 --hz 50 --raw-can
```

### 3. Pull Logs & Open in MoTeC i2 Pro
Double-click `Sync_Telemetry.bat` on Windows (or visit `http://printrpi.local:8080/motec`).

---

## MoTeC i2 Pro — Driver Improvement Playbook

Once your `.ld` / `.ldx` opens in **MoTeC i2 Pro**, set your **Fastest Lap** as the reference (Red) and a comparison lap as Overlay (Blue). Switch the X-axis to **Distance** (`F9`) and inspect these 5 views:

1. **Time Slip / Variance (`Time Diff`) — Find Where the Time Is:**
   - Look only at segments where the delta slope goes steeply **up** (losing time) or **down** (gaining time). Ignore flat sections; focus on the 2–3 corners costing >0.3s each.
2. **Braking & Trail-Braking (`Brake Pressure` + `Ground Speed` + `G Force Long`):**
   - **Initial hit:** Look for a sharp vertical rise in `Brake Pressure` at the braking marker (a lazy ramp means braking too early and coasting).
   - **Trail-brake release:** Compare how smoothly `Brake Pressure` bleeds off as `Steering Angle` increases toward the apex.
   - **Lockup check:** Overlay `Wheel Speed FL`, `FR`, `RL`, `RR` (or `Front Brake Slip`) — a sudden downward spike on one front wheel means early ABS/lockup.
3. **Coast Time (`Throttle Pos` + `Brake Pressure`):**
   - Measure dead gaps where both `Throttle Pos < 5%` and `Brake Pressure < 2%`. Reducing mid-corner coasting and committing earlier to maintenance throttle is one of the quickest ways to drop time in an ND-2.
4. **Cornering Balance (`Steering Angle` + `G Force Lat` + `Yaw Rate`):**
   - **Understeer:** `Steering Angle` increases past apex while `G Force Lat` and `Yaw Rate` flatten out.
   - **Oversteer / corrections:** Rapid counter-steering spikes on `Steering Angle` or `Steering Rate` on entry/exit.
   - **G-G Friction Circle (`G Force Lat` vs `G Force Long`):** Look for a rounded outer boundary (smooth trail-braking into max lateral grip) rather than a sharp "T" or diamond shape.
5. **Shifts & Minimum Corner Speed (`Engine RPM` + `Gear` + `Ground Speed`):**
   - Check apex minimum speeds and verify downshifts happen cleanly under braking without unsettling the rear axle (`Rear Drive Slip`).
