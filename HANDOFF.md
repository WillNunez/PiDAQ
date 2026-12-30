# PiDAQ — Agent Session Handoff & Next Steps

This document captures the exact project state, real-car calibration findings, hardware details, and prioritized next steps so a new agent session can pick up immediately without re-discovering context.

---

## 1. Repository & Environment Map

- **GitHub Remote (Public):** `https://github.com/WillNunez/PiDAQ.git` (`main` branch)
- **Canonical Local Repo (Windows):** `C:\Users\wsnun\Documents\Personal-Lenovo\Projects\Data_Logger`
  - *Note:* `H:\Other computers\My Computer\Coding_Scratch` is an **older pre-Git scratch folder** — do not develop there; use `Data_Logger`.
- **Companion Sim Repo:** `C:\Users\wsnun\Documents\GitHub\Vehicle_Dynamics` (see `VEHICLE_DYNAMICS_SYNC.md` for shared CSV schema & sign conventions).
- **Raspberry Pi Target:** `will_nunez@printrpi.local` (Ethernet link-local fallback `169.254.142.134`), path `/home/will_nunez/Data_logger`, systemd unit `nd2_logger.service` (active & auto-starting on boot).
- **MoTeC i2 Pro Data Dir (Windows):** `C:\Users\wsnun\Documents\MoTeC\Logged Data\`
- **Security / Hygiene:** Repo is **public**. `gopro_config.json`, `logs/*.csv`, `logs/*.ld`, `logs/*.ldx`, and `logs/*.log` are in `.gitignore`. Never commit GoPro credentials or raw logs.

---

## 2. Vehicle & Hardware Inventory

- **Vehicle:** Mazda MX-5 ND-2 (2019–2023, Skyactiv-MT 6MT, `2.866` final drive, `205/45R17` tires, wheelbase `2.310 m`, track `1.495 m` F / `1.505 m` R)
- **Primary Track:** Streets of Willow Springs (SOW) — S/F gate `34.872250, -118.263889` (`18m` radius)
- **Current CAN Adapter:** **OBDMONSTER MS-327** (Amazon ASIN `B083FML519`)
  - Wired USB ELM327 v1.5 (`PIC18F25K80` + CH340 `1a86:7523`, `/dev/ttyUSB0`, `ATI ELM327 v1.5`) with physical **HS-CAN / MS-CAN toggle switch**.
  - **Measured real-car throughput (Dec 29 drives):** `38,400 baud` UART (chip did not boost via `ATBRD`), `0` buffer overflows, **~4.7–4.9 Hz full-set HS-CAN** (`~20–22 frames/sec` across all 6 IDs).
- **Optional Future Upgrade (already supported by code):** Native Linux SocketCAN — **Waveshare 2-CH Isolated CAN HAT** (simultaneous 100 Hz HS-CAN + 125 kbps MS-CAN) or **CANable 2.0 / Innomaker USB2CAN** (`--backend socketcan --iface can0`).
- **GPS:** GP-20UP UART NMEA receiver on `/dev/serial0` -> `/dev/ttyS0` (`enable_uart=1`, `9600` baud).
- **Camera:** GoPro Hero 5 via HTTP API (`10.5.5.9`), credentials stored locally only in ignored `gopro_config.json`.

---

## 3. Real-Car Validation Findings (Dec 29, 2026 Drives)

Two live HS-CAN street drives were recorded on the Pi and pulled locally to `logs/`:
- `session_20261229_144125`: 8.0 min (1.3 km), 2,332 rows @ 4.86 Hz, max 45.4 km/h, 10,536 raw CAN frames.
- `session_20261229_144937`: 7.5 min (2.1 km), 2,122 rows @ 4.69 Hz, max 55.4 km/h, peak 0.57 G, 9,004 raw CAN frames.

### Confirmed Working HS-CAN IDs & Physics-Verified Scaling (`nd2_dbc.py`)
Validated directly against 4-wheel-speed turn kinematics (`(V_left - V_right)/track_width`, zero steering-ratio assumption):
- **`0x202`** (`4.86 Hz`): Engine RPM (`725–4143`), Speed, Accelerator Pedal % — **verified**.
- **`0x215`** (`4.86 Hz`): 4-Wheel Speeds FL/FR/RL/RR — **verified** (matches ground speed within 0.1 km/h).
- **`0x086`** (`4.86 Hz`): Steering Angle `(16000 - raw) * 0.1` — **verified** (`r = -0.9976` vs wheel-speed road angle, implied ratio `15.65:1` vs factory `15.5:1`, Right Turn = `+deg`).
- **`0x078`** (`4.85 Hz`):
  - **Brake Pressure** (`bits 28..39`): Stationary baseline **`153`**, rises cleanly under braking (`149–237` on light street braking).
  - **Yaw Rate** (`bits 16..26`, 11-bit signed): **Fixed!** Real scale is **`0.03581 deg/s/bit`** (`0.000625 rad/s = 1/1600 rad/s`, previously `0.1` which was ~2.8× too high) with **`yaw_sign = -1.0`** so Right Turn = `+deg/s` (`r = +0.9951` vs wheel-speed yaw!).
  - **Longitudinal Accel** (`bits 2..15`, 14-bit unsigned): **Fixed!** Scale **`0.00434 m/s^2/bit`**, offset `34.72` (center `8000`), `long_g_sign = +1.0` (`r = +0.9153` vs `dV/dt`, Accel = `+G`, Braking = `-G`).
- **`0x079`** (`2.42 Hz`):
  - **Lateral Accel** (`bits 2..15`, 14-bit unsigned): **Fixed!** Scale **`0.00434 m/s^2/bit`**, offset `34.72` (center `8000`), **`lat_g_sign = -1.0`** so Right Turn = `+Lat G` (`r = +0.9373` vs `V * r_ws / g`).
- **`0x420`** (`0.11 Hz`): Coolant Temp (`43°C -> 90°C`) — **verified**.

### Root Causes Diagnosed & Fixed Today
1. **Slow OBD-II Mode 01 PIDs were all flat (`Engine Load`, `IAT`, `MAF`, `MAP`, `Oil Temp`, `Fuel`, etc.):**
   - Root cause: `query_obd_slow()` sent bare `ATCRA` (no args), which ELM327 v1.5 clones ignore — leaving the hardware filter stuck on `0x215`/`0x420` and dropping ECU replies on `0x7E8`!
   - **Fixed in `can_backends.py`:** Explicitly sends `ATCRA 7E8` (fallback `ATCF 7E8` / `ATCM 7FF`) and uses a `0.35s` timeout.
2. **GPS was flat (`sats: 0`, `Lat/Lon = 0.0`) during Dec 29 drives:**
   - Verified `/api/debug` shows **`gps_alive: true`** and `enable_uart=1` on `/dev/ttyS0` — the GP-20UP hardware & UART are working, it simply had **no sky lock** (antenna placement / garage / cold-start). Move the ceramic patch antenna flat on top of the dash facing the sky outdoors and wait 30–60s for 3D fix (`sats >= 4`).
3. **Retroactive re-export of Dec 29 drives:** Both `session_20261229_144125_raw.log` and `session_20261229_144937_raw.log` were re-decoded with the fixed Yaw/LatG/LongG calibration and exported to clean `.ld`/`.ldx` files in `logs/` and `C:\Users\wsnun\Documents\MoTeC\Logged Data\`.

---

## 4. Prioritized Next Steps for the Next Session

### Step 1 — Verify Fixed OBD-II PIDs, Stationary Calibration & GPS Sky Lock on the Car
1. Pull/verify latest `main` is deployed on `/home/will_nunez/Data_logger` and `nd2_logger.service` is restarted.
2. Place the **GP-20UP GPS antenna face-up on top of the dashboard outdoors** and confirm `sats >= 4` / `GPS: 3D FIX` on `http://printrpi.local:8080/debug`.
3. Park on **level ground** with steering straight, foot off brake, ignition **ON / RUN**, and run:
   ```bash
   sudo systemctl stop nd2_logger
   python3 probe_nd2_can.py --calibrate
   sudo systemctl start nd2_logger
   ```
   This saves `nd2_calibration.json` with exact zero biases (`steer_zero_raw`, `brake_zero_raw`, `lat_g_zero_bias`, `long_g_zero_bias`, `yaw_zero_bias`).
4. Verify in `/debug` (or `monitor_live.py`) that slow OBD-II Mode 01 PIDs (`Engine Load`, `Intake Temp`, `MAF`, `MAP`, `Fuel Level`, `Timing Adv`, `Oil Temp` if supported) now populate live after the `ATCRA 7E8` fix.
5. Do one hard threshold-brake press while stopped/rolling and note max `brake_raw` to dial in `brake_full_span_raw` (currently `256` counts).

### Step 2 — Collect a High-G Validation Run for `Vehicle_Dynamics` & MoTeC i2 Pro
- The Dec 29 street drives peaked at `55 km/h` / `0.57 G` (great for DBC verification).
- Next, record a **steady-state skidpad / spirited cornering / track session (`0.7–1.0 G`)** with GPS lock active so:
  - **MoTeC i2 Pro** gets a full GPS Track Map, lap beacons, braking/steering/wheel-speed/G-G traces.
  - **Nunez Vehicle Dynamics** (`ACTelemetryDataset.load_pidaq_csv`) can calibrate tire cornering stiffness & understeer gradient up to the grip limit.

### Step 3 — MS-CAN TPMS & Native SocketCAN Upgrade (Optional)
- **MS-CAN scan:** Flip the MS-327 toggle switch to MS-CAN and run `python3 probe_nd2_can.py --bus ms --scan 6` to map 2019+ ND-2 direct **TPMS tire pressures & temperatures**.
- **50–100 Hz Hardware Upgrade:** Because the OBDMONSTER MS-327 tops out at `38,400 baud` (~4.8 Hz full-set HS-CAN), upgrading to a **Waveshare 2-CH Isolated CAN HAT** (~$35, simultaneous `can0` 500k HS-CAN + `can1` 125k MS-CAN) or **CANable 2.0 / Innomaker USB2CAN** (`can0`) unlocks 50–100 Hz lossless logging with zero decoder changes (`--backend socketcan`).

### Step 4 — Driver-Coaching & Track Workflow Polish
1. [x] **Graceful USB disconnect handling & orphan CSV auto-export:** Added in-place serial reconnect inside `can_logger.py` (survives mid-drive `/dev/ttyUSB0` `Errno 5` glitches without splitting sessions) + background boot-time backfill (`convert_orphaned_csvs`) that auto-exports any `.csv` missing `.ld`/`.ldx`.
2. [x] **Multi-track S/F gates (`tracks.json` + `tracks.py`):** Auto-detects SoCal/CA tracks by GPS proximity (Streets of Willow CW/CCW, Big Willow, Buttonwillow, Chuckwalla, Laguna Seca) with CW/CCW direction detection and automatic MoTeC `Venue` metadata.
3. [x] **GoPro video sync metadata:** Captures sub-millisecond `gopro.start_recording()` offset (`GOPRO_SYNC_START`), persists to power-cut-safe `<session>_meta.json`, and embeds `<MarkerGroup Name="VideoSync">` + `<String Id="GOPRO_SYNC_START">` into `.ldx` for frame-accurate MoTeC i2 Pro video overlay.
4. [ ] **10 Hz GPS upgrade (optional):** Upgrade 1 Hz GP-20UP to a 10 Hz u-blox GNSS receiver for sharper Track Maps and Lap Delta.
