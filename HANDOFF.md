# PiDAQ — Agent Session Handoff & Next Steps

This document captures the exact project state, hardware details, and prioritized next steps so a new agent session can pick up immediately without re-discovering context.

---

## 1. Repository & Environment Map

- **GitHub Remote (Public):** `https://github.com/WillNunez/PiDAQ.git` (`main` branch)
- **Canonical Local Repo (Windows):** `C:\Users\wsnun\Documents\Personal-Lenovo\Projects\Data_Logger`
  - *Note:* `H:\Other computers\My Computer\Coding_Scratch` is an **older pre-Git scratch folder** — do not develop there; use `Data_Logger`.
- **Raspberry Pi Target:** `will_nunez@printrpi.local` (or Ethernet link-local `169.254.142.134`), path `/home/will_nunez/Data_logger`, systemd unit `nd2_logger.service`.
- **MoTeC i2 Pro Data Dir (Windows):** `C:\Users\wsnun\Documents\MoTeC\Logged Data\`
- **Security / Hygiene:** Repo is **public**. `gopro_config.json`, `logs/*.csv`, `logs/*.ld`, `logs/*.ldx`, and `logs/*.log` are in `.gitignore`. Never commit GoPro passwords/MACs or multi-MB raw logs.

---

## 2. Vehicle & Hardware Inventory

- **Vehicle:** Mazda MX-5 ND-2 (2019–2023, Skyactiv-MT 6MT, `2.866` final drive, `205/45R17` tires)
- **Primary Track:** Streets of Willow Springs (SOW) — S/F gate `34.872250, -118.263889` (`18m` radius)
- **Current CAN Adapter:** **OBDMONSTER MS-327** (Amazon ASIN `B083FML519`)
  - Wired USB ELM327 v1.5 (`PIC18F25K80`) with a **physical HS-CAN / MS-CAN toggle switch** (`/dev/ttyUSB0`).
  - *Important limitation:* Single hardware acceptance filter (`ATCRA`) and serial UART bottleneck (`38,400` default, boostable via `ATBRD` if firmware allows). Cannot run unfiltered `ATMA` on 500 kbps HS-CAN without `BUFFER FULL`, and cannot read HS + MS simultaneously.
- **Optional Future Upgrade (already supported by code):** Native Linux SocketCAN — **Waveshare 2-CH Isolated CAN HAT** (simultaneous 100 Hz HS-CAN + 125 kbps MS-CAN) or **CANable 2.0 / Innomaker USB2CAN** (`can0`).
- **GPS:** GP-20UP UART NMEA receiver on `/dev/serial0` (`9600` baud).
- **Camera:** GoPro Hero 5 via HTTP API (`10.5.5.9`), local credentials in ignored `gopro_config.json`.

---

## 3. Current Completed State

- [x] Cleaned & pushed full project to `https://github.com/WillNunez/PiDAQ.git` (`main`).
- [x] Built Mazda ND-2 HS-CAN decoder (`nd2_dbc.py`):
  - `0x202` (RPM, Vehicle Speed, Accelerator Pedal %), `0x086` (Steering Angle & Rate), `0x078`/`0x079` (Brake Pressure raw & %, Brake Switch, DSC Long/Lat G, Yaw Rate), `0x215`/`0x4B0` (4-Wheel Speeds FL/FR/RL/RR + Front Lockup Slip + Rear Drive Slip), `0x420` (Coolant Temp), plus ND-2 6MT Gear estimator and `nd2_calibration.json` loader.
- [x] Built pluggable CAN transports (`can_backends.py`):
  - `ELM327FilteredBackend`: Auto `ATBRD` baud boost (`500k -> 230k -> 115.2k -> 38.4k`), `ATS0`, hardware `ATCRA` single-frame cycling, HS-CAN (`ATSP 6`) & MS-CAN (`ATPB C0 04` + `ATSP B`), and interleaved slow OBD-II health polls.
  - `SocketCANBackend`: Zero-dependency Linux `AF_CAN` (`can0` / `vcan0`).
  - `ReplayBackend`: Offline `candump` `.log` replay.
- [x] Built driveway probe & stationary zero-offset calibrator (`probe_nd2_can.py`) and full HS-CAN + GPS + Web + MoTeC logger (`can_logger.py`).
- [x] Upgraded `convert_csv_to_ld.py` for MoTeC i2 Pro:
  - Fixed-rate uniform resampling (eliminates lap/beacon time drift).
  - High-precision `int32` (`dec=7`, `1e-7 deg` ≈ 1.1 cm) GPS Latitude & Longitude.
  - Step interpolation for discrete channels (`Gear`, `Brake Switch`, `Lap`, `Satellites`) and circular unwrap for `GPS Heading`.
- [x] Updated `telemetry_server.py` (real Brake Pressure pedal bar + HS-CAN channels in `/channels`).
- [x] Verified offline end-to-end with `python test_can_pipeline.py` (`9/9` unit + replay + legacy CSV + `.ld` round-trip tests passing).

---

## 4. Prioritized Next Steps

### Step 1 — Deploy Latest `PiDAQ` to the Raspberry Pi
1. Connect to the Pi (`ssh will_nunez@printrpi.local` or `169.254.142.134`).
2. Check existing `/home/will_nunez/Data_logger` and `/etc/systemd/system/nd2_logger.service` so no Pi-only config (`gopro_config.json`, service unit) is overwritten.
3. Pull `origin/main` onto `/home/will_nunez/Data_logger` (or initialize git tracking on the Pi against `https://github.com/WillNunez/PiDAQ.git`).
4. Add a sanitized `systemd/nd2_logger.service` file to the repo for version control.

### Step 2 — Real-Car Driveway Probe & DBC Calibration (OBDMONSTER MS-327)
With ignition **ON / RUN**, car parked level, steering wheel straight, foot off brake, and the physical cable switch on **HS-CAN**:
```bash
python3 probe_nd2_can.py --calibrate
```
Verify and adjust based on actual output:
1. **Adapter throughput:** Confirm whether `ATBRD` boosted UART to `500k`/`230k`/`115.2k` or stayed at `38,400`, check actual achieved full-set Hz, and verify `overflow_count == 0`.
2. **Arbitration IDs present on this specific ND-2:** Confirm which IDs respond (`0x202`, `0x086`, `0x078`, `0x079`, `0x215` vs `0x4B0`, `0x420`).
3. **Signal signs & scaling:**
   - Steering wheel right -> positive `Steer` (flip `steer_sign` in `nd2_calibration.json` if inverted).
   - Firm brake press -> `Brake%` reaches ~100% (tune `brake_full_span_raw` in `nd2_calibration.json`).
   - Short drive around the block -> verify `Wheel Speed FL/FR/RL/RR` match vehicle speed, `Gear` matches 1st–6th, and `G Force Lat` / `G Force Long` / `Yaw Rate` signs match MoTeC convention (positive Long G = accel, negative = braking).
4. If any bit offset or scaling differs on this ND-2 model year, update `nd2_dbc.py` and add regression test cases to `test_can_pipeline.py`.

### Step 3 — Street Drive Verification in MoTeC i2 Pro
1. Record a short test drive:
   ```bash
   python3 can_logger.py --backend elm327 --bus hs --port /dev/ttyUSB0 --raw-can
   ```
2. Offload with `Sync_Telemetry.bat` on Windows and open the `.ld` / `.ldx` in **MoTeC i2 Pro**.
3. Verify all core driver-coaching graphs populate cleanly: Track Map (smooth GPS trace), `Brake Pressure`, `Throttle Pos`, `Steering Angle`, `Wheel Speed FL/FR/RL/RR`, `G Force Lat/Long`, `Yaw Rate`, `Engine RPM`, `Gear`.
4. Update `nd2_logger.service` on the Pi to run `can_logger.py` on boot (optionally adding automatic fallback to `obd_logger.py` if no CAN frames arrive within 5s).

### Step 4 — MS-CAN & Hardware Upgrade Path (Optional)
- **MS-CAN discovery with MS-327:** Flip physical switch to MS-CAN and run `python3 probe_nd2_can.py --bus ms --scan 6` to identify direct TPMS tire pressure/temperature frames on 2019+ ND-2.
- **If upgrading to Native SocketCAN (50–100 Hz lossless):**
  - **Recommended:** Waveshare 2-CH Isolated CAN HAT (enables simultaneous `can0` @ 500k HS-CAN + `can1` @ 125k MS-CAN) or CANable 2.0 / Innomaker USB2CAN (`can0`).
  - Extend `can_logger.py` to support optional dual-interface SocketCAN (`--hs-iface can0 --ms-iface can1`) so TPMS logs alongside 100 Hz HS-CAN in one `.ld` file.
  - Add Pi setup script (`setup_socketcan.sh`) for `/boot/firmware/config.txt` and automatic `can0`/`can1` bring-up.

### Step 5 — Driver-Improvement Features for MoTeC i2 Pro
1. **Multi-Track Auto-Detection (`tracks.json`):** Add S/F gates (and optional sector splits) for SoCal tracks (Streets of Willow CW/CCW, Big Willow, Buttonwillow, Chuckwalla, Laguna Seca) selected automatically by GPS proximity.
2. **Driver-Coaching Derived Channels:** Export `Coast Flag` (`Throttle < 5%` & `Brake < 2%`), `Brake/Throttle Overlap`, and `Understeer Index` (steering angle vs actual yaw/lat-G) directly to `.ld` for instant i2 Pro review.
3. **GoPro Video Sync for MoTeC i2 Pro:** Write the exact `GOPRO_SYNC_START` offset into `.ldx` / session metadata so GoPro MP4s align frame-accurately with MoTeC traces.
4. **GPS Upgrade Path (Optional):** Consider upgrading the 1 Hz GP-20UP to a 10 Hz u-blox GNSS receiver so GPS Track Map, Line Comparison, and Live Lap Delta match HS-CAN fidelity.

---

## 5. Cross-Repo Validation Link (`Vehicle_Dynamics`)

- See `VEHICLE_DYNAMICS_SYNC.md` for the shared telemetry validation contract with `C:\Users\wsnun\Documents\GitHub\Vehicle_Dynamics` (Milliken RCVD Skidpad, Moment Method YMD & `g-g` Simulator).
- Key alignment for Step 2 (`probe_nd2_can.py --calibrate`): keep **Right turn = positive `Steering Angle`, positive `G Force Lat`, positive `Yaw Rate`** and **Acceleration = positive `G Force Long`** so PiDAQ `session_*_hscan_motec.csv` logs load directly into `Vehicle_Dynamics` with zero manual conversion.
