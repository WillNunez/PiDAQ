# 🏁 WILL NUNEZ RACING -- ND-2 TRACK DAY MASTER GUIDE 🏁
### Autonomous Telemetry, GPS Lap Timing & MoTeC i2 Pro DAQ System
**Car:** Mazda MX-5 ND-2 | **Track:** Streets of Willow Springs (SOW) | **Driver:** Will Nunez

---

## 📋 QUICK REFERENCE CARD (TRACKSIDE CHEATSHEET)

| Stage | Action | Expected Result |
|---|---|---|
| **1. Cockpit Power** | Turn car ignition to **ON / RUN** | Pi boots up in ~20s; `nd2_logger` service starts and begins Session 1. |
| **2. Live Dash** | Phone browser: `http://printrpi.local:8080` (or `192.168.4.43:8080`) | 60 FPS prototype cluster (shift lights, lap timer, delta bar, G-circle, GPS badge). |
| **3. Session Control** | Tap **`[ ⏹ STOP REC ]`** / **`[ ● START REC ]`** on touch dock | Split sessions between track runs; flushes clean separate MoTeC CSVs. |
| **4. Channel Inspector** | Tap **`[ 📊 ALL CHANNELS ]`** (`/channels`) | Live diagnostic table of all 28 OBD-II PIDs, GPS stats, min/max values. |
| **5. GoPro Sync** | Connect to Pi via USB-C or Wi-Fi (`<YOUR_GOPRO_SSID>`) | Auto-triggers video start/stop synchronously with your DAQ sessions. |
| **6. Paddock Offload** | Plug Ethernet into laptop & double-click **`Sync_Telemetry.bat`** on Desktop | Copies logs to laptop & auto-launches **MoTeC i2 Pro** with latest laps. |

---

## 🏎️ 1. HARDWARE CONNECTIONS IN THE COCKPIT

Ensure these 4 connections are set before rolling to pre-grid:

1. **OBD-II Cable (CH340 Serial):**
   * Plug into the car's diagnostic port under the driver's dash.
   * USB plugged into any Raspberry Pi USB port (`/dev/ttyUSB0`).
2. **GP-20UP GPS Receiver:**
   * Place the ceramic patch antenna flat on the dashboard or windshield base with a clear view of the sky.
   * Wiring to Pi 40-pin GPIO header:
     * **VCC** $\rightarrow$ Pin 1 (3.3V) or Pin 2 (5V)
     * **GND** $\rightarrow$ Pin 6 (Ground)
     * **TX on GPS** $\rightarrow$ Pin 10 (**GPIO 15 / RX on Pi**)
3. **GoPro Hero 5:**
   * Mount on roll bar / windshield.
   * Wi-Fi SSID: `<YOUR_GOPRO_SSID>` | Password: `<YOUR_GOPRO_PASSWORD>` (configure locally in `gopro_config.json`, see `gopro_config.example.json`) | HTTP API: `http://10.5.5.9`.
   * **Recommended Connection:** Plug GoPro via standard USB-C cable directly into the Pi for zero-interference control and continuous charging.
4. **Power:**
   * Plug a high-quality 12V USB charger into the ND-2 passenger footwell accessory socket.
   * Connect Micro-USB cable to power the Pi.
   * *(Note: On the ND-2, this socket is ignition-switched—it turns ON with the key and cuts power when the car is off).*

---

## ⚡ 2. AUTOMATIC RECORDING & INTERACTIVE SESSION CONTROL

* **Fail-Safe Auto-Start on Ignition:**
  The background service (`nd2_logger.service`) starts recording Session 1 automatically the second the car turns on. You will never lose a session if you forget to touch the screen.
* **Interactive Start / Stop Recording Buttons:**
  * At the bottom of the cockpit display (`http://printrpi.local:8080`), tap **`[ ⏹ STOP RECORDING ]`** when pulling off track into the paddock. This cleanly finalizes the session file with `os.fsync`.
  * When lining up for your next session (Session 2, Session 3), tap **`[ ● START RECORDING ]`**. A fresh timestamped file (`session_YYYYMMDD_HHMMSS_motec.csv`) is created, and lap counters reset to Lap 1!
* **Synchronized Channels Logged Simultaneously:**
  * **Engine & Dynamics (OBD-II):** Engine RPM (`010C`), Vehicle Speed (`010D`), Throttle Position TPS (`0111`), Coolant Temp ECT (`0105`), Engine Load (`0104`), Intake Air Temp IAT (`010F`), Ignition Timing Advance (`010E`), Fuel Level % (`012F`), Battery Voltage (`ATRV`).
  * **GPS Satellite Telemetry (GP-20UP):** GPS Ground Speed, Latitude, Longitude, Altitude, Heading, Satellites locked, Fix validity.
  * **Automatic Lap Timing:** Current Lap #, Live Lap Time, Best Lap Time, Lap Distance, MoTeC Beacon markers.
  * **Chassis Grip:** Calculated Lateral G, Longitudinal G, Peak Lateral G, Resultant Total G.
* **Streets of Willow (SOW) S/F Detection:**
  * Pre-configured at the main front-straight timing tower gate (`34.872250, -118.263889`, 18m radius).
  * Triggers automatically when crossing at speed; prints `[🏁] LAP X COMPLETE: XX.XXs`.
* **Crash & Power-Cut Proof:**
  * Every row is flushed to disk with `os.fsync()`.
  * Even with an abrupt 12V power cut, 100% of your data up to the final millisecond is saved cleanly in `/home/will_nunez/Data_logger/logs/`.

---

## 💻 3. LIVE COCKPIT DISPLAY & CHANNEL INSPECTOR

### Screen 1: Real-Time Racing Cockpit (`http://printrpi.local:8080`)
Open Chrome on your phone, navigate to `http://printrpi.local:8080`, and tap **3 dots $\rightarrow$ "Add to Home screen"**:
* **Shift Lights Bar:** 16-segment LEDs (Green $\rightarrow$ Yellow $\rightarrow$ Red at 7,000 RPM $\rightarrow$ Strobe Blue at 7,500 Redline).
* **Live Delta Bar:** iRacing-style green/red delta vs session best lap.
* **2D G-G Friction Circle:** Real-time cornering and braking forces with resultant G.
* **GPS Status Badge (Top Header):**
  * 🟢 `GPS: 3D FIX (7 SATS)` -- Satellites locked, lap timing ready.
  * 🟡 `GPS: SEARCHING` -- Acquiring lock.
  * 🔴 `GPS: NO FIX` -- No antenna signal.
* **Session Recording Status:** Glowing red `● REC (04:12)` badge vs `STANDBY`.
* **Action Dock:** `[ ⏹ STOP REC ]`, `[ 📹 GOPRO ]`, `[ ⚡ ZERO G ]`, `[ ⇄ MPH ]`, `[ ⏻ SHUTDOWN ]`.

### Screen 2: All-Channels Live Diagnostic Inspector (`http://printrpi.local:8080/channels`)
Tap **`[ 📊 ALL CHANNELS ]`** in the top navigation bar or go directly to `/channels`:
* Real-time table of all 28 OBD-II and GPS telemetry channels.
* Displays live values, units, PID codes, and **Session Min / Max values** recorded.
* Category filter buttons: `[ ALL ]`, `[ ENGINE DYNAMICS ]`, `[ POWERTRAIN HEALTH ]`, `[ GPS SPATIAL ]`, `[ LAP TIMING & DAQ ]`.
* Live search bar (e.g. type `temp` or `010C` to instantly isolate channels).

---

## 📹 4. GOPRO HERO 5 WIRELESS & WIRED INTEGRATION

### Why Wi-Fi Instead of Bluetooth?
* The GoPro Hero 5 creates a direct **Wi-Fi Access Point** (configured in local `gopro_config.json`) and listens for commands on `http://10.5.5.9`.
* Bluetooth Low Energy (BLE) on the Hero 5 is used by the mobile app primarily to "wake up" the camera's Wi-Fi chip when sleeping.
* **Network Setup at the Track:**
  * **Option A (Plug via USB-C cable into Pi - Recommended):** The GoPro receives power from the Pi and creates a virtual network interface, leaving `wlan0` free for your phone's web dashboard.
  * **Option B (Direct Wi-Fi at the Track):** When you are at the track away from home Wi-Fi, the Pi will auto-connect its Wi-Fi to your GoPro AP.
  * **Option C (Dual Wi-Fi with an $8 USB Dongle):** A tiny USB Wi-Fi dongle on the Pi gives you `wlan0` (hotspot for phone) and `wlan1` (locked to GoPro Wi-Fi).

---

## 📊 5. PADDOCK OFFLOAD & MOTEC i2 PRO (1-CLICK)

When you pull off track into the paddock:

1. Bring your laptop into the car.
2. Plug an Ethernet cable between your laptop and the Raspberry Pi.
3. On your laptop Desktop, double-click:
   ### 👉 **`Sync_Telemetry.bat`**

### What Happens Automatically:
1. Connects to the Pi over Ethernet (`169.254.142.134`) via your pre-authorized SSH key (no password prompt).
2. Syncs all session files to your laptop at:
   `C:\Users\wsnun\Documents\Personal-Lenovo\Projects\Data_Logger\logs\`
3. Copies them into your MoTeC working folder:
   `C:\Users\wsnun\Documents\MoTeC\Logged Data\`
4. Automatically opens **MoTeC i2 Pro** with the latest track session loaded!

### Browser Direct Download Alternative:
You can also visit `http://printrpi.local:8080/motec` from any phone or laptop browser to download individual `.csv` files or download all sessions as a single `.zip`!
