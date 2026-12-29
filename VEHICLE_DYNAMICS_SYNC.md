# PiDAQ ↔ Nunez Vehicle Dynamics — Shared Telemetry Validation Contract

> **Purpose:** Shared interface document between the **PiDAQ** repo (`C:\Users\wsnun\Documents\GitHub\PiDAQ`) and **Nunez Vehicle Dynamics** (`C:\Users\wsnun\Documents\GitHub\Vehicle_Dynamics`) so real Mazda MX-5 ND-2 datasets collected with PiDAQ can be loaded directly into Nunez Vehicle Dynamics for model validation and tire/suspension calibration.

---

## 1. Compatibility Status: Already Compatible Out of the Box!

`Vehicle_Dynamics` (`ac_bridge/ac_shared_memory.py` → `ACTelemetryDataset.load_pidaq_csv`) now natively parses the exact MoTeC CSV format produced by `PiDAQ/can_logger.py` (`session_*_hscan_motec.csv`), including the 10-line metadata header, column names row, and units row.

### Required Channels Used for Model Validation

| PiDAQ CSV Column | Units | CAN Source (`nd2_dbc.py`) | Used in `Vehicle_Dynamics` For |
| :--- | :---: | :---: | :--- |
| `Time` | `s` | Logger clock | Yaw acceleration $\dot{r} = dr/dt$ & time traces |
| `Ground Speed` | `km/h` | `0x215` / `0x202` | Forward velocity $V$, curvature $r/V$, aero speed |
| `Steering Angle` | `deg` | `0x086` | Handwheel $\delta_{SW} \to$ road steer $\delta = \delta_{SW} / 15.5$ |
| `Steering Rate` | `deg/s` | `0x086` deriv | Filtering steady-state cornering (`|rate| < 20 deg/s`) |
| `G Force Lat` | `G` | `0x079` DSC IMU | Lateral acceleration $A_Y$ (Skidpad, YMD, `g-g` diagram) |
| `G Force Long` | `G` | `0x078` DSC IMU | Longitudinal acceleration $A_X$ (`g-g` diagram & steady-state filter) |
| `Yaw Rate` | `deg/s` | `0x078` DSC IMU | Curvature $1/R = r/V$, Ackermann steer $l/R$, yaw moment $C_N = I_{zz}\dot{r}/(Wl)$ |
| `Wheel Speed FL/FR/RL/RR` | `km/h` | `0x215` | Speed cross-check & slip/lockup diagnostics |
| `Throttle Pos` | `%` | `0x202` | Separating power-on vs. coasting/neutral steady-state turns |
| `Brake Pressure` | `%` | `0x078` | Trail-braking vs. pure lateral cornering filter |
| `Lap Distance` | `m` | Integrated $V\,dt$ | Circuit velocity trace overlay vs. QSS Lap Sim |

---

## 2. Sign Conventions to Verify During Step 2 (`probe_nd2_can.py --calibrate`)

For direct 1-to-1 overlay onto the **Skidpad Understeer Curve**, **Moment Method ($C_N\text{–}A_Y$ YMD)**, and **`g-g` Diagram**, please ensure `nd2_calibration.json` enforces these signs during the driveway/street calibration:

1. **Right-hand turn:**
   - `Steering Angle` **positive (`> 0`)**
   - `G Force Lat` **positive (`> 0`)**
   - `Yaw Rate` **positive (`> 0`)**
2. **Longitudinal:**
   - `G Force Long` **positive (`> 0`)** under forward acceleration, **negative (`< 0`)** under braking.
3. **Zero-offset check:** Park on level ground with steering wheel centered and zero out `steer_zero_raw`, `lat_g_zero_bias`, `long_g_zero_bias`, and `yaw_zero_bias`.

---

## 3. Recommended Validation Data Collection Protocol (ND-2)

When collecting a validation dataset for `Vehicle_Dynamics`:
1. **Steady-State Skidpad / Constant-Radius Ramp (Best for Understeer Gradient $K$ & Peak $\mu_0$):**
   - Drive a large smooth circle (or wide empty lot / skidpad) both **clockwise** and **counterclockwise**.
   - Hold constant radius and slowly increase speed from ~`20 km/h` up to steady cornering limit over `15–20 seconds` (keep `|G Force Long| < 0.10 G` and smooth steering).
   - Averaging CW + CCW cancels any residual steering-zero or lateral-G sensor offset!
2. **Track Session (e.g., Streets of Willow):**
   - Even without a dedicated skidpad, `Vehicle_Dynamics` automatically filters steady-state mid-corner samples (`|Steering Rate| < 20 deg/s`, `|G Force Long| < 0.15 G`, `V > 20 km/h`) and computes Ackermann-compensated understeer angle $\delta - \frac{l \cdot r}{V}$ vs. $A_Y$, plus plots the full `g-g` envelope!
3. **Record Setup Metadata Alongside the Log:**
   - Tire make/model/size + hot pressures (FL/FR/RL/RR)
   - Spring rates (e.g., `7k/4k`), ARB settings, alignment sheet (F/R camber & toe), approximate fuel level & driver weight.

---

## 4. Optional Future PiDAQ Enhancements (Not Required for Initial Validation)

- **Sample Rate:** Native SocketCAN (`50–100 Hz`) will produce much cleaner $\dot{r} = dr/dt$ for transient Moment Method ($C_N\text{–}A_Y$) plots than ELM327 `20 Hz` polling.
- **6-Axis IMU (Roll Angle / Roll Rate):** Optional future channel (`Roll Angle [deg]`) would directly validate our predicted roll gradient (`deg/g`) and chassis twist.
- **Keep CSV Column Names Stable:** `Vehicle_Dynamics` matches columns by exact header string from `CSV_COLUMNS` in `can_logger.py`.
