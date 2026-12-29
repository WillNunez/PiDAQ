#!/usr/bin/env python3
"""
Mazda MX-5 ND-2 (2019-2023) HS-CAN & MS-CAN Signal Decoder
==========================================================
Decodes high-frequency chassis & powertrain frames from Mazda's 6th-gen
Skyactiv HS-CAN bus (500 kbps, 11-bit IDs, Motorola / Big-Endian) for
MoTeC i2 Pro driver improvement analysis.

Primary HS-CAN IDs targeted for driver coaching:
  - 0x202 (514):  Engine RPM, Vehicle Speed, Accelerator Pedal Position (100 Hz)
  - 0x086 (134):  Steering Wheel Angle (83 Hz)
  - 0x078 (120):  Brake Master Cylinder Pressure, Longitudinal Accel, Yaw (50 Hz)
  - 0x079 (121):  Lateral Accel, Secondary Yaw Rate (50 Hz)
  - 0x215 (533):  4-Wheel Speeds FL / FR / RL / RR (100 Hz, ND2 primary)
  - 0x4B0 (1200): 4-Wheel Speeds FL / FR / RL / RR (legacy / simulated fallback)
  - 0x420 (1056): Coolant Temperature (ECT) (10 Hz)

Note on calibration:
  Factory zero-offsets and axis signs can vary slightly across ND1/ND2 model
  years and steering rack alignments. Run `probe_nd2_can.py` in the driveway
  to verify and optionally write `nd2_calibration.json`.
"""

import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional, Tuple


# --- ND-2 6MT Drivetrain Constants (2019-2023 Skyactiv-MT, 205/45R17) ---
ND2_FINAL_DRIVE = 2.866
ND2_TIRE_DIAMETER_M = 0.6163
ND2_TIRE_CIRCUMFERENCE_M = math.pi * ND2_TIRE_DIAMETER_M  # ~1.936 m
ND2_GEAR_RATIOS = {
    1: 5.087,
    2: 2.991,
    3: 2.035,
    4: 1.594,
    5: 1.286,
    6: 1.000,
}

# Precomputed expected RPM per (km/h) for each gear
ND2_RPM_PER_KMH = {
    g: (ratio * ND2_FINAL_DRIVE * 1000.0) / (60.0 * ND2_TIRE_CIRCUMFERENCE_M)
    for g, ratio in ND2_GEAR_RATIOS.items()
}

# Canonical ND-2 HS-CAN Arbitration IDs
ID_BRAKE_IMU = 0x078      # Brake pressure + Long G / Yaw
ID_LAT_IMU = 0x079        # Lat G / Yaw
ID_STEERING = 0x086       # Steering wheel angle
ID_POWERTRAIN = 0x202     # RPM, Vehicle speed, Accelerator pedal
ID_WHEEL_SPEEDS = 0x215   # ND2 individual wheel speeds (FL, FR, RL, RR)
ID_COOLANT = 0x420        # Coolant temp / status
ID_WHEEL_SPEEDS_ALT = 0x4B0  # Legacy Mazda / vcan0 wheel speeds

# Priority groups for ELM327 single-filter polling vs SocketCAN listening
HS_CAN_FAST_IDS = [ID_POWERTRAIN, ID_STEERING, ID_BRAKE_IMU, ID_WHEEL_SPEEDS, ID_WHEEL_SPEEDS_ALT]
HS_CAN_MEDIUM_IDS = [ID_LAT_IMU]
HS_CAN_SLOW_IDS = [ID_COOLANT]
HS_CAN_ALL_IDS = HS_CAN_FAST_IDS + HS_CAN_MEDIUM_IDS + HS_CAN_SLOW_IDS


def bits_to_uint(data: bytes, start_bit: int, length: int) -> int:
    """
    Extract an unsigned integer from big-endian (MSB0) bit numbering.
    Matches RaceChrono `bitsToUInt(raw, start_bit, length)` convention where
    bit 0 is the MSB of byte 0 and bit 7 is the LSB of byte 0.
    """
    if not data or length <= 0:
        return 0
    total_bits = len(data) * 8
    if start_bit < 0 or start_bit + length > total_bits:
        return 0
    val = int.from_bytes(data, byteorder="big", signed=False)
    shift = total_bits - (start_bit + length)
    mask = (1 << length) - 1
    return (val >> shift) & mask


def bits_to_int(data: bytes, start_bit: int, length: int) -> int:
    """Extract a two's-complement signed integer using MSB0 big-endian bit numbering."""
    u = bits_to_uint(data, start_bit, length)
    sign_bit = 1 << (length - 1)
    if u & sign_bit:
        u -= (1 << length)
    return u


def bytes_to_uint(data: bytes, offset: int, count: int) -> int:
    """Extract unsigned big-endian integer from `count` bytes starting at `offset`."""
    if offset < 0 or offset + count > len(data):
        return 0
    return int.from_bytes(data[offset:offset + count], byteorder="big", signed=False)


def estimate_nd2_gear(rpm: float, speed_kmh: float, tolerance: float = 0.12) -> int:
    """
    Estimate current ND-2 6MT gear (1..6, or 0 for Neutral/Clutch-in) from
    engine RPM and road speed using factory 6MT + 2.866 final drive ratios.
    """
    if speed_kmh < 6.0 or rpm < 900.0:
        return 0
    observed = rpm / speed_kmh
    best_gear = 0
    best_err = tolerance
    for gear, expected in ND2_RPM_PER_KMH.items():
        err = abs(observed - expected) / expected
        if err < best_err:
            best_err = err
            best_gear = gear
    return best_gear


@dataclass
class ND2Calibration:
    """
    Per-vehicle calibration offsets & sign flips for Mazda ND-2 CAN signals.
    Can be persisted in `nd2_calibration.json` after driveway verification.
    """
    steer_zero_raw: float = 16000.0     # Raw 16-bit value at straight-ahead
    steer_scale_deg: float = 0.1        # Degrees per raw count
    steer_sign: float = 1.0             # +1.0 = positive right, -1.0 to invert

    brake_zero_raw: float = 153.0       # Raw 12-bit value with foot off brake (verified Dec 29 ND2 drive)
    brake_full_span_raw: float = 256.0  # Raw delta for 100% hard threshold braking
    brake_switch_pct: float = 2.0       # % threshold for Brake Switch = 1

    wheel_speed_offset: float = 10000.0 # Offset in 0.01 km/h units (10000 = 100.00 km/h)
    wheel_speed_scale_kmh: float = 0.01 # km/h per raw count

    # DSC IMU acceleration & yaw calibration (verified against 4-wheel-speed kinematics
    # on real ND-2 drives: r=0.995 yaw, r=0.937 lat G, r=0.915 long G).
    # Sign convention (matches VEHICLE_DYNAMICS_SYNC.md):
    #   Right turn -> +Steering Angle, +G Force Lat, +Yaw Rate
    #   Acceleration -> +G Force Long, Braking -> -G Force Long
    long_g_offset_mps2: float = 34.72   # 8000 * 0.00434 m/s^2
    long_g_scale_mps2: float = 0.00434
    long_g_sign: float = 1.0
    long_g_zero_bias: float = 0.0

    lat_g_offset_mps2: float = 34.72    # 8000 * 0.00434 m/s^2
    lat_g_scale_mps2: float = 0.00434
    lat_g_sign: float = -1.0            # Inverted raw DSC axis so right turn = +Lat G
    lat_g_zero_bias: float = 0.0

    yaw_scale_dps: float = 0.03581      # 0.000625 rad/s (1/1600 rad/s) per raw bit
    yaw_sign: float = -1.0              # Inverted raw DSC axis so right turn = +Yaw Rate
    yaw_zero_bias: float = 0.0

    coolant_offset_c: float = 40.0

    @classmethod
    def load(cls, path: Optional[Path] = None) -> "ND2Calibration":
        candidates = []
        if path:
            candidates.append(Path(path))
        candidates.extend([
            Path(__file__).parent / "nd2_calibration.json",
            Path.home() / "Data_logger" / "nd2_calibration.json",
        ])
        for p in candidates:
            if p.exists():
                try:
                    raw = json.loads(p.read_text(encoding="utf-8"))
                    valid_keys = {f for f in cls.__dataclass_fields__}
                    filtered = {k: v for k, v in raw.items() if k in valid_keys}
                    return cls(**filtered)
                except Exception:
                    pass
        return cls()

    def save(self, path: Path) -> None:
        path = Path(path)
        data = {k: getattr(self, k) for k in self.__dataclass_fields__}
        path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


@dataclass
class ND2TelemetryState:
    """Latest decoded vehicle telemetry state across HS-CAN, OBD, and GPS."""
    # Powertrain (0x202)
    rpm: float = 0.0
    can_speed_kmh: float = 0.0
    throttle_pct: float = 0.0           # Accelerator pedal position (%)
    gear: int = 0

    # Steering (0x086)
    steering_deg: float = 0.0
    steering_raw: int = 16000
    steering_rate_dps: float = 0.0

    # Braking (0x078)
    brake_pressure_pct: float = 0.0     # Calibrated 0..100%
    brake_pressure_raw: int = 156
    brake_switch: int = 0

    # 4-Wheel Speeds (0x215 / 0x4B0) in km/h
    wheel_fl_kmh: float = 0.0
    wheel_fr_kmh: float = 0.0
    wheel_rl_kmh: float = 0.0
    wheel_rr_kmh: float = 0.0
    front_brake_slip_pct: float = 0.0   # Positive = front wheels slower than rear (lockup)
    rear_drive_slip_pct: float = 0.0    # Positive = rear wheels faster than front (wheelspin)

    # IMU / Chassis Dynamics (0x078 / 0x079)
    lat_g: float = 0.0
    long_g: float = 0.0
    yaw_rate_dps: float = 0.0
    resultant_g: float = 0.0
    has_can_imu: bool = False

    # Temperatures & Health (0x420 / OBD slow polls)
    coolant_c: float = 85.0
    intake_temp_c: float = 25.0
    engine_load_pct: float = 0.0
    timing_adv_deg: float = 10.0
    fuel_level_pct: float = 75.0
    battery_v: float = 13.5
    throttle_blade_pct: float = 0.0     # OBD 0111 ECU throttle plate (compare vs 0x202 pedal)
    map_kpa: float = 0.0                # OBD 010B Intake Manifold Pressure (kPa)
    maf_gps: float = 0.0                # OBD 0110 Mass Air Flow (g/s)
    stft_b1_pct: float = 0.0            # OBD 0106 Short Term Fuel Trim B1 (%)
    ltft_b1_pct: float = 0.0            # OBD 0107 Long Term Fuel Trim B1 (%)
    lambda_cmd: float = 1.0             # OBD 0144 Commanded Air-Fuel Equivalence Ratio
    cat_temp_c: float = 0.0             # OBD 013C Catalyst Temp B1S1 (C)
    ambient_temp_c: float = 0.0         # OBD 0146 Ambient Air Temp (C)
    baro_kpa: float = 101.0             # OBD 0133 Barometric Pressure (kPa)
    oil_temp_c: float = 0.0             # OBD 015C Engine Oil Temp (C, if supported)

    # Frame reception diagnostics
    frame_counts: Dict[int, int] = field(default_factory=dict)
    last_seen: Dict[int, float] = field(default_factory=dict)
    _prev_steer_deg: float = 0.0
    _prev_steer_ts: float = 0.0

    def average_wheel_speed_kmh(self) -> float:
        ws = [self.wheel_fl_kmh, self.wheel_fr_kmh, self.wheel_rl_kmh, self.wheel_rr_kmh]
        valid = [v for v in ws if v >= 0.0]
        if valid and max(valid) > 0.5:
            return sum(valid) / len(valid)
        return self.can_speed_kmh


class ND2CANDecoder:
    """Stateful decoder for Mazda MX-5 ND-2 HS-CAN frames."""

    def __init__(self, calibration: Optional[ND2Calibration] = None):
        self.cal = calibration or ND2Calibration.load()
        self.state = ND2TelemetryState()

    def decode_frame(self, arb_id: int, data: bytes, timestamp: Optional[float] = None) -> Dict[str, float]:
        """
        Decode a single CAN frame, update `self.state`, and return a dict of
        updated signal values (empty dict if ID is unrecognized or malformed).
        """
        ts = timestamp if timestamp is not None else time.time()
        s = self.state
        s.frame_counts[arb_id] = s.frame_counts.get(arb_id, 0) + 1
        s.last_seen[arb_id] = ts

        if arb_id == ID_POWERTRAIN and len(data) >= 5:
            return self._decode_0x202(data)
        if arb_id == ID_STEERING and len(data) >= 2:
            return self._decode_0x086(data, ts)
        if arb_id == ID_BRAKE_IMU and len(data) >= 5:
            return self._decode_0x078(data)
        if arb_id == ID_LAT_IMU and len(data) >= 4:
            return self._decode_0x079(data)
        if arb_id in (ID_WHEEL_SPEEDS, ID_WHEEL_SPEEDS_ALT) and len(data) >= 8:
            return self._decode_wheel_speeds(data)
        if arb_id == ID_COOLANT and len(data) >= 1:
            return self._decode_0x420(data)
        return {}

    def _decode_0x202(self, data: bytes) -> Dict[str, float]:
        """
        0x202 (514) Powertrain (100 Hz):
          - Bytes 0..1: Engine RPM = raw / 4.0
          - Bytes 2..3: Vehicle Speed = raw * 0.01 km/h
          - Byte 4:     Accelerator Pedal Position = raw / 2.5 (%)
        """
        s = self.state
        rpm_raw = bytes_to_uint(data, 0, 2)
        spd_raw = bytes_to_uint(data, 2, 2)
        app_raw = data[4]

        s.rpm = rpm_raw / 4.0
        s.can_speed_kmh = spd_raw * 0.01
        s.throttle_pct = max(0.0, min(100.0, app_raw / 2.5))

        ref_speed = s.average_wheel_speed_kmh()
        s.gear = estimate_nd2_gear(s.rpm, ref_speed)
        return {
            "rpm": s.rpm,
            "can_speed_kmh": s.can_speed_kmh,
            "throttle_pct": s.throttle_pct,
            "gear": float(s.gear),
        }

    def _decode_0x086(self, data: bytes, ts: float) -> Dict[str, float]:
        """
        0x086 (134) Steering Angle (83 Hz):
          - Bytes 0..1: unsigned 16-bit big-endian, center ~16000, 0.1 deg/bit
            deg = (steer_zero_raw - raw) * 0.1 * steer_sign
            (+ = right, - = left by default)
        """
        s = self.state
        cal = self.cal
        raw = bytes_to_uint(data, 0, 2)
        deg = (cal.steer_zero_raw - raw) * cal.steer_scale_deg * cal.steer_sign

        if s._prev_steer_ts > 0.0 and ts > s._prev_steer_ts:
            dt = ts - s._prev_steer_ts
            if 0.005 <= dt <= 0.5:
                s.steering_rate_dps = (deg - s._prev_steer_deg) / dt
        s._prev_steer_deg = deg
        s._prev_steer_ts = ts
        s.steering_raw = raw
        s.steering_deg = deg
        return {
            "steering_deg": s.steering_deg,
            "steering_raw": float(raw),
            "steering_rate_dps": s.steering_rate_dps,
        }

    def _decode_0x078(self, data: bytes) -> Dict[str, float]:
        """
        0x078 (120) DSC Brake Pressure & Longitudinal/Yaw Dynamics (50 Hz):
          - Bits 28..39 (12-bit unsigned): Brake pressure raw (baseline ~156, span ~256 -> 0..100%)
          - Bits 2..15  (14-bit unsigned): Longitudinal accel = (raw * 0.005 - 40.0) m/s^2 -> / 9.80665 G
          - Bits 16..26 (11-bit signed):   Yaw rate = raw * 0.1 deg/s
        """
        s = self.state
        cal = self.cal

        brake_raw = bits_to_uint(data, 28, 12)
        brake_pct = max(0.0, min(100.0, ((brake_raw - cal.brake_zero_raw) / cal.brake_full_span_raw) * 100.0))
        s.brake_pressure_raw = brake_raw
        s.brake_pressure_pct = brake_pct
        s.brake_switch = 1 if brake_pct >= cal.brake_switch_pct else 0

        # Longitudinal acceleration sanity check (guard against zeroed/dummy frames)
        long_raw = bits_to_uint(data, 2, 14)
        if 4000 <= long_raw <= 12000:
            long_mps2 = (long_raw * cal.long_g_scale_mps2) - cal.long_g_offset_mps2
            long_g = (long_mps2 / 9.80665) * cal.long_g_sign - cal.long_g_zero_bias
            if abs(long_g) <= 2.5:
                s.long_g = long_g
                s.has_can_imu = True

        yaw_raw = bits_to_int(data, 16, 11)
        yaw_dps = (yaw_raw * cal.yaw_scale_dps) * cal.yaw_sign - cal.yaw_zero_bias
        if abs(yaw_dps) <= 120.0:
            s.yaw_rate_dps = yaw_dps

        s.resultant_g = math.hypot(s.lat_g, s.long_g)
        return {
            "brake_pressure_pct": s.brake_pressure_pct,
            "brake_pressure_raw": float(brake_raw),
            "brake_switch": float(s.brake_switch),
            "long_g": s.long_g,
            "yaw_rate_dps": s.yaw_rate_dps,
        }

    def _decode_0x079(self, data: bytes) -> Dict[str, float]:
        """
        0x079 (121) DSC Lateral Acceleration (50 Hz):
          - Bits 2..15 (14-bit unsigned): Lateral accel = (raw * 0.005 - 40.0) m/s^2 -> / 9.80665 G
        """
        s = self.state
        cal = self.cal
        lat_raw = bits_to_uint(data, 2, 14)
        if 4000 <= lat_raw <= 12000:
            lat_mps2 = (lat_raw * cal.lat_g_scale_mps2) - cal.lat_g_offset_mps2
            lat_g = (lat_mps2 / 9.80665) * cal.lat_g_sign - cal.lat_g_zero_bias
            if abs(lat_g) <= 2.5:
                s.lat_g = lat_g
                s.has_can_imu = True
                s.resultant_g = math.hypot(s.lat_g, s.long_g)
        return {"lat_g": s.lat_g}

    def _decode_wheel_speeds(self, data: bytes) -> Dict[str, float]:
        """
        0x215 (533) / 0x4B0 (1200) 4-Wheel Speeds (100 Hz):
          - Bytes 0..1: FL, Bytes 2..3: FR, Bytes 4..5: RL, Bytes 6..7: RR
          - Formula: (raw - 10000) * 0.01 km/h  (clamped >= 0)
        """
        s = self.state
        cal = self.cal

        def _w(offset: int) -> float:
            raw = bytes_to_uint(data, offset, 2)
            kmh = (raw - cal.wheel_speed_offset) * cal.wheel_speed_scale_kmh
            return max(0.0, kmh)

        s.wheel_fl_kmh = _w(0)
        s.wheel_fr_kmh = _w(2)
        s.wheel_rl_kmh = _w(4)
        s.wheel_rr_kmh = _w(6)

        front_avg = 0.5 * (s.wheel_fl_kmh + s.wheel_fr_kmh)
        rear_avg = 0.5 * (s.wheel_rl_kmh + s.wheel_rr_kmh)

        # Compute lockup (under braking) and rear wheelspin (under acceleration)
        if rear_avg > 15.0:
            s.front_brake_slip_pct = max(0.0, ((rear_avg - min(s.wheel_fl_kmh, s.wheel_fr_kmh)) / rear_avg) * 100.0)
        else:
            s.front_brake_slip_pct = 0.0

        if front_avg > 15.0:
            s.rear_drive_slip_pct = max(0.0, ((max(s.wheel_rl_kmh, s.wheel_rr_kmh) - front_avg) / front_avg) * 100.0)
        else:
            s.rear_drive_slip_pct = 0.0

        return {
            "wheel_fl_kmh": s.wheel_fl_kmh,
            "wheel_fr_kmh": s.wheel_fr_kmh,
            "wheel_rl_kmh": s.wheel_rl_kmh,
            "wheel_rr_kmh": s.wheel_rr_kmh,
            "front_brake_slip_pct": s.front_brake_slip_pct,
            "rear_drive_slip_pct": s.rear_drive_slip_pct,
        }

    def _decode_0x420(self, data: bytes) -> Dict[str, float]:
        """
        0x420 (1056) Engine Coolant Temperature (10 Hz):
          - Byte 0: Coolant temp = raw - 40 (°C)
        """
        s = self.state
        temp_c = float(data[0]) - self.cal.coolant_offset_c
        if -30.0 <= temp_c <= 160.0:
            s.coolant_c = temp_c
        return {"coolant_c": s.coolant_c}


def parse_elm_can_line(line: str) -> Optional[Tuple[int, bytes]]:
    """
    Parse an ELM327 CAN frame line captured with ATH1 + ATCAF0 (with or without ATS0).
    Examples:
      - "20251371ACA00000000"        (ATS0, 11-bit ID + 8 bytes)
      - "202 51 37 1A CA 00 00 00 00" (ATS1, space-separated)
      - "078 1F 40 00 09 C0 00 00 00"
    Returns (arb_id, payload_bytes) or None if not a valid data frame.
    """
    cleaned = line.strip().upper()
    if not cleaned:
        return None
    # Ignore ELM status / error lines
    for bad in ("BUFFER", "STOPPED", "NO DATA", "ERROR", "SEARCHING", "BUS", "OK", "?", ">", "AT"):
        if cleaned.startswith(bad) or bad in ("BUFFER", "ERROR") and bad in cleaned:
            return None

    # Strip spaces so both ATS0 and ATS1 parse identically
    compact = cleaned.replace(" ", "")
    if len(compact) < 5 or any(c not in "0123456789ABCDEF" for c in compact):
        return None

    # Standard 11-bit CAN ID is 3 hex chars followed by an even number of hex chars (1..8 bytes)
    payload_hex = compact[3:]
    if len(payload_hex) % 2 != 0 or not (2 <= len(payload_hex) <= 16):
        return None

    try:
        arb_id = int(compact[:3], 16)
        payload = bytes.fromhex(payload_hex)
        return arb_id, payload
    except ValueError:
        return None
