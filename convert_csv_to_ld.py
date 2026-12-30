#!/usr/bin/env python3
"""
Convert PiDAQ MoTeC CSV Telemetry to Native MoTeC .ld Binary & .ldx Index Files
===============================================================================
Produces clean, fixed-rate MoTeC i2 Pro sessions with:
  - Strict uniform time-grid resampling (eliminates lap/beacon time drift in i2 Pro)
  - High-precision GPS Latitude & Longitude (int32 @ 1e-7 deg = 1.1 cm resolution)
  - Full Mazda ND-2 HS-CAN driver-coaching channels (Steering Angle, Brake Pressure,
    4-Wheel Speeds, G Force Lat/Long, Yaw Rate, Gear, Throttle Pos, Engine RPM)
  - Backward compatibility with legacy OBD-II CSVs from `obd_logger.py`
  - Companion `.ldx` XML lap-beacon markers and session metadata
"""

import argparse
import datetime
import json
import struct
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import numpy as np

try:
    from ldparser import ldData, ldHead, ldChan, ldEvent
except ImportError:
    sys.path.append(str(Path(__file__).parent))
    from ldparser import ldData, ldHead, ldChan, ldEvent


# Channel definitions:
#   (CSV Column, MoTeC Long Name, Short Name, Units, ld_dtype, dec_places, interp_mode)
# interp_mode: "linear" | "step" | "angle" | "impulse"
CHANNEL_SPECS: List[Tuple[str, str, str, str, object, int, str]] = [
    # Core Driver Coaching & Chassis Dynamics (HS-CAN)
    ("Engine RPM", "Engine RPM", "RPM", "rpm", np.float32, 0, "linear"),
    ("Ground Speed", "Ground Speed", "Speed", "km/h", np.float32, 0, "linear"),
    ("Throttle Pos", "Throttle Pos", "Throt", "%", np.float32, 0, "linear"),
    ("Brake Pressure", "Brake Pressure", "Brake", "%", np.float32, 0, "linear"),
    ("Brake Pressure Raw", "Brake Pressure Raw", "BrkRaw", "cnt", np.float32, 0, "linear"),
    ("Brake Switch", "Brake Switch", "BrkSw", "", np.int16, 0, "step"),
    ("Steering Angle", "Steering Angle", "Steer", "deg", np.float32, 0, "linear"),
    ("Steering Rate", "Steering Rate", "StrRate", "deg/s", np.float32, 0, "linear"),
    ("Gear", "Gear", "Gear", "", np.int16, 0, "step"),
    ("G Force Lat", "G Force Lat", "LatG", "G", np.float32, 0, "linear"),
    ("G Force Long", "G Force Long", "LongG", "G", np.float32, 0, "linear"),
    ("Resultant G", "Resultant G", "ResG", "G", np.float32, 0, "linear"),
    ("Yaw Rate", "Yaw Rate", "Yaw", "deg/s", np.float32, 0, "linear"),
    ("Wheel Speed FL", "Wheel Speed FL", "WS_FL", "km/h", np.float32, 0, "linear"),
    ("Wheel Speed FR", "Wheel Speed FR", "WS_FR", "km/h", np.float32, 0, "linear"),
    ("Wheel Speed RL", "Wheel Speed RL", "WS_RL", "km/h", np.float32, 0, "linear"),
    ("Wheel Speed RR", "Wheel Speed RR", "WS_RR", "km/h", np.float32, 0, "linear"),
    ("Front Brake Slip", "Front Brake Slip", "F_Slip", "%", np.float32, 0, "linear"),
    ("Rear Drive Slip", "Rear Drive Slip", "R_Slip", "%", np.float32, 0, "linear"),
    ("Coast Flag", "Coast Flag", "Coast", "", np.int16, 0, "step"),
    ("Brake Throttle Overlap", "Brake Throttle Overlap", "Overlap", "", np.int16, 0, "step"),
    # Powertrain Health
    ("Coolant Temp", "Coolant Temp", "ECT", "C", np.float32, 0, "linear"),
    ("Engine Load", "Engine Load", "Load", "%", np.float32, 0, "linear"),
    ("Intake Temp", "Intake Air Temp", "IAT", "C", np.float32, 0, "linear"),
    ("Battery Volt", "Battery Voltage", "Batt", "V", np.float32, 0, "linear"),
    ("Timing Adv", "Timing Advance", "Timing", "deg", np.float32, 0, "linear"),
    ("Fuel Level", "Fuel Level", "Fuel", "%", np.float32, 0, "linear"),
    ("Throttle Blade", "Throttle Blade Pos", "ThrBld", "%", np.float32, 0, "linear"),
    ("Manifold Pressure", "Manifold Pressure", "MAP", "kPa", np.float32, 0, "linear"),
    ("MAF Air Flow", "MAF Air Flow", "MAF", "g/s", np.float32, 0, "linear"),
    ("Short Fuel Trim", "Short Term Fuel Trim", "STFT", "%", np.float32, 0, "linear"),
    ("Long Fuel Trim", "Long Term Fuel Trim", "LTFT", "%", np.float32, 0, "linear"),
    ("Commanded Lambda", "Commanded Lambda", "Lambda", "", np.float32, 0, "linear"),
    ("Catalyst Temp", "Catalyst Temp", "CatTmp", "C", np.float32, 0, "linear"),
    ("Ambient Temp", "Ambient Air Temp", "AmbTmp", "C", np.float32, 0, "linear"),
    ("Baro Pressure", "Barometric Pressure", "Baro", "kPa", np.float32, 0, "linear"),
    ("Oil Temp", "Engine Oil Temp", "OilTmp", "C", np.float32, 0, "linear"),
    # GPS Spatial (int32 @ dec=7 preserves 1e-7 deg = ~1.1 cm accuracy for i2 Pro Track Map!)
    ("GPS Speed", "GPS Speed", "GPS_Spd", "km/h", np.float32, 0, "linear"),
    ("GPS Lat", "GPS Latitude", "GPS_Lat", "deg", np.int32, 7, "linear"),
    ("GPS Long", "GPS Longitude", "GPS_Lon", "deg", np.int32, 7, "linear"),
    ("GPS Altitude", "GPS Altitude", "GPS_Alt", "m", np.float32, 0, "linear"),
    ("GPS Heading", "GPS Heading", "GPS_Head", "deg", np.float32, 0, "angle"),
    ("Satellites", "Satellites", "Sats", "", np.int16, 0, "step"),
    # Lap Timing & Beacons
    ("Lap", "Lap Number", "Lap", "", np.int16, 0, "step"),
    ("Lap Time", "Lap Time", "LapTime", "s", np.float32, 0, "linear"),
    ("Lap Distance", "Lap Distance", "LapDist", "m", np.float32, 0, "linear"),
    ("Beacon", "Beacon", "Beacon", "", np.int16, 0, "impulse"),
]


def parse_motec_csv(csv_path: Path) -> Tuple[Dict[str, str], List[str], List[Dict[str, float]], List[float]]:
    """
    Parse a MoTeC CSV file into:
      - metadata dict
      - channel_names list
      - list of row dicts (channel -> float)
      - beacon_times list (timestamps where Beacon > 0 or Lap increments)
    """
    with open(csv_path, "r", encoding="utf-8", errors="ignore") as f:
        lines = [l.strip() for l in f if l.strip()]

    metadata: Dict[str, str] = {}
    channel_names: List[str] = []
    header_idx = -1

    for i, line in enumerate(lines):
        if line.startswith('"Time"') or line.startswith("Time,"):
            header_idx = i
            break
        parts = [p.strip().strip('"') for p in line.split(",")]
        if len(parts) >= 2:
            metadata[parts[0]] = parts[1]

    if header_idx == -1:
        raise ValueError(f"Could not find channel header row in {csv_path}")

    channel_names = [c.strip().strip('"') for c in lines[header_idx].split(",")]

    data_start_idx = header_idx + 1
    if data_start_idx < len(lines):
        first_token = lines[data_start_idx].split(",")[0].strip().strip('"')
        if first_token and first_token[0].isalpha():
            data_start_idx += 1

    records: List[Dict[str, float]] = []
    beacon_times: List[float] = [0.0]
    last_lap = 1

    for line in lines[data_start_idx:]:
        parts = line.split(",")
        if len(parts) < len(channel_names):
            continue
        try:
            row = {}
            for col_name, val_str in zip(channel_names, parts):
                clean_val = val_str.strip().strip('"')
                row[col_name] = float(clean_val) if clean_val else 0.0
            records.append(row)

            t = row.get("Time", 0.0)
            beacon = row.get("Beacon", 0.0)
            lap = int(row.get("Lap", 1))
            if beacon > 0 or (lap > last_lap and t > 10.0):
                beacon_times.append(t)
                last_lap = lap
        except Exception:
            continue

    return metadata, channel_names, records, beacon_times


def _resample_series(
    src_t: np.ndarray,
    src_y: np.ndarray,
    grid_t: np.ndarray,
    mode: str,
) -> np.ndarray:
    """Resample an irregularly sampled series onto a strict uniform MoTeC time grid."""
    if len(src_t) == 1:
        return np.full(len(grid_t), src_y[0], dtype=np.float64)

    if mode == "step":
        idx = np.searchsorted(src_t, grid_t, side="right") - 1
        idx = np.clip(idx, 0, len(src_y) - 1)
        return src_y[idx]

    if mode == "angle":
        rad = np.deg2rad(src_y)
        unwrapped = np.unwrap(rad)
        interp_rad = np.interp(grid_t, src_t, unwrapped)
        return np.mod(np.rad2deg(interp_rad), 360.0)

    if mode == "impulse":
        out = np.zeros(len(grid_t), dtype=np.float64)
        hit_times = src_t[src_y > 0.5]
        for ht in hit_times:
            pos = int(np.argmin(np.abs(grid_t - ht)))
            out[pos] = 1.0
        return out

    return np.interp(grid_t, src_t, src_y)


def _session_base_name(csv_path: Path) -> str:
    base_name = csv_path.stem
    for suffix in ("_hscan_motec", "_motec", "_telemetry"):
        if base_name.endswith(suffix):
            base_name = base_name[:-len(suffix)]
            break
    return base_name


def convert_csv_to_motec_ld(
    csv_path: Path,
    output_ld_path: Optional[Path] = None,
    target_hz: Optional[int] = None,
    venue_override: Optional[str] = None,
    gopro_sync_offset_s: Optional[float] = None,
    gopro_sync_wall_iso: Optional[str] = None,
) -> Tuple[Path, Path]:
    """
    Convert a MoTeC CSV file to native fixed-rate `.ld` and `.ldx` files.
    Auto-loads optional companion `<session>_meta.json` for detected track venue
    and GoPro video sync offsets (`GOPRO_SYNC_START`).
    """
    csv_path = Path(csv_path)
    base_name = _session_base_name(csv_path)
    if output_ld_path is None:
        output_ld_path = csv_path.parent / f"{base_name}.ld"
    else:
        output_ld_path = Path(output_ld_path)

    # Load optional sidecar metadata saved during live logging (power-cut safe)
    meta_sidecar: Dict[str, object] = {}
    meta_path = csv_path.parent / f"{base_name}_meta.json"
    if meta_path.exists():
        try:
            meta_sidecar = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
            meta_sidecar = {}

    if venue_override is None and meta_sidecar.get("venue"):
        venue_override = str(meta_sidecar["venue"])
    if gopro_sync_offset_s is None and meta_sidecar.get("gopro_sync_offset_s") is not None:
        try:
            gopro_sync_offset_s = float(meta_sidecar["gopro_sync_offset_s"])
        except (TypeError, ValueError):
            gopro_sync_offset_s = None
    if gopro_sync_wall_iso is None and meta_sidecar.get("gopro_sync_wall_iso"):
        gopro_sync_wall_iso = str(meta_sidecar["gopro_sync_wall_iso"])

    metadata, channel_names, records, beacon_times = parse_motec_csv(csv_path)
    if not records:
        raise ValueError(f"No data rows found in {csv_path}")

    # Build monotonic source time axis
    raw_t = np.array([r.get("Time", 0.0) for r in records], dtype=np.float64)
    # Shift to start at t=0.0 so beacons align cleanly
    t_offset = raw_t[0]
    src_t = raw_t - t_offset
    beacon_times_rel = sorted({max(0.0, bt - t_offset) for bt in beacon_times})
    if not beacon_times_rel or beacon_times_rel[0] > 0.01:
        beacon_times_rel.insert(0, 0.0)

    # Deduplicate non-increasing timestamps (keep last value at identical timestamp)
    if len(src_t) > 1:
        keep_mask = np.ones(len(src_t), dtype=bool)
        for i in range(len(src_t) - 1):
            if src_t[i + 1] <= src_t[i]:
                keep_mask[i] = False
        src_t = src_t[keep_mask]
        records = [rec for rec, keep in zip(records, keep_mask) if keep]

    duration = float(src_t[-1] - src_t[0]) if len(src_t) > 1 else 0.0
    if target_hz is not None:
        freq = max(1, min(100, int(target_hz)))
    else:
        meta_sr = metadata.get("Sample Rate", "")
        if meta_sr.isdigit():
            freq = max(1, min(100, int(meta_sr)))
        elif duration > 0.0:
            freq = max(1, min(100, int(round(len(src_t) / duration))))
        else:
            freq = 10

    if duration > 0.0:
        n_samples = max(2, int(round(duration * freq)) + 1)
        grid_t = np.linspace(0.0, (n_samples - 1) / float(freq), n_samples, dtype=np.float64)
    else:
        grid_t = np.array([0.0], dtype=np.float64)

    # Build channel data resampled onto the uniform grid
    channels_meta = []
    for csv_col, motec_name, short_name, units, ld_dtype, dec_places, interp_mode in CHANNEL_SPECS:
        if csv_col in channel_names:
            src_y = np.array([r.get(csv_col, 0.0) for r in records], dtype=np.float64)
            resampled = _resample_series(src_t, src_y, grid_t, interp_mode)
            # Keep float64 in chan._data when using scaled int32 (dec > 0) so ldData.write()
            # scales before casting to int32 without float32 quantization loss!
            arr = resampled if dec_places > 0 else resampled.astype(ld_dtype)
            channels_meta.append((motec_name, short_name, units, arr, ld_dtype, dec_places))

    mapped_csv_cols = {c[0] for c in CHANNEL_SPECS}
    for col in channel_names:
        if col not in mapped_csv_cols and col != "Time":
            src_y = np.array([r.get(col, 0.0) for r in records], dtype=np.float64)
            resampled = _resample_series(src_t, src_y, grid_t, "linear").astype(np.float32)
            channels_meta.append((col[:31], col[:8], "", resampled, np.float32, 0))

    if not channels_meta:
        raise ValueError("No valid numeric telemetry channels to export.")

    # Calculate MoTeC binary layout pointers
    meta_ptr = struct.calcsize(ldHead.fmt) + struct.calcsize(ldEvent.fmt)
    chanheadsize = struct.calcsize(ldChan.fmt)
    data_ptr = meta_ptr + len(channels_meta) * chanheadsize
    event_ptr = struct.calcsize(ldHead.fmt)

    venue = venue_override or metadata.get("Venue", "Streets of Willow")
    vehicle = metadata.get("Vehicle", "Mazda MX-5 ND2")
    driver = metadata.get("Driver", "Will Nunez")
    comment = metadata.get("Comment", "ND-2 Track Telemetry")
    event_name = "TrackSession"
    session_num = "1"

    log_date = metadata.get("Log Date", datetime.datetime.now().strftime("%d/%m/%Y"))
    log_time = metadata.get("Log Time", datetime.datetime.now().strftime("%H:%M:%S"))
    try:
        session_dt = datetime.datetime.strptime(f"{log_date} {log_time}", "%d/%m/%Y %H:%M:%S")
    except Exception:
        session_dt = datetime.datetime.now()

    event = ldEvent(event_name, session_num, comment, 0, None)
    head = ldHead(
        meta_ptr, data_ptr, event_ptr, event,
        driver, vehicle, venue,
        session_dt, comment,
    )

    channs, prev, nxt = [], 0, meta_ptr + chanheadsize
    for n, (name, sname, unit, arr, ld_dtype, dec_places) in enumerate(channels_meta):
        chan = ldChan(
            None, meta_ptr, prev, nxt if n < len(channels_meta) - 1 else 0,
            data_ptr, len(arr), ld_dtype, freq, 0, 1, 1, dec_places,
            name, sname, unit,
        )
        chan._data = arr
        prev = meta_ptr
        meta_ptr = nxt
        nxt += chanheadsize
        data_ptr += len(arr) * np.dtype(ld_dtype).itemsize
        channs.append(chan)

    ld_obj = ldData(head, channs)
    ld_obj.write(str(output_ld_path))
    print(f"[+] Exported MoTeC .ld binary: {output_ld_path.name} ({len(channs)} ch @ {freq} Hz, {len(grid_t)} samples)")

    # Generate companion .ldx XML index with lap beacons and optional GoPro video sync
    ldx_path = output_ld_path.with_suffix(".ldx")
    markers_xml = [
        f'        <Marker Flags="0" Time="{b_time:.6f}" Value="{b_time:.6f}" Version="100"/>'
        for b_time in beacon_times_rel
    ]

    video_sync_group_xml = ""
    gopro_details_xml = ""
    if gopro_sync_offset_s is not None:
        sync_t = max(0.0, float(gopro_sync_offset_s) - float(t_offset))
        video_sync_group_xml = (
            '\n      <MarkerGroup Name="VideoSync">\n'
            f'        <Marker Flags="0" Name="GOPRO_SYNC_START" Time="{sync_t:.6f}" Value="{sync_t:.6f}" Version="100"/>\n'
            '      </MarkerGroup>'
        )
        gopro_details_xml += f'\n    <String Id="GOPRO_SYNC_START" Value="{sync_t:.6f}"/>'
        if gopro_sync_wall_iso:
            gopro_details_xml += f'\n    <String Id="GoPro Sync Wall Time" Value="{gopro_sync_wall_iso}"/>'

    ldx_content = f"""<?xml version="1.0"?>
<LDXFile ExplicitTime="0" Version="1.6">
  <Layers>
    <Layer>
      <MarkerGroup Name="Beacons">
{chr(10).join(markers_xml)}
      </MarkerGroup>{video_sync_group_xml}
    </Layer>
  </Layers>
  <Details>
    <String Id="Venue" Value="{venue}"/>
    <String Id="Vehicle ID" Value="{vehicle}"/>
    <String Id="Driver" Value="{driver}"/>
    <String Id="Short Comment" Value="{comment}"/>
    <String Id="Event Session" Value="{session_num}"/>{gopro_details_xml}
  </Details>
</LDXFile>
"""
    with open(ldx_path, "w", encoding="utf-8") as f:
        f.write(ldx_content)
    print(f"[+] Exported MoTeC .ldx index:  {ldx_path.name}")

    return output_ld_path, ldx_path


def convert_orphaned_csvs(
    logs_dir: Path,
    exclude_csv: Optional[Path] = None,
    target_hz: Optional[int] = None,
) -> List[Path]:
    """
    Find any MoTeC CSV sessions in `logs_dir` that are missing `.ld` or `.ldx`
    (e.g. after a 12V power cut or USB disconnect) and export them automatically.
    Returns list of newly generated `.ld` paths.
    """
    logs_dir = Path(logs_dir)
    if not logs_dir.exists():
        return []
    excluded = Path(exclude_csv).resolve() if exclude_csv else None
    created: List[Path] = []

    candidates = sorted(
        list(logs_dir.glob("session_*_hscan_motec.csv"))
        + list(logs_dir.glob("session_*_motec.csv")),
        key=lambda p: p.stat().st_mtime,
    )
    for csv_file in candidates:
        if excluded and csv_file.resolve() == excluded:
            continue
        try:
            if csv_file.stat().st_size < 512:
                continue
        except OSError:
            continue
        base_name = _session_base_name(csv_file)
        ld_path = csv_file.parent / f"{base_name}.ld"
        ldx_path = csv_file.parent / f"{base_name}.ldx"
        if ld_path.exists() and ldx_path.exists():
            continue
        try:
            out_ld, _ = convert_csv_to_motec_ld(csv_file, output_ld_path=ld_path, target_hz=target_hz)
            created.append(out_ld)
        except Exception as exc:
            print(f"[-] Orphan CSV export skipped for {csv_file.name}: {exc}")
    return created


def convert_all_in_dir(logs_dir: Path, target_hz: Optional[int] = None) -> None:
    logs_dir = Path(logs_dir)
    csv_files = list(logs_dir.glob("*.csv"))
    print(f"[*] Found {len(csv_files)} CSV files in {logs_dir}")
    converted = 0
    for csv_file in csv_files:
        try:
            convert_csv_to_motec_ld(csv_file, target_hz=target_hz)
            converted += 1
        except Exception as exc:
            print(f"[-] Could not convert {csv_file.name}: {exc}")
    print(f"[+] Successfully converted {converted} files to native MoTeC .ld/.ldx format!")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Convert PiDAQ CSV logs to native MoTeC .ld/.ldx")
    parser.add_argument("target", nargs="?", default=None, help="CSV file or directory (default: ./logs)")
    parser.add_argument("--hz", type=int, default=None, help="Force fixed resampling rate in Hz (e.g. 20 or 50)")
    args = parser.parse_args()

    target = Path(args.target) if args.target else (Path(__file__).parent / "logs")
    if target.is_dir():
        convert_all_in_dir(target, target_hz=args.hz)
    else:
        convert_csv_to_motec_ld(target, target_hz=args.hz)
