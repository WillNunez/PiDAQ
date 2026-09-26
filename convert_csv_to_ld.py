#!/usr/bin/env python3
"""
Convert MoTeC CSV Telemetry to Native MoTeC .ld Binary & .ldx Index Files
========================================================================
Enables MoTeC i2 Pro to natively open session logs with full metadata:
Venue, Vehicle ID, Driver, Session, Date/Time, and Lap Beacon Markers.
"""

import sys
import struct
import datetime
from pathlib import Path
from typing import Optional, List, Dict, Tuple
import numpy as np

# Import local ldparser
try:
    from ldparser import ldData, ldHead, ldChan, ldEvent
except ImportError:
    sys.path.append(str(Path(__file__).parent))
    from ldparser import ldData, ldHead, ldChan, ldEvent


def parse_motec_csv(csv_path: Path) -> Tuple[Dict[str, str], List[str], List[Dict[str, float]], List[float]]:
    """
    Parses a MoTeC CSV file into:
    - metadata dictionary (Venue, Vehicle, Driver, Date, Time, etc.)
    - channel names list
    - list of row dictionaries mapping channel name -> float value
    - beacon times list (timestamps where Beacon == 1 or Lap changes)
    """
    with open(csv_path, "r", encoding="utf-8", errors="ignore") as f:
        lines = [l.strip() for l in f if l.strip()]

    metadata = {}
    channel_names = []
    header_idx = -1

    for i, line in enumerate(lines):
        if line.startswith('"Time"') or line.startswith('Time,'):
            header_idx = i
            break
        # Header metadata lines: "Venue","Streets of Willow"
        parts = [p.strip().strip('"') for p in line.split(",")]
        if len(parts) >= 2:
            metadata[parts[0]] = parts[1]

    if header_idx == -1:
        raise ValueError(f"Could not find channel header row in {csv_path}")

    # Channel header row
    channel_names = [c.strip().strip('"') for c in lines[header_idx].split(",")]

    # Optional units row (starts with "s" or "rpm" or "%")
    data_start_idx = header_idx + 1
    if data_start_idx < len(lines):
        first_char = lines[data_start_idx].strip().strip('"')[0] if lines[data_start_idx].strip().strip('"') else ""
        if first_char.isalpha():
            # This is the units row
            data_start_idx += 1

    records = []
    beacon_times = [0.0]  # Lap 1 start at 0.0s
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

            # Check for beacon trigger or lap increment
            t = row.get("Time", 0.0)
            beacon = row.get("Beacon", 0.0)
            lap = int(row.get("Lap", 1))

            if beacon > 0 or (lap > last_lap and t > 10.0):
                beacon_times.append(t)
                last_lap = lap

        except Exception:
            continue

    return metadata, channel_names, records, beacon_times


def convert_csv_to_motec_ld(csv_path: Path, output_ld_path: Optional[Path] = None) -> Tuple[Path, Path]:
    """
    Converts a MoTeC CSV file to native .ld and .ldx files.
    """
    csv_path = Path(csv_path)
    if output_ld_path is None:
        # Replace _motec.csv or _telemetry.csv with .ld
        base_name = csv_path.stem
        if base_name.endswith("_motec"):
            base_name = base_name[:-6]
        elif base_name.endswith("_telemetry"):
            base_name = base_name[:-10]
        output_ld_path = csv_path.parent / f"{base_name}.ld"
    else:
        output_ld_path = Path(output_ld_path)

    metadata, channel_names, records, beacon_times = parse_motec_csv(csv_path)

    if not records:
        raise ValueError(f"No data rows found in {csv_path}")

    # Determine sample rate
    times = [r["Time"] for r in records if "Time" in r]
    if len(times) > 1 and times[-1] > times[0]:
        duration = times[-1] - times[0]
        freq = max(1, min(100, int(round(len(times) / duration))))
    else:
        freq = 4  # Default 4 Hz for OBD

    # Channel mappings: (CSV Column, MoTeC Long Name, Short Name, Units, dtype)
    CHANNEL_MAP = [
        ("Engine RPM", "Engine RPM", "RPM", "rpm", np.float32),
        ("Ground Speed", "Ground Speed", "Speed", "km/h", np.float32),
        ("Throttle Pos", "Throttle Pos", "Throt", "%", np.float32),
        ("Coolant Temp", "Coolant Temp", "ECT", "C", np.float32),
        ("Engine Load", "Engine Load", "Load", "%", np.float32),
        ("Intake Temp", "Intake Air Temp", "IAT", "C", np.float32),
        ("Battery Volt", "Battery Voltage", "Batt", "V", np.float32),
        ("Timing Adv", "Timing Advance", "Timing", "deg", np.float32),
        ("Fuel Level", "Fuel Level", "Fuel", "%", np.float32),
        ("GPS Speed", "GPS Speed", "GPS_Spd", "km/h", np.float32),
        ("GPS Lat", "GPS Latitude", "GPS_Lat", "deg", np.float32),
        ("GPS Long", "GPS Longitude", "GPS_Lon", "deg", np.float32),
        ("GPS Altitude", "GPS Altitude", "GPS_Alt", "m", np.float32),
        ("GPS Heading", "GPS Heading", "GPS_Head", "deg", np.float32),
        ("Satellites", "Satellites", "Sats", "", np.int16),
        ("Lap", "Lap Number", "Lap", "", np.int16),
        ("Lap Time", "Lap Time", "LapTime", "s", np.float32),
        ("Lap Distance", "Lap Distance", "LapDist", "m", np.float32),
        ("Beacon", "Beacon", "Beacon", "", np.int16),
    ]

    channels_meta = []
    dtype_float = np.float32
    dtype_int = np.int16

    # Extract available channels
    for csv_col, motec_name, short_name, units, dtype in CHANNEL_MAP:
        if csv_col in channel_names:
            arr = np.array([r.get(csv_col, 0.0) for r in records], dtype=dtype)
            channels_meta.append((motec_name, short_name, units, arr, dtype))

    # Add any remaining columns in CSV that weren't in CHANNEL_MAP
    mapped_csv_cols = {c[0] for c in CHANNEL_MAP}
    for col in channel_names:
        if col not in mapped_csv_cols and col != "Time":
            arr = np.array([r.get(col, 0.0) for r in records], dtype=dtype_float)
            sname = col[:8]
            channels_meta.append((col, sname, "", arr, dtype_float))

    if not channels_meta:
        raise ValueError("No valid numeric telemetry channels to export.")

    # Calculate MoTeC pointers
    meta_ptr = struct.calcsize(ldHead.fmt) + struct.calcsize(ldEvent.fmt)
    chanheadsize = struct.calcsize(ldChan.fmt)
    data_ptr = meta_ptr + len(channels_meta) * chanheadsize
    event_ptr = struct.calcsize(ldHead.fmt)

    venue = metadata.get("Venue", "Streets of Willow")
    vehicle = metadata.get("Vehicle", "Mazda MX-5 ND2")
    driver = metadata.get("Driver", "Will Nunez")
    comment = metadata.get("Comment", "ND-2 Track Telemetry")
    event_name = "TrackSession"
    session_num = "1"

    # Parse log date/time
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
        session_dt, comment
    )

    channs, prev, nxt = [], 0, meta_ptr + chanheadsize
    for n, (name, sname, unit, arr, dtype) in enumerate(channels_meta):
        chan = ldChan(
            None, meta_ptr, prev, nxt if n < len(channels_meta) - 1 else 0,
            data_ptr, len(arr), dtype, freq, 0, 1, 1, 0,
            name, sname, unit
        )
        chan._data = arr
        prev = meta_ptr
        meta_ptr = nxt
        nxt += chanheadsize
        data_ptr += chan._data.nbytes
        channs.append(chan)

    ld_obj = ldData(head, channs)
    ld_obj.write(str(output_ld_path))
    print(f"[+] Exported MoTeC .ld binary: {output_ld_path.name}")

    # Generate companion .ldx file (XML markers and metadata)
    ldx_path = output_ld_path.with_suffix(".ldx")
    markers_xml = []
    for b_time in beacon_times:
        markers_xml.append(f'        <Marker Flags="0" Time="{b_time:.6f}" Value="{b_time:.6f}" Version="100"/>')

    if not markers_xml:
        markers_xml.append('        <Marker Flags="0" Time="0.000000" Value="0.000000" Version="100"/>')

    ldx_content = f"""<?xml version="1.0"?>
<LDXFile ExplicitTime="0" Version="1.6">
  <Layers>
    <Layer>
      <MarkerGroup Name="Beacons">
{chr(10).join(markers_xml)}
      </MarkerGroup>
    </Layer>
  </Layers>
  <Details>
    <String Id="Venue" Value="{venue}"/>
    <String Id="Vehicle ID" Value="{vehicle}"/>
    <String Id="Driver" Value="{driver}"/>
    <String Id="Short Comment" Value="{comment}"/>
    <String Id="Event Session" Value="{session_num}"/>
  </Details>
</LDXFile>
"""
    with open(ldx_path, "w", encoding="utf-8") as f:
        f.write(ldx_content)
    print(f"[+] Exported MoTeC .ldx index:  {ldx_path.name}")

    return output_ld_path, ldx_path


def convert_all_in_dir(logs_dir: Path):
    """Converts all CSV files in a directory to .ld / .ldx."""
    logs_dir = Path(logs_dir)
    csv_files = list(logs_dir.glob("*.csv"))
    print(f"[*] Found {len(csv_files)} CSV files in {logs_dir}")
    converted = 0
    for csv_file in csv_files:
        try:
            convert_csv_to_motec_ld(csv_file)
            converted += 1
        except Exception as e:
            print(f"[-] Could not convert {csv_file.name}: {e}")
    print(f"[+] Successfully converted {converted} files to native MoTeC .ld/.ldx format!")


if __name__ == "__main__":
    if len(sys.argv) > 1:
        target = Path(sys.argv[1])
        if target.is_dir():
            convert_all_in_dir(target)
        else:
            convert_csv_to_motec_ld(target)
    else:
        # Default: convert all in local logs dir
        local_dir = Path(__file__).parent / "logs"
        if local_dir.exists():
            convert_all_in_dir(local_dir)
