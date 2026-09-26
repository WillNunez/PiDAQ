# PiDAQ — Mazda MX-5 ND-2 Track Telemetry & MoTeC i2 Pro DAQ

Raspberry Pi–based motorsport data acquisition system for a **Mazda MX-5 ND-2**, featuring real-time vehicle telemetry logging, GPS lap timing, live cockpit dashboard, GoPro shutter sync, and native **MoTeC i2 Pro** (`.ld` / `.ldx`) export.

See [RACEDAY_README.md](RACEDAY_README.md) for the full trackside setup and operating guide.

## Components

| File / Directory | Purpose |
|---|---|
| `obd_logger.py` | Main Raspberry Pi DAQ logger (OBD-II + GP-20UP GPS + S/F lap timing + crash-resilient MoTeC CSV + UDP broadcast) |
| `telemetry_server.py` | Embedded 50 Hz SSE cockpit web dashboard (`/`), all-channel inspector (`/channels`), and MoTeC download portal (`/motec`) |
| `convert_csv_to_ld.py` & `ldparser.py` | Native MoTeC i2 Pro `.ld` binary and `.ldx` lap-beacon exporter |
| `sync_telemetry.py` & `Sync_Telemetry.bat` | One-click Ethernet/HTTP/SCP offload from Pi to laptop & auto-launch in MoTeC i2 Pro |
| `gopro_controller.py` | GoPro Hero 5 HTTP shutter sync (copy `gopro_config.example.json` to `gopro_config.json`) |
| `check_can_cable.py` & `test_clone.py` | USB-to-CAN / ELM327 adapter diagnostics |
| `android_app/` | Companion Android Auto telemetry receiver skeleton (`ND2TrackDash`) |

## Setup

1. Copy `gopro_config.example.json` to `gopro_config.json` and fill in your local camera credentials (ignored by Git).
2. Run `obd_logger.py` on the Raspberry Pi (or via `nd2_logger.service`).
3. Pull logs and launch MoTeC i2 Pro from Windows with `Sync_Telemetry.bat`.
