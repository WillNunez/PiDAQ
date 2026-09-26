#!/usr/bin/env python3
r"""
MoTeC i2 Pro Ethernet DAQ Sync Tool
====================================
Smart high-speed sync from Raspberry Pi to Laptop over Ethernet.
Features:
- Incremental Delta Sync: Only downloads new or updated files (instant 0.5s sync).
- Windows File Lock Immune: Gracefully handles files currently open inside MoTeC i2 Pro.
- Automatic MoTeC Conversion: Automatically converts raw CSV telemetry into native binary .ld & .ldx files.
- Auto-clean: Ensures MoTeC's working directory contains only clean, native .ld and .ldx files.
- 1-Click Launch: Automatically launches MoTeC i2 Pro with the newest session loaded.
"""

import os
import sys
import time
import shutil
import urllib.request
import urllib.error
import json
import subprocess
from pathlib import Path

CURRENT_DIR = Path(__file__).parent.resolve()
sys.path.append(str(CURRENT_DIR))

try:
    from convert_csv_to_ld import convert_all_in_dir
except ImportError:
    convert_all_in_dir = None

PI_HOSTS = ["printrpi.local", "169.254.142.134"]
PI_USER = "will_nunez"
REMOTE_LOGS_DIR = "/home/will_nunez/Data_logger/logs"

LOCAL_PROJECT_DIR = CURRENT_DIR
LOCAL_LOGS_DIR = LOCAL_PROJECT_DIR / "logs"

MOTEC_DOCS_DIR = Path.home() / "Documents" / "MoTeC" / "Logged Data"

MOTEC_EXE_PATHS = [
    Path(r"C:\Program Files\MoTeC\i2\1.1\i2.exe"),
    Path(r"C:\Program Files\MoTeC\i2 Standard\1.1\i2.exe"),
    Path(r"C:\Program Files (x86)\MoTeC\i2\1.1\i2.exe"),
]


def find_motec_exe():
    for p in MOTEC_EXE_PATHS:
        if p.exists():
            return p
    return None


def fetch_sessions_http(host: str, port: int = 8080):
    url = f"http://{host}:{port}/api/motec/sessions"
    req = urllib.request.Request(url, headers={"User-Agent": "MoTeC-Sync/2.0"})
    with urllib.request.urlopen(req, timeout=2.5) as resp:
        return json.loads(resp.read().decode("utf-8"))


def download_file_http(host: str, port: int, filename: str, dest_path: Path):
    url = f"http://{host}:{port}/api/motec/download/{filename}"
    req = urllib.request.Request(url, headers={"User-Agent": "MoTeC-Sync/2.0"})
    tmp_path = dest_path.with_suffix(dest_path.suffix + ".tmp")
    with urllib.request.urlopen(req, timeout=15.0) as resp, open(tmp_path, "wb") as f:
        shutil.copyfileobj(resp, f)
    # Safely replace destination
    try:
        if dest_path.exists():
            dest_path.unlink()
        tmp_path.rename(dest_path)
    except PermissionError:
        # File is currently open in MoTeC or another process
        if tmp_path.exists():
            tmp_path.unlink()
        raise


def sync_via_scp_incremental(host: str, dest_dir: Path):
    """Fallback incremental sync over SCP if HTTP is unreachable."""
    # List remote files and sizes
    list_cmd = ["ssh", "-o", "ConnectTimeout=3", f"{PI_USER}@{host}", f"ls -1s --block-size=1 {REMOTE_LOGS_DIR}"]
    res = subprocess.run(list_cmd, capture_output=True, text=True)
    if res.returncode != 0:
        return False

    for line in res.stdout.splitlines():
        parts = line.strip().split()
        if len(parts) >= 2 and parts[0].isdigit():
            size = int(parts[0])
            fname = parts[1]
            local_file = dest_dir / fname
            if not local_file.exists() or local_file.stat().st_size != size:
                try:
                    subprocess.run(
                        ["scp", "-o", "ConnectTimeout=3", f"{PI_USER}@{host}:{REMOTE_LOGS_DIR}/{fname}", str(local_file)],
                        capture_output=True, check=True
                    )
                except Exception:
                    pass
    return True


def clean_stale_csv_from_motec_dir():
    """Removes raw CSV files from MoTeC's Logged Data folder so MoTeC indexer doesn't display blank rows."""
    if not MOTEC_DOCS_DIR.exists():
        return
    for pattern in ["*_motec.csv", "*_telemetry.csv"]:
        for f in MOTEC_DOCS_DIR.glob(pattern):
            try:
                f.unlink()
            except Exception:
                pass


def main():
    print("=" * 70)
    print("      WILL NUNEZ RACING -- MOTEC i2 PRO ETHERNET OFFLOADER")
    print("=" * 70)
    print(f"[*] Local Storage:  {LOCAL_LOGS_DIR}")
    print(f"[*] MoTeC Storage:  {MOTEC_DOCS_DIR}")
    print("-" * 70)

    LOCAL_LOGS_DIR.mkdir(parents=True, exist_ok=True)
    MOTEC_DOCS_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Probe for Pi connection
    active_host = None
    sessions = []
    for h in PI_HOSTS:
        try:
            print(f"[*] Probing DAQ connection to {h}...", end="", flush=True)
            sessions = fetch_sessions_http(h, 8080)
            print(f" CONNECTED! ({len(sessions)} session files found)")
            active_host = h
            break
        except Exception:
            print(" no response.")

    downloaded = 0
    skipped = 0

    if active_host and sessions:
        # High-Speed HTTP Delta Sync
        print(f"\n[*] Syncing sessions from DAQ Hub ({active_host})...")
        for s in sessions:
            fname = s["filename"]
            target = LOCAL_LOGS_DIR / fname
            remote_size = s.get("size", 0)

            # Check if file is already up to date
            if target.exists() and target.stat().st_size == remote_size:
                skipped += 1
                continue

            try:
                print(f"    --> Syncing {fname} ({s.get('size_str', '')})...", end="", flush=True)
                download_file_http(active_host, 8080, fname, target)
                print(" DONE")
                downloaded += 1
            except PermissionError:
                print(" (in use by MoTeC - skipped)")
            except Exception as e:
                print(f" (error: {e})")

        print(f"[+] Download complete: {downloaded} new/updated file(s), {skipped} already up-to-date.")

    else:
        # Fallback to SCP if HTTP server was unreachable
        print("\n[*] Probing fallback SSH/SCP link over Ethernet...")
        scp_ok = False
        for h in PI_HOSTS:
            if sync_via_scp_incremental(h, LOCAL_LOGS_DIR):
                print(f"[+] Synced files from {h} via SSH/SCP!")
                scp_ok = True
                break

        if not scp_ok:
            print("\n[-] Could not reach Raspberry Pi over Ethernet.")
            print("Troubleshooting:")
            print("  1. Ensure the Ethernet cable is securely connected between laptop and Pi.")
            print("  2. Ensure the vehicle ignition or Pi power is ON.")
            print("  3. Wait ~5-10 seconds for the Ethernet link to negotiate.")
            input("\nPress Enter to exit...")
            sys.exit(1)

    # 2. Auto-convert all CSV sessions to native MoTeC .ld & .ldx files
    if convert_all_in_dir:
        print("\n[*] Verifying native MoTeC .ld and .ldx files with full metadata...")
        convert_all_in_dir(LOCAL_LOGS_DIR)

    # 3. Clean up any raw CSV files from MoTeC Logged Data folder
    clean_stale_csv_from_motec_dir()

    # 4. Copy ONLY valid .ld and .ldx files into MoTeC working folder
    ld_files = list(LOCAL_LOGS_DIR.glob("*.ld")) + list(LOCAL_LOGS_DIR.glob("*.ldx"))
    synced_to_motec = 0
    for f in ld_files:
        dest = MOTEC_DOCS_DIR / f.name
        if not dest.exists() or dest.stat().st_mtime < f.stat().st_mtime:
            try:
                shutil.copy2(f, dest)
                synced_to_motec += 1
            except PermissionError:
                # File is currently open in MoTeC
                pass

    print(f"[+] Synced {synced_to_motec} updated MoTeC file(s) to: {MOTEC_DOCS_DIR}")

    # 5. Find the newest native MoTeC .ld file
    latest_ld_files = sorted(
        [f for f in MOTEC_DOCS_DIR.glob("*.ld") if "session" in f.name.lower()],
        key=lambda p: p.stat().st_mtime,
        reverse=True
    )

    if latest_ld_files:
        latest = latest_ld_files[0]
        print(f"\n[+] Latest Track Session: {latest.name} ({latest.stat().st_size / 1024:.1f} KB)")
        motec_exe = find_motec_exe()
        if motec_exe:
            print(f"[*] Opening in MoTeC i2 Pro: {latest.name}...")
            try:
                subprocess.Popen([str(motec_exe), str(latest)])
                print("[+] MoTeC i2 Pro active!")
            except Exception as e:
                print(f"[!] Could not launch MoTeC automatically: {e}")
        else:
            print("[!] MoTeC i2 Pro executable not found in default paths.")
            print(f"    You can open this file manually: {latest}")
    else:
        print("[!] No .ld session files found.")

    print("\n" + "=" * 70)
    print("                     SYNC COMPLETE!")
    print("=" * 70)


if __name__ == "__main__":
    main()
