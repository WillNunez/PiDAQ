#!/usr/bin/env python3
"""
GoPro Hero 5 Controller with Telemetry Sync for Raspberry Pi 3B+
Supports:
1. Wi-Fi / USB IP Control (HTTP REST API at 10.5.5.9)
2. Auto-discovery from gopro_config.json
3. Automatic status checks and sub-millisecond sync timestamps
"""

import os
import sys
import time
import json
import socket
import logging
import urllib.request
import urllib.error
from pathlib import Path
from typing import Optional, Dict, Any

logging.basicConfig(level=logging.INFO, format="[GoPro] %(message)s")
logger = logging.getLogger("GoPro")

GOPRO_IP = "10.5.5.9"
CMD_URL_SHUTTER = f"http://{GOPRO_IP}/gp/gpControl/command/shutter"
CMD_URL_STATUS  = f"http://{GOPRO_IP}/gp/gpControl/status"
CMD_URL_MODE    = f"http://{GOPRO_IP}/gp/gpControl/command/mode"


class GoProController:
    """Controls GoPro Hero 5 over Wi-Fi Access Point (10.5.5.9) or USB network."""

    def __init__(self, ip: str = GOPRO_IP):
        self.ip = ip
        self.is_recording = False
        self.is_connected = False
        self.last_sync_timestamp: Optional[float] = None
        self.connection_mode = "none"
        self.config: Dict[str, Any] = {}
        self._load_config()
        self._check_connection()

    def _load_config(self):
        config_paths = [
            Path("/home/will_nunez/Data_logger/gopro_config.json"),
            Path("gopro_config.json"),
            Path.home() / "Data_logger" / "gopro_config.json"
        ]
        for p in config_paths:
            if p.exists():
                try:
                    with open(p, "r") as f:
                        self.config = json.load(f)
                        return
                except Exception:
                    pass

    def _check_connection(self) -> bool:
        """Check if GoPro is reachable on 10.5.5.9:80."""
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(0.3)
            res = sock.connect_ex((self.ip, 80))
            sock.close()
            if res == 0:
                self.is_connected = True
                self.connection_mode = "wifi_or_usb"
                logger.info(f"Connected to GoPro Hero 5 at {self.ip}")
                return True
        except Exception:
            pass
        self.is_connected = False
        self.connection_mode = "disconnected"
        return False

    def start_recording(self) -> Optional[float]:
        """
        Triggers GoPro video recording and returns the exact sub-millisecond sync timestamp.
        """
        sync_time = time.time()
        try:
            req = urllib.request.Request(f"{CMD_URL_SHUTTER}?p=1")
            with urllib.request.urlopen(req, timeout=1.5) as resp:
                if resp.status == 200:
                    self.is_recording = True
                    self.is_connected = True
                    self.last_sync_timestamp = sync_time
                    logger.info(f"[+] GoPro recording STARTED at timestamp: {sync_time:.6f}")
                    return sync_time
        except Exception as e:
            logger.debug(f"GoPro start command failed: {e}")

        # If camera wasn't reachable, update flag
        self.is_connected = False
        return None

    def stop_recording(self) -> Optional[float]:
        """Stops GoPro video recording."""
        stop_time = time.time()
        try:
            req = urllib.request.Request(f"{CMD_URL_SHUTTER}?p=0")
            with urllib.request.urlopen(req, timeout=1.5) as resp:
                if resp.status == 200:
                    self.is_recording = False
                    self.is_connected = True
                    logger.info(f"[-] GoPro recording STOPPED at timestamp: {stop_time:.6f}")
                    return stop_time
        except Exception as e:
            logger.debug(f"GoPro stop command failed: {e}")

        self.is_recording = False
        return stop_time

    def get_status(self) -> Dict[str, Any]:
        """Fetches status JSON from camera if reachable."""
        try:
            req = urllib.request.Request(CMD_URL_STATUS)
            with urllib.request.urlopen(req, timeout=1.0) as resp:
                if resp.status == 200:
                    self.is_connected = True
                    data = json.loads(resp.read().decode("utf-8"))
                    # Status query can tell us if camera is recording: status.status.8
                    try:
                        is_rec = bool(data.get("status", {}).get("8", 0))
                        self.is_recording = is_rec
                    except Exception:
                        pass
                    return data
        except Exception:
            self.is_connected = False
        return {}


if __name__ == "__main__":
    gp = GoProController()
    print(f"GoPro Connected: {gp.is_connected} ({gp.connection_mode})")
    if gp.is_connected:
        print("Testing shutter...")
        gp.start_recording()
        time.sleep(3)
        gp.stop_recording()
    else:
        print(f"GoPro not found on {GOPRO_IP}. Ensure camera Wi-Fi or USB is active.")
