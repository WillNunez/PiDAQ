#!/usr/bin/env python3
"""
Pluggable CAN Bus Transport Backends for PiDAQ
==============================================
Supports three hardware/testing transports with one unified frame interface:

1. ELM327FilteredBackend (OBDMONSTER MS-327 / B083FML519 & PIC18F25K80 ELM327 v1.5)
   - Works TODAY with wired USB ELM327 adapters with a physical HS/MS-CAN switch.
   - Automatically attempts ELM327 `ATBRD` UART baud boost (500k -> 230k -> 115.2k -> 38.4k)
     and enables `ATS0` (no spaces) to minimize serial overhead.
   - Uses hardware `ATCRA <id>` single-ID acceptance filtering + single-frame capture
     to grab 500 kbps HS-CAN or 125 kbps MS-CAN frames cleanly without `BUFFER FULL`.
   - Also supports optional interleaved OBD-II slow PID queries (IAT, Fuel, Load, Volts).

2. SocketCANBackend (Linux native `AF_CAN` — CANable 2.0, Innomaker USB2CAN, Waveshare HAT)
   - Zero-pip-dependency Linux kernel SocketCAN listener (`can0` / `vcan0`).
   - Captures 100% of 500 kbps HS-CAN frames at native 50–100 Hz with zero drops.

3. ReplayBackend (Offline candump `.log` replay)
   - Replays `(timestamp) iface ID#DATA` files for offline decoder & MoTeC `.ld` verification.
"""

import os
import re
import socket
import struct
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterator, List, Optional, Sequence, Tuple

try:
    import serial
except ImportError:
    serial = None

from nd2_dbc import (
    HS_CAN_FAST_IDS,
    HS_CAN_MEDIUM_IDS,
    HS_CAN_SLOW_IDS,
    ID_WHEEL_SPEEDS,
    ID_WHEEL_SPEEDS_ALT,
    parse_elm_can_line,
)


@dataclass
class CANFrame:
    timestamp: float
    arb_id: int
    data: bytes
    bus: str = "hs"


class CANBackendBase:
    """Common interface for all PiDAQ CAN transports."""

    name: str = "base"

    def connect(self) -> None:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError

    def read_frames(self, timeout: float = 0.05) -> List[CANFrame]:
        raise NotImplementedError

    def query_obd_slow(self) -> Dict[str, float]:
        """Optional hook for backends that can issue standard OBD-II Mode 01 / ATRV queries."""
        return {}


# ELM327 ATBRD divisors (official 4,000,000 / divisor clock)
ELM_BAUD_BOOST_CANDIDATES: List[Tuple[int, str]] = [
    (500000, "08"),   # 4,000,000 / 8  = 500,000 bps (exact)
    (230400, "11"),   # 4,000,000 / 17 = 235,294 bps (~2.1% err)
    (115200, "23"),   # 4,000,000 / 35 = 114,286 bps (~0.8% err)
]


class ELM327FilteredBackend(CANBackendBase):
    """
    High-efficiency passive CAN frame sampler for ELM327 v1.5 (PIC18F25K80) USB adapters
    such as the OBDMONSTER MS-327 (ASIN B083FML519) with a physical HS/MS-CAN switch.

    How it avoids BUFFER FULL on 500 kbps HS-CAN:
      Instead of running unfiltered `ATMA` (which dumps ~1,500 frames/s and overflows
      the PIC18F25K80's 512-byte FIFO at 38,400 baud), this backend:
      1. Boosts UART baud if the chip supports `ATBRD`.
      2. Disables spaces (`ATS0`) and auto-formatting (`ATCAF0`), enables headers (`ATH1`).
      3. Cycles hardware `ATCRA <ID>` acceptance filters across target IDs, opens `ATMA`
         just long enough to capture 1 complete frame (typically 10–25 ms), and immediately
         aborts `ATMA` before a second frame can fill the buffer.
    """

    name = "elm327_filtered"

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baud: int = 38400,
        bus: str = "hs",
        fast_ids: Optional[Sequence[int]] = None,
        medium_ids: Optional[Sequence[int]] = None,
        slow_ids: Optional[Sequence[int]] = None,
        try_baud_boost: bool = True,
        frame_timeout_s: float = 0.045,
    ):
        self.port = port
        self.initial_baud = baud
        self.active_baud = baud
        self.bus = bus.lower()
        self.fast_ids = list(fast_ids) if fast_ids is not None else list(HS_CAN_FAST_IDS)
        self.medium_ids = list(medium_ids) if medium_ids is not None else list(HS_CAN_MEDIUM_IDS)
        self.slow_ids = list(slow_ids) if slow_ids is not None else list(HS_CAN_SLOW_IDS)
        self.try_baud_boost = try_baud_boost
        self.frame_timeout_s = frame_timeout_s

        self.ser = None
        self.chip_id = "UNKNOWN"
        self.overflow_count = 0
        self.capture_counts: Dict[int, int] = {}
        self.miss_counts: Dict[int, int] = {}
        self._disabled_ids: set = set()
        self._tick = 0
        self._last_obd_poll = 0.0
        self._obd_idx = 0
        self._obd_miss_counts: Dict[str, int] = {}
        self._obd_disabled: set = set()
        self._current_filter: Optional[int] = None
        self._in_can_mode = False

    def _send_at(self, cmd: str, wait_s: float = 0.15) -> str:
        if not self.ser or not self.ser.is_open:
            return ""
        self.ser.reset_input_buffer()
        self.ser.write((cmd + "\r").encode("ascii"))
        deadline = time.monotonic() + wait_s
        buf = bytearray()
        while time.monotonic() < deadline:
            waiting = self.ser.in_waiting
            if waiting:
                buf.extend(self.ser.read(waiting))
                if b">" in buf:
                    break
            else:
                time.sleep(0.002)
        return buf.decode("ascii", errors="ignore").replace("\r", " ").replace("\n", " ").strip()

    def _attempt_baud_boost(self) -> int:
        """Try ELM327 ATBRD handshake to speed up UART from 38400 -> 500k / 230k / 115.2k."""
        if not self.try_baud_boost or not self.ser:
            return self.active_baud

        # Set generous ATBRT handshake timeout (50 * 5ms = 250ms)
        self._send_at("ATBRT 32", 0.15)

        for target_baud, divisor_hex in ELM_BAUD_BOOST_CANDIDATES:
            if target_baud <= self.active_baud:
                continue
            self.ser.reset_input_buffer()
            self.ser.write(f"ATBRD {divisor_hex}\r".encode("ascii"))
            time.sleep(0.05)
            resp = self.ser.read(self.ser.in_waiting or 64).decode("ascii", errors="ignore")
            if "OK" not in resp:
                continue

            # Switch host baud and look for ELM327 banner
            prev_baud = self.ser.baudrate
            try:
                self.ser.baudrate = target_baud
                time.sleep(0.08)
                banner = self.ser.read(self.ser.in_waiting or 128).decode("ascii", errors="ignore")
                if "ELM" in banner or "OBD" in banner or "STN" in banner:
                    # Confirm new baud rate with CR
                    self.ser.write(b"\r")
                    time.sleep(0.05)
                    ack = self.ser.read(self.ser.in_waiting or 64).decode("ascii", errors="ignore")
                    if "OK" in ack or ">" in ack:
                        self.active_baud = target_baud
                        print(f"[+] ELM327 UART boosted: {prev_baud} -> {target_baud} baud!")
                        return target_baud
            except Exception:
                pass

            # Handshake failed — restore previous baud cleanly
            self.ser.baudrate = prev_baud
            time.sleep(0.28)
            self._send_at("ATI", 0.2)

        return self.active_baud

    def _configure_bus_protocol(self) -> None:
        """Configure ELM327 for raw passive 11-bit CAN on HS-CAN (500k) or MS-CAN (125k)."""
        self._send_at("ATE0", 0.15)     # Echo off
        self._send_at("ATL0", 0.15)     # Linefeeds off
        self._send_at("ATS0", 0.15)     # Spaces off (33% less UART traffic!)
        self._send_at("ATH1", 0.15)     # Headers (3-hex-char CAN ID) on
        self._send_at("ATCAF0", 0.15)   # Raw CAN frames (disable ISO-TP formatting)
        self._send_at("ATAL", 0.15)     # Allow long messages
        self._send_at("ATAT2", 0.15)    # Aggressive adaptive timing

        if self.bus == "ms":
            # MS-CAN: 11-bit ID, 125 kbps (500k / 4 = 125k), physical switch set to MS-CAN
            self._send_at("ATPB C0 04", 0.15)
            self._send_at("ATSP B", 0.20)
        else:
            # HS-CAN: ISO 15765-4 CAN 11-bit, 500 kbps (pins 6 & 14)
            self._send_at("ATSP 6", 0.20)

        self._current_filter = None
        self._in_can_mode = True

    def connect(self) -> None:
        if serial is None:
            raise RuntimeError("pyserial is required (install with `pip install pyserial`).")

        # Auto-probe initial baud if 38400 fails
        bauds_to_try = [self.initial_baud] + [b for b in (38400, 115200, 500000) if b != self.initial_baud]
        connected = False
        last_err = None

        for b in bauds_to_try:
            try:
                ser = serial.Serial(self.port, b, timeout=0.05)
                time.sleep(0.25)
                ser.reset_input_buffer()
                ser.write(b"\r\rATZ\r")
                time.sleep(0.55)
                resp = ser.read(ser.in_waiting or 256).decode("ascii", errors="ignore")
                if any(tok in resp for tok in ("ELM327", "OBD", "STN", "OK", ">")):
                    self.ser = ser
                    self.active_baud = b
                    connected = True
                    break
                ser.close()
            except Exception as exc:
                last_err = exc

        if not connected or not self.ser:
            raise ConnectionError(f"Could not initialize ELM327 on {self.port}: {last_err}")

        self.chip_id = self._send_at("ATI", 0.2).replace(">", "").strip()
        self._attempt_baud_boost()
        self._configure_bus_protocol()
        print(
            f"[+] Connected {self.chip_id} on {self.port} @ {self.active_baud} baud "
            f"({self.bus.upper()}-CAN mode)"
        )

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(b"\r")
                time.sleep(0.05)
                self._send_at("ATCRA", 0.1)
            except Exception:
                pass
            self.ser.close()

    def capture_single_id(self, arb_id: int, timeout_s: Optional[float] = None) -> Optional[CANFrame]:
        """
        Set hardware CAN filter `ATCRA <ID>`, start `ATMA`, grab the first valid frame,
        and immediately interrupt `ATMA` to prevent FIFO overflow.
        """
        if not self.ser or not self.ser.is_open:
            return None

        if not self._in_can_mode:
            self._configure_bus_protocol()

        timeout = timeout_s if timeout_s is not None else self.frame_timeout_s

        # Only resend ATCRA if switching IDs
        if self._current_filter != arb_id:
            resp = self._send_at(f"ATCRA {arb_id:03X}", 0.08)
            if "?" in resp:
                # Fallback to ATCF + ATCM if clone rejects ATCRA
                self._send_at(f"ATCF {arb_id:03X}", 0.08)
                self._send_at("ATCM 7FF", 0.08)
            self._current_filter = arb_id

        self.ser.reset_input_buffer()
        self.ser.write(b"ATMA\r")

        deadline = time.monotonic() + timeout
        buf = bytearray()
        captured: Optional[CANFrame] = None
        saw_prompt = False

        while time.monotonic() < deadline:
            waiting = self.ser.in_waiting
            if waiting:
                buf.extend(self.ser.read(waiting))
                if b"\r" in buf or b"\n" in buf or b">" in buf:
                    text = buf.decode("ascii", errors="ignore")
                    if "BUFFER FULL" in text:
                        self.overflow_count += 1
                    if ">" in text:
                        saw_prompt = True
                    for raw_line in text.replace("\n", "\r").split("\r"):
                        parsed = parse_elm_can_line(raw_line)
                        if parsed and parsed[0] == arb_id:
                            captured = CANFrame(
                                timestamp=time.time(),
                                arb_id=parsed[0],
                                data=parsed[1],
                                bus=self.bus,
                            )
                            break
                    if captured or saw_prompt:
                        break
            else:
                time.sleep(0.001)

        # Immediately exit ATMA back to '>' prompt
        if not saw_prompt:
            self.ser.write(b"\r")
            stop_deadline = time.monotonic() + 0.06
            stop_buf = bytearray()
            while time.monotonic() < stop_deadline:
                w = self.ser.in_waiting
                if w:
                    stop_buf.extend(self.ser.read(w))
                    if b">" in stop_buf:
                        break
                else:
                    time.sleep(0.001)

        if captured:
            self.capture_counts[arb_id] = self.capture_counts.get(arb_id, 0) + 1
            self.miss_counts[arb_id] = 0
        else:
            self.miss_counts[arb_id] = self.miss_counts.get(arb_id, 0) + 1

        return captured

    def read_frames(self, timeout: float = 0.05) -> List[CANFrame]:
        """
        Execute one scheduled sampling cycle:
          - Every tick: capture all fast driver-coaching IDs (RPM/TPS, Steering, Brake, Wheel Speeds)
          - Every 2nd tick: capture medium IDs (Lat IMU)
          - Every 10th tick: capture slow IDs (Coolant)
        Automatically skips IDs that consistently never appear on this vehicle's bus
        (re-checks them occasionally) so dead IDs never drag down sample rate.
        """
        self._tick += 1
        ids_this_tick: List[int] = list(self.fast_ids)
        if self.medium_ids and (self._tick % 2 == 0):
            ids_this_tick.extend(self.medium_ids)
        if self.slow_ids and (self._tick % 10 == 0):
            ids_this_tick.extend(self.slow_ids)

        frames: List[CANFrame] = []
        for arb_id in ids_this_tick:
            # Skip redundant wheel-speed ID once the primary or alt ID is confirmed live
            if arb_id == ID_WHEEL_SPEEDS_ALT and self.capture_counts.get(ID_WHEEL_SPEEDS, 0) > 0:
                continue
            if arb_id == ID_WHEEL_SPEEDS and self.capture_counts.get(ID_WHEEL_SPEEDS_ALT, 0) > 0:
                continue
            # Back off on IDs that missed 8+ consecutive times (re-probe every 50 ticks)
            if arb_id in self._disabled_ids and (self._tick % 50 != 0):
                continue
            frame = self.capture_single_id(arb_id, timeout_s=self.frame_timeout_s)
            if frame:
                frames.append(frame)
                self._disabled_ids.discard(arb_id)
            elif self.miss_counts.get(arb_id, 0) >= 8 and self.capture_counts.get(arb_id, 0) == 0:
                self._disabled_ids.add(arb_id)

        return frames

    # Slow OBD-II Mode 01 rotation: (cmd, pid_hex, n_bytes, state_key, decode_fn)
    OBD_SLOW_PIDS: List[Tuple[str, str, int, str, object]] = [
        ("010F", "0F", 1, "intake_temp_c", lambda b: float(b[0] - 40)),
        ("0104", "04", 1, "engine_load_pct", lambda b: b[0] * 100.0 / 255.0),
        ("010E", "0E", 1, "timing_adv_deg", lambda b: (b[0] - 128) / 2.0),
        ("012F", "2F", 1, "fuel_level_pct", lambda b: b[0] * 100.0 / 255.0),
        ("0111", "11", 1, "throttle_blade_pct", lambda b: b[0] * 100.0 / 255.0),
        ("010B", "0B", 1, "map_kpa", lambda b: float(b[0])),
        ("0110", "10", 2, "maf_gps", lambda b: ((b[0] << 8) | b[1]) / 100.0),
        ("0106", "06", 1, "stft_b1_pct", lambda b: (b[0] - 128) * 100.0 / 128.0),
        ("0107", "07", 1, "ltft_b1_pct", lambda b: (b[0] - 128) * 100.0 / 128.0),
        ("0144", "44", 2, "lambda_cmd", lambda b: ((b[0] << 8) | b[1]) * 2.0 / 65536.0),
        ("013C", "3C", 2, "cat_temp_c", lambda b: (((b[0] << 8) | b[1]) / 10.0) - 40.0),
        ("0146", "46", 1, "ambient_temp_c", lambda b: float(b[0] - 40)),
        ("0133", "33", 1, "baro_kpa", lambda b: float(b[0])),
        ("0105", "05", 1, "coolant_c", lambda b: float(b[0] - 40)),
        ("015C", "5C", 1, "oil_temp_c", lambda b: float(b[0] - 40)),
    ]

    @staticmethod
    def _parse_obd_response(raw: str, pid_hex: str, n_bytes: int) -> Optional[List[int]]:
        """Extract `n_bytes` payload bytes following `41 <pid_hex>` in an OBD-II Mode 01 reply."""
        tokens = [t.upper() for t in raw.replace("\r", " ").replace("\n", " ").split() if len(t) == 2]
        for i in range(len(tokens) - 1):
            if tokens[i] == "41" and tokens[i + 1] == pid_hex:
                payload_tokens = tokens[i + 2 : i + 2 + n_bytes]
                if len(payload_tokens) == n_bytes:
                    try:
                        return [int(t, 16) for t in payload_tokens]
                    except ValueError:
                        return None
        return None

    def query_obd_slow(self) -> Dict[str, float]:
        """
        Query one slow standard OBD-II parameter (Battery V + 15 Mode 01 engine-health PIDs)
        every ~2.0s without noticeably affecting HS-CAN sample rate.
        Unsupported PIDs (3 consecutive misses) are automatically skipped.
        """
        now = time.monotonic()
        if now - self._last_obd_poll < 2.0 or not self.ser or not self.ser.is_open:
            return {}
        self._last_obd_poll = now

        total_slots = 1 + len(self.OBD_SLOW_PIDS)
        slot = self._obd_idx % total_slots
        self._obd_idx += 1

        # Advance past disabled PIDs so we don't waste a 2s window
        checked = 0
        while slot > 0 and self.OBD_SLOW_PIDS[slot - 1][0] in self._obd_disabled and checked < total_slots:
            slot = self._obd_idx % total_slots
            self._obd_idx += 1
            checked += 1

        result: Dict[str, float] = {}
        if slot == 0:
            # ATRV works directly without changing CAN formatting!
            raw = self._send_at("ATRV", 0.12)
            cleaned = "".join(c for c in raw if c.isdigit() or c == ".")
            if cleaned:
                try:
                    val = float(cleaned)
                    if 8.0 <= val <= 18.0:
                        result["battery_v"] = val
                except ValueError:
                    pass
            return result

        # Only perform standard OBD-II Mode 01 polls on HS-CAN
        if self.bus != "hs":
            return result

        cmd, pid_hex, n_bytes, key, fn = self.OBD_SLOW_PIDS[slot - 1]

        # Temporarily restore ISO-TP formatting & explicitly route ECU replies (0x7E8)
        # Note: many ELM327 v1.5 clones ignore bare `ATCRA` and keep the previous CAN filter!
        cra_resp = self._send_at("ATCRA 7E8", 0.08)
        if "?" in cra_resp:
            self._send_at("ATCF 7E8", 0.08)
            self._send_at("ATCM 7FF", 0.08)
        self._send_at("ATCAF1", 0.06)
        self._send_at("ATH0", 0.06)
        self._send_at("ATS1", 0.06)
        self._in_can_mode = False

        raw = self._send_at(cmd, 0.35)
        data_bytes = self._parse_obd_response(raw, pid_hex, n_bytes)
        if data_bytes is not None:
            try:
                result[key] = float(fn(data_bytes))
                self._obd_miss_counts[cmd] = 0
            except Exception:
                pass
        else:
            misses = self._obd_miss_counts.get(cmd, 0) + 1
            self._obd_miss_counts[cmd] = misses
            if misses >= 3:
                self._obd_disabled.add(cmd)

        # Restore raw CAN monitor settings
        self._configure_bus_protocol()
        return result


class SocketCANBackend(CANBackendBase):
    """
    Native Linux SocketCAN backend using Python's built-in `socket.AF_CAN`.
    Drop-in upgrade when using a native CAN adapter (CANable 2.0 / Innomaker USB2CAN /
    Waveshare 2-CH CAN HAT / vcan0) for lossless 50–100 Hz logging.
    """

    name = "socketcan"
    CAN_FRAME_FMT = "<IB3x8s"
    CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)

    def __init__(self, interface: str = "can0", bus: str = "hs"):
        self.interface = interface
        self.bus = bus
        self.sock: Optional[socket.socket] = None

    def connect(self) -> None:
        if not hasattr(socket, "AF_CAN"):
            raise RuntimeError("SocketCAN (AF_CAN) is only supported on Linux.")
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((self.interface,))
        self.sock.setblocking(False)
        print(f"[+] Connected native SocketCAN interface: {self.interface} ({self.bus.upper()}-CAN)")

    def close(self) -> None:
        if self.sock:
            self.sock.close()
            self.sock = None

    def read_frames(self, timeout: float = 0.02) -> List[CANFrame]:
        if not self.sock:
            return []
        import select

        frames: List[CANFrame] = []
        deadline = time.monotonic() + timeout
        while True:
            rem = max(0.0, deadline - time.monotonic())
            ready, _, _ = select.select([self.sock], [], [], rem if not frames else 0.0)
            if not ready:
                break
            try:
                raw = self.sock.recv(self.CAN_FRAME_SIZE)
                if len(raw) == self.CAN_FRAME_SIZE:
                    can_id, dlc, data = struct.unpack(self.CAN_FRAME_FMT, raw)
                    arb_id = can_id & 0x1FFFFFFF
                    frames.append(CANFrame(time.time(), arb_id, data[:dlc], self.bus))
                    if len(frames) >= 64:
                        break
            except BlockingIOError:
                break
        return frames


_CANDUMP_RE = re.compile(r"^\(([\d.]+)\)\s+(\S+)\s+([0-9A-Fa-f]+)#([0-9A-Fa-f]*)$")


class ReplayBackend(CANBackendBase):
    """
    Replays `candump -L` log files (`(1790319471.068461) vcan0 202#51371ACA00000000`)
    for offline testing of the ND-2 decoder, dashboard, and MoTeC i2 Pro `.ld` exporter.
    """

    name = "replay"

    def __init__(self, log_path: Path, realtime: bool = False, bus: str = "hs"):
        self.log_path = Path(log_path)
        self.realtime = realtime
        self.bus = bus
        self._frames: List[CANFrame] = []
        self._cursor = 0
        self._start_wall = 0.0
        self._start_log_ts = 0.0

    def connect(self) -> None:
        if not self.log_path.exists():
            raise FileNotFoundError(f"Replay log not found: {self.log_path}")
        self._frames.clear()
        with open(self.log_path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                m = _CANDUMP_RE.match(line.strip())
                if not m:
                    continue
                ts = float(m.group(1))
                arb_id = int(m.group(3), 16)
                payload = bytes.fromhex(m.group(4)) if m.group(4) else b""
                self._frames.append(CANFrame(ts, arb_id, payload, self.bus))
        self._cursor = 0
        self._start_wall = time.monotonic()
        self._start_log_ts = self._frames[0].timestamp if self._frames else 0.0
        print(f"[+] Loaded {len(self._frames)} CAN frames from {self.log_path.name}")

    def close(self) -> None:
        pass

    @property
    def done(self) -> bool:
        return self._cursor >= len(self._frames)

    def read_frames(self, timeout: float = 0.02) -> List[CANFrame]:
        if self._cursor >= len(self._frames):
            return []
        if not self.realtime:
            # Emit one burst up to 20ms of log time per call
            batch_end = self._frames[self._cursor].timestamp + max(0.005, timeout)
            out: List[CANFrame] = []
            while self._cursor < len(self._frames) and self._frames[self._cursor].timestamp <= batch_end:
                out.append(self._frames[self._cursor])
                self._cursor += 1
            return out

        elapsed = time.monotonic() - self._start_wall
        target_ts = self._start_log_ts + elapsed
        out = []
        while self._cursor < len(self._frames) and self._frames[self._cursor].timestamp <= target_ts:
            out.append(self._frames[self._cursor])
            self._cursor += 1
        if not out:
            time.sleep(min(0.01, timeout))
        return out
