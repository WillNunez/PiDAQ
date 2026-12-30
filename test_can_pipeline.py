#!/usr/bin/env python3
"""
Offline Verification Suite for PiDAQ HS-CAN Pipeline & MoTeC i2 Pro Exporter
=============================================================================
Verifies:
  1. Big-endian bit/byte extraction & Mazda ND-2 HS-CAN decoders (0x202, 0x086,
     0x078, 0x079, 0x215, 0x4B0, 0x420).
  2. ND-2 6MT gear ratio calculation across gears 1..6 and Neutral.
  3. ELM327 raw CAN line parser (ATS0 compact, ATS1 spaced, error rejection).
  4. End-to-end replay -> CSV -> fixed-rate MoTeC .ld / .ldx -> ldparser readback,
     including int32 (1e-7 deg) GPS precision, step Gear interpolation, and
     circular GPS Heading wrap-around across 359 -> 1 deg.
  5. Backward compatibility with existing Streets of Willow OBD CSV logs.
"""

import argparse
import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from can_backends import CANBackendBase, CANFrame, ELM327FilteredBackend
from can_logger import run_logger
from convert_csv_to_ld import convert_csv_to_motec_ld, convert_orphaned_csvs
from ldparser import ldData
from tracks import TrackDetector
from nd2_dbc import (
    ID_BRAKE_IMU,
    ID_COOLANT,
    ID_LAT_IMU,
    ID_POWERTRAIN,
    ID_STEERING,
    ID_WHEEL_SPEEDS,
    ND2CANDecoder,
    ND2Calibration,
    bits_to_int,
    bits_to_uint,
    estimate_nd2_gear,
    parse_elm_can_line,
)


def _pack_bits(bit_fields):
    """Helper: pack list of (start_bit, length, unsigned_val) into 8 big-endian bytes."""
    acc = 0
    for start, length, val in bit_fields:
        mask = (1 << length) - 1
        shift = 64 - (start + length)
        acc |= (val & mask) << shift
    return acc.to_bytes(8, byteorder="big")


class TestND2Decoder(unittest.TestCase):
    def test_powertrain_0x202_and_gear(self):
        dec = ND2CANDecoder()
        # 6000 RPM (24000 = 0x5DC0), 119.5 km/h (11950 = 0x2EAE), 80% APP (200 = 0xC8)
        payload = bytes([0x5D, 0xC0, 0x2E, 0xAE, 0xC8, 0x00, 0x00, 0x00])
        dec.decode_frame(ID_POWERTRAIN, payload, timestamp=1.0)
        self.assertAlmostEqual(dec.state.rpm, 6000.0, places=2)
        self.assertAlmostEqual(dec.state.can_speed_kmh, 119.5, places=2)
        self.assertAlmostEqual(dec.state.throttle_pct, 80.0, places=1)
        # 6000 / 119.5 = 50.2 rpm/(km/h) -> exact ND-2 3rd gear!
        self.assertEqual(dec.state.gear, 3)

    def test_all_nd2_gears(self):
        # Test exact rpm/speed pairs for 1st..6th at 5000 RPM
        expected_speeds = {
            1: 39.8,
            2: 67.8,
            3: 99.6,
            4: 127.1,
            5: 157.6,
            6: 202.7,
        }
        for gear, spd in expected_speeds.items():
            self.assertEqual(estimate_nd2_gear(5000.0, spd), gear)
        self.assertEqual(estimate_nd2_gear(750.0, 0.0), 0)

    def test_steering_0x086(self):
        dec = ND2CANDecoder()
        # Raw 16000 = 0.0 deg; Raw 15550 = +45.0 deg right; Raw 16900 = -90.0 deg left
        dec.decode_frame(ID_STEERING, (16000).to_bytes(2, "big") + bytes(6), timestamp=1.00)
        self.assertAlmostEqual(dec.state.steering_deg, 0.0, places=2)
        dec.decode_frame(ID_STEERING, (15550).to_bytes(2, "big") + bytes(6), timestamp=1.10)
        self.assertAlmostEqual(dec.state.steering_deg, 45.0, places=2)
        self.assertAlmostEqual(dec.state.steering_rate_dps, 450.0, places=1)
        dec.decode_frame(ID_STEERING, (16900).to_bytes(2, "big") + bytes(6), timestamp=1.20)
        self.assertAlmostEqual(dec.state.steering_deg, -90.0, places=2)

    def test_brake_and_imu_0x078_0x079(self):
        dec = ND2CANDecoder()
        # Verified ND-2 scaling: 0.00434 m/s^2 per bit, offset 34.72 (center 8000)
        # Long accel = -9.80665 m/s^2 (-1.0 G braking) -> raw = (-9.80665 + 34.72) / 0.00434 = 5740
        # Right turn Yaw = +15.5 deg/s -> yaw_sign=-1.0, scale=0.03581 -> raw = -433 (signed 11-bit)
        # Brake raw = 153 + 128 = 281 -> 50.0%
        yaw_twos = (-433) & 0x7FF
        frame_078 = _pack_bits([
            (2, 14, 5740),
            (16, 11, yaw_twos),
            (28, 12, 281),
        ])
        dec.decode_frame(ID_BRAKE_IMU, frame_078, timestamp=2.0)
        self.assertAlmostEqual(dec.state.brake_pressure_pct, 50.0, places=1)
        self.assertEqual(dec.state.brake_switch, 1)
        self.assertAlmostEqual(dec.state.long_g, -1.0, places=2)
        self.assertAlmostEqual(dec.state.yaw_rate_dps, 15.5, places=1)

        # Right turn Lat accel = +1.20 G (+11.768 m/s^2) -> lat_sign=-1.0 -> raw = (-11.768 + 34.72) / 0.00434 = 5288
        frame_079 = _pack_bits([(2, 14, 5288)])
        dec.decode_frame(ID_LAT_IMU, frame_079, timestamp=2.01)
        self.assertAlmostEqual(dec.state.lat_g, 1.20, places=2)
        self.assertTrue(dec.state.has_can_imu)
        self.assertAlmostEqual(dec.state.resultant_g, math.hypot(1.20, -1.0), places=2)

    def test_wheel_speeds_0x215_and_lockup(self):
        dec = ND2CANDecoder()
        # FL=80 km/h (lockup!), FR=95 km/h, RL=100 km/h, RR=100 km/h -> +10000 offset
        ws_vals = [18000, 19500, 20000, 20000]
        payload = b"".join(v.to_bytes(2, "big") for v in ws_vals)
        dec.decode_frame(ID_WHEEL_SPEEDS, payload, timestamp=3.0)
        self.assertAlmostEqual(dec.state.wheel_fl_kmh, 80.0, places=2)
        self.assertAlmostEqual(dec.state.wheel_fr_kmh, 95.0, places=2)
        self.assertAlmostEqual(dec.state.wheel_rl_kmh, 100.0, places=2)
        self.assertAlmostEqual(dec.state.wheel_rr_kmh, 100.0, places=2)
        self.assertAlmostEqual(dec.state.front_brake_slip_pct, 20.0, places=1)

    def test_coolant_0x420(self):
        dec = ND2CANDecoder()
        # 92 C -> raw = 132 = 0x84
        dec.decode_frame(ID_COOLANT, bytes([0x84, 0, 0, 0, 0, 0, 0, 0]), timestamp=4.0)
        self.assertAlmostEqual(dec.state.coolant_c, 92.0, places=1)

    def test_elm_line_parser(self):
        self.assertEqual(
            parse_elm_can_line("20251371ACA00000000"),
            (0x202, bytes.fromhex("51371ACA00000000")),
        )
        self.assertEqual(
            parse_elm_can_line("078 1F 40 00 09 C0 00 00 00"),
            (0x078, bytes.fromhex("1F400009C0000000")),
        )
        self.assertIsNone(parse_elm_can_line("BUFFER FULL"))
        self.assertIsNone(parse_elm_can_line("STOPPED"))
        self.assertIsNone(parse_elm_can_line("NO DATA"))
        self.assertIsNone(parse_elm_can_line("OK"))

    def test_obd_slow_pid_parser(self):
        # 2-byte MAF (0110): 0x0B 0xB8 = 3000 -> 30.00 g/s
        b_maf = ELM327FilteredBackend._parse_obd_response("41 10 0B B8 >", "10", 2)
        self.assertEqual(b_maf, [0x0B, 0xB8])
        # 2-byte Commanded Lambda (0144): 0x80 0x00 = 32768 -> 1.000 lambda
        b_lam = ELM327FilteredBackend._parse_obd_response("41 44 80 00 >", "44", 2)
        self.assertEqual(b_lam, [0x80, 0x00])
        # 1-byte Coolant (0105): 0x82 = 130 -> 90 C
        b_ect = ELM327FilteredBackend._parse_obd_response("41 05 82 >", "05", 1)
        self.assertEqual(b_ect, [0x82])
        # Reject NO DATA
        self.assertIsNone(ELM327FilteredBackend._parse_obd_response("NO DATA >", "5C", 1))


class TestMoTeCExporterRoundTrip(unittest.TestCase):
    def test_resampling_gps_precision_and_heading_wrap(self):
        with tempfile.TemporaryDirectory() as tmp:
            csv_path = Path(tmp) / "test_hscan_motec.csv"
            # Irregularly timed rows with heading crossing 358 -> 2 deg and gear stepping 2 -> 3
            csv_path.write_text(
                '"Format","MoTeC CSV File"\n'
                '"Venue","Streets of Willow"\n'
                '"Vehicle","Mazda MX-5 ND2"\n'
                '"Driver","Will Nunez"\n'
                '"Log Date","28/12/2026"\n'
                '"Log Time","12:00:00"\n'
                '"Sample Rate","20"\n\n'
                '"Time","Engine RPM","Ground Speed","Throttle Pos","Brake Pressure","Steering Angle","Gear","G Force Lat","G Force Long","GPS Lat","GPS Long","GPS Heading","Lap","Beacon"\n'
                '"s","rpm","km/h","%","%","deg","","G","G","deg","deg","deg","",""\n'
                '0.00,4000,60.0,100.0,0.0,10.0,2,0.50,0.40,34.8722501,-118.2638891,358.0,1,0\n'
                '0.13,5000,75.0,100.0,0.0,12.0,2,0.60,0.35,34.8722601,-118.2638791,359.5,1,0\n'
                '0.50,4500,90.0,0.0,65.0,-25.0,3,-0.80,-0.95,34.8722801,-118.2638591,2.0,1,1\n'
                '1.00,3800,70.0,20.0,15.0,-40.0,3,-1.10,-0.30,34.8723001,-118.2638391,15.0,2,0\n',
                encoding="utf-8",
            )
            ld_path, ldx_path = convert_csv_to_motec_ld(csv_path, target_hz=20)
            self.assertTrue(ld_path.exists())
            self.assertTrue(ldx_path.exists())

            ld = ldData.fromfile(str(ld_path))
            self.assertEqual(ld["Engine RPM"].freq, 20)
            self.assertEqual(len(ld["Engine RPM"].data), 21)  # 0.00..1.00 at 20 Hz

            # Verify GPS int32 @ 1e-7 deg precision (< 2e-7 deg error vs ~8e-6 for float32)
            lat0 = float(ld["GPS Latitude"].data[0])
            lon0 = float(ld["GPS Longitude"].data[0])
            self.assertAlmostEqual(lat0, 34.8722501, places=6)
            self.assertAlmostEqual(lon0, -118.2638891, places=6)

            # Verify Gear never produces fractional values (step interpolation)
            gears = set(np.round(ld["Gear"].data, 4).tolist())
            self.assertTrue(gears.issubset({2.0, 3.0}))

            # Verify GPS Heading wrapped smoothly across 359.5 -> 2.0 (never ~180 deg)
            headings = ld["GPS Heading"].data
            self.assertTrue(all(h > 350.0 or h < 20.0 for h in headings))

            # Verify Brake Pressure & Steering Angle exist with expected peak values
            self.assertGreater(float(np.max(ld["Brake Pressure"].data)), 60.0)
            self.assertLess(float(np.min(ld["Steering Angle"].data)), -35.0)

    def test_end_to_end_replay_and_legacy_csv(self):
        repo_logs = Path(__file__).parent / "logs"
        raw_log = repo_logs / "session_20260924_235750_raw.log"
        if raw_log.exists():
            with tempfile.TemporaryDirectory() as tmp:
                args = argparse.Namespace(
                    backend="replay",
                    bus="hs",
                    port="/dev/ttyUSB0",
                    baud=38400,
                    no_boost=True,
                    iface="can0",
                    replay_file=str(raw_log),
                    realtime=False,
                    hz=50,
                    logs_dir=tmp,
                    venue="Streets of Willow",
                    raw_can=False,
                    no_web=True,
                    web_port=8080,
                    no_gps=True,
                    no_export=False,
                    quiet=True,
                )
                csv_out = run_logger(args)
                self.assertIsNotNone(csv_out)
                self.assertTrue(csv_out.exists())
                ld_files = list(Path(tmp).glob("*.ld"))
                self.assertEqual(len(ld_files), 1)
                ld = ldData.fromfile(str(ld_files[0]))
                self.assertIn("Steering Angle", list(ld))
                self.assertIn("Brake Pressure", list(ld))
                self.assertIn("Wheel Speed FL", list(ld))
                self.assertGreater(float(np.max(ld["Engine RPM"].data)), 1000.0)

        legacy_csv = repo_logs / "session_20260925_231901_motec.csv"
        if legacy_csv.exists():
            with tempfile.TemporaryDirectory() as tmp:
                out_ld = Path(tmp) / "legacy_check.ld"
                ld_path, ldx_path = convert_csv_to_motec_ld(legacy_csv, output_ld_path=out_ld, target_hz=10)
                ld = ldData.fromfile(str(ld_path))
                self.assertAlmostEqual(float(ld["GPS Latitude"].data[0]), 34.874096, places=5)
                self.assertAlmostEqual(float(ld["GPS Longitude"].data[0]), -118.257106, places=5)


class TestStep4WorkflowFeatures(unittest.TestCase):
    def test_multi_track_detection_and_direction(self):
        det = TrackDetector()
        # Near Laguna Seca S/F gate -> auto-detects Laguna Seca
        beacon, trk, changed = det.update(36.584700, -121.755200, current_lap_time=10.0, heading_deg=295.0, speed_kmh=100.0)
        self.assertEqual(beacon, 0)  # < min_lap_s (65s)
        self.assertIsNotNone(trk)
        self.assertEqual(trk.id, "laguna_seca")
        self.assertTrue(changed)

        # Leave gate, then cross again after min_lap_s -> fires beacon!
        det.update(36.586000, -121.756000, current_lap_time=40.0, heading_deg=295.0, speed_kmh=110.0)
        beacon2, _, _ = det.update(36.584705, -121.755205, current_lap_time=95.0, heading_deg=295.0, speed_kmh=120.0)
        self.assertEqual(beacon2, 1)

        # Willow Springs complex: Streets of Willow CCW heading (~270 deg)
        det_sow = TrackDetector()
        beacon_sow, trk_sow, _ = det_sow.update(34.872250, -118.263889, current_lap_time=80.0, heading_deg=272.0, speed_kmh=90.0)
        self.assertEqual(beacon_sow, 1)
        self.assertEqual(trk_sow.id, "streets_of_willow")
        self.assertEqual(det_sow.venue_name, "Streets of Willow (CCW)")

    def test_orphan_csv_backfill_and_gopro_ldx_sync(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            csv_path = tmp_dir / "session_20261229_150000_hscan_motec.csv"
            csv_path.write_text(
                '"Format","MoTeC CSV File"\n'
                '"Venue","Streets of Willow"\n'
                '"Vehicle","Mazda MX-5 ND2"\n'
                '"Driver","Will Nunez"\n'
                '"Device","PiDAQ HS-CAN + GPS"\n'
                '"Comment","ND-2 HS-CAN Driver Telemetry"\n'
                '"Log Date","29/12/2026"\n'
                '"Log Time","15:00:00"\n'
                '"Sample Rate","10"\n'
                '"Range","All"\n\n'
                '"Time","Engine RPM","Ground Speed","Throttle Pos","Brake Pressure","Lap","Beacon"\n'
                '"s","rpm","km/h","%","%","",""\n'
                + "\n".join(
                    f"{i * 0.1:.3f},{3000 + i * 50},{60.0 + i},80.0,0.0,1,0"
                    for i in range(20)
                )
                + "\n",
                encoding="utf-8",
            )
            # Sidecar metadata with auto-detected track & GoPro sync offset
            meta_path = tmp_dir / "session_20261229_150000_meta.json"
            meta_path.write_text(
                json.dumps({
                    "venue": "Laguna Seca",
                    "gopro_sync_offset_s": 0.3125,
                    "gopro_sync_wall_iso": "2026-12-29T15:00:00.312",
                }),
                encoding="utf-8",
            )

            created = convert_orphaned_csvs(tmp_dir)
            self.assertEqual(len(created), 1)
            ldx_path = created[0].with_suffix(".ldx")
            self.assertTrue(ldx_path.exists())
            ldx_text = ldx_path.read_text(encoding="utf-8")
            self.assertIn('Id="Venue" Value="Laguna Seca"', ldx_text)
            self.assertIn('Id="GOPRO_SYNC_START" Value="0.312500"', ldx_text)
            self.assertIn('<MarkerGroup Name="VideoSync">', ldx_text)

            # Second run finds no remaining orphans
            self.assertEqual(convert_orphaned_csvs(tmp_dir), [])

    def test_graceful_usb_reconnect_preserves_session(self):
        class GlitchyBackend(CANBackendBase):
            name = "glitchy_mock"

            def __init__(self):
                self.connects = 0
                self.calls = 0

            def connect(self):
                self.connects += 1

            def close(self):
                pass

            def read_frames(self, timeout=0.02):
                self.calls += 1
                if self.calls == 2:
                    raise OSError(5, "Input/output error")
                if self.calls >= 5:
                    import can_logger
                    can_logger.RUNNING = False
                # Valid 0x202 frame: 4000 RPM, 80 km/h, 50% throttle
                payload = bytes([0x3E, 0x80, 0x1F, 0x40, 0x7D, 0x00, 0x00, 0x00])
                return [CANFrame(timestamp=1000.0 + self.calls * 0.1, arb_id=0x202, data=payload)]

        backend = GlitchyBackend()
        with tempfile.TemporaryDirectory() as tmp:
            args = argparse.Namespace(
                backend="elm327",
                bus="hs",
                port="/dev/ttyUSB0",
                baud=38400,
                no_boost=True,
                iface="can0",
                replay_file=None,
                realtime=False,
                hz=10,
                logs_dir=tmp,
                venue="Streets of Willow",
                track="auto",
                raw_can=True,
                no_web=True,
                web_port=8080,
                no_gps=True,
                no_export=False,
                quiet=True,
            )
            fake_clock = [1000.0]
            def _tick_time():
                fake_clock[0] += 0.12
                return fake_clock[0]

            with mock.patch("can_logger.build_backend", return_value=backend), \
                 mock.patch("can_logger.time.sleep", return_value=None), \
                 mock.patch("can_logger.time.time", side_effect=_tick_time):
                csv_out = run_logger(args)

            self.assertEqual(backend.connects, 2)
            self.assertIsNotNone(csv_out)
            self.assertTrue(csv_out.exists())
            # Single uninterrupted session exported cleanly to .ld and .ldx
            self.assertEqual(len(list(Path(tmp).glob("*.ld"))), 1)
            self.assertEqual(len(list(Path(tmp).glob("*_raw.log"))), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
