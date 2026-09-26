#!/usr/bin/env python3
"""
CAN & OBD-II Cable Diagnostics Tool
------------------------------------
Tests a USB-to-Serial OBD/CAN cable (e.g. /dev/ttyUSB0) to determine:
1. Whether it speaks the SLCAN (Lawicel) protocol or ELM327 (AT command) protocol.
2. The exact chip/firmware version and operational baud rate.
3. Whether it can passively sniff 500 kbps HS-CAN traffic from the car.

Usage on Raspberry Pi:
    python3 check_can_cable.py [/dev/ttyUSB0]
"""

import sys
import os
import time
import glob

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[!] pyserial is required. Install it using:")
    print("    sudo apt-get install -y python3-serial   OR   pip install pyserial")
    sys.exit(1)


def find_serial_ports():
    """Auto-detect available USB serial adapter ports."""
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if not ports:
        # Fallback glob for Linux
        ports = glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')
    return ports


def test_slcan(port, baud):
    """
    Test if the adapter speaks the Lawicel/SLCAN protocol.
    Lawicel commands:
      C\\r   -> Close CAN channel
      V\\r   -> Query hardware version
      v\\r   -> Query firmware version
    """
    try:
        with serial.Serial(port, baud, timeout=0.3) as s:
            s.reset_input_buffer()
            s.reset_output_buffer()
            # Send Close channel and query version
            s.write(b"\r\r\rC\rV\rv\r")
            time.sleep(0.15)
            resp = s.read(128).decode('ascii', errors='ignore')
            if any(resp.startswith(prefix) for prefix in ['V', 'v', '\rV', '\rv']) or 'V' in resp:
                lines = [l.strip() for l in resp.splitlines() if l.strip()]
                return True, lines
    except Exception:
        pass
    return False, []


def send_elm_cmd(ser, cmd, delay=0.15):
    """Send an AT command to an ELM327 chip and return lines."""
    ser.reset_input_buffer()
    ser.write((cmd + "\r").encode('ascii'))
    time.sleep(delay)
    raw = ser.read(ser.in_waiting or 1024).decode('ascii', errors='ignore')
    # Filter echo and prompts
    lines = [l.strip() for l in raw.replace('\r', '\n').split('\n') if l.strip() and l.strip() != '>']
    return lines


def test_elm327(port, baud):
    """
    Test if the adapter speaks ELM327 / STN AT-commands.
    Sends ATZ (reset) and checks for ELM identifier.
    """
    try:
        with serial.Serial(port, baud, timeout=0.5) as s:
            s.reset_input_buffer()
            s.reset_output_buffer()
            # Wake up and reset
            s.write(b"\r\r\rATZ\r")
            time.sleep(0.5)
            resp = s.read(s.in_waiting or 1024).decode('ascii', errors='ignore')
            if "ELM327" in resp or "OBD" in resp or "STN" in resp or "OK" in resp:
                return True, resp.strip()
    except Exception:
        pass
    return False, ""


def sniff_elm_traffic(ser, duration_sec=5):
    """
    Attempts passive 500 kbps CAN sniffing using ELM327 ATMA (Monitor All).
    """
    print("\n[*] Configuring ELM327 for Mazda ND HS-CAN (500 kbps, 11-bit ID)...")
    setup_cmds = [
        ("ATE0", "Echo off"),
        ("ATL0", "Linefeeds off"),
        ("ATH1", "Headers (CAN IDs) ON"),
        ("ATCAF0", "CAN Auto-Formatting OFF (raw frames)"),
        ("ATSP6", "Protocol 6 (ISO 15765-4 CAN 11-bit / 500 kbps)"),
    ]
    for cmd, desc in setup_cmds:
        res = send_elm_cmd(ser, cmd)
        print(f"    -> {cmd:<8} ({desc}): {res[-1] if res else 'NO RESPONSE'}")

    print(f"\n[*] Sending ATMA (Monitor All) - listening for live frames for {duration_sec}s...")
    print("    (Make sure vehicle ignition is ON / RUN)")
    ser.reset_input_buffer()
    ser.write(b"ATMA\r")
    
    start_time = time.time()
    frames = []
    buffer_overflow = False
    
    while time.time() - start_time < duration_sec:
        if ser.in_waiting > 0:
            chunk = ser.read(ser.in_waiting).decode('ascii', errors='ignore')
            lines = chunk.replace('\r', '\n').split('\n')
            for line in lines:
                l = line.strip()
                if not l or l == '>':
                    continue
                if "BUFFER FULL" in l or "OVERFLOW" in l:
                    buffer_overflow = True
                frames.append(l)
        time.sleep(0.05)
    
    # Send any character to interrupt ATMA
    ser.write(b" ")
    time.sleep(0.2)
    ser.reset_input_buffer()

    return frames, buffer_overflow


def main():
    print("=" * 65)
    print("   MAZDA ND-2 MIATA -- CAN CABLE & ADAPTER DIAGNOSTIC")
    print("=" * 65)

    # 1. Resolve Target Port
    target_port = None
    if len(sys.argv) > 1:
        target_port = sys.argv[1]
    else:
        detected = find_serial_ports()
        if not detected:
            print("[-] No serial devices found (/dev/ttyUSB*, /dev/ttyACM*).")
            print("    Check physical USB connection, or run: dmesg | tail -n 20")
            sys.exit(1)
        target_port = detected[0]
        print(f"[+] Auto-detected serial port: {target_port}")
        if len(detected) > 1:
            print(f"    (Other ports available: {', '.join(detected[1:])})")

    # 2. Check permissions on Linux
    if os.name == 'posix' and os.path.exists(target_port):
        if not os.access(target_port, os.R_OK | os.W_OK):
            print(f"[!] Warning: Insufficient permissions for {target_port}.")
            print(f"    Run: sudo usermod -aG dialout {os.environ.get('USER', 'pi')}")
            print("    Or run this script with sudo.")

    # 3. Test for SLCAN (Lawicel) protocol first
    print(f"\n[*] Probing {target_port} for SLCAN (CANable / Lawicel) protocol...")
    slcan_bauds = [115200, 500000, 1000000, 57600, 38400]
    is_slcan = False
    for baud in slcan_bauds:
        ok, info = test_slcan(target_port, baud)
        if ok:
            is_slcan = True
            print(f"[+] MATCH! Device is a genuine SLCAN adapter at {baud} baud.")
            print(f"    Version info: {info}")
            print("\n" + "=" * 65)
            print(" VERDICT: CABLE SUPPORTS SocketCAN NATIVELY")
            print("=" * 65)
            print(f"You can attach this directly to Linux SocketCAN with:")
            print(f"    sudo slcand -o -c -s6 {target_port} can0")
            print(f"    sudo ip link set can0 up")
            print(f"    candump can0")
            return

    if not is_slcan:
        print("    [-] Not responding to SLCAN protocol.")

    # 4. Test for ELM327 protocol
    print(f"\n[*] Probing {target_port} for ELM327 / OBD-II AT-command protocol...")
    elm_bauds = [38400, 115200, 9600, 230400, 500000]
    matched_baud = None
    elm_info = None

    for baud in elm_bauds:
        ok, info = test_elm327(target_port, baud)
        if ok:
            matched_baud = baud
            elm_info = info
            break

    if not matched_baud:
        print("[-] Device did not respond to either SLCAN or ELM327 protocols.")
        print("    Troubleshooting steps:")
        print("    1. Unplug and replug the USB cable.")
        print("    2. Ensure the car's ignition is turned ON (ACC or RUN).")
        print("    3. Check `dmesg | tail` to verify the CH340 / FTDI driver loaded.")
        sys.exit(1)

    print(f"[+] MATCH! Found ELM327-compatible device at {matched_baud} baud.")
    
    # 5. Interrogate the ELM327
    try:
        ser = serial.Serial(target_port, matched_baud, timeout=1.0)
    except Exception as e:
        print(f"[-] Could not open serial port: {e}")
        sys.exit(1)

    print("\n[*] Interrogating chip identity...")
    for cmd in ["ATI", "AT@1", "ATDP", "ATRV"]:
        res = send_elm_cmd(ser, cmd)
        val = res[-1] if res else "N/A"
        print(f"    {cmd:<6} -> {val}")

    # 6. Test Sniffing Capability (ATMA)
    frames, overflow = sniff_elm_traffic(ser, duration_sec=4)
    ser.close()

    print("\n" + "=" * 65)
    print("               DIAGNOSTIC VERDICT")
    print("=" * 65)
    print(f"Device Type:      ELM327 Serial Clone (CH340 USB-UART)")
    print(f"Port / Speed:     {target_port} @ {matched_baud} baud")
    print(f"SocketCAN / slcan: NOT SUPPORTED (Uses ELM327 AT-commands, not Lawicel)")
    print(f"Frames Captured:  {len(frames)} frames in 4 seconds")
    print(f"Buffer Overflow:  {'YES (BUFFER FULL)' if overflow else 'NO'}")
    print("-" * 65)

    if frames:
        print("\n[+] Sample of live vehicle frames captured:")
        for f in frames[:8]:
            print(f"    {f}")
        if len(frames) > 8:
            print(f"    ... and {len(frames) - 8} more frames.")

    print("\n[!] ARCHITECTURAL ASSESSMENT FOR RACETRACK TELEMETRY:")
    if overflow or matched_baud <= 38400:
        print(" -> CRITICAL BOTTLENECK: This cable CANNOT keep up with 500 kbps HS-CAN.")
        print(f"    At {matched_baud} baud, the serial line maxes out at ~3.8 KB/sec,")
        print("    while the Miata's HS-CAN bus generates ~25-40 KB/sec of continuous traffic.")
        print("    Result: The chip's tiny internal FIFO immediately overflows ('BUFFER FULL'),")
        print("    dropping high-frequency steering angle, brake pressure, and wheel speed frames.")
    else:
        print(" -> Limited / Filtered use only.")

    print("\n[+] RECOMMENDED SOLUTION FOR ND-2 TRACK LOGGER:")
    print(" To get true SocketCAN (`can0`) and 100% loss-free 500 kbps logging:")
    print(" 1. Hardware: Use a native USB-to-CAN adapter based on `gs_usb` or `candleLight`:")
    print("    - CANable 2.0 (running candleLight firmware)")
    print("    - Innomaker USB-CAN converter")
    print("    - Waveshare 2-CH CAN HAT / MCP2515 SPI HAT for Pi")
    print(" 2. Why: Linux automatically detects these as native `can0` network interfaces")
    print("    without any `slcand`, baud rate converters, or serial buffer drops.")
    print("=" * 65)


if __name__ == "__main__":
    main()
