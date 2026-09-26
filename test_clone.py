import serial
import time
import sys

port = '/dev/ttyUSB0'
baud = 38400

print(f"Connecting to {port} at {baud} baud...")
try:
    ser = serial.Serial(port, baud, timeout=0.5)
except Exception as e:
    print(f"Failed to open {port}: {e}")
    sys.exit(1)

def send_cmd(cmd_bytes):
    ser.reset_input_buffer()
    ser.write(cmd_bytes + b'\r')
    time.sleep(0.15)
    # read available
    res = ser.read(ser.in_waiting or 1024).decode('ascii', errors='ignore').strip()
    clean_res = res.replace('\r', ' ').replace('\n', ' ')
    print(f"Sent: {cmd_bytes.decode():<12} -> Response: {repr(clean_res)}")
    return res

print("\n--- Testing Clone Capabilities ---")
test_cmds = [
    b"ATZ",       # Reset
    b"ATE0",      # Echo off
    b"ATL0",      # Linefeeds off
    b"ATI",       # Identify chip
    b"AT@1",      # Device description
    b"ATSP6",     # Set protocol to ISO 15765-4 CAN (11 bit, 500 kbaud)
    b"ATH1",      # Headers on
    b"ATCAF0",    # CAN auto-formatting off
    b"ATCF 202",  # Set CAN ID filter to 0x202 (Engine RPM/Speed on many Mazdas)
    b"ATCM 7FF",  # Set CAN ID mask (match exact ID)
    b"ATMT 202",  # Monitor transmitter/target 0x202
    b"ATCRA 202", # CAN Rx Address filter (official ELM v1.3+)
    b"ATDP",      # Describe current protocol
    b"ATRV"       # Read battery voltage from OBD pin 16
]

for c in test_cmds:
    send_cmd(c)

ser.close()
print("\nDone testing clone capabilities.")
