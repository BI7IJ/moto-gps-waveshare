"""Record the ESP32 serial console while the user retries the Wi-Fi join.

Opens COM3 without touching DTR/RTS so the running session is not reset,
stamps every line with a relative timestamp, and writes two files:

  wifi_capture.log     raw lines with [t+ss.sss] prefixes
  wifi_capture_key.log only the lines that matter for the join diagnosis

Usage: python wifi_capture.py [seconds] [port]
"""

import re
import sys
import time

import serial

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 420.0
PORT = sys.argv[2] if len(sys.argv) > 2 else "COM3"
RAW_PATH = r"D:\esp\projects\moto-gps\tools\wifi_capture.log"
KEY_PATH = r"D:\esp\projects\moto-gps\tools\wifi_capture_key.log"

KEY = re.compile(
    r"wifi_weather|moto_ble|hotspot|connect|disconnect|reason|authmode|"
    r"ap\[|scan|credentials|link|sta|heap|Booting|rst:",
    re.IGNORECASE,
)

start = time.time()
with serial.Serial(PORT, 115200, timeout=0.2) as ser, open(
    RAW_PATH, "w", encoding="utf-8", errors="replace"
) as raw, open(KEY_PATH, "w", encoding="utf-8", errors="replace") as key:
    ser.reset_input_buffer()
    pending = b""
    while time.time() - start < SECONDS:
        chunk = ser.read(4096)
        if not chunk:
            continue
        pending += chunk
        while b"\n" in pending:
            line, pending = pending.split(b"\n", 1)
            text = line.decode("utf-8", "replace").rstrip("\r")
            if not text.strip():
                continue
            stamped = "[t+%6.2f] %s" % (time.time() - start, text)
            raw.write(stamped + "\n")
            raw.flush()
            if KEY.search(text):
                key.write(stamped + "\n")
                key.flush()

print("capture done:", RAW_PATH, KEY_PATH)
