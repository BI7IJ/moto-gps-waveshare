"""Reset the board over DTR/RTS and capture the serial console from the very
first line, so the PHY calibration messages are not lost."""
import sys
import time

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM3"
seconds = int(sys.argv[2]) if len(sys.argv) > 2 else 60
out_path = sys.argv[3] if len(sys.argv) > 3 else "boot_capture.log"

s = serial.Serial(port, 115200, timeout=0.2)
s.setDTR(False)
s.setRTS(True)          # hold EN low -> reset
time.sleep(0.15)
s.reset_input_buffer()
s.setRTS(False)         # release reset
time.sleep(0.05)

deadline = time.time() + seconds
with open(out_path, "w", encoding="utf-8", errors="replace") as f:
    buf = b""
    while time.time() < deadline:
        chunk = s.read(4096)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode("utf-8", "replace").rstrip("\r")
            f.write(text + "\n")
            f.flush()
            print(text, flush=True)
s.close()
print("capture finished ->", out_path)
