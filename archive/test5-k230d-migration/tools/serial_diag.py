#!/usr/bin/env python3
"""Quick serial diagnostic - shows all raw data from K230D"""
import serial, sys

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM8"
ser = serial.Serial(PORT, 115200, timeout=1)
print(f"Listening on {PORT}... (Ctrl+C to stop)")
print("-" * 60)

buf = b""
try:
    while True:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
            while b"\n" in buf or b"\r" in buf:
                for sep in [b"\n", b"\r"]:
                    if sep in buf:
                        line, buf = buf.split(sep, 1)
                        line = line.strip()
                        if line:
                            try:
                                s = line.decode("ascii", errors="replace")
                                if s.startswith("$J,"):
                                    print(f"$J frame: {len(s)} chars")
                                else:
                                    print(s)
                            except:
                                print(f"[{len(line)} bytes binary]")
                        break
except KeyboardInterrupt:
    print(f"\nDone. Remaining buffer: {len(buf)} bytes")
finally:
    ser.close()
