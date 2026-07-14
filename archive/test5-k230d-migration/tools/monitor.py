#!/usr/bin/env python3
"""Serial monitor for STM32F407 + ESP32 debug output."""
import serial, argparse
from datetime import datetime

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port', '-p', required=True)
    p.add_argument('--baud', '-b', type=int, default=115200)
    args = p.parse_args()
    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    print(f"[{datetime.now():%H:%M:%S}] Monitoring {args.port}...")
    print("-" * 60)
    while True:
        line = ser.readline()
        if line:
            ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]
            print(f"[{ts}] {line.decode('utf-8', errors='replace').rstrip()}")

if __name__ == '__main__':
    main()
