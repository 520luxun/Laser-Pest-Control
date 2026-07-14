#!/usr/bin/env python3
"""Gimbal calibration tool — set servo center/min/max via serial."""
import serial, argparse

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', '-p', required=True)
    parser.add_argument('--baud', '-b', type=int, default=115200)
    args = parser.parse_args()
    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    print("Gimbal Calibration Tool")
    print("Commands: cx=N  cy=N  (set center X/Y in us)")
    print("          test   (sweep test)")
    print("          $C,servo,x_center,N#  (raw config frame)")
    print("          quit")
    while True:
        cmd = input("> ").strip()
        if cmd == 'quit': break
        elif cmd == 'test':
            for us in range(500, 2501, 200):
                # Use correct $C protocol: $C,servo,<param>,<val>#
                ser.write(f"$C,servo,x_center,{us}#".encode())
                ser.flush()
                resp = ser.readline().decode(errors='ignore').strip()
                print(f"  X → {us}us  [{resp}]")
        elif cmd.startswith('cx='):
            us = cmd.split('=')[1]
            ser.write(f"$C,servo,x_center,{us}#".encode())
            ser.flush()
            resp = ser.readline().decode(errors='ignore').strip()
            print(f"  Center X → {us}us  [{resp}]")
        elif cmd.startswith('cy='):
            us = cmd.split('=')[1]
            ser.write(f"$C,servo,y_center,{us}#".encode())
            ser.flush()
            resp = ser.readline().decode(errors='ignore').strip()
            print(f"  Center Y → {us}us  [{resp}]")
        elif cmd.startswith('$C,'):
            # Raw $C frame — send as-is
            ser.write((cmd + '\r\n').encode())
            ser.flush()
            resp = ser.readline().decode(errors='ignore').strip()
            print(f"  [{resp}]")
        else:
            print(f"  Unknown command: {cmd}")
            print("  Use: cx=N, cy=N, test, $C,servo,x_center,N#")
    ser.close()

if __name__ == '__main__':
    main()
