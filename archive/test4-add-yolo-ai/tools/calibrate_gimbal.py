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
    print("          minx=N  maxx=N  (set X limits)")
    print("          test   (sweep test)")
    print("          quit")
    while True:
        cmd = input("> ").strip()
        if cmd == 'quit': break
        elif cmd == 'test':
            for us in range(500, 2501, 200):
                ser.write(f"$C,x,{us}#".encode())
                ser.flush()
                print(f"  X = {us}us")
        elif cmd.startswith('cx='):
            us = cmd.split('=')[1]
            ser.write(f"$C,cx,{us}#".encode())
            ser.flush()
            print(f"  Center X → {us}us")
        elif cmd.startswith('cy='):
            us = cmd.split('=')[1]
            ser.write(f"$C,cy,{us}#".encode())
            ser.flush()
            print(f"  Center Y → {us}us")
        else:
            ser.write((cmd + '\r\n').encode())
            ser.flush()
    ser.close()

if __name__ == '__main__':
    main()
