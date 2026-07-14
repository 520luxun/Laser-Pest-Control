#!/usr/bin/env python3
"""
Carmer Camera Viewer — 接收K230D USB串口JPEG图传并实时显示.

Usage:
    python camera_viewer.py                  # 自动检测串口
    python camera_viewer.py --port COM5      # 指定串口
    python camera_viewer.py --port COM5 --record output.avi  # 录制视频

协议:
    K230D 发送: $J,len,base64#  (JPEG帧, base64编码)
    K230D 发送: $T,cls,x,y,w,h,conf#  (检测结果, 叠加显示)
    K230D 发送: [N] xxx  (普通文本, 显示在终端)

依赖: pip install pyserial opencv-python numpy
"""

import argparse
import base64
import cv2
import numpy as np
import serial
import serial.tools.list_ports
import sys
import time
import re
from collections import deque


class CameraViewer:
    def __init__(self, port=None, baudrate=115200, record_path=None):
        self.port = port
        self.baudrate = baudrate
        self.record_path = record_path
        self.ser = None
        self.writer = None

        # Frame buffer
        self.latest_frame = None
        self.latest_det = None
        self.frame_count = 0
        self.fps = 0.0
        self.fps_timer = time.time()
        self.fps_history = deque(maxlen=30)

        # Line parser state
        self.line_buf = b""

    def find_port(self):
        """Auto-detect K230D serial port"""
        ports = serial.tools.list_ports.comports()
        for p in ports:
            if "USB" in p.description or "Serial" in p.description:
                print(f"[AUTO] Found: {p.device} - {p.description}")
                return p.device
        if ports:
            print(f"[AUTO] Using first available: {ports[0].device}")
            return ports[0].device
        return None

    def connect(self):
        """Open serial port"""
        if not self.port:
            self.port = self.find_port()
        if not self.port:
            raise RuntimeError("No serial port found. Use --port to specify.")

        print(f"[SERIAL] Opening {self.port} @ {self.baudrate}...")
        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
        )
        print(f"[SERIAL] Connected to {self.port}")

    def parse_frame(self, line):
        """Parse a complete line from K230D.
        Returns: ('J', jpg_bytes) | ('T', det_dict) | ('text', msg) | None
        """
        line = line.strip()
        if not line:
            return None

        # $J,len,base64#  — JPEG frame
        if line.startswith(b"$J,"):
            try:
                idx = line.find(b"#")
                if idx < 0:
                    return None
                payload = line[3:idx]  # skip "$J,"
                comma_idx = payload.find(b",")
                if comma_idx < 0:
                    return None
                b64_data = payload[comma_idx + 1:]
                jpg = base64.b64decode(b64_data)
                return ("J", jpg)
            except Exception as e:
                print(f"[PARSE] $J error: {e}")
                return None

        # $T,cls,x,y,w,h,conf#  — Detection
        if line.startswith(b"$T,"):
            try:
                s = line.decode("ascii", errors="ignore")
                m = re.match(r"\$T,(\d+),(\d+),(\d+),(\d+),(\d+),(\d+)#", s)
                if m:
                    return ("T", {
                        "cls": int(m.group(1)),
                        "x": int(m.group(2)),
                        "y": int(m.group(3)),
                        "w": int(m.group(4)),
                        "h": int(m.group(5)),
                        "conf": int(m.group(6)),
                    })
            except Exception:
                pass
            return None

        # $N#  — No target
        if line.startswith(b"$N#"):
            return ("N", None)

        # Other text (status, debug, etc.)
        try:
            text = line.decode("ascii", errors="ignore")
            return ("text", text)
        except Exception:
            return None

    def read_serial(self):
        """Read and parse all available serial data. Returns list of parsed events."""
        events = []
        try:
            while self.ser.in_waiting > 0:
                chunk = self.ser.read(self.ser.in_waiting)
                self.line_buf += chunk

                while b"\n" in self.line_buf:
                    line, self.line_buf = self.line_buf.split(b"\n", 1)
                    evt = self.parse_frame(line)
                    if evt:
                        events.append(evt)

                while b"\r" in self.line_buf:
                    line, self.line_buf = self.line_buf.split(b"\r", 1)
                    evt = self.parse_frame(line)
                    if evt:
                        events.append(evt)
        except serial.SerialException as e:
            print(f"[SERIAL] Error: {e}")
        return events

    def render_frame(self, jpg_data, det_info=None):
        """Decode JPEG and overlay detection info. Returns BGR numpy array."""
        try:
            nparr = np.frombuffer(jpg_data, np.uint8)
            frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            if frame is None:
                return None

            h, w = frame.shape[:2]

            # Draw detection box
            if det_info:
                x, y, bw, bh = det_info["x"], det_info["y"], det_info["w"], det_info["h"]
                cv2.rectangle(frame, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
                label = f"cls={det_info['cls']} conf={det_info['conf']}%"
                cv2.putText(frame, label, (x, max(y - 8, 15)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)

            # Draw center crosshair
            cx, cy = w // 2, h // 2
            cv2.line(frame, (cx - 25, cy), (cx + 25, cy), (0, 0, 255), 1)
            cv2.line(frame, (cx, cy - 25), (cx, cy + 25), (0, 0, 255), 1)
            cv2.circle(frame, (cx, cy), 30, (0, 0, 255), 1)

            # FPS overlay
            cv2.putText(frame, f"FPS: {self.fps:.1f}",
                        (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 255, 255), 1)

            # Connection status
            cv2.putText(frame, f"K230D @ {self.port}",
                        (10, 20), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (200, 200, 200), 1)

            return frame
        except Exception as e:
            print(f"[RENDER] Error: {e}")
            return None

    def run(self):
        """Main loop"""
        self.connect()

        if self.record_path:
            fourcc = cv2.VideoWriter_fourcc(*"XVID")
            self.writer = cv2.VideoWriter(
                self.record_path, fourcc, 10.0, (640, 480))

        cv2.namedWindow("Carmer Camera", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Carmer Camera", 800, 500)

        print("[VIEWER] Running. Press ESC or 'q' to quit.")
        print("[VIEWER] Waiting for K230D JPEG frames ($J)...")

        latest_jpg = None
        latest_det = None
        display_frame = None

        try:
            while True:
                events = self.read_serial()

                for evt_type, evt_data in events:
                    if evt_type == "J":
                        latest_jpg = evt_data
                        self.frame_count += 1

                        # FPS calculation
                        now = time.time()
                        self.fps_history.append(now)
                        if len(self.fps_history) > 1:
                            self.fps = len(self.fps_history) / (
                                self.fps_history[-1] - self.fps_history[0])

                        # Render immediately on new JPEG
                        display_frame = self.render_frame(latest_jpg, latest_det)
                        if display_frame is not None and self.writer:
                            self.writer.write(display_frame)

                    elif evt_type == "T":
                        latest_det = evt_data
                        if latest_jpg:
                            display_frame = self.render_frame(latest_jpg, latest_det)

                    elif evt_type == "N":
                        latest_det = None

                    elif evt_type == "text":
                        print(f"[K230D] {evt_data}")

                # Display
                if display_frame is not None:
                    cv2.imshow("Carmer Camera", display_frame)
                    display_frame = None

                # Key handling
                key = cv2.waitKey(1) & 0xFF
                if key == 27 or key == ord("q"):
                    break
                elif key == ord("s"):
                    if latest_jpg:
                        fname = f"snap_{int(time.time())}.jpg"
                        with open(fname, "wb") as f:
                            f.write(latest_jpg)
                        print(f"[SAVE] {fname}")
                elif key == ord(" "):
                    if latest_jpg:
                        display_frame = self.render_frame(latest_jpg, latest_det)

        except KeyboardInterrupt:
            print("\n[EXIT] User interrupt")
        finally:
            self.cleanup()

    def cleanup(self):
        if self.ser:
            self.ser.close()
            print("[SERIAL] Closed")
        if self.writer:
            self.writer.release()
            print(f"[RECORD] Saved to {self.record_path}")
        cv2.destroyAllWindows()
        print("[VIEWER] Stopped.")


def main():
    parser = argparse.ArgumentParser(
        description="Carmer Camera Viewer — K230D USB serial JPEG receiver")
    parser.add_argument("--port", "-p", default=None,
                        help="Serial port (auto-detect if omitted)")
    parser.add_argument("--baud", "-b", type=int, default=115200,
                        help="Baud rate (default: 115200)")
    parser.add_argument("--record", "-r", default=None,
                        help="Record to video file (e.g. output.avi)")
    args = parser.parse_args()

    viewer = CameraViewer(
        port=args.port,
        baudrate=args.baud,
        record_path=args.record,
    )
    viewer.run()


if __name__ == "__main__":
    main()
