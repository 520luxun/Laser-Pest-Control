#!/usr/bin/env python3
"""
Insect Tracker — YOLOv8 detection + UART output to STM32F407.
Usage: python insect_tracker.py --port COM3
Press ESC to quit.
"""
import argparse, time, cv2, serial
from ultralytics import YOLO


class InsectTracker:
    def __init__(self, model_path='yolov8n.pt', serial_port=None,
                 baudrate=115200, camera_id=0, img_w=640, img_h=480,
                 conf_thresh=0.4):
        self.model = YOLO(model_path)
        self.img_w, self.img_h = img_w, img_h
        self.conf_thresh = conf_thresh
        self.serial = None
        self.frame_count = 0
        self.fps = 0.0
        self.fps_timer = time.time()

        if serial_port:
            try:
                self.serial = serial.Serial(serial_port, baudrate, timeout=0.1)
                print(f"[SERIAL] Opened {serial_port} @ {baudrate}")
            except Exception as e:
                print(f"[SERIAL] ERROR: {e}")

        self.cap = cv2.VideoCapture(camera_id)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, img_w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, img_h)
        if not self.cap.isOpened():
            raise RuntimeError(f"Cannot open camera {camera_id}")
        print(f"[CAMERA] {img_w}x{img_h}")

        self.last_no_target_sent = 0

    def send_tracking(self, det):
        """Send $T tracking detection frame (YOLO output). $O is used for motion commands."""
        if not self.serial: return
        frame = f"$T,{det['cls']},{det['x']},{det['y']},{det['w']},{det['h']},{det['conf']}#"
        self.serial.write(frame.encode())
        self.serial.flush()
        if self.frame_count % 30 == 0:
            print(f"[TX] {frame}", end='\r')

    def send_no_target(self):
        if not self.serial: return
        now = time.time()
        if now - self.last_no_target_sent >= 0.5:
            self.serial.write(b"$N#")
            self.serial.flush()
            self.last_no_target_sent = now

    def monitor_loop(self):
        """Monitor mode: display $S status and $E errors from STM32."""
        print("[MONITOR] Listening for $S/$E/$D frames...")
        state_names = ['IDLE', 'TRACKING', 'APPROACH', 'IN_RANGE', 'RETREAT']
        while True:
            if self.serial and self.serial.in_waiting > 0:
                try:
                    line = self.serial.readline().decode('utf-8', errors='ignore').strip()
                    if line.startswith('$S'):
                        parts = line[3:-1].split(',') if line.endswith('#') else line[3:].split(',')
                        if len(parts) >= 3:
                            bat = int(parts[0]) / 1000.0
                            err = int(parts[1])
                            state_idx = int(parts[2]) if len(parts) > 2 else 0
                            state = state_names[state_idx] if state_idx < len(state_names) else '?'
                            print(f"[STS] Battery: {bat:.1f}V  Error: 0x{err:02X}  State: {state}")
                    elif line.startswith('$E'):
                        code = line[3:-1] if line.endswith('#') else line[3:]
                        print(f"[ERR] Error code: 0x{int(code):02X}")
                    elif line.startswith('$D'):
                        msg = line[3:-1] if line.endswith('#') else line[3:]
                        print(f"[DBG] {msg}")
                except Exception as e:
                    print(f"[MONITOR] Parse error: {e}")
            else:
                time.sleep(0.05)
            if cv2.waitKey(1) == 27:
                break
        print("[MONITOR] Stopped.")

    def send_motion(self, v_x, v_y, rot):
        """Send $O omnidirectional motion command (for direct test)."""
        if not self.serial: return
        frame = f"$O,{v_x},{v_y},0,{rot}#"
        self.serial.write(frame.encode())
        self.serial.flush()
        print(f"[TX-MOTION] {frame}")

    def select_best(self, detections):
        valid = [d for d in detections if d['conf'] >= self.conf_thresh * 100]
        return max(valid, key=lambda d: d['w'] * d['h']) if valid else None

    def run(self):
        print("[TRACKER] Running. ESC to quit.")
        while True:
            ret, frame = self.cap.read()
            if not ret: continue
            frame = cv2.resize(frame, (self.img_w, self.img_h))

            results = self.model(frame, verbose=False)
            detections = []

            if results and results[0].boxes:
                boxes = results[0].boxes
                for i in range(len(boxes)):
                    cls_id = int(boxes.cls[i].item())
                    conf   = boxes.conf[i].item()
                    xyxy   = boxes.xyxy[i].cpu().numpy()
                    x1, y1, x2, y2 = xyxy
                    w, h = x2 - x1, y2 - y1
                    cx, cy = int((x1+x2)/2), int((y1+y2)/2)

                    detections.append({
                        'cls': cls_id, 'x': cx, 'y': cy,
                        'w': int(w), 'h': int(h),
                        'conf': int(conf * 100)
                    })

                    cv2.rectangle(frame, (int(x1), int(y1)),
                                  (int(x2), int(y2)), (0, 255, 0), 2)
                    cv2.putText(frame, f"ID{cls_id} {conf:.2f}",
                                (int(x1), int(y1)-5),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)

            best = self.select_best(detections)
            if best:
                self.send_tracking(best)
                cv2.drawMarker(frame, (best['x'], best['y']),
                               (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
                ratio = (best['w'] * best['h']) / 4800.0
                state = "IN_RANGE" if 0.3 <= ratio <= 2.0 else \
                        ("APPROACH" if ratio < 0.3 else "RETREAT")
                cv2.putText(frame, f"Ratio:{ratio:.2f} {state}",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (255, 255, 0), 2)
            else:
                self.send_no_target()

            cv2.drawMarker(frame, (self.img_w//2, self.img_h//2),
                           (255, 0, 0), cv2.MARKER_CROSS, 15, 1)

            self.frame_count += 1
            if self.frame_count % 30 == 0:
                now = time.time()
                self.fps = 30.0 / (now - self.fps_timer)
                self.fps_timer = now
            cv2.putText(frame, f"FPS:{self.fps:.1f}",
                        (10, self.img_h-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,255), 1)

            cv2.imshow('Insect Tracker', frame)
            if cv2.waitKey(1) == 27:
                break

        self.cleanup()

    def cleanup(self):
        if self.serial: self.serial.close()
        if self.cap: self.cap.release()
        cv2.destroyAllWindows()
        print("[TRACKER] Stopped.")


def main():
    parser = argparse.ArgumentParser(description='Insect Tracker')
    parser.add_argument('--port', '-p', default=None, help='Serial port (e.g. COM3)')
    parser.add_argument('--baud', '-b', type=int, default=115200)
    parser.add_argument('--camera', '-c', type=int, default=0, help='Camera device ID')
    parser.add_argument('--model', '-m', default='yolov8n.pt', help='YOLO model path')
    parser.add_argument('--conf', type=float, default=0.4, help='Confidence threshold')
    parser.add_argument('--monitor', action='store_true',
                        help='Monitor mode: display $S/$E frames without tracking')
    args = parser.parse_args()
    tracker = InsectTracker(model_path=args.model, serial_port=args.port,
                            baudrate=args.baud, camera_id=args.camera,
                            conf_thresh=args.conf)

    if args.monitor:
        tracker.monitor_loop()
        return

    tracker.run()


if __name__ == '__main__':
    main()
