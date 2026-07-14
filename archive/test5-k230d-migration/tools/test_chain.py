#!/usr/bin/env python3
"""
Carmer Chain Test — 分层测试全链路 K230D→STM32→ESP32

测试层次:
  L1: K230D 串口检测 — 验证 $T/$N 帧输出
  L2: STM32 跟踪引擎 — 发送模拟 $T 帧, 观察 $O 输出
  L3: ESP32 底盘 — 发送 $O 帧, 观察 $S 回传 + 电机动作
  L4: 全链路 — K230D→STM32→ESP32 端到端监控

用法:
  python test_chain.py --test l1 --port COM8           # 测 K230D
  python test_chain.py --test l2 --port-stm COM3       # 测 STM32 跟踪
  python test_chain.py --test l3 --port-esp COM4       # 测 ESP32 底盘
  python test_chain.py --test l4 --port-stm COM3 --port-esp COM4  # 全链路
"""

import argparse, serial, sys, time, threading
from datetime import datetime


def ts():
    return datetime.now().strftime('%H:%M:%S.%f')[:-3]


def open_port(port, baud=115200):
    try:
        s = serial.Serial(port, baud, timeout=0.3)
        print(f"[{ts()}] OPEN {port} @ {baud}")
        return s
    except Exception as e:
        print(f"[{ts()}] FAIL {port}: {e}")
        return None


# ═══════════════════════════════════════════════════════
#  L1: K230D 串口检测
# ═══════════════════════════════════════════════════════
def test_l1(port):
    """Connect to K230D USB serial, verify $T/$N output"""
    s = open_port(port)
    if not s: return False

    print(f"\n{'='*60}")
    print(" L1: K230D Vision Output Test")
    print(f"{'='*60}")
    print(" Watching for $T (detection) and $N (no-target) frames...")
    print(" Move an object in front of GC2093 to trigger detection.\n")

    buf = b""
    frames = 0
    t0 = time.time()
    try:
        while time.time() - t0 < 30:
            if s.in_waiting:
                chunk = s.read(s.in_waiting)
                buf += chunk
                while b"\n" in buf or b"\r" in buf:
                    for sep in [b"\n", b"\r"]:
                        if sep in buf:
                            line, buf = buf.split(sep, 1)
                            line = line.strip()
                            if not line: break
                            try:
                                s_line = line.decode("ascii", errors="replace")
                            except:
                                break
                            if s_line.startswith("$T,"):
                                parts = s_line[3:].rstrip("#").split(",")
                                if len(parts) >= 6:
                                    print(f"  [DET] cls={parts[0]} "
                                          f"pos=({parts[1]},{parts[2]}) "
                                          f"{parts[3]}x{parts[4]} "
                                          f"conf={parts[5]}%")
                                    frames += 1
                            elif s_line.startswith("$N#"):
                                print(f"  [NOP] no target")
                                frames += 1
                            elif s_line.startswith("[SYS]") or \
                                 s_line.startswith("[AI]") or \
                                 s_line.startswith("[CAM]"):
                                print(f"  [LOG] {s_line}")
                            elif s_line and not s_line.startswith("["):
                                print(f"  [LOG] {s_line[:100]}")
                            break
            else:
                time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        s.close()

    print(f"\n[{'PASS' if frames > 0 else 'WARN'}] L1: {frames} frames in {time.time()-t0:.1f}s")
    return frames > 0


# ═══════════════════════════════════════════════════════
#  L2: STM32 跟踪引擎测试
# ═══════════════════════════════════════════════════════
def test_l2(port_stm, port_esp=None):
    """Send simulated $T to STM32 USART2, monitor $O on USART1"""
    stm = open_port(port_stm)
    esp = open_port(port_esp) if port_esp else None
    if not stm: return False

    print(f"\n{'='*60}")
    print(" L2: STM32 Tracking Engine Test")
    print(f"{'='*60}")
    print(" Sending simulated $T frames → STM32 USART2")
    if esp:
        print(" Monitoring $O/$S on ESP32 side\n")
    else:
        print(" (Check STM32 LED pattern: slow blink=TRACKING, solid=IN_RANGE)\n")

    esp_buf = b""
    running = [True]

    def read_esp():
        if not esp: return
        nonlocal esp_buf
        while running[0]:
            try:
                if esp.in_waiting:
                    esp_buf += esp.read(esp.in_waiting)
                    while b"\n" in esp_buf:
                        line, esp_buf = esp_buf.split(b"\n", 1)
                        line = line.strip()
                        if line:
                            try:
                                s = line.decode("ascii", errors="replace")
                                if s.startswith("$O,"):
                                    parts = s[3:].rstrip("#").split(",")
                                    vx, vy, vz, rot = parts if len(parts)==4 else (s,)*4
                                    print(f"  [→ESP] vx={vx} vy={vy} rot={rot}")
                                elif s.startswith("$S,"):
                                    print(f"  [←ESP] STATUS {s[3:]}")
                            except:
                                pass
            except:
                pass
            time.sleep(0.01)

    t = threading.Thread(target=read_esp, daemon=True)
    t.start()

    scenarios = [
        (100, 240, 60, 60,  "LEFT edge → chassis should rotate right"),
        (200, 240, 80, 80,  "LEFT-MID → proportional rotation"),
        (320, 240, 80, 60,  "CENTER → IN_RANGE, no motion"),
        (500, 200, 90, 70,  "RIGHT edge → chassis should rotate left"),
        (320, 240, 20, 20,  "TINY → APPROACH, forward"),
        (320, 240, 200, 200,"HUGE → RETREAT, backward"),
    ]

    try:
        for x, y, w, h, desc in scenarios:
            frame = f"$T,0,{x},{y},{w},{h},75#\n"
            stm.write(frame.encode())
            stm.flush()
            print(f"  [TX] $T,0,{x},{y},{w},{h},75# ← {desc}")
            time.sleep(1.5)
        stm.write(b"$N#\n")
        stm.flush()
        print(f"  [TX] $N# ← simulate lost target")
        time.sleep(2)
    except KeyboardInterrupt:
        pass
    finally:
        running[0] = False
        t.join(timeout=1)
        stm.close()
        if esp: esp.close()

    print(f"\n[PASS] L2 complete")
    return True


# ═══════════════════════════════════════════════════════
#  L3: ESP32 底盘测试
# ═══════════════════════════════════════════════════════
def test_l3(port_esp):
    """Send $O to ESP32, verify $S response and motor movement"""
    s = open_port(port_esp)
    if not s: return False

    print(f"\n{'='*60}")
    print(" L3: ESP32 Chassis Test")
    print(f"{'='*60}")
    print(" ⚠️  Ensure motors are clear to spin!\n")

    cmds = [
        (b"$O,0,0,0,0#\n",   "STOP"),
        (b"$O,300,0,0,0#\n",  "FORWARD slow"),
        (b"$O,0,0,0,0#\n",    "STOP"),
        (b"$O,-300,0,0,0#\n", "BACKWARD slow"),
        (b"$O,0,0,0,0#\n",    "STOP"),
        (b"$O,0,0,0,200#\n",  "ROTATE CW (mecanum spin)"),
        (b"$O,0,0,0,0#\n",    "STOP"),
        (b"$O,0,200,0,0#\n",  "STRAFE RIGHT (mecanum lateral)"),
        (b"$O,0,0,0,0#\n",    "STOP"),
    ]

    buf = b""
    for cmd, desc in cmds:
        print(f"  [TX] {cmd.decode().strip():30s} ← {desc}")
        s.write(cmd)
        s.flush()
        time.sleep(0.8)
        while s.in_waiting:
            buf += s.read(s.in_waiting)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.strip()
                if line:
                    try:
                        print(f"  [RX] {line.decode('ascii', errors='replace')}")
                    except:
                        pass
            time.sleep(0.05)

    s.write(b"$O,0,0,0,0#\n")
    s.flush()
    s.close()
    print(f"\n[PASS] L3 complete — verify motors moved correctly")
    return True


# ═══════════════════════════════════════════════════════
#  L4: 全链路监控
# ═══════════════════════════════════════════════════════
def test_l4(port_stm, port_esp):
    """Monitor both K230D→STM and STM↔ESP links simultaneously"""
    stm_rx = open_port(port_stm) if port_stm else None
    stm_tx = open_port(port_esp) if port_esp else None

    if not stm_rx and not stm_tx:
        print("[FAIL] No ports available")
        return False

    print(f"\n{'='*60}")
    print(" L4: Full Chain Live Monitor")
    print(f"{'='*60}")
    print(f" K230D → STM32: {port_stm if stm_rx else '(skip)'}")
    print(f" STM32 ↔ ESP32: {port_esp if stm_tx else '(skip)'}")
    print("\n Real-time:\n")

    running = [True]
    buf_rx, buf_tx = [], []

    def read_port(label, ser, buf_list):
        while running[0]:
            try:
                if ser and ser.in_waiting:
                    chunk = ser.read(ser.in_waiting)
                    for b in chunk:
                        buf_list.append(b)
                        if b == ord('#'):
                            frame = bytes(buf_list)
                            buf_list.clear()
                            try:
                                s = frame.decode("ascii", errors="replace")
                                if s.startswith("$T,"):
                                    p = s[3:].split(",")
                                    print(f"  [{label}] DET cls={p[0]} pos=({p[1]},{p[2]}) {p[3]}x{p[4]}")
                                elif s.startswith("$O,"):
                                    p = s[3:].split(",")
                                    print(f"  [{label}] CMD vx={p[0]} vy={p[1]} rot={p[3]}")
                                elif s.startswith("$S,"):
                                    print(f"  [{label}] STS {s[3:]}")
                                elif s.startswith("$N"):
                                    print(f"  [{label}] NOP")
                            except:
                                pass
                    if len(buf_list) > 1024:
                        buf_list.clear()
            except:
                pass
            time.sleep(0.01)

    t1 = threading.Thread(target=read_port, args=("K→S", stm_rx, buf_rx), daemon=True)
    t2 = threading.Thread(target=read_port, args=("S↔E", stm_tx, buf_tx), daemon=True)
    t1.start(); t2.start()

    try:
        print(" Press Ctrl+C to stop\n")
        while True: time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        running[0] = False
        t1.join(timeout=1); t2.join(timeout=1)
        if stm_rx: stm_rx.close()
        if stm_tx: stm_tx.close()

    print(f"\n[PASS] L4 monitor complete")
    return True


# ═══════════════════════════════════════════════════════
def main():
    p = argparse.ArgumentParser(description="Carmer Chain Test Tool")
    p.add_argument("--test", "-t", choices=["l1","l2","l3","l4"], default="l4")
    p.add_argument("--port", "-p", default=None, help="Port for L1 (K230D USB)")
    p.add_argument("--port-stm", default=None, help="STM32 USART2 port ($T in)")
    p.add_argument("--port-esp", default=None, help="ESP32 UART2 port ($O out + $S in)")
    args = p.parse_args()

    tests = {
        "l1": lambda: test_l1(args.port or args.port_stm or "COM8"),
        "l2": lambda: test_l2(args.port_stm or "COM3", args.port_esp),
        "l3": lambda: test_l3(args.port_esp or "COM4"),
        "l4": lambda: test_l4(args.port_stm, args.port_esp),
    }
    tests[args.test]()


if __name__ == "__main__":
    main()
