###############################################################################
# K230D 检测 — 串口反馈 + SD卡截图 + UART2
# USB串口: 实时打印目标位置(左/右/上/下/远近)
# UART2:   $T帧 → STM32
# KEY0:    按一次 → 保存截图 /sdcard/snap.jpg (插入电脑查看)
###############################################################################

from libs.YOLO import YOLOv5
from media.sensor import *
from media.media import *
import gc, os, sys
import utime as time
from machine import UART, FPIOA, Pin

KMODEL  = "/sdcard/examples/kmodel/person_detect_yolov5n.kmodel"
LABELS  = ["person"]
MW, MH  = 640, 640
CONF    = 0.35
NMS     = 0.45
HB_MS   = 2000
UART_BAUD = 115200
UART2_TX  = 44
UART2_RX  = 45
AI_W, AI_H = 1280, 720

def desc(cx, cy, w, h):
    """位置+距离文字描述"""
    fx, fy = float(cx)/AI_W, float(cy)/AI_H
    pct = int(float(w*h)/(AI_W*AI_H)*100)
    if fx < 0.25:     hp = "←←左"
    elif fx < 0.40:   hp = "←偏左"
    elif fx < 0.60:   hp = "◎正中"
    elif fx < 0.75:   hp = "偏右→"
    else:             hp = "右→→"
    if fy < 0.25:     vp = "上"
    elif fy < 0.40:   vp = "偏上"
    elif fy < 0.60:   vp = "中"
    elif fy < 0.75:   vp = "偏下"
    else:             vp = "下"
    if pct < 5:       dp = "太远↑↑"
    elif pct < 10:    dp = "稍远↑"
    elif pct < 40:    dp = "距离✓"
    elif pct < 70:    dp = "稍近↓"
    else:             dp = "太近↓↓"
    return "%s %s %%%d %s" % (hp, vp, pct, dp)

print("=" * 50)
print("K230D Detector + Feedback")
print("Model:", KMODEL)
print("=" * 50)

# UART2
print("[1/4] UART2...")
fpioa = FPIOA()
fpioa.set_function(UART2_TX, FPIOA.UART2_TXD)
fpioa.set_function(UART2_RX, FPIOA.UART2_RXD)
uart2 = UART(UART.UART2, baudrate=UART_BAUD,
             bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
             stop=UART.STOPBITS_ONE)

# KEY0
fpioa.set_function(34, FPIOA.GPIO34)
key0 = Pin(34, Pin.IN, Pin.PULL_UP)
print("  KEY0: 按一下截图到SD卡")

# Camera
print("[2/4] Camera...")
try: MediaManager.deinit()
except: pass
s = Sensor(fps=30); s.reset()
s.set_framesize(w=AI_W, h=AI_H, chn=CAM_CHN_ID_2)
s.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)
MediaManager.init(); s.run()

# YOLO
print("[3/4] Model...")
det = YOLOv5(
    task_type="detect", mode="video",
    kmodel_path=KMODEL, labels=LABELS,
    rgb888p_size=[AI_W, AI_H], model_input_size=[MW, MH],
    display_size=[AI_W, AI_H],
    conf_thresh=CONF, nms_thresh=NMS, max_boxes_num=10,
)
det.config_preprocess()
print("  OK")
print("=" * 50)
print("USB串口: 实时位置提示")
print("UART2:   $T → STM32")
print("KEY0:    截图 → /sdcard/snap.jpg")
print("=" * 50)

fc = 0
last_det = time.ticks_ms()
last_key = time.ticks_ms()
snap_idx = 0

try:
    while True:
        os.exitpoint()
        img = s.snapshot(chn=CAM_CHN_ID_2)
        res = det.run(img.to_numpy_ref())
        fc += 1

        if res and len(res[0]) > 0:
            best_i = max(range(len(res[0])), key=lambda i: res[2][i])
            x, y, w, h = map(int, res[0][best_i])
            sc = res[2][best_i]
            cls_id = res[1][best_i]

            # UART2 → STM32
            uart2.write("$T,%d,%d,%d,%d,%d,%d#" %
                        (cls_id, x, y, w, h, int(sc*100)))
            last_det = time.ticks_ms()

            # USB串口反馈
            if fc % 20 == 0:
                cx, cy = x + w//2, y + h//2
                info = desc(cx, cy, w, h)
                print("[%d] (%d,%d) %dx%d sc=%.2f  %s" %
                      (fc, cx, cy, w, h, sc, info))
        else:
            now = time.ticks_ms()
            if time.ticks_diff(now, last_det) > HB_MS:
                uart2.write("$N#"); last_det = now
            if fc % 40 == 0:
                print("[%d] 无目标" % fc)

        # KEY0截图
        if key0.value() == 0:
            now = time.ticks_ms()
            if time.ticks_diff(now, last_key) > 500:
                last_key = now
                try:
                    # 用chn0拍一张(需要chn0也被配置)
                    fname = "/sdcard/snap_%d.jpg" % snap_idx
                    img.compress(quality=80)
                    img.save(fname)
                    print("[SNAP] 已保存: %s" % fname)
                    snap_idx += 1
                except Exception as e:
                    print("[SNAP ERR]", e)

except KeyboardInterrupt: pass
except Exception as e:
    print("ERR:", e); sys.print_exception(e)
finally:
    s.stop(); MediaManager.deinit()
    print("END")
