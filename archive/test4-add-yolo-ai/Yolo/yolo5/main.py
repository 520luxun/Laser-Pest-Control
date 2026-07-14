###############################################################################
# K230D YOLOv5 目标检测 — 统一生产版
# =====================================
# 平台: 正点原子 K230D BOX (ATK-DNK230D), CanMV v1.3, nncase v2.9.0
# 模型: 自动选择 best.kmodel(昆虫) 或 person_detect_yolov5n.kmodel(人体)
#
# 功能:
#   1. UART2 → STM32 $T/$N 帧 (IO44→TX, IO45→RX @115200)
#   2. USB串口 → 位置文字反馈 (左/右/上/下/远近)
#   3. 定时自动截图 → /sdcard/live.jpg (实时预览)
#   4. KEY0 → SD卡截图 /sdcard/snap_N.jpg
#
# 协议:
#   → STM32:  $T,cls,x,y,w,h,conf#  /  $N#
#   ← PC:     $C,track,param,val#    (配置指令)
#
# 查看画面: CanMV IDE 文件浏览器打开 /sdcard/live.jpg
#
# 连接:
#   K230D UART2_TX (IO44) → STM32F407 PA3 (USART2_RX)
#   K230D UART2_RX (IO45) → STM32F407 PA2 (USART2_TX)
###############################################################################

from libs.YOLO import YOLOv5
from media.sensor import *
from media.media import *
import nncase_runtime as nn
import gc, os, sys
import utime as time
from machine import UART, FPIOA, Pin

# ============================================================
# 0. 配置区 (部署前修改这里)
# ============================================================

# --- 模型配置 ---
KMODEL_INSECT  = "/sdcard/best.kmodel"                   # 昆虫YOLOv5n (需nncase v2.9导出)
KMODEL_PERSON  = "/sdcard/examples/kmodel/person_detect_yolov5n.kmodel"
LABELS_INSECT  = ["fly", "mosquito"]
LABELS_PERSON  = ["person"]
MODEL_W  = 640
MODEL_H  = 640
CONF     = 0.35
NMS      = 0.45
MAX_BOX  = 10

# --- 摄像头 ---
# GC2093 sensor: single-channel 640x480 RGB888P
CAM_W, CAM_H = 640, 480

# --- 功能开关 ---
UART2_ENABLE    = True            # STM32串口通信
FEEDBACK_ENABLE = True            # USB串口位置文字反馈
AUTO_SNAP_ENABLE = True           # 定时自动截图到 /sdcard/live.jpg
SNAPSHOT_ENABLE = True            # KEY0 SD卡截图

# --- 自动截图参数 ---
AUTO_SNAP_EVERY_N = 20           # 每N帧更新一次 live.jpg
SNAP_QUALITY = 50                 # live.jpg JPEG质量

# --- 串口 ---
UART_BAUD  = 115200
UART2_TX   = 44
UART2_RX   = 45
HB_MS      = 2000               # 无目标心跳间隔


# ============================================================
# 1. 自动模型选择
# ============================================================

def auto_select_model():
    """检测SD卡上可用的模型, 返回 (kmodel_path, labels)"""
    try:
        if KMODEL_INSECT in os.listdir("/sdcard/"):
            print("[MODEL] Using insect detection: %s" % KMODEL_INSECT)
            return KMODEL_INSECT, LABELS_INSECT
    except:
        pass
    print("[MODEL] Using person detection: %s" % KMODEL_PERSON)
    return KMODEL_PERSON, LABELS_PERSON


# ============================================================
# 2. 位置文字描述
# ============================================================

def describe_position(cx, cy, w, h, iw, ih):
    """返回目标位置和距离的中文描述"""
    fx, fy = float(cx) / iw, float(cy) / ih
    pct = int(float(w * h) / (iw * ih) * 100)

    if fx < 0.20:     hp = "←←左"
    elif fx < 0.38:   hp = "←偏左"
    elif fx < 0.62:   hp = "◎正中"
    elif fx < 0.80:   hp = "偏右→"
    else:             hp = "右→→"

    if fy < 0.20:     vp = "上"
    elif fy < 0.38:   vp = "偏上"
    elif fy < 0.62:   vp = "中"
    elif fy < 0.80:   vp = "偏下"
    else:             vp = "下"

    if pct < 3:       dp = "太远↑↑"
    elif pct < 8:     dp = "稍远↑"
    elif pct < 35:    dp = "距离✓"
    elif pct < 60:    dp = "稍近↓"
    else:             dp = "太近↓↓"

    return "%s %s %%%d %s" % (hp, vp, pct, dp)


# ============================================================
# 3. 帧格式化
# ============================================================

def select_best(res):
    """从检测结果中选面积最大的目标.
    res[0]=boxes, res[1]=classes, res[2]=scores (来自 YOLOv5.postprocess)"""
    if not res or len(res) == 0 or len(res[0]) == 0:
        return None
    boxes = res[0]
    clses = res[1]
    scors = res[2]
    best_i = max(range(len(boxes)), key=lambda i: scors[i])
    return (boxes[best_i], clses[best_i], scors[best_i])


def build_T_frame(best, ai_w, ai_h):
    """构建 $T,cls,x,y,w,h,conf# 帧"""
    box, cls_id, sc = best
    x, y, w, h = map(lambda v: max(0, int(round(float(v)))), box)
    w = max(1, min(w, ai_w - x))
    h = max(1, min(h, ai_h - y))
    conf = max(0, min(100, int(sc * 100)))
    return "$T,%d,%d,%d,%d,%d,%d#" % (cls_id, x, y, w, h, conf)




# ============================================================
# 4. JPEG缩略图生成 (在检测结果上画框)
# ============================================================

def draw_detections(img, results, labels):
    """在图像上叠加检测框和十字准星"""
    try:
        if results and len(results[0]) > 0:
            for i in range(len(results[0])):
                x, y, w, h = map(lambda v: int(round(float(v))), results[0][i])
                cls_id = results[1][i]
                sc = results[2][i]
                img.draw_rectangle(x, y, w, h, color=(0, 255, 0), thickness=3)
                label = labels[cls_id] if cls_id < len(labels) else "?"
                img.draw_string_advanced(x, max(y - 20, 0), 24,
                    "%s %.2f" % (label, sc), color=(0, 255, 0))
        # 画十字准星
        cw, ch = img.width() // 2, img.height() // 2
        img.draw_line(cw - 20, ch, cw + 20, ch, color=(255, 0, 0), thickness=1)
        img.draw_line(cw, ch - 20, cw, ch + 20, color=(255, 0, 0), thickness=1)
    except:
        pass
    return img


# ============================================================
# 5. 主程序
# ============================================================

KMODEL, LABELS = auto_select_model()

print("=" * 50)
print("K230D Target Detector v3.0")
print("Model: %s" % KMODEL)
print("Classes: %s (nc=%d)" % (str(LABELS), len(LABELS)))
print("AI: %dx%d  Sensor: %dx%d" % (MODEL_W, MODEL_H, CAM_W, CAM_H))
feats = []
if UART2_ENABLE:       feats.append("UART2")
if FEEDBACK_ENABLE:    feats.append("Feedback")
if AUTO_SNAP_ENABLE:   feats.append("AutoSnap->live.jpg")
if SNAPSHOT_ENABLE:    feats.append("Snapshot")
print("Features: %s" % ", ".join(feats))
print("=" * 50)

# ---- 1. UART2 ----
uart2 = None
if UART2_ENABLE:
    print("[1/5] UART2...")
    fpioa = FPIOA()
    fpioa.set_function(UART2_TX, FPIOA.UART2_TXD)
    fpioa.set_function(UART2_RX, FPIOA.UART2_RXD)
    uart2 = UART(UART.UART2, baudrate=UART_BAUD,
                 bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                 stop=UART.STOPBITS_ONE)
    print("  IO%d->TX IO%d->RX @%d" % (UART2_TX, UART2_RX, UART_BAUD))
else:
    print("[1/5] UART2 SKIP")

# ---- 2. KEY0 ----
key0 = None
snap_idx = 0
if SNAPSHOT_ENABLE:
    print("[2/5] KEY0...")
    fpioa.set_function(34, FPIOA.GPIO34)
    key0 = Pin(34, Pin.IN, Pin.PULL_UP)
    print("  Press to save /sdcard/snap_N.jpg")
else:
    print("[2/5] KEY0 SKIP")

# ---- 3. Camera (single-channel, headless) ----
print("[3/5] Camera...")
try:
    MediaManager.deinit()
except:
    pass

sensor_dev = Sensor(fps=30)
sensor_dev.reset()
sensor_dev.set_framesize(w=CAM_W, h=CAM_H)
sensor_dev.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR)
MediaManager.init()
sensor_dev.run()
print("  %dx%d RGB888P OK" % (CAM_W, CAM_H))

# ---- 4. Model ----
print("[4/5] Model...")
nn.shrink_memory_pool()       # free NPU memory before loading kmodel
detector = YOLOv5(
    task_type="detect", mode="video",
    kmodel_path=KMODEL, labels=LABELS,
    rgb888p_size=[CAM_W, CAM_H],
    model_input_size=[MODEL_W, MODEL_H],
    display_size=[CAM_W, CAM_H],
    conf_thresh=CONF, nms_thresh=NMS,
    max_boxes_num=MAX_BOX,
)
detector.config_preprocess()
print("  OK")

# ---- 5. Ready ----
print("[5/5] Ready!")
print("=" * 50)
print("USB Serial: text feedback (use CanMV IDE)")
if UART2_ENABLE:
    print("UART2:      $T/$N -> STM32")
if AUTO_SNAP_ENABLE:
    print("AutoSnap:   /sdcard/live.jpg (open in IDE to preview)")
if SNAPSHOT_ENABLE:
    print("KEY0:       snapshot -> /sdcard/snap_N.jpg")
print("=" * 50)

# ---- Main loop ----
fc = 0
last_det_ms = time.ticks_ms()
last_stat_ms = time.ticks_ms()
last_key_ms = time.ticks_ms()
stat_fc = 0
total_inf = 0

try:
    while True:
        os.exitpoint()

        # 取帧
        img = sensor_dev.snapshot()

        # 推理
        t0 = time.ticks_ms()
        res = detector.run(img.to_numpy_ref())
        t1 = time.ticks_ms()
        total_inf += time.ticks_diff(t1, t0)
        fc += 1
        stat_fc += 1

        # 检测结果处理
        best = select_best(res)
        now = time.ticks_ms()

        if best:
            # UART2 -> STM32
            if UART2_ENABLE and uart2:
                uart2.write(build_T_frame(best, CAM_W, CAM_H))
            last_det_ms = now

            # USB text feedback
            if FEEDBACK_ENABLE and fc % 20 == 0:
                box, cls_id, sc = best
                x, y, w, h = map(int, box)
                cx, cy = x + w//2, y + h//2
                info = describe_position(cx, cy, w, h, CAM_W, CAM_H)
                label = LABELS[cls_id] if cls_id < len(LABELS) else "?"
                print("[%d] %s (%d,%d) %dx%d sc=%.2f  %s" %
                      (fc, label, cx, cy, w, h, sc, info))
        else:
            # No target heartbeat
            if UART2_ENABLE and uart2:
                if time.ticks_diff(now, last_det_ms) > HB_MS:
                    uart2.write("$N#")
                    last_det_ms = now
            if FEEDBACK_ENABLE and fc % 40 == 0:
                print("[%d] no target" % fc)

        # Auto-snapshot to /sdcard/live.jpg (realtime preview)
        if AUTO_SNAP_ENABLE and fc % AUTO_SNAP_EVERY_N == 0:
            try:
                draw_detections(img, res, LABELS)
                img.compress(quality=SNAP_QUALITY)
                img.save("/sdcard/live.jpg")
            except:
                pass

        # KEY0 snapshot
        if SNAPSHOT_ENABLE and key0 and key0.value() == 0:
            if time.ticks_diff(now, last_key_ms) > 500:
                last_key_ms = now
                try:
                    draw_detections(img, res, LABELS)
                    fname = "/sdcard/snap_%d.jpg" % snap_idx
                    img.compress(quality=80)
                    img.save(fname)
                    print("[SNAP] %s" % fname)
                    snap_idx += 1
                except Exception as e:
                    print("[SNAP ERR]", e)

        # FPS stats (every 2s)
        if time.ticks_diff(now, last_stat_ms) >= 2000:
            fps = stat_fc * 1000.0 / max(time.ticks_diff(now, last_stat_ms), 1)
            avg_inf = total_inf / max(stat_fc, 1)
            print("[STAT] FPS=%.1f  inf=%.0fms  mem=%d" %
                  (fps, avg_inf, gc.mem_free()))
            stat_fc = 0
            total_inf = 0
            last_stat_ms = now

        # Periodic GC
        if fc % 10 == 0:
            gc.collect()

except KeyboardInterrupt:
    print("\n[EXIT] User interrupt")
except Exception as e:
    print("[FATAL] %s" % str(e))
    sys.print_exception(e)
finally:
    print("[CLEANUP] Shutting down...")
    try:
        detector.deinit()
    except:
        pass
    try:
        sensor_dev.stop()
        MediaManager.deinit()
    except:
        pass
    print("[CLEANUP] Done")
