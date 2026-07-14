###############################################################################
# K230D 检测 — 生产版 (UART2 → STM32, 匹配 protocol.c)
# =====================================================
# 输出协议: $T,cls,x,y,w,h,conf#  /  $N#
# UART2: IO44→TX(STM32 PA3)  IO45→RX(STM32 PA2)  @115200
#
# 当前用官方person模型验证流程, best.kmodel需nncase v2.9.0重导出
###############################################################################

from media.sensor import *
from media.media import *
import nncase_runtime as nn
import ulab.numpy as np
import gc, os, sys
import utime as time
from machine import UART, FPIOA

# ================================================================
# 模型配置 (切换模型只需改这里)
# ================================================================
# KMODEL  = "/sdcard/best.kmodel"       # 你的昆虫模型(需nncase v2.9重导出)
KMODEL  = "/sdcard/examples/kmodel/person_detect_yolov5n.kmodel"
LABELS  = ["fly", "mosquito"]
NC      = len(LABELS)
MW, MH  = 640, 640

# ================================================================
# 通用配置
# ================================================================
SW, SH  = 1920, 1080      # 摄像头
CONF    = 0.35             # 置信度阈值
HB_MS   = 2000             # 无目标心跳间隔(ms)
UART_BAUD = 115200
UART2_TX  = 44
UART2_RX  = 45
DBG_EVERY = 60             # 每N帧打印一次状态


def sig(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -15.0, 15.0)))


def init_camera():
    try: MediaManager.deinit()
    except: pass
    s = Sensor(fps=30); s.reset()
    s.set_framesize(w=SW, h=SH)
    s.set_pixformat(PIXEL_FORMAT_YUV_SEMIPLANAR_420)
    s.set_framesize(w=SW, h=SH, chn=CAM_CHN_ID_2)
    s.set_pixformat(PIXEL_FORMAT_RGB_888_PLANAR, chn=CAM_CHN_ID_2)
    MediaManager.init(); s.run()
    return s


def init_model(path):
    k = nn.kpu(); k.load_kmodel(path)
    a = nn.ai2d()
    a.set_dtype(nn.ai2d_format.NCHW_FMT, nn.ai2d_format.NCHW_FMT,
                np.uint8, np.uint8)
    a.set_resize_param(True, nn.interp_method.tf_bilinear,
                       nn.interp_mode.half_pixel)
    b = a.build([1, 3, SH, SW], [1, 3, MH, MW])
    return k, b


def detect(kpu, bld, img, xs, ys):
    """返回 (best_score, [x,y,w,h]) 或 (0, None)"""
    inp = nn.from_numpy(img.to_numpy_ref())
    out = nn.from_numpy(np.zeros((1, 3, MH, MW), dtype=np.uint8))
    bld.run(inp, out)
    kpu.set_input_tensor(0, out)
    kpu.run()

    best_sc, best_det = 0.0, None
    for h in range(kpu.outputs_size()):
        raw = kpu.get_output_tensor(h).to_numpy()
        H = raw.shape[1]; C = raw.shape[3]
        d = raw.reshape((H * H, C))
        for a in range(3):
            off = a * 6
            cx    = d[:, off + 0] * MW
            cy    = d[:, off + 1] * MH
            bw    = d[:, off + 2] * MW
            bh    = d[:, off + 3] * MH
            score = sig(d[:, off + 4])

            mx = float(np.max(score))
            if mx > best_sc:
                best_sc = mx
                bi = int(np.argmax(score))
                x1 = int((float(cx[bi]) - 0.5*float(bw[bi])) * xs)
                y1 = int((float(cy[bi]) - 0.5*float(bh[bi])) * ys)
                wp = int(float(bw[bi]) * xs)
                hp = int(float(bh[bi]) * ys)
                x1 = max(0, min(x1, SW-1))
                y1 = max(0, min(y1, SH-1))
                wp = max(1, min(wp, SW-x1))
                hp = max(1, min(hp, SH-y1))
                best_det = [x1, y1, wp, hp]
    return best_sc, best_det


def send_frame(uart, cls_id, det, sc):
    f = "$T,%d,%d,%d,%d,%d,%d#" % (
        cls_id, det[0], det[1], det[2], det[3], int(sc*100))
    uart.write(f)
    return f


def send_n(uart):
    uart.write("$N#")


# ================================================================
# main
# ================================================================
print("=" * 40)
print("K230D Detector")
print("Model:", KMODEL)
print("Classes:", LABELS)
print("=" * 40)

# UART2
print("[1/3] UART2...")
fpioa = FPIOA()
fpioa.set_function(UART2_TX, FPIOA.UART2_TXD)
fpioa.set_function(UART2_RX, FPIOA.UART2_RXD)
uart2 = UART(UART.UART2, baudrate=UART_BAUD,
             bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
             stop=UART.STOPBITS_ONE)
print("  IO%d→TX IO%d→RX @%d" % (UART2_TX, UART2_RX, UART_BAUD))

# Camera
print("[2/3] Camera...")
sensor_dev = init_camera()
print("  OK")

# Model
print("[3/3] Model...")
kpu, builder = init_model(KMODEL)
print("  OK")

# Loop
print("Running...")
xs = float(SW) / MW
ys = float(SH) / MH
fc = 0
last_det = time.ticks_ms()

try:
    while True:
        os.exitpoint()
        img = sensor_dev.snapshot(chn=CAM_CHN_ID_2)
        sc, det = detect(kpu, builder, img, xs, ys)
        fc += 1

        if sc > CONF and det:
            send_frame(uart2, 0, det, sc)
            last_det = time.ticks_ms()
        else:
            now = time.ticks_ms()
            if time.ticks_diff(now, last_det) > HB_MS:
                send_n(uart2)
                last_det = now

        if fc % DBG_EVERY == 0:
            print("f=%d max=%.3f mem=%d" % (fc, sc, gc.mem_free()))
        gc.collect()

except KeyboardInterrupt:
    pass
except Exception as e:
    print("ERR:", e); sys.print_exception(e)
finally:
    sensor_dev.stop()
    MediaManager.deinit()
    print("END")
