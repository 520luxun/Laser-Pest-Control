"""
Carmer K230D -- Insect Detection
================================
GC2093 -> PipeLine -> InsectDetApp -> $T/$N via UART2 -> STM32

Model: insect_det.kmodel (AnchorBaseDet, 6-class bark beetles)
Key fix: PipeLine BEFORE model load (sensor buffers get memory first)
"""

from libs.PipeLine import PipeLine
from libs.AIBase import AIBase
from libs.AI2D import Ai2d
import os, sys, gc, time
from machine import UART
from media.sensor import *
from media.display import *
from media.media import *
import nncase_runtime as nn
import ulab.numpy as np
import aicube

AI_W    = 640
AI_H    = 480
MODEL_W = 640
MODEL_H = 640
UART_BAUD = 115200
UART_TX   = 44
UART_RX   = 45

LABELS  = ["leconte","boerner","armandi","linnaeus","coleoptera","acuminatus"]
ANCHORS = [30,23,21,33,29,43,44,29,41,39,41,68,71,43,59,61,71,72]
STRIDES = [8,16,32]
CONF    = 0.5
NMS     = 0.5
K_MODEL = "/sdcard/insect_det.kmodel"


class InsectDetApp(AIBase):
    def __init__(self, kmodel_path, model_input_size, labels, anchors,
                 confidence_threshold=0.5, nms_threshold=0.5, nms_option=False,
                 strides=[8,16,32], rgb888p_size=[640,480], display_size=[640,480],
                 debug_mode=0):
        super().__init__(kmodel_path, model_input_size, rgb888p_size, debug_mode)
        self.labels = labels
        self.anchors = anchors
        self.strides = strides
        self.confidence_threshold = confidence_threshold
        self.nms_threshold = nms_threshold
        self.nms_option = nms_option
        self.rgb888p_size = [ALIGN_UP(rgb888p_size[0], 16), rgb888p_size[1]]
        self.display_size = [ALIGN_UP(display_size[0], 16), display_size[1]]
        self.ai2d = Ai2d(debug_mode)
        self.ai2d.set_ai2d_dtype(nn.ai2d_format.NCHW_FMT,
                                 nn.ai2d_format.NCHW_FMT,
                                 np.uint8, np.uint8)

    def config_preprocess(self, input_image_size=None):
        ai2d_input_size = input_image_size or self.rgb888p_size
        top, bottom, left, right = self._get_padding()
        self.ai2d.pad([0,0,0,0, top,bottom,left,right], 0, [114,114,114])
        self.ai2d.resize(nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
        self.ai2d.build(
            [1, 3, ai2d_input_size[1], ai2d_input_size[0]],
            [1, 3, self.model_input_size[1], self.model_input_size[0]])

    def postprocess(self, results):
        return aicube.anchorbasedet_post_process(
            results[0], results[1], results[2],
            self.model_input_size, self.rgb888p_size,
            self.strides, len(self.labels),
            self.confidence_threshold, self.nms_threshold,
            self.anchors, self.nms_option)

    def _get_padding(self):
        ratiow = float(self.model_input_size[0]) / self.rgb888p_size[0]
        ratioh = float(self.model_input_size[1]) / self.rgb888p_size[1]
        ratio = min(ratiow, ratioh)
        new_w = int(ratio * self.rgb888p_size[0])
        new_h = int(ratio * self.rgb888p_size[1])
        dw = float(self.model_input_size[0] - new_w) / 2
        dh = float(self.model_input_size[1] - new_h) / 2
        return (int(round(dh - 0.1)), int(round(dh + 0.1)),
                int(round(dw - 0.1)), int(round(dw - 0.1)))


def init_uart2():
    try:
        uart = UART(2, UART_BAUD)
        print("[UART2] TX=IO{} RX=IO{} @{}".format(UART_TX, UART_RX, UART_BAUD))
        return uart
    except Exception as e:
        print("[UART2] FAIL: {}".format(e))
        return None


def main():
    print("")
    print("============================================")
    print("  Carmer K230D -- Bark Beetle Detector")
    print("============================================")
    print("")

    uart2 = init_uart2()

    # 1) PipeLine FIRST -- allocates sensor buffers
    print("[PIPE] Init...")
    gc.collect()
    pl = PipeLine(rgb888p_size=[AI_W, AI_H], display_mode="lcd")
    pl.create()
    print("[PIPE] OK {}x{}".format(AI_W, AI_H))

    # 2) Camera warmup
    print("[CAM] Warmup...")
    for i in range(15):
        pl.get_frame()
    print("[CAM] Warmup OK")

    # 3) Model SECOND -- after sensor buffers are allocated
    print("[AI] Loading {}...".format(K_MODEL))
    for _ in range(5):
        gc.collect()
    det = InsectDetApp(
        kmodel_path=K_MODEL,
        model_input_size=[MODEL_W, MODEL_H],
        labels=LABELS, anchors=ANCHORS,
        confidence_threshold=CONF, nms_threshold=NMS,
        strides=STRIDES,
        rgb888p_size=[AI_W, AI_H],
        display_size=[AI_W, AI_H],
        debug_mode=0,
    )
    det.config_preprocess()
    print("[AI] Ready -- {} classes".format(len(LABELS)))

    # 4) Loop
    print("[SYS] === Loop ===")
    cnt = 0
    last_N = time.ticks_ms()
    t0 = time.ticks_ms()
    skip_inference = True  # Start without inference to verify stability

    while True:
        try:
            img = pl.get_frame()
            cnt += 1

            # Phase 1: just capture 60 frames to verify stability
            if skip_inference:
                if cnt == 60:
                    print("[DBG] 60 frames stable, enabling inference...")
                    skip_inference = False
                res = None
            else:
                res = det.run(img)
                # Free KPU output tensors immediately
                det.results.clear()

            if res:
                bi, ba = 0, 0
                for i, d in enumerate(res):
                    a = (d[4] - d[2]) * (d[5] - d[3])
                    if a > ba:
                        ba, bi = a, i

                d = res[bi]
                cls_id  = int(d[0])
                x1, y1, x2, y2 = int(d[2]), int(d[3]), int(d[4]), int(d[5])
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                w  = x2 - x1
                h  = y2 - y1
                conf_pct = int(d[1] * 100)

                frame = "$T,{},{},{},{},{},{}#".format(
                    cls_id, cx, cy, w, h, conf_pct)
                if uart2:
                    uart2.write(frame)
                last_N = time.ticks_ms()

                if cnt % 30 == 0:
                    elapsed = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
                    fps = cnt / elapsed if elapsed > 0 else 0
                    area = w * h
                    if area < 1500:      dist = "FAR"
                    elif area > 12000:    dist = "NEAR!"
                    else:                dist = "OK"
                    print("[{:4d}] {} ({},{}) {}x{} {}% {} FPS={:.1f}".format(
                        cnt, LABELS[cls_id], cx, cy, w, h, conf_pct, dist, fps))
            else:
                now = time.ticks_ms()
                if time.ticks_diff(now, last_N) > 2000:
                    if uart2:
                        uart2.write(b"$N#")
                    last_N = now
                if cnt % 30 == 0:
                    elapsed = time.ticks_diff(time.ticks_ms(), t0) / 1000.0
                    fps = cnt / elapsed if elapsed > 0 else 0
                    print("[{:4d}] no target  FPS={:.1f}".format(cnt, fps))

            if cnt % 10 == 0:
                gc.collect()

        except KeyboardInterrupt:
            break
        except BaseException as e:
            print("[ERR] {}".format(e))
            time.sleep_ms(100)

    det.deinit()
    pl.destroy()
    print("[SYS] Done.")


if __name__ == "__main__":
    main()
