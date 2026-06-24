#include "blob_tracker.h"
#include <string.h>

static BlobConfig_t g_cfg;
static uint8_t      g_ready = 0;

/* Previous frame luma for motion detection (QQVGA = 19.2KB) */
static uint8_t g_prev_luma[160 * 120];
static uint16_t g_prev_w = 0, g_prev_h = 0;

void blob_tracker_init(const BlobConfig_t *cfg)
{
    if (cfg) memcpy(&g_cfg, cfg, sizeof(BlobConfig_t));
    memset(g_prev_luma, 0, sizeof(g_prev_luma));
    g_prev_w = 0;
    g_prev_h = 0;
    g_ready = 1;
}

void blob_tracker_set_config(const BlobConfig_t *cfg)
{
    if (cfg) memcpy(&g_cfg, cfg, sizeof(BlobConfig_t));
}

uint8_t blob_tracker_is_ready(void) { return g_ready; }

/* Fast RGB565 → HSV. Returns 0-255 per channel */
static void rgb565_to_hsv(uint16_t rgb, uint8_t *h, uint8_t *s, uint8_t *v)
{
    int32_t r = ((rgb >> 11) & 0x1F) * 255 / 31;
    int32_t g = ((rgb >> 5)  & 0x3F) * 255 / 63;
    int32_t b = (rgb & 0x1F) * 255 / 31;

    int32_t max = r, min = r;
    if (g > max) max = g; if (b > max) max = b;
    if (g < min) min = g; if (b < min) min = b;
    int32_t delta = max - min;

    *v = (uint8_t)max;
    if (delta == 0) { *h = 0; *s = 0; return; }

    *s = (uint8_t)(delta * 255 / max);

    int32_t hue;
    if (max == r)      hue = 60 * (g - b) / delta;
    else if (max == g) hue = 60 * (b - r) / delta + 120;
    else               hue = 60 * (r - g) / delta + 240;

    if (hue < 0) hue += 360;
    *h = (uint8_t)(hue * 255 / 360);
}

/* Extract luma from RGB565: Y = 0.299R + 0.587G + 0.114B */
static uint8_t rgb565_to_luma(uint16_t rgb)
{
    int32_t r = ((rgb >> 11) & 0x1F) * 255 / 31;
    int32_t g = ((rgb >> 5)  & 0x3F) * 255 / 63;
    int32_t b = (rgb & 0x1F) * 255 / 31;
    return (uint8_t)((299 * r + 587 * g + 114 * b) / 1000);
}

/*
 * Row-wise blob detection with color + motion filtering.
 * Operates inline on the RGB565 frame buffer without a full-frame mask.
 * Returns 1 if a valid blob found, fills Detection_t with largest component.
 */
uint8_t blob_tracker_process(const uint8_t *frame, uint16_t w, uint16_t h,
                              Detection_t *det)
{
    if (!frame || !det || !g_ready) return 0;
    det->valid = 0;

    uint32_t best_area = 0;
    uint16_t best_cx = 0, best_cy = 0, best_w = 0, best_h = 0;
    uint16_t cur_min_x, cur_min_y, cur_max_x, cur_max_y;
    uint32_t cur_count = 0;
    uint8_t in_blob = 0;

    for (uint16_t y = 0; y < h; y++) {
        in_blob = 0;
        for (uint16_t x = 0; x < w; x++) {
            uint16_t rgb = ((uint16_t*)frame)[y * w + x];
            uint8_t hsv_h, hsv_s, hsv_v;
            rgb565_to_hsv(rgb, &hsv_h, &hsv_s, &hsv_v);

            /* Color match against HSV thresholds */
            uint8_t color_match = (hsv_h >= g_cfg.h_min && hsv_h <= g_cfg.h_max &&
                                   hsv_s >= g_cfg.s_min && hsv_s <= g_cfg.s_max &&
                                   hsv_v >= g_cfg.v_min && hsv_v <= g_cfg.v_max);

            /* Motion match via frame-difference luma */
            uint8_t motion_match = 0;
            if (g_prev_w == w && g_prev_h == h) {
                uint8_t luma   = rgb565_to_luma(rgb);
                uint8_t prev_l = g_prev_luma[y * w + x];
                int diff = (int)luma - (int)prev_l;
                if (diff < 0) diff = -diff;
                motion_match = (diff > g_cfg.motion_thresh);
            }

            /* Both conditions must be satisfied */
            uint8_t is_target = color_match && motion_match;

            if (is_target) {
                if (!in_blob) {
                    in_blob = 1;
                    cur_min_x = x; cur_min_y = y;
                    cur_max_x = x; cur_max_y = y;
                    cur_count = 1;
                } else {
                    if (x < cur_min_x) cur_min_x = x;
                    if (x > cur_max_x) cur_max_x = x;
                    cur_max_y = y;
                    cur_count++;
                }
            } else {
                if (in_blob) {
                    in_blob = 0;
                    if (cur_count > g_cfg.motion_min_area &&
                        cur_count > best_area) {
                        best_area = cur_count;
                        best_cx = (cur_min_x + cur_max_x) / 2;
                        best_cy = (cur_min_y + cur_max_y) / 2;
                        best_w  = cur_max_x - cur_min_x + 1;
                        best_h  = cur_max_y - cur_min_y + 1;
                    }
                }
            }
        }
        /* End-of-row: close any open blob */
        if (in_blob) {
            if (cur_count > g_cfg.motion_min_area &&
                cur_count > best_area) {
                best_area = cur_count;
                best_cx = (cur_min_x + cur_max_x) / 2;
                best_cy = (cur_min_y + cur_max_y) / 2;
                best_w  = cur_max_x - cur_min_x + 1;
                best_h  = cur_max_y - cur_min_y + 1;
            }
            in_blob = 0;
            cur_count = 0;
        }
    }

    /* Save luma for next frame's motion detection */
    if (w * h <= sizeof(g_prev_luma)) {
        for (uint32_t i = 0; i < (uint32_t)w * h; i++) {
            g_prev_luma[i] = rgb565_to_luma(((uint16_t*)frame)[i]);
        }
        g_prev_w = w;
        g_prev_h = h;
    }

    /* Output largest blob */
    if (best_area > g_cfg.motion_min_area) {
        det->valid = 1;
        det->cls   = 0;
        det->x     = best_cx;
        det->y     = best_cy;
        det->w     = best_w;
        det->h     = best_h;
        det->conf  = 70;
        return 1;
    }
    return 0;
}
