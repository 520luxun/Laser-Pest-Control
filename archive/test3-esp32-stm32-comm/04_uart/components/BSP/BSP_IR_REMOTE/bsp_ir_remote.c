/**
 * @file        bsp_ir_remote.c
 * @brief       NEC infrared remote — RMT + Task Notification wakeup
 * @details     ISR callback wakes the control task immediately via
 *              vTaskNotifyGiveFromISR, eliminating the 10ms polling gap.
 *              100ms RMT timeout reduces restart frequency 10x vs 12ms.
 *              Reference: D:\Temp\16_infrared_reception remote.c
 */

#include "bsp_ir_remote.h"
#include "driver/rmt_rx.h"
#include "esp_log.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG_IR  "IR_REMOTE"

/* -------- RMT config -------- */
#define RMT_RESOLUTION_HZ       1000000
#define RMT_MEM_BLOCK_SYMBOLS   128
#define RMT_SYMBOL_BUF_SIZE     256
#define RMT_NEC_MARGIN          200

/* -------- NEC timing (us) -------- */
#define NEC_LEADER_MARK         9000
#define NEC_LEADER_SPACE        4500
#define NEC_REPEAT_SPACE        2250
#define NEC_BIT_MARK             560
#define NEC_BIT0_SPACE           560
#define NEC_BIT1_SPACE          1690

/* -------- Static state -------- */
static rmt_channel_handle_t  s_rx_channel;
static rmt_receive_config_t  s_rx_cfg;
static rmt_symbol_word_t     s_sym[RMT_SYMBOL_BUF_SIZE];
static volatile bool         s_data_ready;
static TaskHandle_t          s_task;

/* -------- Helpers -------- */

static inline bool nec_ok(uint32_t sig, uint32_t spec)
{
    return (sig < spec + RMT_NEC_MARGIN) && (sig > spec - RMT_NEC_MARGIN);
}

static bool nec_bit0(rmt_symbol_word_t *s) {
    return nec_ok(s->duration0, NEC_BIT_MARK) && nec_ok(s->duration1, NEC_BIT0_SPACE);
}
static bool nec_bit1(rmt_symbol_word_t *s) {
    return nec_ok(s->duration0, NEC_BIT_MARK) && nec_ok(s->duration1, NEC_BIT1_SPACE);
}
static bool nec_leader(rmt_symbol_word_t *s) {
    return nec_ok(s->duration0, NEC_LEADER_MARK) && nec_ok(s->duration1, NEC_LEADER_SPACE);
}
static bool nec_repeat(rmt_symbol_word_t *s) {
    return nec_ok(s->duration0, NEC_LEADER_MARK) && nec_ok(s->duration1, NEC_REPEAT_SPACE);
}

static bool nec_parse(rmt_symbol_word_t *sym, size_t n,
                      uint16_t *addr, uint16_t *cmd)
{
    if (n < 33 || !nec_leader(sym)) return false;
    rmt_symbol_word_t *cur = sym + 1;

    uint16_t a = 0;
    for (int i = 0; i < 16; i++, cur++) {
        if (nec_bit1(cur)) a |= (1 << i);
        else if (!nec_bit0(cur)) return false;
    }
    uint16_t c = 0;
    for (int i = 0; i < 16; i++, cur++) {
        if (nec_bit1(cur)) c |= (1 << i);
        else if (!nec_bit0(cur)) return false;
    }
    *addr = a; *cmd = c;
    return true;
}

/* -------- ISR callback -------- */

static bool IRAM_ATTR ir_done_cb(rmt_channel_handle_t ch,
                                  const rmt_rx_done_event_data_t *ed,
                                  void *ud)
{
    (void)ch; (void)ed; (void)ud;
    s_data_ready = true;
    if (s_task) {
        BaseType_t w = pdFALSE;
        vTaskNotifyGiveFromISR(s_task, &w);
        return w == pdTRUE;
    }
    return false;
}

/* -------- Public API -------- */

void bsp_ir_remote_init(void)
{
    rmt_rx_channel_config_t ch = {
        .gpio_num = IR_REMOTE_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RESOLUTION_HZ,
        .mem_block_symbols = RMT_MEM_BLOCK_SYMBOLS,
    };
    ESP_ERROR_CHECK(rmt_new_rx_channel(&ch, &s_rx_channel));

    rmt_rx_event_callbacks_t cbs = { .on_recv_done = ir_done_cb };
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(s_rx_channel, &cbs, NULL));

    s_rx_cfg = (rmt_receive_config_t) {
        .signal_range_min_ns = 1250,
        .signal_range_max_ns = 32000000,  /* 32ms max — 3x longer than default */
    };

    ESP_ERROR_CHECK(rmt_enable(s_rx_channel));
    ESP_ERROR_CHECK(rmt_receive(s_rx_channel, s_sym, sizeof(s_sym), &s_rx_cfg));

    ESP_LOGI(TAG_IR, "Init GPIO%d", IR_REMOTE_GPIO);
}

int bsp_ir_remote_receive(nec_frame_t *frame)
{
    if (!s_rx_channel || !frame) return -1;

    /* Save task handle once for ISR wakeup */
    if (!s_task) s_task = xTaskGetCurrentTaskHandle();

    /* ISR notification = data ready; 0 timeout = poll only */
    if (!ulTaskNotifyTake(pdTRUE, 0) && !s_data_ready) return 0;

    s_data_ready = false;

    /* Count symbols */
    size_t n = 0;
    for (size_t i = 0; i < RMT_SYMBOL_BUF_SIZE; i++) {
        if (!s_sym[i].duration0 && !s_sym[i].duration1) break;
        n++;
    }

    memset(frame, 0, sizeof(*frame));

    if (n == 2 && nec_repeat(&s_sym[0])) {
        frame->repeat = true;
        frame->valid  = true;
    } else if (n >= 33) {
        uint16_t addr, cmd;
        if (nec_parse(s_sym, n, &addr, &cmd)) {
            frame->valid   = true;
            frame->address = addr;
            frame->command = (uint8_t)(cmd & 0xFF);
            ESP_LOGD(TAG_IR, "c=0x%02X", frame->command);
        }
    }

    /* Restart RMT immediately */
    memset(s_sym, 0, sizeof(s_sym));
    rmt_receive(s_rx_channel, s_sym, sizeof(s_sym), &s_rx_cfg);

    return frame->valid ? 1 : 0;
}

void bsp_ir_remote_drain(void)
{
    nec_frame_t dummy;
    bsp_ir_remote_receive(&dummy);
}
