#include "config.h"
#include "uart_bridge.h"
#include "servo.h"
#include "tracker.h"
#include "protocol.h"
#include "ov5640.h"
#include "blob_tracker.h"
#include "watchdog.h"
#include "error.h"

#include "FreeRTOS.h"
#include "task.h"

#define TRACK_TASK_STACK    4096    /* 16KB stack */
#define TRACK_TASK_PRIO     (tskIDLE_PRIORITY + 3)

static Tracker_t g_tracker;
static char     g_rx_line[UART_RX_BUF_SIZE];
static uint16_t g_rx_idx = 0;
static char     g_tx_buf[UART_TX_BUF_SIZE];
static char     g_cfg_buf[64];

static void led_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    gpio.GPIO_Pin   = LED_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    GPIO_Init(LED_PORT, &gpio);
    LED_OFF();
}

static void key_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    gpio.GPIO_Pin  = KEY_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(KEY_PORT, &gpio);
}

static uint8_t key_pressed(void)
{
    return GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == Bit_RESET;
}

static void handle_config(Tracker_t *t, const uint8_t *buf, uint16_t len)
{
    ConfigParam_t param;
    float val;
    if (!protocol_parse_config(buf, len, &param, &val)) return;

    switch (param) {
    case CFG_KF_Q_POS:   kf_set_q_pos(&t->kf, val); break;
    case CFG_KF_R_X:     kf_set_r(&t->kf, val, t->kf.r_y); break;
    case CFG_KF_R_Y:     kf_set_r(&t->kf, t->kf.r_x, val); break;
    case CFG_PID_PROFILE: tracker_set_pid_profile(t, (uint8_t)val); break;
    case CFG_SERVO_X_CENTER: servo_set_center_x((int16_t)val); break;
    case CFG_SERVO_Y_CENTER: servo_set_center_y((int16_t)val); break;
    case CFG_TRACK_MODE:
        tracker_set_mode(t, (val == 0.0f) ? TRACK_MODE_AI : TRACK_MODE_ONBOARD);
        break;
    case CFG_AREA_REF:   t->ref_area = val; break;
    case CFG_SYS_RESET:  NVIC_SystemReset(); break;
    default: break;
    }
    protocol_build_config_ack(g_cfg_buf, sizeof(g_cfg_buf), param, val);
    uart1_send_string(g_cfg_buf);
}

static void tracker_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t now_ms = 0;
    uint32_t key_press_start = 0;
    uint32_t last_error_ms = 0;

    tracker_init(&g_tracker);
    memset(g_rx_line, 0, sizeof(g_rx_line));
    memset(g_tx_buf, 0, sizeof(g_tx_buf));

    /* Blob tracker config (HSV green insect defaults) */
    BlobConfig_t blob_cfg = {
        .h_min = HSV_H_MIN_DEFAULT, .h_max = HSV_H_MAX_DEFAULT,
        .s_min = HSV_S_MIN_DEFAULT, .s_max = HSV_S_MAX_DEFAULT,
        .v_min = HSV_V_MIN_DEFAULT, .v_max = HSV_V_MAX_DEFAULT,
        .motion_thresh = MOTION_THRESHOLD,
        .motion_min_area = MOTION_MIN_AREA,
    };

    /* Init OV5640 — with diagnostic output and error guard */
    printf("[OV5640] Initializing...\r\n");
    OV5640_Err_t ov_err = ov5640_init(OV5640_RES_QVGA);
    if (ov_err != OV5640_OK) {
        printf("[OV5640] FAILED (err=%d) — running AI-only mode\r\n", ov_err);
        ov5640_deinit();  /* clean up partial init */
    } else {
        printf("[OV5640] OK — QQVGA 160x120 RGB565\r\n");
        blob_tracker_init(&blob_cfg);
    }

    /* POST */
    error_init();

    /* 3-blink startup */
    for (int i = 0; i < 3; i++) {
        LED_ON();  vTaskDelay(pdMS_TO_TICKS(100));
        LED_OFF(); vTaskDelay(pdMS_TO_TICKS(100));
    }
    DBG("=== Insect Tracker v2.0 Ready ===\r\n");
    DBG("Mode: %s  PID: %d  OV5640: %s\r\n",
        (g_tracker.mode == TRACK_MODE_AI) ? "AI" :
        (g_tracker.mode == TRACK_MODE_ONBOARD) ? "ONBOARD" : "?",
        g_tracker.pid_profile,
        ov_err == OV5640_OK ? "OK" : "FAIL");

    /* Start IWDG AFTER startup blink (10ms timeout, fed at 5ms in loop) */
    watchdog_init(10);

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SYSTICK_PERIOD_MS));
        now_ms = xTaskGetTickCount();
        watchdog_feed();

        /* ---- Read detection data ---- */
        Detection_t det;
        det.valid = 0;

        if (g_tracker.mode == TRACK_MODE_AI) {
            while (uart2_rx_available()) {
                uint8_t ch = uart2_read_byte();
                if (g_rx_idx < UART_RX_BUF_SIZE - 1)
                    g_rx_line[g_rx_idx++] = ch;
                if (ch == '#') {
                    /* Replace '#' with '\0' — don't advance g_rx_idx */
                    g_rx_line[g_rx_idx - 1] = '\0';
                    uint16_t frame_len = g_rx_idx - 1;  /* length without '#' */
                    FrameType_t ftype = protocol_get_type(
                        (uint8_t*)g_rx_line, frame_len);
                    if (ftype == FRAME_C)
                        handle_config(&g_tracker, (uint8_t*)g_rx_line, frame_len);
                    else
                        protocol_parse_frame((uint8_t*)g_rx_line, frame_len, &det);
                    g_rx_idx = 0;
                }
                if (g_rx_line[0] != '$') g_rx_idx = 0;
            }
        } else {
            if (ov5640_is_ready()) {
                uint8_t *frame = ov5640_get_frame_buffer();
                blob_tracker_process(frame,
                    ov5640_get_frame_width(), ov5640_get_frame_height(), &det);
            }
        }

        /* ---- Read ESP32 $S status feedback (USART1 RX) ---- */
        {
            static char     s_rx_line[UART_RX_BUF_SIZE];
            static uint16_t s_rx_idx = 0;
            while (uart1_rx_available()) {
                uint8_t ch = uart1_read_byte();
                if (s_rx_idx < UART_RX_BUF_SIZE - 1)
                    s_rx_line[s_rx_idx++] = ch;
                if (ch == '#') {
                    s_rx_line[s_rx_idx - 1] = '\0';
                    uint16_t len = s_rx_idx - 1;
                    StatusFrame_t st;
                    if (protocol_parse_status((uint8_t*)s_rx_line, len, &st)) {
                        printf("[ESP32] BAT=%dmV ERR=0x%02X STATE=%d\r\n",
                               st.bat_mv, st.err_code, st.track_state);
                    }
                    s_rx_idx = 0;
                }
                if (s_rx_line[0] != '$') s_rx_idx = 0;
            }
        }

        /* ---- Update tracker ---- */
        tracker_update(&g_tracker, &det, now_ms, g_tx_buf, sizeof(g_tx_buf));
        if (g_tx_buf[0] == '$') uart1_send_string(g_tx_buf);

        /* ---- Key handlers ---- */
        {
            static uint32_t key_debounce = 0;
            static uint8_t  key_long_handled = 0;

            if (key_pressed()) {
                if (key_press_start == 0) {
                    key_press_start = now_ms;
                    key_long_handled = 0;
                }
                /* Long press >3s: mode switch (one-shot) */
                if (!key_long_handled && (now_ms - key_press_start) > 3000) {
                    key_long_handled = 1;
                    TrackModeConfig_t new_mode =
                        (g_tracker.mode == TRACK_MODE_AI) ?
                        TRACK_MODE_ONBOARD : TRACK_MODE_AI;
                    tracker_set_mode(&g_tracker, new_mode);
                    DBG("Mode switched to %s\r\n",
                        (new_mode == TRACK_MODE_AI) ? "AI" : "ONBOARD");
                }
            } else {
                /* Released: short press -> emergency stop */
                if (key_press_start != 0 && !key_long_handled &&
                    (now_ms - key_press_start) > 50 &&
                    (now_ms - key_press_start) <= 3000) {
                    if (now_ms - key_debounce > 300) {
                        key_debounce = now_ms;
                        tracker_emergency_stop(&g_tracker, g_tx_buf, sizeof(g_tx_buf));
                        DBG("EMERGENCY STOP\r\n");
                    }
                }
                key_press_start = 0;
            }
        }

        /* Error reporting every 500ms */
        if ((now_ms - last_error_ms) >= 500) {
            last_error_ms = now_ms;
            uint8_t err = error_get_current();
            if (err != 0) {
                protocol_build_error(g_tx_buf, sizeof(g_tx_buf), err);
                uart1_send_string(g_tx_buf);
            }
        }

        /* ---- LED: error pattern (priority) or state heartbeat ---- */
        uint8_t active_err = error_get_current();
        if (active_err != 0) {
            uint8_t grp = (active_err >> 4) & 0x0F;
            uint32_t phase = now_ms % 2000;
            if (phase < (uint32_t)(grp + 1) * 200 && (phase % 200) < 100)
                LED_ON();
            else
                LED_OFF();
        } else {
            /* Normal state LED */
            if ((now_ms % 500) < 250) {
                TrackState_t s = g_tracker.state;
                if (s == STATE_IDLE) LED_OFF();
                else if (s == STATE_TRACKING) LED_TOG();
                else if (s == STATE_APPROACH)
                    ((now_ms % 200) < 100) ? LED_ON() : LED_OFF();
                else if (s == STATE_IN_RANGE) LED_ON();
                else if (s == STATE_RETREAT)
                    ((now_ms % 400) < 100) ? LED_ON() : LED_OFF();
            }
        }
    }
}

int main(void)
{
    SystemInit();
    led_init();
    key_init();
    servo_init();
    uart1_init(UART1_BAUDRATE);
    uart2_init(UART2_BAUDRATE);

    xTaskCreate(tracker_task, "tracker", TRACK_TASK_STACK, NULL,
                TRACK_TASK_PRIO, NULL);

    vTaskStartScheduler();
    while (1);
}
