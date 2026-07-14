#include "app_tracking.h"
#include "driver/uart.h"

#define TRACK_RX_BUF_SIZE 512

volatile uint8_t g_track_mode = 0;

void app_tracking_init(void)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_NUM_2, &uart_config);
    uart_set_pin(UART_NUM_2, TRACK_UART_TX, TRACK_UART_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_NUM_2, TRACK_RX_BUF_SIZE, 0, 0, NULL, 0);
    ESP_LOGI(TAG, "UART2 (tracking) init: TX=GPIO%d RX=GPIO%d @ %d",
             TRACK_UART_TX, TRACK_UART_RX, TRACK_UART_BAUDRATE);
}

MotionCmd_t app_tracking_parse(const uint8_t *data, uint16_t len)
{
    MotionCmd_t cmd = {0};

    /* Minimum: $X,v# = 5 chars */
    if (len < 5 || data[0] != '$' || data[len-1] != '#') return cmd;

    char type = data[1];

    /* $M,v_x,v_y,v_z# or $O,v_x,v_y,v_z,rot# */
    if (type != 'M' && type != 'O') return cmd;

    /* Skip "$X," */
    char buf[96];
    uint16_t copy_len = (len - 4) < (sizeof(buf) - 1) ? (len - 4) : (sizeof(buf) - 1);
    memcpy(buf, data + 3, copy_len);
    buf[copy_len] = '\0';

    char *tok = strtok(buf, ",");
    if (!tok) return cmd;
    cmd.v_x = atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return cmd;
    cmd.v_y = atoi(tok);

    /* 3rd field: for $M = yaw, for $O = reserved (ignore) */
    int16_t v_z_reserved = 0;
    tok = strtok(NULL, ",");
    if (!tok) return cmd;
    v_z_reserved = atoi(tok);

    if (type == 'O') {
        /* $O has 4th field = rotation */
        tok = strtok(NULL, ",");
        if (!tok) return cmd;
        cmd.v_z = atoi(tok);  /* rotation */
    } else {
        /* $M: 3rd field IS the rotation */
        cmd.v_z = v_z_reserved;
    }

    cmd.valid = 1;
    return cmd;
}
