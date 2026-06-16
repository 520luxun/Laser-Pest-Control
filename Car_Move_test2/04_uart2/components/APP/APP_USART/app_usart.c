#include "app_usart.h"
#include "bsp_uart.h"

#define PACKAGE_SIZE 1024

static uint8_t rx_buff[PACKAGE_SIZE];
static uint8_t new_package[PACKAGE_SIZE];
uint8_t  g_new_package_flag = 0;
uint8_t  IR_data_number[IR_NUM];
uint16_t IR_data_analog[IR_NUM];
uint8_t  g_analog_mode = 0;
uint8_t  g_digital_mode = 0;

void deal_ir_usart(uint8_t rx_byte)
{
    static uint8_t  g_start = 0;
    static uint16_t step    = 0;  /* uint16_t: must cover PACKAGE_SIZE (1024) */

    if (rx_byte == '$') {
        g_start = 1;
        rx_buff[step] = rx_byte;
        step++;
    } else {
        if (g_start == 0) return;
        rx_buff[step] = rx_byte;
        step++;

        if (rx_byte == '#') {
            g_start = 0;
            /* Copy only the actual frame (step+1 bytes), not full buffer.
             * Then null-terminate to avoid stale data from previous frames. */
            uint16_t frame_len = step + 1;
            memcpy(new_package, rx_buff, frame_len);
            new_package[frame_len] = '\0';
            g_new_package_flag = 1;
            deal_usart_digital_data();
            memset(rx_buff, 0, frame_len);
            step = 0;
        }

        if (step >= PACKAGE_SIZE) { /* overflow guard */
            g_start = 0;
            step    = 0;
            memset(rx_buff, 0, PACKAGE_SIZE);
        }
    }
}

void send_ir_control_cmd(uint8_t calibrate, uint8_t analog_en, uint8_t digital_en)
{
    uint8_t buf[8] = "$0,0,0#";
    buf[1] = calibrate ? '1' : '0';
    buf[3] = analog_en  ? '1' : '0';
    buf[5] = digital_en ? '1' : '0';

    if (analog_en)  g_analog_mode  = 1;
    else            g_analog_mode  = 0;
    if (digital_en) g_digital_mode = 1;
    else            g_digital_mode = 0;

    bsp_uart_ir_send(buf, strlen((char *)buf));
}

/* Parse digital data.
 * Supported formats:
 *   Format A: "$D,x1:0,x2:1,...x8:0#"  (with 'x' prefix)
 *   Format B: "$D,1:0,2:1,...8:0#"      (without 'x' prefix)
 * Auto-detected by checking if index 3 is 'x'.
 */
void deal_usart_digital_data(void)
{
    if (new_package[1] != 'D') {
        return;
    }

    /* Auto-detect format: does the payload use "xN" labels? */
    uint8_t is_format_a = (new_package[3] == 'x');
    uint8_t offset = is_format_a ? 6 : 5;
    uint8_t step  = is_format_a ? 5 : 4;  /* "xN:V"=5 chars, "N:V"=4 chars per sensor */

    for (uint8_t i = 0; i < IR_NUM; i++) {
        char c = new_package[offset + i * step];
        /* Validate: must be '0' or '1'. Reject corrupted frames. */
        if (c != '0' && c != '1') {
            ESP_LOGW(TAG, "Corrupted IR frame, rejecting: %s", new_package);
            memset(new_package, 0, PACKAGE_SIZE);
            return;
        }
        IR_data_number[i] = (uint8_t)(c - '0');
    }

    /* DEBUG: print first 10 valid frames at DEBUG level (not visible by default) */
    {
        static int frame_cnt = 0;
        if (++frame_cnt <= 10) {
            ESP_LOGD(TAG, "IR[%d]: [%d%d%d%d%d%d%d%d]",
                     frame_cnt,
                     IR_data_number[0], IR_data_number[1],
                     IR_data_number[2], IR_data_number[3],
                     IR_data_number[4], IR_data_number[5],
                     IR_data_number[6], IR_data_number[7]);
        }
    }

    memset(new_package, 0, PACKAGE_SIZE);
}

/* ---- Analog data parsing (kept for future use) ---- */

static int string_find(const char *src, const char *dst)
{
    int i, j;
    for (i = 0; src[i] != '\0'; i++) {
        if (src[i] != dst[0]) continue;
        j = 0;
        while (dst[j] != '\0' && src[i + j] != '\0') {
            j++;
            if (dst[j] != src[i + j]) break;
        }
        if (dst[j] == '\0') return i;
    }
    return -1;
}

static void split_string(char *mystrArray[], char *str, const char *delimiter)
{
    char *token = strtok(str, delimiter);
    int i = 0;
    while (token != NULL) {
        mystrArray[i] = token;
        i++;
        token = strtok(NULL, delimiter);
    }
}

void deal_usart_analog_data(void)
{
    if (new_package[1] != 'A') return;

    char *strArray[10];
    char *strArrayTemp[2];
    char  str_temp[PACKAGE_SIZE];
    char  mystr_temp[8][10];
    memset(str_temp, 0, sizeof(str_temp));
    memset(mystr_temp, 0, sizeof(mystr_temp));

    size_t pkg_len = strlen((char *)new_package);
    if (pkg_len > 1) {
        strncpy(str_temp, (char *)new_package, pkg_len - 1);
        str_temp[pkg_len - 1] = '\0';
    } else {
        str_temp[0] = '\0';
    }
    split_string(strArray, str_temp, ", ");

    for (int i = 0; i < IR_NUM; i++) {
        strcpy(mystr_temp[i], strArray[i]);
        split_string(strArrayTemp, mystr_temp[i], ": ");
        IR_data_analog[i] = (uint16_t)atoi(strArrayTemp[0]);
    }

    memset(new_package, 0, PACKAGE_SIZE);
    memset(strArray, 0, sizeof(strArray));
    memset(strArrayTemp, 0, sizeof(strArrayTemp));
}
