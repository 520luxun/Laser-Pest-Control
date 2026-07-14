/**
 * @file        bsp_ir_remote.h
 * @brief       NEC infrared remote receiver driver (BSP layer)
 * @details     Uses ESP32-S3 RMT peripheral to receive and decode NEC protocol
 *              infrared signals. Compatible with VS1838B/HX1838 IR receivers.
 *
 *              NEC Protocol timing:
 *              - Leader:   9ms mark + 4.5ms space
 *              - Logic 0:  560us mark + 560us space
 *              - Logic 1:  560us mark + 1690us space
 *              - 32-bit:   Address(8) + ~Address(8) + Command(8) + ~Command(8)
 *              - Repeat:   9ms mark + 2.25ms space + 560us stop
 *
 *              Hardware: IR receiver data pin -> GPIO38 (see bsp_config.h)
 */

#ifndef BSP_IR_REMOTE_H
#define BSP_IR_REMOTE_H

#include "bsp_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* -------- NEC decoded frame -------- */
typedef struct {
    uint16_t address;       /* 16-bit address field (or 8-bit if standard) */
    uint8_t  command;       /* 8-bit command code */
    bool     repeat;        /* true = repeat code received */
    bool     valid;         /* true = frame passed checksum */
} nec_frame_t;

/* -------- Alientek (正点原子) NEC remote command codes --------
 * These are the RAW command bytes (not inverted).
 * Reference: D:\Temp\16_infrared_reception remote.c
 *
 * To verify with your remote, set log level to DEBUG and check the
 * serial output: "NEC: a=0xXXXX c=0xXX" — the c= value is the raw
 * command byte you should use here.
 */
#define NEC_CMD_POWER       0x45   /* POWER button */
#define NEC_CMD_UP          0x46   /* UP arrow */
#define NEC_CMD_ALIENTEK    0x47   /* ALIENTEK logo button */
#define NEC_CMD_LEFT        0x44   /* LEFT arrow (labeled BACK on remote) */
#define NEC_CMD_RIGHT       0x43   /* RIGHT arrow (labeled FORWARD on remote) */
#define NEC_CMD_OK          0x40   /* PLAY/PAUSE button */
#define NEC_CMD_DOWN        0x15   /* DOWN arrow */
#define NEC_CMD_VOL_MINUS   0x07   /* vol- button */
#define NEC_CMD_VOL_PLUS    0x09   /* VOL+ button */
#define NEC_CMD_1           0x16
#define NEC_CMD_2           0x19
#define NEC_CMD_3           0x0D
#define NEC_CMD_4           0x0C
#define NEC_CMD_5           0x18
#define NEC_CMD_6           0x5E
#define NEC_CMD_7           0x08
#define NEC_CMD_8           0x1C
#define NEC_CMD_9           0x5A
#define NEC_CMD_0           0x42
#define NEC_CMD_DELETE      0x4A   /* DELETE button */

/* -------- Public API -------- */

/**
 * @brief   Initialize RMT-based IR remote receiver.
 * @note    Configures RMT RX on IR_REMOTE_GPIO with 1MHz resolution.
 *          Must be called once at startup.
 */
void bsp_ir_remote_init(void);

/**
 * @brief   Try to decode one NEC frame (non-blocking).
 * @param   frame   [out] Pointer to nec_frame_t to fill.
 * @retval  1       Valid frame decoded.
 * @retval  0       No complete frame yet.
 * @retval  -1      RMT error.
 * @note    Call every 20-50ms from a FreeRTOS task.
 */
int bsp_ir_remote_receive(nec_frame_t *frame);
void bsp_ir_remote_drain(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_IR_REMOTE_H */
