#include "error.h"

static uint8_t g_error_groups[5] = {0};
static uint8_t g_current_error = 0;

void error_init(void)
{
    for (int i = 0; i < 5; i++) g_error_groups[i] = 0;
    g_current_error = 0;
}

void error_set(uint8_t group, uint8_t code)
{
    uint8_t idx = group >> 4;
    if (idx > 4) return;
    g_error_groups[idx] = code;
    for (int i = 0; i < 5; i++) {
        if (g_error_groups[i] != 0) {
            g_current_error = (uint8_t)(i * 16) | g_error_groups[i];
            return;
        }
    }
    g_current_error = 0;
}

void error_clear(uint8_t group)
{
    uint8_t idx = group >> 4;
    if (idx > 4) return;
    g_error_groups[idx] = 0;
    for (int i = 0; i < 5; i++) {
        if (g_error_groups[i] != 0) {
            g_current_error = (uint8_t)(i * 16) | g_error_groups[i];
            return;
        }
    }
    g_current_error = 0;
}

uint8_t error_get_current(void) { return g_current_error; }

void error_led_flash(void) { /* LED pattern in main.c */ }
