#ifndef WATCHDOG_H
#define WATCHDOG_H

#include "config.h"

void watchdog_init(uint32_t timeout_ms);
void watchdog_feed(void);
uint8_t watchdog_did_reset(void);

#endif
