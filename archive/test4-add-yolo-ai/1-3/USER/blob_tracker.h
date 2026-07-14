#ifndef BLOB_TRACKER_H
#define BLOB_TRACKER_H

#include "config.h"
#include "protocol.h"

typedef struct {
    uint8_t h_min, h_max;
    uint8_t s_min, s_max;
    uint8_t v_min, v_max;
    uint8_t motion_thresh;
    uint16_t motion_min_area;
} BlobConfig_t;

void blob_tracker_init(const BlobConfig_t *cfg);
void blob_tracker_set_config(const BlobConfig_t *cfg);
uint8_t blob_tracker_process(const uint8_t *frame, uint16_t w, uint16_t h,
                              Detection_t *det);
uint8_t blob_tracker_is_ready(void);

#endif
