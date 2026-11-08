#ifndef PPM_H
#define PPM_H

#include <stdint.h>
#include "config.h"

#define PPM_SYNC_US       2700
#define PPM_MIN_US        800
#define PPM_MAX_US        2200
#define PPM_MIN_CHANNELS  5

typedef struct {
    uint16_t pending[RC_CHANNELS];
    int idx;            /* -1 = waiting for a sync gap */
} ppm_decoder_t;

void ppm_reset(ppm_decoder_t *d);

/*
 * Feed the time between two rising edges. Returns 1 when a full frame has
 * been received, the channels are then copied to out.
 */
int ppm_feed(ppm_decoder_t *d, uint32_t width, uint16_t out[RC_CHANNELS]);

#endif
