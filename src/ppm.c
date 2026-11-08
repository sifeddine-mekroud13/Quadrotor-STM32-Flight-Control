#include "ppm.h"

void ppm_reset(ppm_decoder_t *d)
{
    d->idx = -1;
}

int ppm_feed(ppm_decoder_t *d, uint32_t width, uint16_t out[RC_CHANNELS])
{
    if (width > PPM_SYNC_US) {
        int done = d->idx >= PPM_MIN_CHANNELS;

        if (done)
            for (int i = 0; i < RC_CHANNELS; i++)
                out[i] = d->pending[i];
        for (int i = 0; i < RC_CHANNELS; i++)
            d->pending[i] = RC_MID;
        d->idx = 0;
        return done;
    }

    if (d->idx < 0 || d->idx >= RC_CHANNELS)
        return 0;   /* not synced yet, or extra channels we don't use */

    if (width < PPM_MIN_US || width > PPM_MAX_US)
        d->idx = -1;    /* bad pulse, drop the frame */
    else
        d->pending[d->idx++] = (uint16_t)width;
    return 0;
}
