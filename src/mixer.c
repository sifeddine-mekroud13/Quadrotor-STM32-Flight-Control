#include "mixer.h"

void mixer_mix(float throttle, float roll, float pitch, float yaw, float out[4])
{
    float hi;

    /* roll + lowers the right side, pitch + raises the nose,
       yaw + turns right (speeds up the CCW props) */
    out[0] = throttle - roll + pitch + yaw;   /* front right, CCW */
    out[1] = throttle - roll - pitch - yaw;   /* rear right,  CW  */
    out[2] = throttle + roll - pitch + yaw;   /* rear left,   CCW */
    out[3] = throttle + roll + pitch - yaw;   /* front left,  CW  */

    /* if a motor saturates, give up some throttle to keep attitude control */
    hi = out[0];
    for (int i = 1; i < 4; i++)
        if (out[i] > hi)
            hi = out[i];
    if (hi > 1.0f)
        for (int i = 0; i < 4; i++)
            out[i] -= hi - 1.0f;

    for (int i = 0; i < 4; i++) {
        if (out[i] < 0.0f)
            out[i] = 0.0f;
        if (out[i] > 1.0f)
            out[i] = 1.0f;
    }
}
