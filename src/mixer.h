#ifndef MIXER_H
#define MIXER_H

/*
 * Quad X, seen from above:
 *
 *      M4 (CW)    M1 (CCW)
 *            \  /
 *             \/      front is up
 *             /\
 *            /  \
 *      M3 (CCW)   M2 (CW)
 *
 * Inputs and outputs are in throttle units, outputs clamped to 0..1.
 */
void mixer_mix(float throttle, float roll, float pitch, float yaw, float out[4]);

#endif
