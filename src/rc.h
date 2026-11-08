#ifndef RC_H
#define RC_H

#include <stdint.h>

void rc_init(void);
int rc_ok(void);
uint16_t rc_get(int ch);
float rc_stick(int ch);     /* -1..1 around center, with deadband */
float rc_throttle(void);    /* 0..1 */

#endif
