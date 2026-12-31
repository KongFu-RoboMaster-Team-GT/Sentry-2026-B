#ifndef NAV_BODY_GYRO_H
#define NAV_BODY_GYRO_H
#include <stdint.h>

typedef struct {
    uint32_t samples, errors, rejected, last_ms, since_ms;
    float rate2;
    uint8_t valid, stable;
} nav_body_diag_t;
extern volatile nav_body_diag_t nav_body_diag;
void nav_body_gyro_task(void const *arg);
uint8_t nav_body_gyro_ok(uint32_t now);
#endif
