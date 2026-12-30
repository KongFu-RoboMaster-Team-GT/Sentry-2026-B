#ifndef PC_VELOCITY_H
#define PC_VELOCITY_H

#include <stdint.h>
#include "control_config.h"

/* CMD05 planar norm, independent of the manual and keyboard scales. */
#define PC_VEL_LIMIT_MPS 3.0f
#define PC_VEL_COUNTS_PER_MPS 340
#define PC_VEL_RADIUS 1020
#define PC_VEL_RADIUS_SQ (PC_VEL_RADIUS * PC_VEL_RADIUS)
/* Three binary32 ULPs at 9.0, covering input and squared-norm rounding. */
#define PC_VEL_NORM_SQ_TOL 0.00000286102294921875f

/* motion.c rejects non-finite bit patterns before arithmetic. Checking the
 * components first also avoids overflow on finite, nonsensical requests. */
static inline uint8_t pc_velocity_in_range(float x, float y)
{
    return x >= -PC_VEL_LIMIT_MPS && x <= PC_VEL_LIMIT_MPS &&
           y >= -PC_VEL_LIMIT_MPS && y <= PC_VEL_LIMIT_MPS &&
           x*x + y*y <= PC_VEL_LIMIT_MPS * PC_VEL_LIMIT_MPS + PC_VEL_NORM_SQ_TOL;
}

/* Version 4/5, 0x320 bit4 only. Retain center, channel order and signs.
 * Round symmetrically, correcting the dominant component inward at the
 * edge of the disk. Both endpoints and whole m/s are exactly representable. */
static inline uint8_t pc_velocity_encode(float vx, float vy, uint16_t *ch0, uint16_t *ch1)
{
    int32_t x, y;
    if (!pc_velocity_in_range(vx, vy)) return 0;
    x = (int32_t)((vx < 0 ? -vx : vx) * PC_VEL_COUNTS_PER_MPS + 0.5f);
    y = (int32_t)((vy < 0 ? -vy : vy) * PC_VEL_COUNTS_PER_MPS + 0.5f);
    if (x*x + y*y > PC_VEL_RADIUS_SQ)
    {
        if (x >= y) --x;
        else --y;
    }
    if (x*x + y*y > PC_VEL_RADIUS_SQ) return 0;
    *ch0 = (uint16_t)(RC_CH_CENTER_CNT - (vy < 0 ? -y : y));
    *ch1 = (uint16_t)(RC_CH_CENTER_CNT + (vx < 0 ? -x : x));
    return 1;
}

static inline uint8_t pc_velocity_channels_valid(uint16_t ch0, uint16_t ch1)
{
    int32_t x = (int32_t)ch1 - RC_CH_CENTER_CNT;
    int32_t y = RC_CH_CENTER_CNT - (int32_t)ch0;
    return ch0 <= 2047u && ch1 <= 2047u && x*x + y*y <= PC_VEL_RADIUS_SQ;
}

static inline void pc_velocity_decode(uint16_t ch0, uint16_t ch1, float *vx, float *vy)
{
    int32_t x = (int32_t)ch1 - RC_CH_CENTER_CNT;
    int32_t y = RC_CH_CENTER_CNT - (int32_t)ch0;
    if (!pc_velocity_channels_valid(ch0, ch1))
    {
        *vx = *vy = 0.0f;
        return;
    }
    *vx = (float)x / PC_VEL_COUNTS_PER_MPS;
    *vy = (float)y / PC_VEL_COUNTS_PER_MPS;
    /* A rounded diagonal boundary point (e.g. 1.8f,2.4f) may lie just
     * outside the exact radius in real arithmetic. Bias both axes inward. */
    if (x && y && x*x + y*y == PC_VEL_RADIUS_SQ)
    {
        *vx *= 0.99999988f;
        *vy *= 0.99999988f;
    }
}
#endif
