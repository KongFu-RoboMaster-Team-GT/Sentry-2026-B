#include "ZeroCheck.h"

/* Fold the target angle next to the current one so the 180/-180 boundary
 * cannot command a full-circle reverse rotation. */
void zerocheckangle(float *target_angle, float *now_angle)
{
    float target = *target_angle;
    float now = *now_angle;

    float diff = target - now;

    if (diff > 180.0f)
    {
        *target_angle -= 360.0f; 
    }
    else if (diff < -180.0f)
    {
        *target_angle += 360.0f;
    }
}
