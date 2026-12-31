#ifndef TEST_REFEREE_H
#define TEST_REFEREE_H
#include <stdint.h>
/* Only the external referee input is simulated; heat_control.c is real. */
enum { Referee_Status_DISABLE = 0, Referee_Status_ENABLE = 1 };
#define REFEREE_OFFLINE_TIMEOUT_MS 1000u
typedef struct {
    uint32_t Referee_Status;
    uint32_t Last_Rx_Tick;
    struct {
        uint16_t shooter_42mm_barrel_heat, shooter_17mm_barrel_heat;
    } Robot_Power_Heat;
    struct {
        uint16_t Booster_Heat_CD, Booster_Heat_Max, Chassis_Power_Max;
    } Robot_Status;
} Referee_System_t;
extern Referee_System_t referee;

uint32_t HAL_GetTick(void);

/* 超时判定逻辑与固件共享 User/Middleware/referee_timeout.h 的唯一实现，
 * 这里只注入测试时间源（固件侧 dvc_referee.c 同样只做注入）。 */
#include "referee_timeout.h"
static inline void Referee_Timeout_Update(Referee_System_t *ref)
{
    Referee_Timeout_Update_Ticked(ref, HAL_GetTick());
}
#endif
