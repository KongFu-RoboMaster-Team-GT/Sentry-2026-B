#ifndef TEST_CONTROL_H
#define TEST_CONTROL_H
#include <stdint.h>
#include <stddef.h>
typedef struct {
    uint16_t ch0, ch1, ch2, ch3;
    uint8_t sw, pause;
    uint8_t sw_patrol, sw_spin, sw_friction, sw_estop, sw_ch8;
    int16_t rc6, rc7, rc8, rc9;
    uint8_t btn_l, btn_r;
    /* 板间链路 0x320 flags bit4/5：PC 速度标记与坐标系（仅 LOWER 填充） */
    uint8_t pc_vel;
    uint8_t pc_vel_gimbal;
    uint16_t dial;
    uint8_t trigger;
    /* 键鼠字段已删除；保留 key_b（校准入口） */
    uint16_t key_b, crc;
} VTM_Data_t;
extern VTM_Data_t key;
extern uint8_t rc_estop;
typedef struct { uint8_t flag; } test_calibrate_t;
extern test_calibrate_t calibrate;
uint32_t osKernelSysTick(void);
void osDelay(uint32_t ticks);
void osDelayUntil(uint32_t *wake, uint32_t period);
#endif
