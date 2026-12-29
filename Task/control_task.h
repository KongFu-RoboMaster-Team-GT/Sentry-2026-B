#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H


#include "cmsis_os.h"
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include "usart.h"
#include "calibrate_task.h"

#define VTM_FRAME_SIZE 21
#define RX_BUF_SIZE    21 // 单帧长度
// 键盘 B 键对应的位偏移（校准入口；其余键鼠位已随键鼠模式删除）
#define KEY_B_BIT      (0x01 << 15)
// 21字节原始数据结构体
typedef struct {
    uint16_t ch0;        // 右摇杆水平 (11 bits)
    uint16_t ch1;        // 右摇杆竖直 (11 bits)
    uint16_t ch2;        // 左摇杆竖直 (11 bits)
    uint16_t ch3;        // 左摇杆水平 (11 bits)
    uint8_t  sw;         // 挡位切换 (2 bits): 0-C, 1-N, 2-S
    uint8_t  pause;      // 暂停按键 (1 bit)
    /* FS-i6 四个开关（SBUS 索引 6~9） */
    uint8_t  sw_patrol;   // SwA: 巡逻
    uint8_t  sw_spin;     // SwC 下档小陀螺，上档跟随，中档自由
    uint8_t  sw_friction; // SwB 下档手动发射（摩擦轮和拨弹）
    uint8_t  sw_estop;    // SwD: 急停
    uint8_t  sw_ch8;      // 调试：ch8 原始电平
    int16_t  rc6, rc7, rc8, rc9;   // 归一化开关值（-1 / 0 / +1）
    uint8_t  btn_l;      // 上板为旧按键，下板为 0x320 bit3 跟随请求
    uint8_t  btn_r;      // 自定义右键 (1 bit)
    /* 板间链路 0x320 flags bit4（仅 LOWER 填充）：1 = ch0/ch1 是上板注入的
     * PC 速度；0 = 真实遥控摇杆。VTM 解析不写此位。 */
    uint8_t  pc_vel;
    /* 0x320 flags bit5（仅 LOWER 填充）：PC 速度坐标系，1 = 云台系（做
     * R(theta)），0 = 车体系（直通）。仅 pc_vel=1 时有意义。 */
    uint8_t  pc_vel_gimbal;
    uint16_t dial;       // 拨轮 (11 bits)
    uint8_t  trigger;    // 扳机键 (1 bit)
    /* 键鼠字段已删除（HEAD ≥ 本次 commit）：VTM 帧中的鼠标/键区位不再解析。
     * 仅保留 key_b（键盘 B 键）作为校准入口，属急停/校准路径。 */
    uint16_t key_b;      // 键盘 B 键：按下进校准 (1 bit)
    uint16_t crc;        // CRC16校验 (16 bits)
} VTM_Data_t;

extern VTM_Data_t key; // 全局变量，存储接收的数据
extern uint8_t rc_estop; // SwD 急停（1=已触发）

void CONTROL_TASK(void const * argument);

#endif