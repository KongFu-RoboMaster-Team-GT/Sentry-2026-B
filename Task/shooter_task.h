#ifndef SHOOTER_TASK_H
#define SHOOTER_TASK_H

#include "cmsis_os.h"
#include "alg_pid.h"
#include "drv_CAN_receive.h"
#include "motion.h"
#include "heat_control.h"
#include "control_task.h"
#include "stdbool.h"
#include "calibrate_task.h"

/* ===== 拨弹堵转检测 / 反转退弹（借鉴 Gimbal FireTask 三阶段状态机，
 * 只取"速度低于阈值持续 N ms -> 反转 M ms"，不抄角度环） ===== */
#define SHOOTER_JAM_DETECT_MS    150u     /* 转速不足 + 电流超限 持续该时长判定堵转 */
#define SHOOTER_JAM_REVERSE_MS   300u     /* 反转退弹持续时间 */
#define SHOOTER_JAM_SPEED_RATIO  0.5f     /* 实际转速 < 目标转速 x 该比例 视为转速不足 */
#define SHOOTER_JAM_CURRENT_TH   7000     /* 判堵电流阈值（原始 given_current，与热控 current_th 同源同量纲） */
#define SHOOTER_REVERSE_CURRENT  (-2000)  /* 反转退弹电流（CAN 原始值，小幅值防回弹过冲） */

/* 拨弹轮堵转状态机 */
typedef enum
{
    SHOOTER_TRIGGER_NORMAL = 0,           /* 正常拨弹 / 停止 */
    SHOOTER_TRIGGER_REVERSE               /* 堵转反转退弹中 */
}ShooterJamState_e;

typedef struct
{
    float friction_omega[2];
    float trigger_omega;
    float friction_output[2];
    float trigger_output;
	float trigger_current;
	float target_trigger_omega;
	float desire_trigger_omega;
	float max_trigger_omega;
	uint8_t shoot_flag;		/* 发射机构使能：摩擦轮 + 拨弹轮同时闭环（SwC / 鼠标左键 / CMD01） */
	ShooterJamState_e jam_state;	/* 拨弹堵转状态机 */
	uint16_t jam_timer;		/* 堵转判据持续计数 (ms) */
	uint16_t reverse_timer;		/* 反转退弹持续计数 (ms) */
}shooter_control_t;

extern shooter_control_t shooter_control;

void SHOOTER_TASK(void const * argument);

#endif