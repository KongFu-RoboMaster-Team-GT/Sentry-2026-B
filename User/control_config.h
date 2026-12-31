#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H
#include "board_config.h"

/* LOWER, 2026-12-24: aligned 0x0094, ~90 deg CCW 0x0883 (+2031 counts).
 * Positive relative angle is CCW viewed from above. */
#define CHASSIS_YAW_ZERO_ECD 148u
#define CHASSIS_YAW_ECD_SIGN 1.0f

/* Release requires measured end-to-end timing. The separate bench pair
 * instead tests received cadence + independent gyro. Never infer calibration
 * from USB cadence. No runtime override or simulator inputs on hardware. */
#ifndef NAV_BENCH_3MPS
#define NAV_BENCH_3MPS 0
#endif
#define NAV_GYRO_AGE_MS 3u
#define NAV_ACCEL_MPS2 0.8f
#define NAV_ORDINARY_MPS 1.0f
#define NAV_BRIDGE_VERIFIED 0u
#define NAV_MAX_BODY_RATE 0.05f
#define NAV_MAX_RATE_CHANGE 0.13f
#define NAV_RATE_WINDOW_MS 75u
#define NAV_ANGLE_MAX_GAP_MS 3u
#define NAV_WHEEL_MAX_AGE_MS 5u
#define NAV_SAMPLE_PERIOD_MS 50u
#define NAV_PERIOD_ERROR_MS 3u
/* 单板（BOARD_SINGLE）历史工程的云台编码器零点。双板下板使用上面的实测零点，
 * 单板沿用旧值以保证旧工程行为不变。 */
#define CHASSIS_YAW_ZERO_ECD_SINGLE 6128u

/* 遥控通道原始值（VTM/DBUS 11bit）的公共标定，云台与底盘共用同一套中位/量程。
 * CNT 版本用于整数通道差，浮点版本用于比例换算。 */
#define RC_CH_CENTER     1024.0f
#define RC_CH_CENTER_CNT 1024
#define RC_CH_DEADBAND   20
#define RC_CH_RANGE      660.0f

/* Receiver decoding is unchanged. Measured forward push: ch1 increases
 * (1028 -> 1807); ch0 stays within its original neutral deadband. */
#define CHASSIS_RC_FORWARD_CHANNEL 1u
#define CHASSIS_RC_FORWARD_SIGN 1.0f
#define CHASSIS_RC_LEFT_CHANNEL 0u
#define CHASSIS_RC_LEFT_SIGN (-1.0f)

/* Preserve the measured full-forward speed, remove the center discontinuity.
 * Symmetric endpoints are provisional; raw receiver decoding is unchanged. */
#define CHASSIS_RC_CENTER_DEADBAND 20.0f
#define CHASSIS_RC_FULL_SCALE 783.0f
#define CHASSIS_RC_MAX_SPEED_MPS (783.0f / 660.0f)
#define CHASSIS_STOP_MOTOR_RPS 1.0f
/* Bound zero-reference braking; stay released until a new motion request. */
#define CHASSIS_BRAKE_TIMEOUT_MS 300u
/* 速度环输出（rad/s）→ 电调电流指令：16384 对应 20A，故 16384/20 = 819.2。 */
#define CHASSIS_MOTOR_CMD_PER_RPS 819.2f
/* M3508 绕组相电阻近似值，用于下板功率估计的铜损项 R·I²。
 * 堵转（ω≈0）时反电动势项为 0，该项保证功率估计仍有下界（4×10A≈80W）。 */
#define CHASSIS_MOTOR_RESISTANCE_OHM 0.2f
/* 键盘（Km）模式单轴最大平移速度，m/s。 */
#define CHASSIS_KM_MAX_SPEED_MPS 1.5f
/* 电机反馈转速 rpm → rad/s。沿用历史字面值 0.1047f（2π/60 的截断），
 * 不改动是为了保持现有反馈标定不变。 */
#define MOTOR_RPM_TO_RAD_PER_S 0.1047f
/* 弧度 → 度。同样沿用历史字面值，避免引入标定差异。 */
#define CONTROL_RAD_TO_DEG 57.2958f

#define CHASSIS_LINEAR_ACCEL_MPS2 1.5f
/* LOWER: per-axis slew on manual stick release, before wheel mixing. */
#define CHASSIS_RC_STOP_DECEL_MPS2 3.0f
#define CHASSIS_ANGULAR_ACCEL_RPS2 8.0f
/* SwC 下档顺时针自转一圈/秒。俯视逆时针为正，全向轮各自转项为 -wz*D。 */
#define CHASSIS_SPIN_OMEGA_RPS (-6.28318530718f)

/* Synchronous observer reported OPPOSITE with -1: restore angle/rate agreement.
 * This changes velocity feedback only, not the physical motor output sign. */
#define YAW_RATE_SIGN 1.0f
#define YAW_RC_MAX_RATE_DPS 120.0f
#define YAW_RC_MAX_LEAD_DEG 30.0f
#define YAW_RC_MAX_STEP_MS 5u
/* UPPER response tuning: double the previous position stiffness (c=4 -> 8).
 * At a fixed target: position gain = J*K*c, rate gain = J*(K+c).
 * These are provisional gains, not a verified plant tuning. */
#define YAW_SMC_J 0.8f
#define YAW_SMC_K 120.0f
#define YAW_SMC_C 8.0f
#define YAW_SMC_EPSILON 0.8f
/* Command-unit limit, not a measured current in amperes. */
#define YAW_OUTPUT_SIGN 1.0f
#define YAW_OUTPUT_LIMIT 16384.0f
#define YAW_HOLD_ERROR_DEG 0.15f
#define YAW_HOLD_RATE_DPS 1.5f
/* 0: disable the commissioning overspeed/tracking-error stop latch.
 * Non-finite commands and stale input are still rejected independently. */
#ifndef YAW_MOTION_GUARD_ENABLE
#define YAW_MOTION_GUARD_ENABLE 0
#endif
#define YAW_FAULT_RATE_DPS 180.0f
#define YAW_FAULT_ERROR_DEG 45.0f
#define YAW_FAULT_DELAY_MS 50u
#define YAW_RATE_OBSERVER_WINDOW_MS 20u
#define YAW_RATE_OBSERVER_MAX_GAP_MS 10u
#define YAW_RATE_OBSERVER_MIN_DPS 10.0f

#endif
