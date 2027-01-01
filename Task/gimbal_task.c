#include "gimbal_task.h"
#include "motion.h"
#include "control_config.h"
#include "control_geometry.h"
#include "yaw_control.h"
#if BOARD_ROLE == BOARD_UPPER
#include "board_link.h"
#endif

Sliding yaw;
Sliding pitch;

extern usb_t usb;
extern VTM_Data_t key;
gimbal_t gimbal;
#if BOARD_ROLE == BOARD_UPPER
static control_yaw_tracker_t yaw_tracker;
static control_yaw_guard_t yaw_guard;
static control_yaw_rate_observer_t yaw_rate_observer;
static uint8_t yaw_rc_moving, yaw_rc_tick_seen;
static uint32_t yaw_rc_last_tick;
volatile yaw_diag_t yaw_diag;

static void reset_yaw_rate_observer(void)
{
    control_yaw_rate_reset(&yaw_rate_observer);
    yaw_diag.angle_rate_dps = yaw_diag.gyro_mean_dps = 0;
    yaw_diag.rate_direction = YAW_RATE_DIRECTION_UNKNOWN;
    yaw_diag.last_angle_rate_dps = yaw_diag.last_gyro_mean_dps = 0;
    yaw_diag.last_rate_direction = YAW_RATE_DIRECTION_UNKNOWN;
}

static void reset_yaw_fault(void)
{
    control_yaw_guard_reset(&yaw_guard);
    yaw_rc_moving = yaw_rc_tick_seen = 0;
    yaw_diag.fault = YAW_FAULT_NONE;
    yaw_diag.fault_error_deg = yaw_diag.fault_rate_dps = yaw_diag.fault_raw_output = 0;
    yaw_diag.fault_angle_rate_dps = yaw_diag.fault_gyro_mean_dps = 0;
    yaw_diag.fault_rate_direction = YAW_RATE_DIRECTION_UNKNOWN;
    reset_yaw_rate_observer();
}

static float protected_yaw_output(float raw_output, float rate_dps)
{
    uint32_t previous_fault = yaw_guard.fault;
    yaw_diag.target_deg = gimbal.target_yaw;
    yaw_diag.measured_deg = gimbal.measured_yaw;
    yaw_diag.error_deg = gimbal.yaw_error;
    yaw_diag.rate_dps = rate_dps;
    yaw_diag.target_rate_dps = yaw.error.tar_differential;
    yaw_diag.raw_output = raw_output;
    yaw_diag.fault = control_yaw_guard_update(&yaw_guard, gimbal.yaw_error,
                                             rate_dps, raw_output, HAL_GetTick());
    if (!previous_fault && yaw_diag.fault)
    {
        yaw_diag.fault_error_deg = gimbal.yaw_error;
        yaw_diag.fault_rate_dps = rate_dps;
        yaw_diag.fault_raw_output = raw_output;
        yaw_diag.fault_angle_rate_dps = yaw_diag.angle_rate_dps;
        yaw_diag.fault_gyro_mean_dps = yaw_diag.gyro_mean_dps;
        yaw_diag.fault_rate_direction = yaw_diag.rate_direction;
    }
    /* Braking must not keep the previous torque sign for a slew-down ramp. */
    return yaw_diag.fault ? 0.0f : control_yaw_command(raw_output);
}

static void lock_yaw_target(float measured)
{
    SMC_Clear(&yaw);
    gimbal.target_yaw = measured;
    yaw.error.tar_now = measured;
    yaw.error.tar_last = measured;
}
#endif

static uint8_t rc_control(gimbal_t *gimbal);
uint8_t rc_estop = 0u;   /* SwD 急停状态，全局供底盘/发射模块使用 */
/* CMD01 云台门控（单点）：返回 1 = 上位机云台指令必须被忽略。
 * 键鼠模式已删除（HEAD ≥ 本次 commit），云台控制源只剩"遥控 / 上位机(CMD01)"：
 *   - 遥控器在控制（SwD 急停，或 yaw 摇杆 ch3 偏离中位）时 CMD01 被忽略，
 *     待执行量被清空；摇杆回中 / 急停解除后 CMD01 自动重新生效；
 *   - ch2 偏离中位只接管 pitch，不屏蔽 yaw；回中不补执行旧 pitch 增量。
 *   - 优先级：SwD 急停 > 遥控摇杆 > CMD01。急停三路（SwD/CMD04/校准）
 *     语义不变，在任务主流程中另有独立清零路径。 */
static uint8_t pc_aim_suppressed(void)
{
	return rc_estop ||
        (board_rc_input_valid() && control_rc_delta(key.ch3, RC_CH_CENTER_CNT, RC_CH_DEADBAND) != 0);
}
static void pitch_constraint(gimbal_t *gimbal);
static void yaw_constraint(gimbal_t *gimbal);

#define RC_PITCH_ABS_MAX_DEG 32.0f

/* SwA 扫图，负值顺时针。仅改变巡逻目标，手动 yaw 与 CMD01 独立。 */
#define PATROL_YAW_RATE_RAD_S (-2.5f)
#define PATROL_YAW_ACCEL_RAD_S2 10.0f

/* CMD01 视觉增量按 20 Hz 到达（单帧 yaw ≤4°、pitch ≤2°）。若整帧直接累加进
 * 目标角，1 kHz 的 SMC_ErrorUpdate 会把 4° 当成 1 ms 内的目标角速度
 * （4000°/s），每帧打出一记单周期满幅电流脉冲，云台表现为抖动；遥控 yaw
 * 满杆的目标角速率只有 120°/s，所以遥控不抖。这里把 CMD01 增量也按 120°/s
 * 逐毫秒写入目标角：4° 用 33 ms 写完，小于 50 ms 帧周期，不积压。 */
#define PC_AIM_TARGET_RATE_DPS 120.0f
#define PC_AIM_TARGET_STEP_DEG (PC_AIM_TARGET_RATE_DPS * SAMPLE_PERIOD)
/* 2027-01-01 晚：上面只限制了单周期目标阶跃，仍把一包增量按 120°/s 在若干毫秒
 * 内写完再停（如 30°/s 匀速 = 1.5°/包 → 12.5 ms 写满 + 37.5 ms 停顿），目标角
 * 速度呈 20 Hz 脉冲，云台 yaw 转动时仍抖动。下面按实测包间隔（默认 50 ms）把
 * 待写增量均摊到每一毫秒，保持连续目标角速度，同时保留 120°/s 上限。 */
#define PC_AIM_PERIOD_DEFAULT_MS 50.0f
#define PC_AIM_PERIOD_MIN_MS 5u
#define PC_AIM_PERIOD_MAX_MS 200u

#define PITCH_RATE_LPF_ALPHA 0.10f
#define PITCH_HOLD_ERR_DEG 0.20f
#define PITCH_HOLD_RATE_DPS 2.5f
#define PITCH_CMD_LIMIT 12000.0f
#define PITCH_CMD_DEADZONE 90.0f
#define PITCH_CMD_SLEW_STEP 120.0f

static float clamp_f32(float x, float min_v, float max_v)
{
    if (x > max_v)
    {
        return max_v;
    }
    if (x < min_v)
    {
        return min_v;
    }
    return x;
}

/* 计算本毫秒应写入 target_yaw 的增量（度）。pending 为剩余未写增量；period_ms 为
 * 估计的 CMD01 包间隔；age_ms 为距上一个包的毫秒数。把 pending 均摊到预计的下一包
 * 到达之前（remain = period - age，至少 1 ms），并仍受 max_step（120°/s*1ms）约束。
 * 稳态下每毫秒写入量恒定（如 1.5°/50 ms → 0.03°/ms = 30°/s 连续），不再突发。 */
static float pc_yaw_aim_step(float *pending, float period_ms, float age_ms, float max_step)
{
    float remain, step;
    if (*pending == 0.0f)
    {
        return 0.0f;
    }
    remain = period_ms - age_ms;
    if (remain < 1.0f)
    {
        remain = 1.0f;
    }
    step = clamp_f32(*pending / remain, -max_step, max_step);
    if (control_abs(step) > control_abs(*pending))
    {
        step = *pending;
    }
    *pending -= step;
    return step;
}

/* 协议 v3：CMD01 可带 yaw_omega/pitch_omega（度/秒前馈）。omega 非零且与待写增量
 * 同号时按 omega 给出的角速度逐毫秒写入（上限仍为 120°/s），否则回退到按包间隔
 * 均摊的旧路径（omega=0 时行为与旧固件完全一致）。 */
static float pc_yaw_aim_step_omega(float *pending, float period_ms, float age_ms,
                                   float omega_dps, float max_step)
{
    float step;
    if (*pending == 0.0f)
    {
        return 0.0f;
    }
    if (omega_dps == 0.0f || ((omega_dps > 0.0f) != (*pending > 0.0f)))
    {
        return pc_yaw_aim_step(pending, period_ms, age_ms, max_step);
    }
    step = omega_dps * SAMPLE_PERIOD;
    if (step > max_step)
    {
        step = max_step;
    }
    if (step < -max_step)
    {
        step = -max_step;
    }
    if (control_abs(step) > control_abs(*pending))
    {
        step = *pending;
    }
    *pending -= step;
    return step;
}

/* pitch 前馈角速度对应的每毫秒写入步长（度/ms），上限沿用 120°/s。 */
static float pc_pitch_slew_step(float omega_dps)
{
    float step;
    if (omega_dps == 0.0f)
    {
        return PC_AIM_TARGET_STEP_DEG;
    }
    step = control_abs(omega_dps) * SAMPLE_PERIOD;
    if (step > PC_AIM_TARGET_STEP_DEG)
    {
        step = PC_AIM_TARGET_STEP_DEG;
    }
    return step;
}

void GIMBAL_TASK(void const *pvParameters)
{
    uint32_t xLastWakeTime = osKernelSysTick();
    const portTickType xFrequency = 1;

    SMC_Init(&pitch);
    SMC_Init(&yaw);
#if BOARD_ROLE == BOARD_UPPER
    reset_yaw_fault();
#endif

    gimbal.target_yaw = 0.0f;
    gimbal.target_pitch = 0.0f;

#if BOARD_ROLE == BOARD_UPPER
    SMC_SetParam_Exponent(&yaw, YAW_SMC_J, YAW_SMC_K, YAW_SMC_C, YAW_SMC_EPSILON, 2.0f, 16384.0f, 0.0f);
#else
    SMC_SetParam_Exponent(&yaw, 0.8f, 120.0f, 15.0f, 0.8f, 2.0f, 16384.0f, 0.0f);
#endif
	SMC_SetParam_EISMC(&pitch, 1.0f, 90.0f, 10.0f, 2.5f, 12.0f, 1.0f, 12000.0f, 0.0f);

	osDelay(500);
#if BOARD_ROLE == BOARD_UPPER
    /* Do not replay 500 missed 1ms iterations after the startup delay. */
    xLastWakeTime = osKernelSysTick();
#endif

    /* 启动时将目标角锁到当前姿态，避免追 0 引起抖动 */
#if BOARD_ROLE == BOARD_UPPER
    gimbal.measured_yaw = control_unwrap_yaw(&yaw_tracker, mahony.YAW);
    lock_yaw_target(gimbal.measured_yaw);
#else
    gimbal.target_yaw = mahony.YAW;
#endif
    gimbal.target_pitch = mahony.PITCH;
    pc_note_attitude(mahony.YAW);
    SMC_IntegralClear(&yaw);
    SMC_IntegralClear(&pitch);

    float pitch_rate_dps_lpf = 0.0f;
    float yaw_rate_dps_lpf = 0.0f;
    float pitch_cmd_last = 0.0f;
    float patrol_rate_rad_s = 0.0f;
    /* Absolute RC pitch is recalculated every millisecond. Hold the PC
     * reference separately; a consumed increment must never be replayed. */
    float pc_pitch_ref = 0.0f;
    uint8_t pc_pitch_active = 0;
    /* CMD01 增量缓冲：pending 为尚未写入目标角的 yaw 增量，applied 为 pitch 已写入值。
     * yaw 按实测包间隔（period_ms）均摊写入；last_ms==0 表示尚未/已清空重新计时。 */
    float pc_yaw_pending = 0.0f;
    float pc_yaw_period_ms = PC_AIM_PERIOD_DEFAULT_MS;
    uint32_t pc_yaw_last_ms = 0u;
    float pc_pitch_applied = 0.0f;
    float pc_yaw_omega_dps = 0.0f;     /* CMD01 v3 角速度前馈（度/秒） */
    float pc_pitch_omega_dps = 0.0f;

    uint8_t last_sw = key.sw;
#if BOARD_ROLE == BOARD_UPPER
    uint8_t yaw_was_enabled = 0;
#endif
    while (1)
    {
            pc_note_attitude(mahony.YAW);
#if BOARD_ROLE == BOARD_SINGLE
            if (pc_stop_active())
            {
                patrol_rate_rad_s = 0.0f;
                pc_pitch_active = 0;
                pc_clear_command();
                CAN_cmd_pitch(0); CAN_cmd_yaw(0);
                SMC_Clear(&yaw); SMC_Clear(&pitch);
                gimbal.target_yaw = mahony.YAW;
                gimbal.target_pitch = mahony.PITCH;
                pitch_cmd_last = yaw_rate_dps_lpf = pitch_rate_dps_lpf = 0;
                osDelayUntil(&xLastWakeTime, xFrequency);
                continue;
            }
#endif
#if BOARD_ROLE == BOARD_UPPER
            uint8_t valid_yaw = control_finite(mahony.YAW) && control_finite(mahony.g_smc[2]);
            uint8_t valid_pitch = control_finite(mahony.PITCH) && control_finite(mahony.g_smc[1]);
            if (calibrate.flag == 1 || !board_motion_enabled())
            {
                patrol_rate_rad_s = 0.0f;
                pc_pitch_active = 0;
                pc_yaw_pending = 0.0f;
                pc_yaw_last_ms = 0u;
                pc_clear_command();
                CAN_cmd_pitch(0); CAN_cmd_yaw(0);
                if (calibrate.flag == 1) CAN_cmd_shoot(0, 0, 0);
                if (valid_yaw)
                {
                    yaw_tracker.initialized = 0;
                    gimbal.measured_yaw = control_unwrap_yaw(&yaw_tracker, mahony.YAW);
                    lock_yaw_target(gimbal.measured_yaw);
                }
                if (valid_pitch)
                {
                    gimbal.target_pitch = mahony.PITCH;
                    SMC_IntegralClear(&pitch);
                }
                pitch_cmd_last = 0;
                control_yaw_guard_pause(&yaw_guard);
                yaw_rc_moving = yaw_rc_tick_seen = 0;
                reset_yaw_rate_observer();
                yaw_diag.output = 0;
                yaw_rate_dps_lpf = 0; pitch_rate_dps_lpf = 0;
                gimbal.yaw_output = 0; gimbal.pitch_output = 0;
                yaw_was_enabled = 0;
                osDelayUntil(&xLastWakeTime, xFrequency);
                continue;
            }
            if (valid_yaw)
            {
                gimbal.measured_yaw = control_unwrap_yaw(&yaw_tracker, mahony.YAW);
                if (!yaw_was_enabled)
                {
                    lock_yaw_target(gimbal.measured_yaw);
                    yaw_was_enabled = 1;
                }
            }
            else
            {
                /* Invalid yaw feedback must not disable a healthy pitch axis. */
                SMC_Clear(&yaw);
                yaw_tracker.initialized = 0;
                control_yaw_guard_pause(&yaw_guard);
                yaw_rc_moving = yaw_rc_tick_seen = 0;
                reset_yaw_rate_observer();
                yaw_rate_dps_lpf = 0;
                yaw_was_enabled = 0;
            }
#endif
            if (key.sw != last_sw)
            {
                pc_pitch_active = 0;
                pc_yaw_pending = 0.0f;
                pc_yaw_last_ms = 0u;
                last_sw = key.sw;
#if BOARD_ROLE == BOARD_UPPER
                if (valid_yaw) lock_yaw_target(gimbal.measured_yaw);
                reset_yaw_fault();
#else
                gimbal.target_yaw = mahony.YAW;
#endif
                gimbal.target_pitch = mahony.PITCH;
                SMC_IntegralClear(&yaw);
                SMC_IntegralClear(&pitch);
            }

			/* 急停开关 = SwD（ch9）：通道 > 0（上拨）= 急停，下拨 = 正常。
			 * 2026-12-19 注释纠正：原注释写"ch7 / 负=急停"是历史错误，
			 * 实际 key.sw_estop=(ch9>0)（remote_control.c:289/330）。
			 * 巡航(sw_patrol)与全部云台输出都受这道急停门控——拨错方向会
			 * 表现为"SWA 拨上也不巡航"，先确认 SwD 在下位。 */
			rc_estop = key.sw_estop;

			/* CMD01 云台门控（单点）：键鼠模式已删除，云台控制源只剩
			 * 遥控器与上位机 CMD01 两条。见 pc_aim_suppressed()。 */
			{
                float pc_aim_yaw, pc_aim_pitch;
                float pc_aim_yaw_omega, pc_aim_pitch_omega;
                uint8_t manual_pitch = rc_estop ? 0u : rc_control(&gimbal);
                uint8_t allow_pitch = !manual_pitch && !calibrate.flag;
#if BOARD_ROLE == BOARD_UPPER
                allow_pitch = allow_pitch && valid_pitch;
#endif
                if (pc_aim_suppressed())
                {
                    pc_pitch_active = 0;
                    pc_yaw_pending = 0.0f;
                    pc_yaw_last_ms = 0u;
                    pc_yaw_omega_dps = 0.0f;
                    pc_pitch_omega_dps = 0.0f;
                    pc_clear_command();
                }
                else
                {
                    /* ch2 only takes over pitch. Keep yaw arbitration unchanged. */
                    uint8_t fresh;
                    uint8_t pending = pc_take_aim_snapshot_ex(&pc_aim_yaw, &pc_aim_pitch,
                        &pc_aim_yaw_omega, &pc_aim_pitch_omega, &fresh);
                    if (!allow_pitch || !fresh) pc_pitch_active = 0;
                    if (pending)
                    {
                        uint32_t now_ms = HAL_GetTick();
                        if (pc_yaw_last_ms != 0u)
                        {
                            uint32_t gap_ms = now_ms - pc_yaw_last_ms;
                            if (gap_ms >= PC_AIM_PERIOD_MIN_MS && gap_ms <= PC_AIM_PERIOD_MAX_MS)
                            {
                                pc_yaw_period_ms += 0.25f * ((float)gap_ms - pc_yaw_period_ms);
                            }
                        }
                        pc_yaw_last_ms = now_ms;
                        pc_yaw_omega_dps = pc_aim_yaw_omega;
                        pc_pitch_omega_dps = pc_aim_pitch_omega;
                        pc_yaw_pending += pc_aim_yaw;
                        if (allow_pitch && pc_aim_pitch != 0.0f)
                        {
                            if (!pc_pitch_active)
                            {
                                pc_pitch_ref = gimbal.target_pitch;
                                pc_pitch_applied = gimbal.target_pitch;
                            }
                            pc_pitch_ref = clamp_f32(pc_pitch_ref + pc_aim_pitch,
                                -RC_PITCH_ABS_MAX_DEG, RC_PITCH_ABS_MAX_DEG);
                            pc_pitch_active = 1;
                        }
                    }
                    /* 把 CMD01 yaw 增量按包间隔均摊；带 omega 前馈时按其角速度写入。 */
                    gimbal.target_yaw += pc_yaw_aim_step_omega(&pc_yaw_pending,
                        pc_yaw_period_ms,
                        (float)(uint32_t)(HAL_GetTick() - pc_yaw_last_ms),
                        pc_yaw_omega_dps, PC_AIM_TARGET_STEP_DEG);
                    if (pc_pitch_active)
                    {
                        pc_pitch_applied = control_slew(pc_pitch_ref, pc_pitch_applied,
                                                        pc_pitch_slew_step(pc_pitch_omega_dps));
                        gimbal.target_pitch = pc_pitch_applied;
                    }
                }
			}

            /* SwA 决定扫图，CMD07 不覆盖实体开关。接管或停止时立即撤掉
             * 巡逻增量，再次启用时从零加速。控制器的目标角使用度。 */
            if (!rc_estop && key.sw_patrol && !pc_stop_active() && !calibrate.flag &&
#if BOARD_ROLE == BOARD_UPPER
                valid_yaw && board_rc_input_valid() &&
#endif
                control_rc_delta(key.ch3, RC_CH_CENTER_CNT, RC_CH_DEADBAND) == 0)
            {
                patrol_rate_rad_s = control_slew(PATROL_YAW_RATE_RAD_S, patrol_rate_rad_s,
                                                 PATROL_YAW_ACCEL_RAD_S2 * SAMPLE_PERIOD);
                gimbal.target_yaw += patrol_rate_rad_s * CONTROL_RAD_TO_DEG * SAMPLE_PERIOD;
            }
            else
            {
                patrol_rate_rad_s = 0.0f;
            }

#if BOARD_ROLE != BOARD_UPPER
      zerocheckangle(&gimbal.target_yaw, &mahony.YAW);
#endif
			pitch_constraint(&gimbal);
			yaw_constraint(&gimbal);

        float pitch_rate_dps = mahony.g_smc[1] * CONTROL_RAD_TO_DEG;
        float yaw_rate_dps = mahony.g_smc[2] * CONTROL_RAD_TO_DEG;
#if BOARD_ROLE == BOARD_UPPER
        if (valid_yaw)
        {
        yaw_diag.gyro_z_dps = yaw_rate_dps;
        yaw_rate_dps *= YAW_RATE_SIGN;
        control_yaw_rate_observe(&yaw_rate_observer, gimbal.measured_yaw, yaw_rate_dps, HAL_GetTick());
        yaw_diag.angle_rate_dps = yaw_rate_observer.angle_rate_dps;
        yaw_diag.gyro_mean_dps = yaw_rate_observer.gyro_mean_dps;
        yaw_diag.rate_direction = yaw_rate_observer.direction;
        yaw_diag.last_angle_rate_dps = yaw_rate_observer.last_angle_rate_dps;
        yaw_diag.last_gyro_mean_dps = yaw_rate_observer.last_gyro_mean_dps;
        yaw_diag.last_rate_direction = yaw_rate_observer.last_direction;
#endif
        yaw_rate_dps_lpf += PITCH_RATE_LPF_ALPHA * (yaw_rate_dps - yaw_rate_dps_lpf);

#if BOARD_ROLE == BOARD_UPPER
        /* A +/-360 representation change is not a commanded angular velocity. */
        yaw.error.tar_last = gimbal.target_yaw - control_wrap_deg(gimbal.target_yaw - yaw.error.tar_last);
        SMC_ErrorUpdate(&yaw, gimbal.target_yaw, gimbal.measured_yaw, yaw_rate_dps_lpf);
#else
        SMC_ErrorUpdate(&yaw, gimbal.target_yaw, mahony.YAW, yaw_rate_dps_lpf);
#endif
        gimbal.yaw_output = SMC_Calculate(&yaw);
#if BOARD_ROLE == BOARD_UPPER
        gimbal.yaw_error = control_wrap_deg(gimbal.target_yaw - gimbal.measured_yaw);
        gimbal.yaw_output = protected_yaw_output(gimbal.yaw_output, yaw_rate_dps_lpf);
        if (control_abs(gimbal.yaw_error) < YAW_HOLD_ERROR_DEG &&
            control_abs(yaw_rate_dps_lpf) < YAW_HOLD_RATE_DPS)
        {
            gimbal.yaw_output = 0;
            SMC_IntegralClear(&yaw);
        }
        yaw_diag.output = gimbal.yaw_output;
        }
        else
        {
            gimbal.yaw_output = yaw_diag.output = 0;
        }
        if (valid_pitch && control_finite(gimbal.target_pitch))
        {
#endif
        pitch_rate_dps_lpf += PITCH_RATE_LPF_ALPHA * (pitch_rate_dps - pitch_rate_dps_lpf);
			SMC_ErrorUpdate(&pitch, gimbal.target_pitch, mahony.PITCH, pitch_rate_dps_lpf);
			gimbal.pitch_output = SMC_Calculate(&pitch);

        gimbal.pitch_output = -1.0f * gimbal.pitch_output;

        if ((control_abs(gimbal.target_pitch - mahony.PITCH) < PITCH_HOLD_ERR_DEG)
            && (control_abs(pitch_rate_dps_lpf) < PITCH_HOLD_RATE_DPS))
        {
            gimbal.pitch_output = 0.0f;
            SMC_IntegralClear(&pitch);
        }

        gimbal.pitch_output = clamp_f32(gimbal.pitch_output, -PITCH_CMD_LIMIT, PITCH_CMD_LIMIT);
        gimbal.pitch_output = control_slew(gimbal.pitch_output, pitch_cmd_last, PITCH_CMD_SLEW_STEP);
        pitch_cmd_last = gimbal.pitch_output;

        if (control_abs(gimbal.pitch_output) < PITCH_CMD_DEADZONE)
        {
            gimbal.pitch_output = 0.0f;
        }
#if BOARD_ROLE == BOARD_UPPER
        }
        else
        {
            SMC_Clear(&pitch);
            pitch_rate_dps_lpf = pitch_cmd_last = 0;
            gimbal.pitch_output = 0;
        }
#endif
			
			if (calibrate.flag != 1)
			{
        CAN_cmd_pitch((int16_t)gimbal.pitch_output);
        CAN_cmd_yaw((int16_t)gimbal.yaw_output);
			}
			else if (calibrate.flag == 1)
			{
				CAN_cmd_pitch(0);
				CAN_cmd_shoot(0,0,0);
                gimbal.target_yaw = mahony.YAW;
                gimbal.target_pitch = mahony.PITCH;
                SMC_IntegralClear(&yaw);
                SMC_IntegralClear(&pitch);
                pitch_cmd_last = 0.0f;
			}
        osDelayUntil(&xLastWakeTime,xFrequency);
    }
}


/* The same sample and deadband determine both RC pitch and PC takeover. */
static uint8_t rc_control(gimbal_t *gimbal)
{
    /* 没有有效遥控输入时 key 里通道全是 0，而中位是 1024：直接算会得到 -1024 的满偏，
     * 上电后云台朝一个方向一直转，接上遥控器才停（2026-12-03 实测）。
     * 无输入 -> 按中位处理，云台保持不动。 */
    const uint8_t rc_valid = board_rc_input_valid();
    int16_t ch3_delta = rc_valid ?
        control_rc_delta(key.ch3, RC_CH_CENTER_CNT, RC_CH_DEADBAND) : 0;
    int16_t ch2_delta = rc_valid ?
        control_rc_delta(key.ch2, RC_CH_CENTER_CNT, RC_CH_DEADBAND) : 0;
    float pitch_axis = (float)ch2_delta / RC_CH_RANGE;
#if BOARD_ROLE == BOARD_UPPER
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = yaw_rc_tick_seen ? (uint32_t)(now - yaw_rc_last_tick) : 1u;
    yaw_rc_last_tick = now; yaw_rc_tick_seen = 1;
    /* Replaying task iterations or resuming a debugger must not accumulate
     * a burst of stick motion. Normal control uses the measured 1ms period. */
    if (elapsed > YAW_RC_MAX_STEP_MS) elapsed = 1u;
    if (ch3_delta != 0)
    {
        float axis = clamp_f32((float)ch3_delta / RC_CH_RANGE, -1.0f, 1.0f);
        float lead, requested, constrained;
        if (!yaw_rc_moving)
        {
            lock_yaw_target(gimbal->measured_yaw);
            yaw_rc_moving = 1;
        }
        requested = gimbal->target_yaw + MOUSE_X_MAP * axis * YAW_RC_MAX_RATE_DPS * ((float)elapsed * 0.001f);
        lead = control_wrap_deg(requested - gimbal->measured_yaw);
        constrained = gimbal->measured_yaw +
            clamp_f32(lead, -YAW_RC_MAX_LEAD_DEG, YAW_RC_MAX_LEAD_DEG);
        /* A lead-limit reference correction is not a velocity command. */
        yaw.error.tar_last += constrained - requested;
        gimbal->target_yaw = constrained;
    }
    else if (yaw_rc_moving)
    {
        /* Latch once on stick release; subsequent centered iterations keep
         * this reference so a disturbance produces restoring torque. */
        lock_yaw_target(gimbal->measured_yaw);
        yaw_rc_moving = 0;
    }
#else
    gimbal->target_yaw += MOUSE_X_MAP * ch3_delta * 0.0001f;
#endif
    gimbal->target_pitch = clamp_f32(MOUSE_Y_MAP * pitch_axis * RC_PITCH_ABS_MAX_DEG,
                                     -RC_PITCH_ABS_MAX_DEG,
                                     RC_PITCH_ABS_MAX_DEG);
    return ch2_delta != 0;
}

static void pitch_constraint(gimbal_t *gimbal)
{
    gimbal->target_pitch = clamp_f32(gimbal->target_pitch,
                                     -RC_PITCH_ABS_MAX_DEG, RC_PITCH_ABS_MAX_DEG);
}

static void yaw_constraint(gimbal_t *gimbal)
{
#if BOARD_ROLE == BOARD_UPPER
    if (!control_finite(gimbal->target_yaw)) lock_yaw_target(gimbal->measured_yaw);
    /* 连续角目标不再按 measured 重新 wrap 到 ±180°：measured_yaw 是连续解算，
     * target_yaw 也由连续增量累加，两者同表示。旧实现误差越过 180° 时目标会
     * 瞬间跳到等效反向角，连续扫描/视觉增量会被迫反转并抖动。 */
#else
    gimbal->target_yaw = (gimbal->target_yaw > 180.0f) ? 180.0f : 
                         (gimbal->target_yaw < -180.0f) ? -180.0f : 
                         gimbal->target_yaw;
#endif
}
