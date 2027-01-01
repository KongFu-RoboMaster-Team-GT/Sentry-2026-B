#include "chassis_task.h"
#include "motion.h"
#include "control_geometry.h"
#if BOARD_ROLE == BOARD_LOWER
#include "board_link.h"
#include "nav_sample.h"
#include "chassis_control.h"
#include "dvc_referee.h"
#endif

PID_t chassis[4];
PID_t follow_pid;
chassis_motion_value_t chassis_motion;
extern VTM_Data_t key;

/* 每轮方向符号：1=与指令同向，-1=该轮编码器/接线反向。
 * 反馈与下发必须乘同一个符号，否则 PID 会朝错误方向越纠越远（实测形态：
 * 四轮电流打满、车体净力矩≈0、gyro 不转）。
 * 2026-11-28 实测指向 M3（索引 2）为 -1，但需上车用 lab.py diag 双击确认后
 * 才允许改这里；在此之前保持全 1，行为与改动前完全一致。 */
const float chassis_wheel_sign[4] = {1.0f, 1.0f, 1.0f, 1.0f};

/* 左前、右前、左后、右后对应 CAN ID 4、3、1、2。
 * 反馈、离线保护和电流发送共用这张表，表内为从 0 开始的硬件索引。 */
static const uint8_t chassis_wheel_map[4] = {3u, 2u, 0u, 1u};

#if BOARD_ROLE == BOARD_LOWER
static uint8_t chassis_follow_enabled;
static uint8_t slew_in_body_frame;
static float gimbal_vx_applied, gimbal_vy_applied, chassis_omega_applied;
static uint8_t chassis_idle_latched = 1, chassis_brake_timing;
static uint32_t chassis_brake_start;
static uint8_t chassis_last_stop_requested = 1;
static int16_t chassis_last_command[4];

/* ---- 底盘功率限制（输出级，LOWER 专属） ----
 * 模型：P_est = Σ (Ke·I·ω_rotor + R·I²)，整体下限 0。
 * 推导（M3508 + C620，常数取自 DJI 规格）：
 *   M3508 模块空载 482 rpm @24V 为输出轴转速，乘减速比 G=19.20320856
 *   得转子空载角速度 ω0 = 482·G·2π/60 ≈ 969.3 rad/s；
 *   反电动势常数 Ke ≈ 24V/ω0 ≈ 0.0248 V·s/rad（SI 单位下 Kt = Ke）。
 *   单电机电磁功率 P = e·i = Ke·I·ω_rotor（减速比在 Kt·I·G 与 ω_rotor/G
 *   的乘积中相消）；加绕组铜损 R·I²（CHASSIS_MOTOR_RESISTANCE_OHM）。
 * 电流换算：C620 电流指令 16384 ↔ 20A，即 I[A] = cmd/819.2（带符号，
 *   与 CHASSIS_MOTOR_CMD_PER_RPS 同源）。
 * 为什么用带符号功率、且整体下限 0：
 *   反接制动/急停换向瞬间四轮 I 与 ω 反号，Ke·I·ω < 0 是回充——能量
 *   回到母线抵消其他电机的取电，而裁判系统在电源侧测量的是直流净输入
 *   功率、不计回充。若按 |I|·|ω| 双取绝对值，换向瞬间会凭空估出
 *   ~365W 并把输出压到无力，属于误限。求和后 floor 到 0 既与裁判
 *   计量一致，也保证纯回充时不缩输出。
 * 堵转保护：ω=0 时反电动势项为 0，铜损项使估计有界（4×10A → R·ΣI²
 *   ≈ 80W > 60W 默认限，会被正确限幅），旧 |I|·|ω| 模型在堵转下估计
 *   为 0、毫无保护，该问题由铜损项一并覆盖。
 * 缩放策略：超限时立即按 p_limit/p_est 硬缩放（保护不等滤波收敛），
 *   回到限内后缩放系数经一阶滤波缓慢回升，避免在阈值附近抖动。 */
#define CHASSIS_POWER_DEFAULT_W    60.0f
/* 裁判 Robot_Status.Chassis_Power_Max 的合法上限（RM 规则上限之上留裕量）。
 * 超过即视为非法（如未初始化/坏包写出的 65535），钳到该值，防止功率上限虚设。 */
#define CHASSIS_POWER_REFEREE_MAX_W 300.0f
#define CHASSIS_POWER_CMD_PER_AMP  819.2f
#define CHASSIS_POWER_BACK_EMF_K   0.0248f
#define CHASSIS_POWER_FILTER_ALPHA 0.05f

static float chassis_power_scale = 1.0f;
static uint8_t chassis_power_prev_default;

static void chassis_power_limit(void)
{
    float p_est = 0.0f, p_limit, target;
    uint8_t i;
    uint8_t use_default;

    for (i = 0; i < 4; ++i)
    {
        float amp = chassis_motion.motor_output_value[i] / CHASSIS_POWER_CMD_PER_AMP;
        p_est += CHASSIS_POWER_BACK_EMF_K * amp * chassis_motion.wheel_now_omega[i] +
                 CHASSIS_MOTOR_RESISTANCE_OHM * amp * amp;
    }
    /* 回充不算消耗：裁判只计电源侧正向净功率（见上方注释）。 */
    if (p_est < 0.0f) p_est = 0.0f;

    /* 先做掉线检测：本函数由底盘任务 1ms 周期调用，裁判断流超过
     * REFEREE_OFFLINE_TIMEOUT_MS 后 Referee_Status 被置回 DISABLE，
     * 下面的判断随即退回默认功率上限。 */
    Referee_Timeout_Update(&referee);

    /* 裁判系统在线且给出正值时用其功率上限，否则退回固定默认值。
     * 裁判值超过合法上限（如 65535）时钳到 CHASSIS_POWER_REFEREE_MAX_W，
     * 防止非法大值使功率限制虚设。 */
    use_default = !(referee.Referee_Status == Referee_Status_ENABLE &&
                    referee.Robot_Status.Chassis_Power_Max > 0u);
    if (use_default) p_limit = CHASSIS_POWER_DEFAULT_W;
    else
    {
        p_limit = (float)referee.Robot_Status.Chassis_Power_Max;
        if (p_limit > CHASSIS_POWER_REFEREE_MAX_W)
        {
            p_limit = CHASSIS_POWER_REFEREE_MAX_W;
            /* 每 ms 累加而非边沿计数：持续性误钳（如规则上调超 300W 被静默
             * 误限）会让计数线性增长，实测 dump 一眼可辨；边沿计数恒为 1
             * 反而像偶发毛刺。 */
            ++lower_diag.power_clamp_hit_count;
        }
    }

    if (use_default && !chassis_power_prev_default)
        ++lower_diag.power_limit_fallback_count;
    chassis_power_prev_default = use_default;

#if CHASSIS_SPEED_UNLIMITED
    /* 实测解除限速：功率缩放旁路，target 恒 1，四轮输出不再按 p_limit/p_est
     * 缩小。p_est、p_limit 与下方诊断字段照常更新，Watch 仍可看到真实估计功耗。 */
    target = 1.0f;
#else
    target = (p_est > p_limit && p_est > 0.0f) ? p_limit / p_est : 1.0f;
#endif
    chassis_power_scale += CHASSIS_POWER_FILTER_ALPHA * (target - chassis_power_scale);
    if (target < 1.0f) chassis_power_scale = target; /* 超限立即生效 */
    if (chassis_power_scale > 1.0f) chassis_power_scale = 1.0f;
    if (chassis_power_scale < 0.0f) chassis_power_scale = 0.0f;

    for (i = 0; i < 4; ++i)
        chassis_motion.motor_output_value[i] *= chassis_power_scale;

    lower_diag.power_est_w = p_est;
    lower_diag.power_limit_scale = chassis_power_scale;
    lower_diag.power_limit_w = (uint16_t)p_limit;
    lower_diag.power_limit_source = use_default;
    if (chassis_power_scale < 0.999f)
        ++lower_diag.power_limit_active_count;
}
#endif

static void theta_calculate(chassis_motion_value_t *chassis_motion);
static void output_map(float *value);
static void chassis_wheel_inverse_resolution(chassis_motion_value_t *chassis_motion);
static void gimbal_coordinate_resolution(float theta, chassis_motion_value_t *chassis_motion);
static void rc_control(void);

#if BOARD_ROLE == BOARD_LOWER
#define CHASSIS_WHEEL_KP    0.25f
#else
#define CHASSIS_WHEEL_KP    0.45f
#endif

#define CHASSIS_ZERO_EPS_V  0.02f
#define CHASSIS_ZERO_EPS_W  0.05f

/* theta = gimbal yaw relative to chassis, degrees CCW. Positive chassis
 * omega (rad/s CCW) closes a positive offset. */
#define FOLLOW_KP        0.05f
#define FOLLOW_KI        0.002f
#define FOLLOW_OUT_MAX   3.0f  /* rad/s, PID_t.Out_Max stores whole units */
#define FOLLOW_DEAD_ZONE 2.0f

#if BOARD_ROLE == BOARD_LOWER
/* 松杆回中停机链：rc_control 摇杆回中 → 平移目标归零 → 本任务判定
 * stop_requested → gimbal_coordinate_resolution 以 3 m/s² 斜坡把已应用速度归零
 * → 闭环制动：四路速度环以零目标运行，直到四轮轴转速均低于
 * CHASSIS_STOP_MOTOR_RPS 或达到 CHASSIS_BRAKE_TIMEOUT_MS（1000 ms）安全上限。
 * 停稳后置 idle_latched 由 chassis_stop 零电流退出；到上限仍未停稳则记
 * brake_timeout_count 并同样零电流退出（不提供静态驻车）。 */
static uint8_t chassis_can_release(uint8_t stop_requested)
{
    uint8_t i;
    uint8_t slow = 1;
    if (!stop_requested)
    {
        chassis_idle_latched = chassis_brake_timing = 0;
        return 0;
    }
    /* Feedback noise or an external push must not restart a stopped chassis. */
    if (chassis_idle_latched) return 1;
    if (gimbal_vx_applied != 0 || gimbal_vy_applied != 0 ||
        chassis_omega_applied != 0) return 0;
    if (!chassis_brake_timing)
    {
        chassis_brake_start = HAL_GetTick();
        chassis_brake_timing = 1;
    }
    for (i = 0; i < 4; ++i)
        if (fabsf(chassis_motion.wheel_now_omega[i]) >= CHASSIS_STOP_MOTOR_RPS) slow = 0;
    if (slow || (uint32_t)(HAL_GetTick() - chassis_brake_start) >= CHASSIS_BRAKE_TIMEOUT_MS)
    {
        if (!slow) ++lower_diag.brake_timeout_count;
        chassis_idle_latched = 1;
        chassis_brake_timing = 0;
    }
    return chassis_idle_latched;
}
#endif

/* SwC 下档小陀螺：上板/单板由遥控器直接给 sw_spin；
 * 下板经板间链路只拿到 pause 位（board_link 用 ch8 映射，见 control_config.h）。 */
static uint8_t chassis_spin_requested(void)
{
#if BOARD_ROLE == BOARD_LOWER
	return (key.pause != 0u) ? 1u : 0u;
#else
	return (key.sw_spin != 0u) ? 1u : 0u;
#endif
}

/* Select a new rotation request every period, before the stop decision.
 * Never retain a previous command after PC takeover or loss of yaw data. */
static void chassis_select_rotation(void)
{
#if BOARD_ROLE == BOARD_LOWER
    float request = 0.0f;
    board_rotation_t source = ROTATION_FREE;
    if (!board_motion_enabled())
        source = ROTATION_DISABLED;
    else if (chassis_spin_requested())
        source = ROTATION_SPIN;
    else if (key.pc_vel)
        source = board_pc_omega_fresh(&request) ? ROTATION_PC : ROTATION_PC_WAIT;
    else if (key.btn_l)
    {
        const uint8_t yaw_ok = lower_diag.feedback_age_ms[4] <= BOARD_MOTOR_TIMEOUT_MS &&
                               chassis_motion.now_ecd < 8192.0f && board_yaw_enabled();
        source = yaw_ok ? ROTATION_FOLLOW : ROTATION_YAW_INVALID;
    }
    else if (lower_diag.rotation_reselect)
        source = ROTATION_RESELECT;

    chassis_follow_enabled = source == ROTATION_FOLLOW;
    /* Also run the inactive path: it clears the entire PID history. */
    const float follow = chassis_follow_control(&follow_pid, chassis_motion.theta, chassis_follow_enabled);
    if (chassis_follow_enabled) request = follow;
    else if (source == ROTATION_SPIN) request = CHASSIS_SPIN_OMEGA_RPS;
    else if (source == ROTATION_YAW_INVALID || source == ROTATION_DISABLED)
        chassis_omega_applied = 0.0f;
    chassis_motion.chassis_target_omega = request;
    lower_diag.omega_source = (uint8_t)source;
#else
    chassis_motion.chassis_target_omega = chassis_spin_requested() ? CHASSIS_SPIN_OMEGA_RPS : 0.0f;
#endif
}

/* 急停/停车/输入失效共用：清四路速度环与跟随环、清斜坡状态、下发零电流。 */
static void chassis_stop(void)
{
	uint8_t i;
	chassis_motion.chassis_target_vx = 0.0f;
	chassis_motion.chassis_target_vy = 0.0f;
	chassis_motion.chassis_target_omega = 0.0f;
	for (i = 0; i < 4; ++i) PID_Clear_Error(&chassis[i]);
	PID_Clear_Error(&follow_pid);
#if BOARD_ROLE == BOARD_LOWER
    follow_pid.Target = follow_pid.Now = 0.0f;
    lower_diag.omega_applied = 0.0f;
	gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0.0f;
    slew_in_body_frame = 0;
    nav_lower_output(0.0f, 0.0f, 0);
	for (i = 0; i < 4; ++i)
	{
		chassis_motion.wheel_target_omega[i] = 0;
		chassis_motion.motor_output_value[i] = 0;
		chassis_last_command[i] = 0;
	}
#endif
	CAN_cmd_chassis(0, 0, 0, 0);
}

#if BOARD_ROLE == BOARD_LOWER
/* Trust the failed input snapshot even if the next CAN IRQ has arrived.
 * Ordinary idle release in the follow dead zone keeps its selected mode. */
static void chassis_disable(void)
{
    chassis_follow_enabled = 0;
    lower_diag.omega_source = ROTATION_DISABLED;
    chassis_motion.gimbal_target_vx = chassis_motion.gimbal_target_vy = 0.0f;
    chassis_stop();
    chassis_idle_latched = lower_diag.idle_latched = 1;
    chassis_brake_timing = 0;
}
#endif

void CHASSIS_TASK(void const * argument)
{
    uint32_t xLastWakeTime = osKernelSysTick();
    const portTickType xFrequency = 1;
    uint8_t i;
#if BOARD_ROLE == BOARD_LOWER
    uint32_t previous_loop_tick = HAL_GetTick();
    lower_diag.diagnostic_version = 3;
#endif
    /* PID_Init 内部已调用 PID_Clear_Error，无需重复清零。 */
    for (i = 0; i < 4; ++i)
        PID_Init(&chassis[i], CHASSIS_WHEEL_KP, 0.1f, 0.0f, 0.0f, 10.0f, 10.0f, 0.0f);
    PID_Init(&follow_pid, FOLLOW_KP, FOLLOW_KI, 0.0f, 0.0f, 1.0f, FOLLOW_OUT_MAX, FOLLOW_DEAD_ZONE);

	  chassis_motion.gimbal_target_vx = 0.0f;
		chassis_motion.gimbal_target_vy = 0.0f;
		chassis_motion.chassis_target_omega = 0.0f;
    while(1)
    {
#if BOARD_ROLE == BOARD_SINGLE
            if (pc_stop_active()) {
                chassis_stop();
                osDelayUntil(&xLastWakeTime, xFrequency);
                continue;
            }
#endif
#if BOARD_ROLE == BOARD_LOWER
            uint8_t motor_index, saturated = 0;
            uint8_t previous_stale = lower_diag.stale_wheel_mask;
            uint32_t loop_tick = HAL_GetTick();
            uint32_t loop_gap = (uint32_t)(loop_tick - previous_loop_tick);
            previous_loop_tick = loop_tick;
            if (loop_gap > lower_diag.control_max_gap_ms) lower_diag.control_max_gap_ms = loop_gap;
            ++lower_diag.chassis_loop_count;
            lower_diag.stale_wheel_mask = 0;
            for (motor_index = 0; motor_index < 5; ++motor_index)
            {
                lower_diag.feedback_age_ms[motor_index] = board_motor_feedback_age(motor_index);
                if (motor_index < 4 && lower_diag.feedback_age_ms[motor_index] > BOARD_MOTOR_TIMEOUT_MS)
                {
                    lower_diag.stale_wheel_mask |= 1u << motor_index;
                    if (!(previous_stale & (1u << motor_index)))
                        ++lower_diag.feedback_stale_count[motor_index];
                }
            }
            lower_diag.braking = 0;
            /* Only the input source changes. The original speed loop below
             * still executes every 1ms using LOWER's local CAN2 feedback. */
            if (!board_prepare_chassis_input())
            {
                chassis_disable();
                osDelayUntil(&xLastWakeTime, xFrequency);
                continue;
            }
            if (board_take_chassis_reset())
            {
                ++lower_diag.calibration_reset_count;
                for (i = 0; i < 4; ++i) PID_Clear_Error(&chassis[i]);
            }
#endif
					chassis_motion.now_ecd = get_yaw_gimbal_motor_measure_point()->ecd;
					theta_calculate(&chassis_motion);
					
					for (i = 0; i < 4; i++)
					{
							chassis_motion.wheel_now_omega[i] = chassis_wheel_sign[i] *
								get_chassis_motor_measure_point(chassis_wheel_map[i])->speed_rpm * MOTOR_RPM_TO_RAD_PER_S;
					}
					/* 键鼠模式已删除：底盘控制源只剩遥控摇杆（含 CMD05 注入通道），
				 * 始终走遥控路径。PC 速度由 board_link 在 0x320 帧层注入。 */
					rc_control();

                    chassis_select_rotation();

#if BOARD_ROLE == BOARD_LOWER
                    /* 输入失效必须等同于停车：板间 CAN 一旦 bus-off / 断线，
                     * 下板既收不到新指令也收不到急停，key 里的通道值是最后一次
                     * 的注入值，只按"目标是否为零"判断会让底盘按旧指令一直跑
                     * （2026-11-28 实测：CAN bus-off 后急停完全失效）。
                     * 摇杆回中（平移目标归零）同样在此判为 stop_requested，
                     * 随后进入零目标闭环制动，直到四轮停稳或 1000 ms 超时。 */
                    uint8_t stop_requested = !board_motion_enabled() ||
                        (chassis_motion.gimbal_target_vx == 0.0f &&
                         chassis_motion.gimbal_target_vy == 0.0f &&
                         chassis_motion.chassis_target_omega == 0.0f);
                    if (stop_requested && !chassis_last_stop_requested) ++lower_diag.zero_request_count;
                    chassis_last_stop_requested = stop_requested;
#endif
					gimbal_coordinate_resolution(chassis_motion.theta, &chassis_motion);
#if BOARD_ROLE == BOARD_LOWER
                    uint8_t release_chassis = chassis_can_release(stop_requested);
                    lower_diag.idle_latched = chassis_idle_latched;
#endif
			if (
#if BOARD_ROLE == BOARD_LOWER
                release_chassis
#else
                (fabsf(chassis_motion.chassis_target_vx) < CHASSIS_ZERO_EPS_V)
			    && (fabsf(chassis_motion.chassis_target_vy) < CHASSIS_ZERO_EPS_V)
			    && (fabsf(chassis_motion.chassis_target_omega) < CHASSIS_ZERO_EPS_W)
#endif
                )
			{
				chassis_stop();
			}

			else
			{
#if BOARD_ROLE == BOARD_LOWER
                lower_diag.braking = stop_requested;
#endif
				for (i = 0; i < 4; ++i)
					PID_Set_Values(&chassis[i], chassis_motion.wheel_target_omega[i], chassis_motion.wheel_now_omega[i]);

#if BOARD_ROLE == BOARD_LOWER
                {
                    for (i = 0; i < 4; ++i)
                    {
                        /* The mask uses CAN motor IDs, while the PID array uses wheel slots. */
                        if (lower_diag.stale_wheel_mask & (1u << chassis_wheel_map[i]))
                        {
                            PID_Clear_Error(&chassis[i]);
                            chassis_motion.motor_output_value[i] = 0;
                            chassis_last_command[i] = 0;
                            continue;
                        }
                        chassis_speed_pid(&chassis[i], &chassis_motion.motor_output_value[i]);
                        if (fabsf(chassis_motion.motor_output_value[i]) >= chassis[i].Out_Max)
                        {
                            ++lower_diag.wheel_saturation_count[i];
                            saturated |= 1u << chassis_wheel_map[i];
                        }
                    }
                }
#else
				for (i = 0; i < 4; ++i)
					PID_Calculate(&chassis[i], &chassis_motion.motor_output_value[i]);
#endif

			for (i = 0; i < 4; ++i)
			{
				output_map(&chassis_motion.motor_output_value[i]);
				chassis_motion.motor_output_value[i] *= chassis_wheel_sign[i];
			}
#if BOARD_ROLE == BOARD_LOWER
			chassis_power_limit();
            nav_lower_output(chassis_motion.chassis_target_vx, chassis_motion.chassis_target_vy,
                             saturated | (lower_diag.power_limit_scale < 1.0f ? 0x10u : 0u));
#endif
#if BOARD_ROLE == BOARD_LOWER
                {
                    for (i = 0; i < 4; ++i)
                    {
                        int16_t command = (int16_t)chassis_motion.motor_output_value[i];
                        if ((int32_t)command * chassis_last_command[i] < 0)
                            ++lower_diag.wheel_output_sign_flip_count[i];
                        chassis_last_command[i] = command;
                    }
                }
#endif
					/* slot -> hw 重排后再发：CAN_cmd_chassis 的 4 个实参就是硬件电机 0..3 的顺序。 */
					{
						int16_t wheel_out[4];
						for (i = 0; i < 4; ++i)
							wheel_out[chassis_wheel_map[i]] = (int16_t)chassis_motion.motor_output_value[i];
						CAN_cmd_chassis(wheel_out[0], wheel_out[1], wheel_out[2], wheel_out[3]);
					}
			}
				osDelayUntil(&xLastWakeTime,xFrequency);
		}
			    
}

static void gimbal_coordinate_resolution(float theta, chassis_motion_value_t *chassis_motion)
{   
    float32_t sin_theta, cos_theta;
    float vx = chassis_motion->gimbal_target_vx;
    float vy = chassis_motion->gimbal_target_vy;
#if BOARD_ROLE == BOARD_LOWER
    const uint8_t body = nav_cycle.selected || (key.pc_vel && !key.pc_vel_gimbal);
    /* The sampled target is already in body axes, including while braking.
     * R(theta) is needed only for manual motion or a nonzero basis change. */
    sin_theta = 0.0f; cos_theta = 1.0f;
    if (!nav_cycle.selected)
        arm_sin_cos_f32(theta, &sin_theta, &cos_theta);
    else if (!slew_in_body_frame)
    {
        /* On manual handback the previous physical reference is already
         * available. Re-rotating it by today's yaw would add a lateral step. */
        gimbal_vx_applied = chassis_motion->chassis_target_vx;
        gimbal_vy_applied = chassis_motion->chassis_target_vy;
        slew_in_body_frame = 1;
    }
    /* Preserve the physical velocity at a frame change (CMD08, timeout,
     * RC takeover). Only the basis changes. The normal slew is unchanged. */
    if (body != slew_in_body_frame)
    {
        float old_x = gimbal_vx_applied, old_y = gimbal_vy_applied;
        float s = body ? sin_theta : -sin_theta;
        gimbal_vx_applied = cos_theta * old_x - s * old_y;
        gimbal_vy_applied = s * old_x + cos_theta * old_y;
        slew_in_body_frame = body;
    }
    /* 摇杆回中后目标归零：手动平移以 3 m/s²（CHASSIS_RC_STOP_DECEL_MPS2）斜坡
     * 归零，随后四路速度环以零目标闭环制动，直到四轮轴转速均低于
     * CHASSIS_STOP_MOTOR_RPS 或 1000 ms 超时零电流退出。
     * Releasing the translation stick should brake just as fast while
     * turning to follow. Keep the existing PC and spin translation ramps. */
    const float slew_mps2 = (key.pc_vel == 0u && vx == 0.0f && vy == 0.0f &&
                             (chassis_follow_enabled || chassis_motion->chassis_target_omega == 0.0f))
                          ? CHASSIS_RC_STOP_DECEL_MPS2 : CHASSIS_LINEAR_ACCEL_MPS2;
    if (nav_cycle.selected)
        nav_slew(vx, vy, &gimbal_vx_applied, &gimbal_vy_applied, HAL_GetTick());
    else
        control_slew_vector(vx, vy, &gimbal_vx_applied, &gimbal_vy_applied, slew_mps2 * 0.001f);
    vx = gimbal_vx_applied;
    vy = gimbal_vy_applied;
    chassis_omega_applied = control_slew(chassis_motion->chassis_target_omega, chassis_omega_applied,
                                        CHASSIS_ANGULAR_ACCEL_RPS2 * 0.001f);
    /* Keep the unslewed request visible independently of deceleration. */
    lower_diag.omega_applied = chassis_omega_applied;
#else
    arm_sin_cos_f32(theta, &sin_theta, &cos_theta);
#endif
    /* 只有手动和非自主的旧云台系路径才每周期应用 R(theta)。 */
#if BOARD_ROLE == BOARD_LOWER
    if (body)
    {
        chassis_motion->chassis_target_vx = vx;
        chassis_motion->chassis_target_vy = vy;
    }
    else
#endif
    {
        chassis_motion->chassis_target_vx = cos_theta * vx - sin_theta * vy;
        chassis_motion->chassis_target_vy = sin_theta * vx + cos_theta * vy;
    }
    chassis_wheel_inverse_resolution(chassis_motion);
}

static void chassis_wheel_inverse_resolution(chassis_motion_value_t *chassis_motion)
{
    /* 45° 全向轮，按左前、右前、左后、右后计算电机转速。
     * 与原全向轮工程相同，四轮共用 -wz*D。按当前车头和轮位，
     * CAN ID 1..4 的前进符号为 +--+（实车 SwB 误前进时的组合），
     * 左移为 ++--，顺时针自转为 ++++。不要再对右轮单独反号。 */
    const float x = 0.707f * chassis_motion->chassis_target_vx;
    const float y = 0.707f * chassis_motion->chassis_target_vy;
#if BOARD_ROLE == BOARD_LOWER
    const float spin = -chassis_omega_applied * WHEEL_TO_CORE_DISTANCE;
#else
    const float spin = -chassis_motion->chassis_target_omega * WHEEL_TO_CORE_DISTANCE;
#endif
    const float scale = GEAR_RATIO / WHEEL_RADIUS;
    chassis_motion->wheel_target_omega[0] = scale * ( x - y + spin);
    chassis_motion->wheel_target_omega[1] = scale * (-x - y + spin);
    chassis_motion->wheel_target_omega[2] = scale * ( x + y + spin);
    chassis_motion->wheel_target_omega[3] = scale * (-x + y + spin);
}

static void theta_calculate(chassis_motion_value_t *chassis_motion)
{
#if BOARD_ROLE == BOARD_LOWER
    chassis_motion->theta = control_encoder_yaw((uint16_t)chassis_motion->now_ecd,
                                               CHASSIS_YAW_ZERO_ECD, CHASSIS_YAW_ECD_SIGN);
#else
    /* 单板沿用历史零点 6128；不归一化，保持多圈连续。 */
    chassis_motion->theta = control_encoder_deg(chassis_motion->now_ecd,
                                                (float)CHASSIS_YAW_ZERO_ECD_SINGLE);
#endif
}

static void output_map(float *value)
{
    *value *= CHASSIS_MOTOR_CMD_PER_RPS;
}

static void rc_control(void)
{
#if BOARD_ROLE == BOARD_LOWER
    uint16_t channels[2] = {key.ch0, key.ch1};
    if (nav_cycle.selected)
    {
        chassis_motion.gimbal_target_vx = nav_cycle.x;
        chassis_motion.gimbal_target_vy = nav_cycle.y;
        return;
    }
    if (key.pc_vel)
    {
        pc_velocity_decode(key.ch0, key.ch1, &chassis_motion.gimbal_target_vx,
                           &chassis_motion.gimbal_target_vy);
        return;
    }
    chassis_motion.gimbal_target_vx = CHASSIS_RC_FORWARD_SIGN * chassis_rc_axis(channels[CHASSIS_RC_FORWARD_CHANNEL]);
    chassis_motion.gimbal_target_vy = CHASSIS_RC_LEFT_SIGN * chassis_rc_axis(channels[CHASSIS_RC_LEFT_CHANNEL]);
#else
	chassis_motion.gimbal_target_vx =
		control_rc_delta(key.ch0, RC_CH_CENTER_CNT, RC_CH_DEADBAND) / RC_CH_RANGE;
	chassis_motion.gimbal_target_vy =
		-control_rc_delta(key.ch1, RC_CH_CENTER_CNT, RC_CH_DEADBAND) / RC_CH_RANGE;
#endif
}
