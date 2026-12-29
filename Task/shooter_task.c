#include "shooter_task.h"
#include "remote_control.h"
#include <math.h>

PID_t shooter[3];
shooter_control_t shooter_control;
extern VTM_Data_t key;

static void shooter_gate_update(shooter_control_t *shooter_control);
static void output_map(float *value);
static void shooter_jam_update(void);

/* 复位热控发弹检测状态机（仅在从 REVERSE 退出时调用）。
 * 反转期整次跳过 HeatPredict_Update，状态机被冻结在 SUSPECT；解冻恢复后若
 * 电流短暂超阈值再回落（正转浪涌 / 关断后反转电流消失被当成"电流回落"），
 * SUSPECT→CONFIRM 会把未射出的退弹虚增 +10，且 CONFIRM 清 idle_time 使
 * 裁判 0.30s 强制同步失效、虚高可累积。复位后从 STOP→PRECHECK 干净起步，
 * 必须先见正常转速才重新进入发弹检测。 */
static void shooter_jam_heat_reset(void)
{
    hp.state = HEAT_STOP;
    hp.suspect_time = 0.0f;
}

/* 拨弹堵转检测 / 反转退弹状态机：NORMAL -> (堵转持续 JAM_MS) -> REVERSE -> (M_MS) -> NORMAL。
 * 任何 shoot_flag==0（SwB 关断 / 急停 / 校准 / 失联 / 未上板）立即回 NORMAL。 */
static void shooter_jam_update(void)
{
    if (shooter_control.shoot_flag == 0u)
    {
        /* 关断打断 REVERSE 同样是"解冻"，热控状态机一并复位 */
        if (shooter_control.jam_state == SHOOTER_TRIGGER_REVERSE)
        {
            shooter_jam_heat_reset();
        }
        shooter_control.jam_state = SHOOTER_TRIGGER_NORMAL;
        shooter_control.jam_timer = 0;
        shooter_control.reverse_timer = 0;
        return;
    }

    if (shooter_control.jam_state == SHOOTER_TRIGGER_REVERSE)
    {
        ++shooter_control.reverse_timer;
        if (shooter_control.reverse_timer >= SHOOTER_JAM_REVERSE_MS)
        {
            shooter_control.jam_state = SHOOTER_TRIGGER_NORMAL;
            shooter_control.jam_timer = 0;
            shooter_control.reverse_timer = 0;
            shooter_jam_heat_reset();
        }
        return;
    }

    /* 堵转判据：有拨弹目标、实际转速远低于目标、电流持续超限。
     * 热控停射（目标为 0）不算堵转；正常射弹的瞬时电流尖峰 + 转速跌落
     * 持续时间远短于 JAM_MS，靠持续时间窗区分。 */
    if (shooter_control.target_trigger_omega > 1.0f &&
        shooter_control.trigger_omega <
            shooter_control.target_trigger_omega * SHOOTER_JAM_SPEED_RATIO &&
        shooter_control.trigger_current >= (float)SHOOTER_JAM_CURRENT_TH)
    {
        ++shooter_control.jam_timer;
        if (shooter_control.jam_timer >= SHOOTER_JAM_DETECT_MS)
        {
            shooter_control.jam_state = SHOOTER_TRIGGER_REVERSE;
            shooter_control.reverse_timer = 0;
            shooter_control.jam_timer = 0;
            /* 进入反转先清拨弹环积分，防止恢复瞬间积分残留 / D 项冲击 */
            PID_Clear_Error(&shooter[2]);
        }
    }
    else
    {
        shooter_control.jam_timer = 0;
    }
}

void SHOOTER_TASK(void const * argument)
{
    uint32_t xLastWakeTime = osKernelSysTick();
    const portTickType xFrequency = 1;

    PID_Init(&shooter[0], 0.15f, 0.3f, 0.002f, 0.0f, 10.0f, 10.0f, 0.0f);
    PID_Init(&shooter[1], 0.15f, 0.3f, 0.002f, 0.0f, 10.0f, 10.0f, 0.0f);
    /* 积分限幅保持原值（60，与输出限幅 10 不同量级是原始整定，不动）。
     * 热量限幅把目标射速压到 0 时，由下面的"零目标"分支清积分，
     * 避免积分把输出顶在 +Out_Max 让拨弹轮持续空转。 */
    PID_Init(&shooter[2], 0.1f, 0.02f, 0.0f, 0.0f, 60.0f, 10.0f, 0.0f);
		/* 任务周期 1ms（configTICK_RATE_HZ=1000），dt 传 0.002 会把冷却速率算成 2 倍，
		 * 预测热量系统性偏低、热控偏乐观。 */
		HeatPredict_Init(&hp, ROBOT_INFANTRY, INFANTRY_HEAT_MODE_BURST, 0.001f, 7000);
	/* Positive speed is the forward direction for the current trigger installation. */
	shooter_control.target_trigger_omega = 800.0f;
	shooter_control.desire_trigger_omega = 800.0f;
	shooter_control.max_trigger_omega = 1000.0f;

    while(1)
    {
            /* 控制源门控（单点）：键鼠模式已删除，发射请求只剩两条——
             * 遥控 SwB 总开关与上位机 CMD01 auto_fire，语义见 shooter_gate_update。 */
            shooter_gate_update(&shooter_control);
            /* 急停 / 校准 / 上板输入失效：发射机构（摩擦轮+拨弹）一起清零 */
            if (pc_stop_active() || calibrate.flag == 1)
            {
                shooter_control.shoot_flag = 0;
            }
#if BOARD_ROLE == BOARD_UPPER
            if (!board_motion_enabled())
            {
                shooter_control.shoot_flag = 0;
            }
#endif
            pc_note_fire(shooter_control.shoot_flag);
			
			shooter_control.friction_omega[0] = get_friction_motor_measure_point(0)->speed_rpm * 0.1047f;
      shooter_control.friction_omega[1] = get_friction_motor_measure_point(1)->speed_rpm * 0.1047f;
      shooter_control.trigger_omega = get_trigger_motor_measure_point()->speed_rpm / 6.0f;
			shooter_control.trigger_current = get_trigger_motor_measure_point()->given_current;
			
			/* 拨弹堵转检测 / 反转退弹状态机（参数见 shooter_task.h） */
			shooter_jam_update();

			/* 反转期间屏蔽发弹检测：反转把电流从堵转高位拉成负值，若继续喂给
			 * 热控状态机，"电流回落"会被误判为 HEAT_CONFIRM（弹丸挤出），
			 * 虚增一发热量导致误停射。选整次跳过 update 而非加 suppress 参数：
			 * 状态机与冷却一并冻结，Qnow 只会偏高（保守方向，不放行超量射击），
			 * 且不改 heat_control.c 接口、不影响其并行改动。 */
			if (shooter_control.jam_state != SHOOTER_TRIGGER_REVERSE)
			{
				HeatPredict_Update(&hp, &referee, shooter_control.trigger_current, shooter_control.trigger_omega, shooter_control.target_trigger_omega);
			}
            // 旧实现：直接把负转速传入“发/秒”接口，函数内部会把负值钳为 0，导致无输出。
            // shooter_control.target_trigger_omega = HeatPredict_ComputeSafeFireRate(&hp, shooter_control.desire_trigger_omega, shooter_control.max_trigger_omega);

            // 新实现：转速(单位约为 rpm) -> 发速(rps) 进行热控限幅，再换回带方向的目标转速。
            {
                float desire_fire_rate = fabsf(shooter_control.desire_trigger_omega) / 60.0f;
                float max_fire_rate = fabsf(shooter_control.max_trigger_omega) / 60.0f;
                float safe_fire_rate = HeatPredict_ComputeSafeFireRate(&hp, desire_fire_rate, max_fire_rate);
                float direction = (shooter_control.desire_trigger_omega < 0.0f) ? -1.0f : 1.0f;
                shooter_control.target_trigger_omega = direction * safe_fire_rate * 60.0f;
            }
			
        /* SwB 是发射机构总开关：拨到下档后摩擦轮与拨弹轮同时进入闭环。
         * 拨弹目标由热控限幅给出；限幅到 0 时必须清积分并输出 0，
         * 否则旧的积分会把电流顶在 Out_Max，热控"停射"指令被抵消。 */
        if (shooter_control.shoot_flag != 0u)
        {
            PID_Set_Values(&shooter[0], -600.0f, shooter_control.friction_omega[0]);
            PID_Set_Values(&shooter[1], 600.0f, shooter_control.friction_omega[1]);

            PID_Calculate(&shooter[0], &shooter_control.friction_output[0]);
            PID_Calculate(&shooter[1], &shooter_control.friction_output[1]);

            output_map(&shooter_control.friction_output[0]);
            output_map(&shooter_control.friction_output[1]);

            if (shooter_control.jam_state == SHOOTER_TRIGGER_REVERSE)
            {
                /* 反转退弹：拨弹轮绕过速度环 / output_map，直接下发小幅反转电流。
                 * 每周期清积分，保证恢复正转瞬间 PID 状态干净、无 D 项冲击。 */
                PID_Clear_Error(&shooter[2]);
                shooter_control.trigger_output = 0.0f;
                CAN_cmd_shoot((int16_t)shooter_control.friction_output[0],
                              (int16_t)shooter_control.friction_output[1],
                              SHOOTER_REVERSE_CURRENT);
            }
            else if (shooter_control.target_trigger_omega == 0.0f)
            {
                /* 热控"停射"：清积分并输出 0，防止旧积分把电流顶在 Out_Max */
                PID_Clear_Error(&shooter[2]);
                shooter_control.trigger_output = 0.0f;
                CAN_cmd_shoot((int16_t)shooter_control.friction_output[0],
                              (int16_t)shooter_control.friction_output[1], 0);
            }
            else
            {
                PID_Set_Values(&shooter[2], shooter_control.target_trigger_omega, shooter_control.trigger_omega);
                PID_Calculate(&shooter[2], &shooter_control.trigger_output);
                output_map(&shooter_control.trigger_output);
                CAN_cmd_shoot((int16_t)shooter_control.friction_output[0],
                              (int16_t)shooter_control.friction_output[1],
                              (int16_t)shooter_control.trigger_output);
            }
        }
        else
        {
            uint8_t i;
            for (i = 0; i < 3; ++i) PID_Clear_Error(&shooter[i]);
            CAN_cmd_shoot(0, 0, 0);
        }

        osDelayUntil(&xLastWakeTime,xFrequency);
    }
}

static void output_map(float *value)
{
    *value *= 819.2f; 
}

/* 发射门控（单点）。键鼠模式已删除（HEAD ≥ 本次 commit），发射请求只剩两条：
 * 1. 遥控 SwB（发射机构总开关）：拨到下档即摩擦轮+拨弹一起闭环，持续开火；
 * 2. 上位机 CMD01 auto_fire：经 pc_fire_requested()（含 CMD04 急停锁存、
 *    200ms 时效、command_seen 判断）请求射击，遥控档位不再拦截它。
 * SwD 急停优先：任何射击请求都被清零。CMD04 锁存与校准在主循环中统一清零。 */
static void shooter_gate_update(shooter_control_t *shooter_control)
{
    uint8_t manual = (key.sw_friction != 0u);
#if BOARD_ROLE == BOARD_UPPER
    manual = manual && board_rc_switches_valid();
#endif
    shooter_control->shoot_flag = manual || pc_fire_requested();
    if (rc_estop != 0u)
    {
        shooter_control->shoot_flag = 0u;
    }
}

