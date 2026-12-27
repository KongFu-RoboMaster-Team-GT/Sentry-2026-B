#include "heat_control.h"

RobotType_e type;
HeatPredict_t hp;

void HeatPredict_Init(HeatPredict_t* hp, RobotType_e type, InfantryHeatMode_e default_infantry_mode, float dt, float current_th)
{
    hp->state = HEAT_STOP;
    hp->robot_type = type;
    hp->dt = dt;
    
    hp->Qnow = 0.0f;
    hp->idle_time = 0.0f;
    hp->suspect_time = 0.0f;
    hp->current_th = current_th;

    /* 赋予初始默认值，防止比赛刚开始裁判系统还没连上时热量控制失效 */
    switch (type)
    {
        case ROBOT_HERO:
            hp->fire_heat = 100.0f; // 42mm
            hp->Qmax = 200.0f;      
            hp->Qcd = 24.0f;        
            break;

        case ROBOT_INFANTRY:
            hp->fire_heat = 10.0f;  // 17mm
            if (default_infantry_mode == INFANTRY_HEAT_MODE_BURST) {
                hp->Qmax = 230.0f; hp->Qcd = 14.0f;
            } else {
                hp->Qmax = 88.0f;  hp->Qcd = 24.0f;
            }
            break;

        case ROBOT_SENTRY:
            hp->fire_heat = 10.0f;  // 17mm
            hp->Qmax = 260.0f;      
            hp->Qcd = 30.0f;        
            break;
            
        default:
            hp->fire_heat = 10.0f;
            hp->Qmax = 88.0f;
            hp->Qcd = 24.0f;
            break;
    }
}

void HeatPredict_Update(HeatPredict_t* hp, Referee_System_t* ref, float wheel_current, float wheel_rpm, float target_rpm)
{
    const float dt = hp->dt;
    hp->idle_time += dt;

    /* 裁判掉线检测：本函数由射击任务周期调用，裁判断流超过
     * REFEREE_OFFLINE_TIMEOUT_MS 后 Referee_Status 被置回 DISABLE，
     * 下面第 1 步的 ENABLE 闸门随即停止融合裁判热量，沿用本地默认。 */
    Referee_Timeout_Update(ref);

    /* ==================================================================
     * 1. 动态读取裁判系统参数
     * ================================================================== */
    uint16_t ref_real_heat = 0;

    if (ref != NULL && ref->Referee_Status == Referee_Status_ENABLE)
    {
        /* 热量上限与冷却速率随等级 / Buff 动态变化，必须跟着裁判系统刷新，
         * 否则升级后仍按旧上限限速（Buff 全部失效）。 */
        if (ref->Robot_Status.Booster_Heat_Max > 0u) {
            hp->Qmax = (float)ref->Robot_Status.Booster_Heat_Max;
        }
        if (ref->Robot_Status.Booster_Heat_CD > 0u) {
            hp->Qcd = (float)ref->Robot_Status.Booster_Heat_CD;
        }

        // 读取裁判系统真实的枪口热量
        if (hp->robot_type == ROBOT_HERO) {
            ref_real_heat = ref->Robot_Power_Heat.shooter_42mm_barrel_heat;
        } else {
            ref_real_heat = ref->Robot_Power_Heat.shooter_17mm_barrel_heat;
        }
        /* ==================================================================
         * 2. 数据融合与信任校准逻辑
         * ================================================================== */
        
        // 规则A: 防漏检补齐。如果本地预测的热量居然比裁判系统还低，说明本地漏算了，立即拉高！
        if (hp->Qnow < (float)ref_real_heat) {
            hp->Qnow = (float)ref_real_heat;
        }

        // 规则B: 防误判消除。如果已经 0.25 秒没有检测到发弹了(裁判系统数据通常延迟 0.1秒)，
        // 则认为裁判系统的数据已经是最新的稳态数据。强制将本地热量同步为裁判系统真实热量，消除本地积分误差。
        if (hp->idle_time > 0.30f) {
            hp->Qnow = (float)ref_real_heat;
        }
    }

    /* ==================================================================
     * 3. 本地拨弹检测状态机 (提前于裁判系统预知热量增加)
     * ================================================================== */
    switch (hp->state)
    {
        case HEAT_STOP:
            // 拨弹轮正常转动，开始检测
            if (wheel_rpm > target_rpm * 0.85f) {
                hp->state = HEAT_PRECHECK;
                hp->suspect_time = 0.0f;
            }
            break;

        case HEAT_PRECHECK:
            // 检测到拨弹阻力电流，进入嫌疑态
            if (wheel_current >= hp->current_th) {
                hp->state = HEAT_SUSPECT;
                hp->suspect_time = 0.0f;
            }
            break;

        case HEAT_SUSPECT:
            // 电流回落，确认子弹挤出
            if (wheel_current < hp->current_th) {
                hp->suspect_time += dt;
                // 根据射速微调此确认时间，通常10ms~20ms
                if (hp->suspect_time > 0.015f) {
                    hp->state = HEAT_CONFIRM;
                    hp->suspect_time = 0.0f;
                }
            } else {
                hp->suspect_time = 0.0f; // 仍在挤压中
            }
            break;

        case HEAT_CONFIRM:
            // 确认打出一发，立刻加上热量！
            hp->Qnow += hp->fire_heat;
            hp->idle_time = 0.0f;  // 重置发弹空闲时间，重新积累信任度
            
            // 循环检测下一发
            hp->state = HEAT_PRECHECK;
            hp->suspect_time = 0.0f;
            break;

        default:
            hp->state = HEAT_STOP;
            hp->suspect_time = 0.0f;
            break;
    }

    /* ==================================================================
     * 4. 本地热量衰减计算
     * ================================================================== */
    hp->Qnow -= hp->Qcd * dt;
    if (hp->Qnow < 0.0f) {
        hp->Qnow = 0.0f;
    }
}

float HeatPredict_ComputeSafeFireRate(const HeatPredict_t* hp, float desire_rate, float max_rate)
{
    /* ==================================================================
     * 热量→射速三段线性映射 (移植自 rm_control HeatLimit::getShootFrequency,
     * BSD-3-Clause, Copyright (c) 2021, Qiayuan Liao)
     *
     * 设余量 room = Qmax - Q，降速区宽度 W = d + Qcd*T_ramp：
     *   段1 room >= W      : 自由射击 (min(desire, max))
     *   段2 d <= room < W  : 线性降速，射速从满速线性降到冷却平衡射速 Qcd/d
     *   段3 room < d       : 停射 (再打一发必超上限)
     *
     * 迟滞机制（射击冷却回滞）：段2 的下限取 Qcd/d——该射速恰好抵消冷却，
     * 热量稳定在阈值附近不再增长，因此不会在"满速↔停射"之间来回振荡，
     * 等效于在 Qmax-d 处形成天然迟滞区间。
     * ================================================================== */
    const float d = hp->fire_heat;  // 每发热量
    const float Q = hp->Qnow;       // 融合了裁判系统与本地预测的最新最优热量
    const float Qmax = hp->Qmax;
    const float a = hp->Qcd;        // 冷却速率 (点/秒)

    /* 提前降速时间窗：预留一发弹丸余量 + T_ramp 秒的冷却量开始线性降速。
     * 17mm (d=10) 约 24~34 点余量，42mm (d=100) 约 124 点余量，
     * 与旧版 safety_margin (15 / 105) 同量级。 */
    const float T_ramp = 1.0f;
    const float W = d + a * T_ramp;

    /* 防御：每发热量为 0（配置错误或异常裁判包）时，r_balance = a/0 会产生
     * inf/NaN 并沿 PID 一路传成非法电流指令。此时射速不受热量限制。 */
    if (d <= 0.0f) {
        float r = desire_rate;
        if (r > max_rate) r = max_rate;
        if (r < 0.0f) r = 0.0f;
        return r;
    }

    /* 段3：剩余热量不足一发，彻底停射 */
    if (Qmax - Q < d) {
        return 0.0f;
    }

    /* 段2：线性降速区，下限为冷却平衡射速 a/d */
    const float r_balance = a / d;
    const float room = Qmax - Q;
    if (room < W) {
        /* t=0 (room=d) 时降速到 a/d，t=1 (room=W) 时恢复满速 */
        float t = (room - d) / (W - d);
        float r = r_balance + t * (max_rate - r_balance);
        if (r > max_rate) r = max_rate;   /* max_rate < r_balance 时防止超硬件上限 */
        if (r > desire_rate) r = desire_rate;
        if (r < 0.0f) r = 0.0f;
        return r;
    }

    /* 段1：自由射击区 */
    float r = desire_rate;
    if (r > max_rate) r = max_rate;
    if (r < 0.0f) r = 0.0f;
    return r;
}
