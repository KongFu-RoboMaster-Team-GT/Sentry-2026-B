#include "board_link.h"
#include "nav_sample.h"
#include "control_config.h"
#include "drv_CAN_receive.h"
#include "cmsis_os.h"
#include <string.h>
#include "motion.h"
#include "control_task.h"

volatile uint8_t board_armed;
volatile uint32_t board_rx_count;
volatile uint32_t board_tx_fail_count;
volatile uint8_t board_remote_motor_mask;
volatile uint32_t board_chassis_rx_count;
volatile uint32_t board_yaw_rx_count;
volatile board_link_diag_t board_diag = {BOARD_ROLE, BOARD_PROTOCOL_VERSION};
#if BOARD_ROLE == BOARD_LOWER
volatile board_lower_diag_t lower_diag;
#endif

static volatile uint32_t input_tick, chassis_tick, yaw_tick, status_tick, yaw_cache_tick;
static volatile uint8_t autonomy_allow;
static volatile uint8_t input_seen, chassis_seen, chassis_enable, yaw_seen, yaw_enable, status_seen, yaw_cache_seen;
static int16_t yaw_command;
static VTM_Data_t chassis_input;

/* v4/v5: a separate scale for PC vectors, never interpreted as RC sticks. */
#if BOARD_ROLE == BOARD_UPPER
static uint16_t pc_ch0, pc_ch1;
static volatile float pc_wz_rps;
static volatile uint8_t pc_injecting;
static uint8_t radio_stop, stop_barrier_valid;
static uint32_t stop_barrier_tick;
#endif
static volatile uint32_t pc_vel_tick;
static volatile uint8_t pc_vel_seen;
static volatile uint8_t pc_vel_active_latch;   /* 诊断：最近 2s 内发生过注入 */
static volatile uint32_t pc_vel_active_tick;
/* CMD 0x0B RC 避障守护（见 board_rc_guard_active）：上位机 20Hz 刷新。 */
static volatile uint8_t rc_guard_block, rc_guard_seen;
static volatile uint32_t rc_guard_tick;
static volatile uint8_t chassis_reset_pending;
#if BOARD_ROLE == BOARD_UPPER
/* SwD 释放边沿检测（只在 0x320 底盘帧的发送处使用，见 board_link_poll）：
 *   rc_estop_last       上一拍看到的 SwD 状态（1=急停位）
 *   rc_estop_last_valid 上一拍「遥控是否在线」——也就是上一拍的状态可不可信。
 *                       遥控离线期间 rc_estop 是陈旧值，绝不能当成人松手。
 * 两个计数只给 Keil Watch 诊断用（statics 在 Watch 窗口按名字加），不进任何帧。 */
static uint8_t rc_estop_last;
static volatile uint8_t rc_estop_last_valid;
static volatile uint8_t rc_switches_seen;
static volatile uint32_t rc_switches_tick;

/* Decisions are made on physical receiver edges, never on an old key
 * value sampled after a timeout. IRQs are locked by each caller. */
static volatile uint8_t follow_hold, middle_ready, follow_selected, spin_ready;

static void disarm_manual_rotation(void)
{
    middle_ready = follow_selected = spin_ready = 0;
}

static void inhibit_follow(uint8_t reason)
{
    follow_hold |= reason;
    middle_ready = follow_selected = 0;
    /* An explicit spin remains available during PC control and patrol. */
}
static volatile uint32_t rc_estop_release_count, rc_estop_release_blocked_count;
#endif
static uint8_t feedback_data[5][8], feedback_seen[5];
static uint32_t feedback_tick[5];
static uint8_t chassis_sequence_seen, last_chassis_sequence;
static uint8_t yaw_sequence_seen, last_yaw_sequence;
static uint8_t status_sequence_seen, last_status_sequence;
#if BOARD_ROLE == BOARD_LOWER
/* PC yaw rate (0x322) applies only during PC takeover without spin. */
static volatile float chassis_omega_input;
static volatile uint32_t chassis_omega_tick;
static volatile uint8_t chassis_omega_seen;
static uint8_t omega_sequence_seen, last_omega_sequence;
static uint32_t omega_sequence_tick;
static volatile uint8_t manual_rotation_ready, rotation_reset;
static float cycle_omega;
static uint8_t cycle_omega_valid, sampled_input;
#endif
#if BOARD_ROLE != BOARD_SINGLE
typedef struct {
    uint32_t tick;
    uint8_t active, aborting, status;
} board_tx_lifetime_t;
static board_tx_lifetime_t can1_tx_lifetime[3];
#endif

#if BOARD_ROLE != BOARD_SINGLE
typedef struct {
    volatile uint8_t stage;
    uint8_t abort_pending;
} board_can_recovery_t;
static board_can_recovery_t can_recovery[2];

/* RM0090: with ABOM disabled, Bus-Off recovery requires entering/leaving
 * initialization and then 128 occurrences of 11 recessive bits. Poll the
 * hardware acknowledgments; never block the control tasks waiting for them.
 * Do not reset CAN1: its filter block is also used by CAN2. */
static void service_can(CAN_HandleTypeDef *can, board_can_recovery_t *recovery,
                        volatile board_can_diag_t *diag)
{
    const uint32_t mailboxes = CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2;
    uint32_t esr = can->Instance->ESR;
    if (!recovery->stage)
    {
        uint8_t busoff = (esr & CAN_ESR_BOFF) != 0u;
        uint8_t start_failed =
            (can->State == HAL_CAN_STATE_ERROR && (can->ErrorCode & HAL_CAN_ERROR_TIMEOUT)) ||
            (can->State == HAL_CAN_STATE_READY && (can->Instance->MSR & CAN_MSR_INAK));
        if (!busoff && !start_failed) return;
        recovery->stage = 1; recovery->abort_pending = 1;
        diag->stage = 1; diag->last_error_esr = esr; diag->last_hal_error = can->ErrorCode;
        if (busoff) ++diag->busoff_count;
        else ++diag->start_retry_count;
        /* HAL init/start already configured the peripheral. Restore the HAL
         * state only for a timed-out start so cancellation can be requested. */
        if (can->State == HAL_CAN_STATE_ERROR) can->State = HAL_CAN_STATE_READY;
        can->Instance->MCR |= CAN_MCR_INRQ;
    }
    if (recovery->stage == 1)
    {
        if (recovery->abort_pending)
        {
            if (HAL_CAN_AbortTxRequest(can, mailboxes) != HAL_OK)
            { ++diag->abort_fail_count; return; }
            recovery->abort_pending = 0;
        }
        if ((can->Instance->MSR & CAN_MSR_INAK) == 0u) return;
        /* Mirrors HAL_CAN_Start's state transition, without its blocking wait. */
        can->State = HAL_CAN_STATE_LISTENING;
        can->Instance->MCR &= ~(CAN_MCR_INRQ | CAN_MCR_SLEEP);
        recovery->stage = 2; diag->stage = 2;
        return;
    }
    if ((can->Instance->MSR & CAN_MSR_INAK) || (can->Instance->ESR & CAN_ESR_BOFF)) return;
    /* An abort is asynchronous. Do not allow old requests to survive recovery. */
    if ((can->Instance->TSR & CAN_TSR_TME) != CAN_TSR_TME) return;
    if (HAL_CAN_ActivateNotification(can, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
    { ++diag->notify_fail_count; return; }
    can->ErrorCode = HAL_CAN_ERROR_NONE;
    ++diag->recovered_count;
    recovery->stage = 0; diag->stage = 0;
}

static uint8_t can_ready_to_send(const CAN_HandleTypeDef *can)
{
    uint8_t index = can->Instance == CAN1 ? 0u : 1u;
    return !can_recovery[index].stage && can->State == HAL_CAN_STATE_LISTENING &&
           !(can->Instance->ESR & CAN_ESR_BOFF) && !(can->Instance->MSR & CAN_MSR_INAK) &&
           !(can->Instance->MCR & CAN_MCR_INRQ);
}
#endif

static uint32_t lock_irq(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq(); return mask;
}
static void unlock_irq(uint32_t mask) { __set_PRIMASK(mask); }

#if BOARD_ROLE == BOARD_UPPER
static uint8_t nav_rc_override(void)
{
    int32_t x = (int32_t)key.ch0 - RC_CH_CENTER_CNT;
    int32_t y = (int32_t)key.ch1 - RC_CH_CENTER_CNT;
    return board_rc_input_valid() &&
           (x > (int32_t)CHASSIS_RC_CENTER_DEADBAND || x < -(int32_t)CHASSIS_RC_CENTER_DEADBAND ||
            y > (int32_t)CHASSIS_RC_CENTER_DEADBAND || y < -(int32_t)CHASSIS_RC_CENTER_DEADBAND);
}
static uint8_t nav_mode_allowed(void)
{
    return autonomy_allow && board_motion_enabled() && !calibrate.flag && !nav_rc_override() &&
           !(board_rc_input_valid() && key.sw_estop) &&
           !can_recovery[0].stage && !can_recovery[1].stage;
}
#endif
uint8_t board_nav_bits(void)
{
#if BOARD_ROLE == BOARD_UPPER
    if (!nav_mode_allowed()) return 0;
    if (board_rc_switches_valid() && ((spin_ready && key.sw_spin) ||
        (follow_selected && !follow_hold && key.rc8 < 0)))
        return nav_upper_status() & NAV_CONFIRMED;
    return nav_upper_status();
#else
    return 0;
#endif
}
/* Do not hook this into pc_clear_command(): normal gimbal operations
 * also clear CMD01 and must never cancel an unrelated velocity stream. */
void board_cancel_pc_velocity(void)
{
#if BOARD_ROLE == BOARD_UPPER
    uint32_t mask = lock_irq();
    /* A complete CMD04 stop/release can fit between two 0x320 frames. */
    if (pc_stop_active()) disarm_manual_rotation();
    if (nav_diag.selected)
        nav_reset(pc_stop_active() || (board_rc_input_valid() && key.sw_estop) ? NAV_STOP :
                  (nav_rc_override() ? NAV_RC : NAV_DISABLED));
    pc_vel_seen = pc_injecting = 0;
    pc_ch0 = pc_ch1 = RC_CH_CENTER_CNT;
    pc_wz_rps = 0;
    unlock_irq(mask);
#endif
}

uint8_t board_set_pc_velocity(float vx, float vy, float wz, uint32_t received_tick)
{
#if BOARD_ROLE == BOARD_UPPER
    uint16_t ch0, ch1;
    uint32_t mask;
    if (!pc_velocity_in_range(vx, vy) ||
        !(wz >= -PC_OMEGA_LIMIT_RPS && wz <= PC_OMEGA_LIMIT_RPS)) return 0;
    mask = lock_irq();
    /* Reject queued bytes from before a physical stop/release. For an
     * ambiguous same-ms frame require a new CMD05 on the next tick. */
    if (pc_stop_active() || board_rc_estop_active() ||
        (board_rc_input_valid() && key.sw_estop) ||
        (stop_barrier_valid && (uint32_t)(HAL_GetTick() - stop_barrier_tick) <= PC_COMMAND_TIMEOUT_MS &&
         (int32_t)(received_tick - stop_barrier_tick) <= 0))
    {
        unlock_irq(mask);
        return 0;
    }
    if (board_motion_enabled() && (uint32_t)(HAL_GetTick() - received_tick) <= PC_COMMAND_TIMEOUT_MS)
    {
        uint32_t effective;
        uint8_t admitted;
        if (autonomy_allow && !nav_mode_allowed())
        {
            board_cancel_pc_velocity();
            unlock_irq(mask);
            return 0;
        }
        admitted = nav_upper_cmd(vx, vy, wz, received_tick, autonomy_allow, &effective);
        if (admitted == NAV_KEEP_PENDING)
        {
            unlock_irq(mask);
            return 0;
        }
        if (!admitted)
        {
            pc_vel_seen = pc_injecting = 0;
            pc_wz_rps = 0.0f;
            unlock_irq(mask);
            return 0;
        }
        /* Only quantize after classifying the original three float payloads. */
        if (!pc_velocity_encode(vx, vy, &ch0, &ch1))
        {
            board_cancel_pc_velocity();
            unlock_irq(mask);
            return 0;
        }
        if (autonomy_allow) inhibit_follow(FOLLOW_HOLD_PC);
        pc_ch0 = ch0; pc_ch1 = ch1;
        pc_wz_rps = wz;
        pc_vel_tick = effective; /* Original USB arrival, never a repeated Twist. */
        pc_vel_seen = 1;
        /* A pending middle sample must not span a fresh velocity stream.
         * Actual arbitration below latches the hold, including zero speed. */
        middle_ready = 0;
    }
    else
    {
        /* Retain the legacy ACK, recording reception only, never a target. */
        nav_upper_record_rx(received_tick);
        board_cancel_pc_velocity();
    }
    unlock_irq(mask);
    return 1;
#else
    (void)vx; (void)vy; (void)wz; (void)received_tick;
    return 0;
#endif
}

uint8_t board_pc_omega_fresh(float *out)
{
#if BOARD_ROLE == BOARD_LOWER
    if (cycle_omega_valid && out) *out = cycle_omega;
    return cycle_omega_valid;
#else
    (void)out;
    return 0u;
#endif
}

static uint8_t fresh(uint32_t tick, uint32_t limit)
{
    return (uint32_t)(HAL_GetTick() - tick) <= limit;
}
static void put16(uint8_t *p, int16_t value)
{
    p[0] = (uint8_t)((uint16_t)value >> 8); p[1] = (uint8_t)value;
}
static int16_t get16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static uint8_t checksum(const uint8_t data[8])
{
    uint8_t value = 0xA5u, i;
    for (i = 0; i < 7; ++i) value ^= data[i];
    return value;
}
static uint8_t advanced(uint8_t seq, uint8_t previous)
{
    uint8_t delta = (uint8_t)(seq - previous);
    return delta != 0u && delta < 128u;
}
#if BOARD_ROLE != BOARD_SINGLE
/* Called with IRQs locked. An abort request does not make a mailbox empty;
 * wait for TME before allowing any new CAN1 traffic to overtake an old frame. */
static uint8_t expire_can1_tx_locked(void)
{
    uint8_t i, ready = 1;
    uint32_t now = HAL_GetTick();
    if (can_recovery[0].stage) return 0;
    for (i = 0; i < 3; ++i)
    {
        board_tx_lifetime_t *slot = &can1_tx_lifetime[i];
        if (!slot->active) continue;
        if (hcan1.Instance->TSR & (CAN_TSR_TME0 << i))
        {
            /* bxCAN TSR completion bits are spaced by 8 per mailbox.
             * TXOK/ALST/TERR describe final completion, not all retries. */
            uint32_t done = (hcan1.Instance->TSR >> (8u * i)) & 15u;
            if (done & 1u)
            {
                if (done & 4u) ++board_diag.can1_tx_arbitration;
                if (done & 8u) ++board_diag.can1_tx_error;
                if (slot->status)
                {
                    if (done & 2u) ++board_diag.status_tx_ok;
                    else ++board_diag.status_tx_failure;
                    if (done & 4u) ++board_diag.status_tx_arbitration;
                }
            }
            slot->active = slot->aborting = 0;
            continue;
        }
        if (slot->aborting) { ready = 0; continue; }
        if ((uint32_t)(now - slot->tick) < BOARD_CAN1_TX_LIFETIME_MS) continue;
        ready = 0;
        if (HAL_CAN_AbortTxRequest(&hcan1, 1u << i) == HAL_OK)
        {
            slot->aborting = 1;
            ++board_diag.can1_tx_expired_count;
            if (slot->status) ++board_diag.status_expired;
        }
        else ++board_diag.can1_tx_abort_fail_count;
    }
    return ready;
}
#endif
static uint8_t transmit(CAN_HandleTypeDef *can, uint32_t id, uint8_t data[8])
{
    CAN_TxHeaderTypeDef header = {0};
    uint32_t mailbox, mask;
    uint8_t ok;
    header.StdId = id; header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA; header.DLC = 8;
    mask = lock_irq();
    ok =
#if BOARD_ROLE != BOARD_SINGLE
         (can->Instance != CAN1 || expire_can1_tx_locked()) &&
         can_ready_to_send(can) &&
#endif
         HAL_CAN_GetTxMailboxesFreeLevel(can) != 0u &&
         HAL_CAN_AddTxMessage(can, &header, data, &mailbox) == HAL_OK;
    if (!ok) ++board_tx_fail_count;
#if BOARD_ROLE != BOARD_SINGLE
    if (ok && can->Instance == CAN1)
    {
        uint8_t i;
        for (i = 0; i < 3; ++i)
            if (mailbox == (1u << i))
            {
                can1_tx_lifetime[i].tick = HAL_GetTick();
                can1_tx_lifetime[i].status = id == BOARD_STATUS_ID;
                can1_tx_lifetime[i].active = 1;
                can1_tx_lifetime[i].aborting = 0;
            }
    }
#endif
#if BOARD_ROLE == BOARD_UPPER
    if (!ok && can->Instance == CAN1 && id == BOARD_CHASSIS_INPUT_ID)
        ++board_diag.chassis_tx_fail_count;
    if (can->Instance == CAN1 && id == CAN_CHASSIS_ALL_ID)
    {
        if (ok) ++board_diag.shooter_tx_queued_count;
        else ++board_diag.shooter_tx_fail_count;
    }
#endif
#if BOARD_ROLE == BOARD_LOWER
    if (can->Instance == CAN2)
    {
        if (ok) ++lower_diag.can2_tx_queued_count;
        else ++lower_diag.can2_tx_fail_count;
    }
#endif
    unlock_irq(mask);
    return ok;
}
#if BOARD_ROLE != BOARD_SINGLE
uint8_t nav_transmit(uint32_t id, uint8_t data[8])
{
    return transmit(&hcan1, id, data);
}
#endif
void board_send_motor(CAN_HandleTypeDef *can, uint32_t id, int16_t a,
                      int16_t b, int16_t c, int16_t d)
{
    uint8_t data[8];
#if BOARD_ROLE == BOARD_LOWER
    if (can->Instance == CAN2)
    {
        if (id == CAN_CHASSIS_ALL_ID)
        {
            lower_diag.chassis_command[0] = a; lower_diag.chassis_command[1] = b;
            lower_diag.chassis_command[2] = c; lower_diag.chassis_command[3] = d;
        }
        else if (id == CAN_GIMBAL_ALL_ID) lower_diag.yaw_command = a;
    }
#endif
    put16(data, a); put16(data + 2, b); put16(data + 4, c); put16(data + 6, d);
    transmit(can, id, data);
}
#if BOARD_ROLE == BOARD_UPPER
void board_note_rc_switches(uint8_t valid, uint8_t swc_valid)
{
    uint32_t mask = lock_irq();
    if (!valid || !board_rc_switches_valid())
    {
        /* A failsafe-synthesized stop is never a physical release edge. */
        rc_estop_last_valid = 0;
        disarm_manual_rotation();
    }
    rc_switches_tick = HAL_GetTick();
    rc_switches_seen = valid;
    if (valid && (key.sw_estop || radio_stop))
    {
        stop_barrier_tick = rc_switches_tick;
        stop_barrier_valid = 1;
        board_cancel_pc_velocity();
    }
    if (valid) radio_stop = key.sw_estop;
    if (!valid && !autonomy_allow) board_cancel_pc_velocity();

    if (valid && key.sw_patrol) inhibit_follow(FOLLOW_HOLD_PATROL);
    if (!valid || !swc_valid || key.sw_estop || board_rc_estop_active() ||
        pc_stop_active() || calibrate.flag ||
        can_recovery[0].stage)
    {
        disarm_manual_rotation();
    }
    else
    {
        /* Only a fresh, safe non-down sample can prepare a later down edge.
         * A held down switch after boot, stop or link loss is inert. */
        if (!key.sw_spin) spin_ready = 1;
        if (key.rc8 >= 0) follow_selected = 0;
        if (key.rc8 < 0 && middle_ready && !key.sw_patrol && !board_pc_vel_seen())
        {
            follow_hold = 0;
            follow_selected = 1;
        }
        middle_ready = key.rc8 == 0 && !key.sw_patrol && !board_pc_vel_seen();
    }
    unlock_irq(mask);
}
uint8_t board_rc_switches_valid(void)
{
    return rc_switches_seen && fresh(rc_switches_tick, BOARD_RC_TIMEOUT_MS);
}
#endif
void board_note_input(void)
{
    /* Original receiver/VTM has already updated key. Do not reinterpret it. */
    input_tick = HAL_GetTick(); input_seen = 1; board_armed = 1;
#if BOARD_ROLE == BOARD_UPPER
    /* Catch a takeover even when it begins and ends between two CAN polls. */
    if (autonomy_allow && nav_rc_override())
    {
        stop_barrier_tick = input_tick;
        stop_barrier_valid = 1;
        board_cancel_pc_velocity();
    }
#endif
}
void board_set_autonomy(uint8_t on)
{
    if (autonomy_allow != (on != 0u)) board_cancel_pc_velocity();
    autonomy_allow = on ? 1u : 0u;
}
uint8_t board_autonomy_enabled(void)
{
    return autonomy_allow;
}
uint8_t board_pc_vel_seen(void)
{
    return pc_vel_seen && (uint32_t)(HAL_GetTick() - pc_vel_tick) <= PC_COMMAND_TIMEOUT_MS;
}
void board_set_rc_guard(uint8_t block)
{
    rc_guard_block = (block != 0u) ? 1u : 0u;
    rc_guard_seen = 1u;
    rc_guard_tick = HAL_GetTick();
}
uint8_t board_rc_guard_active(void)
{
    return (rc_guard_seen != 0u && rc_guard_block != 0u &&
            (uint32_t)(HAL_GetTick() - rc_guard_tick) <= PC_RC_GUARD_TIMEOUT_MS) ? 1u : 0u;
}
uint8_t board_pc_vel_active(void)
{
    /* 按时间窗判断，与上方的注释（"最近 2s 内发生过注入"）一致：
     * latch 只会由 0 变 1、从不清零，单看 latch 会让 CMD06 data[15] bit3
     * 第一次注入后永久为 1。 */
    return (pc_vel_active_latch &&
            (uint32_t)(HAL_GetTick() - pc_vel_active_tick) <= 2000u) ? 1u : 0u;
}
uint8_t board_chassis_link_ok(void)
{
#if BOARD_ROLE == BOARD_UPPER
    /* "下板在线"的唯一证据是 0x32F 状态帧 → status_seen/status_tick。
     * 原来错用 chassis_seen/chassis_tick：这两个只在 LOWER 侧收到 0x320
     * 时才置位，在 UPPER 上恒为 0，导致 CMD06 data[15] bit5 永远报 0，
     * 被误判成"板间 CAN 未通"（2026-11-28 实测：CAN 全程正常）。 */
    return board_lower_online();
#else
    return 1u;
#endif
}
uint8_t board_motion_enabled(void)
{
#if BOARD_ROLE == BOARD_UPPER
    /* 遥控器摇杆有机械零偏、调不到中点，实测无法作为使能前提；
     * CMD09 授权后改用「PC 在线 + 未急停」即可执行 PC 速度。
     * 但**急停优先于授权**：只要遥控在线且 SwD 拨到急停，使能一律为 0。
     * 遥控离线时 rc_estop 是陈旧值，不能据此锁死（否则"不开遥控车不动"复现）。 */
    if (pc_stop_active()) return 0;
    if (board_rc_estop_active()) return 0;
    if (autonomy_allow) return 1u;
    return input_seen && fresh(input_tick, BOARD_RC_TIMEOUT_MS);
#else
#if BOARD_ROLE == BOARD_LOWER
    if (can_recovery[0].stage || can_recovery[1].stage) return 0;
#endif
    return chassis_seen && chassis_enable && fresh(chassis_tick, BOARD_LINK_TIMEOUT_MS);
#endif
}
/* SwD 急停是否"当前有效"：必须同时满足「遥控在线」+「开关在急停位」。
 * 供 board_motion_enabled() 与 CMD06 data[15] bit4 共用，避免两处口径漂移。 */
/* 遥控输入是否可用：SBUS 收到过帧且未超时。
 * 上电到接上遥控器之间各通道是 0，而中位是 1024 —— 直接用会被当成"摇杆打死"
 * （2026-12-03 实测：上电后云台朝一个方向一直转，接遥控器才停）。
 * 云台/底盘所有读 key.ch* 的控制环都要先过这道门。 */
uint8_t board_rc_input_valid(void)
{
#if BOARD_ROLE == BOARD_UPPER
    return (input_seen && fresh(input_tick, BOARD_RC_TIMEOUT_MS)) ? 1u : 0u;
#else
    return (chassis_seen && fresh(chassis_tick, BOARD_LINK_TIMEOUT_MS)) ? 1u : 0u;
#endif
}

uint8_t board_rc_estop_active(void)
{
#if BOARD_ROLE == BOARD_UPPER
    const uint8_t rc_online = (input_seen && fresh(input_tick, BOARD_RC_TIMEOUT_MS)) ? 1u : 0u;
    return (uint8_t)((rc_online != 0u && rc_estop != 0u) ? 1u : 0u);
#else
    /* LOWER 侧的 SwD 走 0x320 的 enabled 位，没有独立的 ch9 通路。 */
    return 0u;
#endif
}
uint8_t board_yaw_enabled(void)
{
#if BOARD_ROLE == BOARD_UPPER
    return board_motion_enabled() && yaw_cache_seen &&
           fresh(yaw_cache_tick, BOARD_YAW_CACHE_TIMEOUT_MS);
#else
    return yaw_seen && yaw_enable && fresh(yaw_tick, BOARD_LINK_TIMEOUT_MS);
#endif
}
uint8_t board_lower_online(void)
{
    return status_seen && fresh(status_tick, BOARD_LINK_TIMEOUT_MS);
}
void board_set_yaw_command(int16_t current)
{
    yaw_command = current; yaw_cache_tick = HAL_GetTick(); yaw_cache_seen = 1;
}
void board_capture_feedback(uint8_t index, const uint8_t data[8])
{
    if (index < 5u)
    {
#if BOARD_ROLE == BOARD_LOWER
        uint32_t gap = (uint32_t)(HAL_GetTick() - feedback_tick[index]);
        if (feedback_seen[index] && gap > lower_diag.feedback_max_gap_ms[index])
            lower_diag.feedback_max_gap_ms[index] = gap;
        ++lower_diag.motor_rx_count[index];
        nav_lower_feedback(index, data, HAL_GetTick());
#endif
        memcpy(feedback_data[index], data, 8);
        feedback_tick[index] = HAL_GetTick(); feedback_seen[index] = 1;
    }
}
uint32_t board_motor_feedback_age(uint8_t index)
{
    uint32_t age = UINT32_MAX;
    uint32_t mask = lock_irq();
    if (index < 5u && feedback_seen[index])
        age = (uint32_t)(HAL_GetTick() - feedback_tick[index]);
    unlock_irq(mask);
    return age;
}
uint8_t board_prepare_chassis_input(void)
{
#if BOARD_ROLE == BOARD_LOWER
    uint8_t ok;
    static uint8_t was_enabled;
    uint32_t mask = lock_irq();
    ok = board_motion_enabled();
    lower_diag.input_age_ms = chassis_seen ? (uint32_t)(HAL_GetTick() - chassis_tick) : UINT32_MAX;
    lower_diag.input_reason = !chassis_seen ? 1u :
        (lower_diag.input_age_ms > BOARD_LINK_TIMEOUT_MS ? 3u : (!chassis_enable ? 2u : 0u));
    lower_diag.motion_enabled = ok;
    if (was_enabled && !ok)
    {
        ++lower_diag.input_loss_count;
        lower_diag.last_input_loss_reason = lower_diag.input_reason;
        lower_diag.last_input_loss_tick_ms = HAL_GetTick();
        lower_diag.last_input_loss_age_ms = lower_diag.input_age_ms;
    }
    was_enabled = ok;
    if (!ok) chassis_omega_seen = manual_rotation_ready = 0;
    if (!fresh(chassis_omega_tick, PC_COMMAND_TIMEOUT_MS)) chassis_omega_seen = 0;
    /* Snapshot 0x320 and 0x322 together. The next CAN ISR belongs to the
     * next control cycle, even if it interrupts the wheel calculations. */
    cycle_omega_valid = ok && !rotation_reset && chassis_input.pc_vel &&
                        !chassis_input.pause && chassis_omega_seen;
    cycle_omega = cycle_omega_valid ? chassis_omega_input : 0.0f;
    nav_lower_cycle(ok && !rotation_reset);
    if (sampled_input)
    {
        /* Lack of a complete pair is an explicit zero, never legacy decode. */
        nav_cycle.selected = 1;
        cycle_omega_valid = ok && nav_cycle.valid && chassis_input.pc_vel &&
                            !chassis_input.pause && !rotation_reset;
        cycle_omega = cycle_omega_valid ? nav_cycle.w : 0.0f;
    }
    lower_diag.rotation_reselect = !manual_rotation_ready;
    if (ok)
    {
        key = chassis_input;
        if (!manual_rotation_ready) key.pause = key.btn_l = 0;
        lower_diag.ch0 = key.ch0; lower_diag.ch1 = key.ch1; lower_diag.mode = key.sw;
    }
    unlock_irq(mask);
    return ok;
#else
    return 1;
#endif
}
uint8_t board_take_chassis_reset(void)
{
    uint8_t reset;
    uint32_t mask = lock_irq();
    reset = chassis_reset_pending; chassis_reset_pending = 0;
    unlock_irq(mask);
    return reset;
}
uint8_t board_link_receive(uint32_t id, const uint8_t data[8])
{
#if BOARD_ROLE != BOARD_SINGLE
    if (nav_receive(id, data)) return 1;
#endif
#if BOARD_ROLE == BOARD_LOWER
    if (id == BOARD_CHASSIS_INPUT_ID)
    {
        uint16_t flags = (uint16_t)get16(data + 4);
        ++board_diag.chassis_frame_count;
        board_diag.chassis_rx_version = flags >> 12;
        if ((flags >> 12) != BOARD_PROTOCOL_VERSION)
        { board_diag.chassis_reject_reason = BOARD_CHASSIS_BAD_VERSION; return 1; }
        if (data[7] != checksum(data))
        { board_diag.chassis_reject_reason = BOARD_CHASSIS_BAD_CHECKSUM; return 1; }
        if ((uint16_t)get16(data) > 2047u || (uint16_t)get16(data + 2) > 2047u)
        { board_diag.chassis_reject_reason = BOARD_CHASSIS_BAD_CHANNEL; return 1; }
        if ((flags & 0x0010u) && !pc_velocity_channels_valid((uint16_t)get16(data), (uint16_t)get16(data + 2)))
        { board_diag.chassis_reject_reason = BOARD_CHASSIS_BAD_CHANNEL; return 1; }
        if (((flags & (NAV_PAIR | NAV_REPEAT | NAV_FAST)) && !(flags & NAV_SELECT)) ||
            ((flags & NAV_SELECT) && ((flags & 0x0c00u) != 0x0800u ||
             ((flags & NAV_PC) && (flags & BOARD_CHASSIS_FOLLOW_FLAG)))) ||
            ((flags & NAV_PAIR) && !(flags & NAV_PC)) ||
            ((flags & NAV_REPEAT) && !(flags & NAV_PAIR)))
        { board_diag.chassis_reject_reason = BOARD_CHASSIS_BAD_CHANNEL; return 1; }
        if (chassis_sequence_seen && fresh(chassis_tick, BOARD_LINK_TIMEOUT_MS) &&
            !advanced(data[6], last_chassis_sequence))
        { board_diag.chassis_reject_reason = BOARD_CHASSIS_OLD_SEQUENCE; return 1; }
        /* After a LOWER-only reset, disable or CAN gap, a held bit is
         * not a new switch action. Wait for a valid rotation-free snapshot.
         * This interlock concerns manual rotation only, never PC velocity. */
        nav_lower_input(data, flags, board_motion_enabled());
        if (sampled_input || (flags & NAV_SELECT)) chassis_omega_seen = 0;
        sampled_input = (flags & NAV_SELECT) != 0;
        rotation_reset = (flags & 0x0400u) != 0u;
        if (!board_motion_enabled() || !(flags & 0x0800u) || rotation_reset)
            manual_rotation_ready = 0;
        if ((flags & 0x0800u) && !rotation_reset && !can_recovery[0].stage && !can_recovery[1].stage &&
            !(flags & (BOARD_CHASSIS_SPIN_FLAG | BOARD_CHASSIS_FOLLOW_FLAG)))
            manual_rotation_ready = 1;
        /* Never reuse wz across a change of owner or frame. */
        if ((flags & 0x0810u) != 0x0810u || !chassis_input.pc_vel || !board_motion_enabled() ||
            rotation_reset || (flags & BOARD_CHASSIS_SPIN_FLAG) || chassis_input.pause ||
            chassis_input.pc_vel_gimbal != ((flags >> 5) & 1u))
            chassis_omega_seen = 0;
        chassis_input.ch0 = (uint16_t)get16(data);
        chassis_input.ch1 = (uint16_t)get16(data + 2);
        chassis_input.sw = sampled_input ? 0u : (flags & 3u);
        chassis_input.pause = (flags & BOARD_CHASSIS_SPIN_FLAG) != 0u;
        /* On LOWER only, btn_l is the decoded follow request, never ch9. */
        chassis_input.btn_l = (flags & BOARD_CHASSIS_FOLLOW_FLAG) != 0u;
        /* bit4（原 W 键）改作 PC 速度标记：上板只在把 PC 速度注入 ch0/ch1
         * 时置 1。bit5（原 S 键）是 PC 速度坐标系：1=云台系、0=车体系。
         * v5 的 bit6~9 由 nav_lower_input 解释。 */
        chassis_input.pc_vel = (flags >> 4) & 1u;
        chassis_input.pc_vel_gimbal = chassis_input.pc_vel && (flags & 0x0020u);
        if (flags & 0x0400u) chassis_reset_pending = 1;
        chassis_enable = (flags >> 11) & 1u;
        if (chassis_seen)
        {
            uint32_t gap = (uint32_t)(HAL_GetTick() - chassis_tick);
            if (gap > lower_diag.input_max_gap_ms) lower_diag.input_max_gap_ms = gap;
        }
        chassis_tick = HAL_GetTick(); chassis_seen = 1;
        last_chassis_sequence = data[6]; chassis_sequence_seen = 1;
        board_diag.chassis_reject_reason = BOARD_CHASSIS_ACCEPTED;
        board_armed = board_motion_enabled(); ++board_chassis_rx_count; ++board_rx_count;
        return 1;
    }
    if (id == BOARD_CHASSIS_OMEGA_ID)
    {
        if (sampled_input) return 1;
        /* PC 角速度（CMD05 的 wz）。int16、单位 0.001 rad/s，±32 rad/s 量程。
         * 与 0x321 同格式：data[2] 使能、data[3] 序号、魔数 + 校验。 */
        if (data[2] > 1u || data[4] != BOARD_PROTOCOL_VERSION ||
            data[5] != 0x5Cu || data[6] != 0x3Au || data[7] != checksum(data)) return 1;
        if (get16(data) < -(int16_t)(PC_OMEGA_LIMIT_RPS * 1000.0f) ||
            get16(data) > (int16_t)(PC_OMEGA_LIMIT_RPS * 1000.0f)) return 1;
        if (omega_sequence_seen && fresh(omega_sequence_tick, PC_COMMAND_TIMEOUT_MS) &&
            !advanced(data[3], last_omega_sequence)) return 1;
        chassis_omega_input = (float)(int16_t)get16(data) * 0.001f;
        if (!data[2] || !chassis_input.pc_vel || chassis_input.pause ||
            rotation_reset || !board_motion_enabled()) chassis_omega_seen = 0;
        else { chassis_omega_tick = HAL_GetTick(); chassis_omega_seen = 1; }
        last_omega_sequence = data[3]; omega_sequence_seen = 1;
        omega_sequence_tick = HAL_GetTick();
        ++board_rx_count; return 1;
    }
    if (id == BOARD_YAW_COMMAND_ID)
    {
        if (data[2] > 1u || data[4] != BOARD_PROTOCOL_VERSION ||
            data[5] != 0x55u || data[6] != 0xAAu || data[7] != checksum(data)) return 1;
        if (!data[2]) yaw_enable = 0;
        if (yaw_sequence_seen && fresh(yaw_tick, BOARD_LINK_TIMEOUT_MS) &&
            !advanced(data[3], last_yaw_sequence)) return 1;
        yaw_command = get16(data); yaw_enable = data[2];
        lower_diag.yaw_received = yaw_command;
        yaw_tick = HAL_GetTick(); yaw_seen = 1;
        last_yaw_sequence = data[3]; yaw_sequence_seen = 1;
        ++board_yaw_rx_count; ++board_rx_count; return 1;
    }
#else
    if (id == BOARD_STATUS_ID)
    {
        if (data[0] != BOARD_PROTOCOL_VERSION || (data[2] & 0xE0u) ||
            data[3] != 0x4Cu || data[4] != 0x4Fu || data[5] != 0x57u ||
            data[6] != 0)
        { ++board_diag.status_bad_format; return 1; }
        if (data[7] != checksum(data))
        { ++board_diag.status_bad_checksum; return 1; }
        if (status_sequence_seen && fresh(status_tick, BOARD_LINK_TIMEOUT_MS) &&
            !advanced(data[1], last_status_sequence))
        { ++board_diag.status_old_seq; return 1; }
        if (status_sequence_seen)
        {
            uint32_t gap = HAL_GetTick() - status_tick;
            if (gap > board_diag.status_max_gap_ms) board_diag.status_max_gap_ms = gap;
            if (status_seen && gap > BOARD_LINK_TIMEOUT_MS) ++board_diag.status_timeouts;
        }
        ++board_diag.status_rx;
        board_diag.status_last_ms = HAL_GetTick();
        board_diag.status_seq = data[1];
        last_status_sequence = data[1]; status_sequence_seen = 1;
        board_remote_motor_mask = data[2];
        status_tick = HAL_GetTick(); status_seen = 1; ++board_rx_count;
        return 1;
    }
#endif
    return 0;
}
void board_link_poll(void)
{
    uint32_t now = HAL_GetTick();
#if BOARD_ROLE != BOARD_SINGLE
    service_can(&hcan1, &can_recovery[0], &board_diag.can1);
    service_can(&hcan2, &can_recovery[1], &board_diag.can2);
    /* A short recovery can start and finish between two input frames. */
#if BOARD_ROLE == BOARD_UPPER
    if (can_recovery[0].stage)
    {
        uint32_t mask = lock_irq();
        disarm_manual_rotation();
        board_cancel_pc_velocity();
        unlock_irq(mask);
    }
#else
    if (can_recovery[0].stage || can_recovery[1].stage)
    {
        uint32_t mask = lock_irq();
        chassis_enable = manual_rotation_ready = chassis_omega_seen = 0;
        if (nav_diag.selected) nav_reset(NAV_BUS);
        unlock_irq(mask);
    }
#endif
#endif
    ++board_diag.poll_count;
    /* Count controller error-state transitions separately from enqueue
     * failures. LEC/TEC/REC polling cannot count every individual bus error. */
    if (board_diag.can1_esr != hcan1.Instance->ESR &&
        (hcan1.Instance->ESR & 0xffff0077u)) ++board_diag.can1_error_events;
    board_diag.can1_esr = hcan1.Instance->ESR;
    board_diag.can1_hal_error = hcan1.ErrorCode;
    board_armed = board_motion_enabled();
#if BOARD_ROLE == BOARD_UPPER
    {
        uint8_t i;
        static uint8_t poll_seen;
        static uint32_t previous_poll;
        uint32_t mask = lock_irq();
        uint32_t gap = (uint32_t)(now - previous_poll);
        if (poll_seen && gap > board_diag.poll_max_gap_ms) board_diag.poll_max_gap_ms = gap;
        previous_poll = now; poll_seen = 1;
        (void)expire_can1_tx_locked();
        if (status_seen && !fresh(status_tick, BOARD_LINK_TIMEOUT_MS))
        {
            ++board_diag.status_timeouts;
            status_seen = 0;
            if (autonomy_allow) board_cancel_pc_velocity();
        }
        nav_upper_select(nav_mode_allowed(), pc_get_velocity_frame(),
                         board_rc_switches_valid() && ((spin_ready && key.sw_spin) ||
                          (follow_selected && !follow_hold && key.rc8 < 0)));
        if (autonomy_allow && pc_vel_seen && !nav_upper_usable())
            pc_vel_seen = pc_injecting = 0;
        board_diag.can1_mcr = hcan1.Instance->MCR;
        board_diag.can1_tsr = hcan1.Instance->TSR;
        for (i = 0; i < 7; ++i)
            board_diag.motor_can1_age_ms[i] = board_diag.motor_can1_rx_count[i] ?
                (uint32_t)(HAL_GetTick() - board_diag.motor_can1_last_tick_ms[i]) : UINT32_MAX;
        unlock_irq(mask);
    }
    static uint8_t yaw_started, input_started, yaw_seq, input_seq;
    static uint8_t omega_started, omega_seq, omega_nonzero, omega_zero_retry;
    static uint32_t yaw_tx_tick, input_tx_tick, omega_tx_tick;
    /* A due chassis snapshot takes the last mailbox before the 2ms yaw frame.
     * Otherwise a busy CAN1 can repeatedly admit yaw and starve chassis. */
    if (!input_started || (uint32_t)(now - input_tx_tick) >= BOARD_CHASSIS_INPUT_PERIOD_MS)
    {
        VTM_Data_t snapshot;
        uint8_t data[8] = {0};
        uint16_t flags;
        uint8_t enabled, reset, pc_vel_active = 0, pc_vel_gimbal = 0;
        uint8_t rc_online_link, rc_estop_link, switches_live, follow, spin;
        uint32_t mask = lock_irq();
        /* 遥控是否在线，必须在这个位置先判：它是"授权能不能豁免急停"的唯一依据。
         * 授权（CMD09）豁免的是「遥控器缺席」，不是「人按了急停」。 */
        rc_online_link = (input_seen && fresh(input_tick, BOARD_RC_TIMEOUT_MS)) ? 1u : 0u;
        /* rc_estop 原来**只**由 GIMBAL_TASK 从 key.sw_estop 刷新（Task/gimbal_task.c:251）。
         * 只要云台任务不在跑（不切云台模式、或云台被单独禁用），这个全局就永远停在
         * 上电头 SBUS failsafe 写下的 1 —— 现场表现：SwD 拨回非急停位，ch9 已经是 0，
         * 但 rc_estop 仍是 1 → board_rc_estop_active() 恒真 → 底盘永远禁能，
         * "解除急停"怎么都不行（2026-12-02 实测：ch9=-1 而 rc_estop=1，卡死）。
         * 这里每 2ms 直接从 key.sw_estop 取一次并回写全局，让急停不再依赖云台任务；
         * key.sw_estop 由 RC 中断每帧刷新（remote_control.c），是唯一可信来源。 */
        rc_estop = key.sw_estop;
        /* 在本拍第一次用到之前读进局部量，保证「在线判定」和「释放边沿判定」
         * 用的是同一个快照，不会被中途刷新出撕裂（比如在线=旧、开关=新）。
         * 后面本块内一律用 rc_estop_link，不再直接读全局。 */
        rc_estop_link = rc_estop;
        /* 自主授权下遥控缺席：SBUS failsafe 在上电头 3s（授权还没下发）里会把
         * key.sw_estop 置 1，之后没有遥控帧来清它，rc_estop 就一直是 1，
         * 底盘被永久禁能（CMD05 回 0x00 但车不动）。
         * 只在**遥控离线**时清：遥控在线时 ch9 是唯一可信来源，清掉等于废掉
         * 车边那一个物理急停（2026-11-28：授权态下 SwD 拨上去车不停，就是这个）。 */
        if (autonomy_allow != 0u && rc_online_link == 0u) { key.sw_estop = 0u; }
        snapshot = key;
        /* 2026-12-05（F4 钳制·帧层兜底，未编译、未刷板）：
         * 遥控不在线时，0x320 不允许把 key 里的摇杆值直通下板。
         * 为什么只改 rc_apply_failsafe() 不够：那条路径只在**收到 SBUS 帧且
         * flags 带 failsafe / frame-lost** 时才跑（remote_control.c 的 ISR 分支）；
         * 接收机断电 / 拔线 / 线松时根本没有帧，ISR 不跑，failsafe 分支进不去，
         * key.ch0/ch1 就永久停在最后一条正常帧的值上。
         * 而 rc_online_link 走的是 input_tick 的 100ms 超时，能覆盖这种形态。
         * 生效条件只有 rc_online_link == 0：遥控在线时行为一个字不变。
         * 1024 = RC_CH_CENTER_CNT，手动与 v4 PC 的零速都对应中位，
         * 也就是「没有摇杆输入」。 */
        if (rc_online_link == 0u)
        {
            snapshot.ch0 = (uint16_t)RC_CH_CENTER_CNT;
            snapshot.ch1 = (uint16_t)RC_CH_CENTER_CNT;
        }
        /* ---- SwD 释放边沿：主动解除 PC 急停锁存（CMD04）-------------------
         * 缺陷：pc_stop_active() 是 PC 用 0x04 写下的 latch，只有 PC 再发一条
         * 0x04 data=0 才会清（User/PC/motion.c 的 case 4）。而
         * board_motion_enabled() 第一行就是 if (pc_stop_active()) return 0，
         * 所以在 board_rc_estop_active() 之前就被永久压住 —— 人把 SwD 从急停位
         * 拨回来，底盘照样不动，现场只能重启上位机。这里补一条「人操作优先」的
         * 解除通路，协议不动（沿用 0x04，不新增命令号、不改版本）。
         *
         * 三条安全前提，缺一不可：
         *   1) rc_online_link != 0：遥控离线时 rc_estop 是陈旧值（上电头 3s 的
         *      SBUS failsafe 就会把它留成 1），不能当成「人松手了」。离线一律不清。
         *   2) rc_estop 本拍为 0 且**上一拍为 1**：只在真正的释放上升沿清一次。
         *      每拍都清等于把 PC 急停废掉 —— PC 再也锁不住车，这是不能接受的。
         *   3) 两个摇杆都在中位死区内才清：解锁瞬间不叠加任何平移指令，
         *      否则使能位一变 1 就顶着正推的摇杆窜车。
         *   边沿那一拍摇杆不在中位 → 本次不解（宁可让人重新拨一次开关，
         *      也不要在摇杆推着的时候突然恢复使能）。
         * 注意顺序：先解锁，再取 enabled，这样本拍下发的 0x320 bit11 就已经是 1，
         * 不需要额外等一帧。 */
        {
            const int16_t d0 = (int16_t)snapshot.ch0 - RC_CH_CENTER_CNT;
            const int16_t d1 = (int16_t)snapshot.ch1 - RC_CH_CENTER_CNT;
            const int16_t idle = (int16_t)CHASSIS_RC_CENTER_DEADBAND;
            const uint8_t sticks_centered =
                (d0 <= idle && d0 >= -idle && d1 <= idle && d1 >= -idle) ? 1u : 0u;
            if (rc_online_link && board_rc_switches_valid() && rc_estop_link == 0u &&
                rc_estop_last_valid != 0u && rc_estop_last != 0u)
            {
                if (sticks_centered != 0u)
                { pc_clear_stop(); ++rc_estop_release_count; }
                else ++rc_estop_release_blocked_count;
            }
        }
        /* 记下本拍状态给下一拍判边沿。离线时 valid 归 0：重新连上的第一拍很可能
         * 还带着 failsafe 的残留值，不能当「释放」。 */
        rc_estop_last = rc_estop_link;
        rc_estop_last_valid = rc_online_link && board_rc_switches_valid();
        enabled = board_motion_enabled(); reset = calibrate.flag;
        /* SwD 急停：直接把使能位拉低，下板会停止底盘平移、小陀螺与跟随。
         * 这是现成通路，不需要改下板固件。
         * 授权态不再豁免 —— 人在车边按急停必须无条件停车。
         * 遥控离线时 rc_estop 是陈旧值（可能是上电头 failsafe 留下的），
         * 不能据此锁死，否则「不开遥控器车不动」的老坑原样复现。 */
        if (rc_online_link != 0u && rc_estop_link != 0u) { enabled = 0u; }
#if BOARD_ROLE == BOARD_UPPER
        /* PC 速度新鲜时顶替摇杆值，遥控仍保持"在线"（enabled 照旧），
         * 所以底盘的安全门控不变，只是摇杆读数被替换。
         * 注意必须同时要求 enabled：急停/输入失效时不能把上一次速度
         * 混进帧里，否则解除急停的瞬间会顶着旧指令窜出去。 */
        if (stop_barrier_valid && !fresh(stop_barrier_tick, PC_COMMAND_TIMEOUT_MS))
            stop_barrier_valid = 0;
        if (pc_vel_seen && (!enabled || !fresh(pc_vel_tick, PC_COMMAND_TIMEOUT_MS)))
        {
            if (enabled && autonomy_allow)
            {
                nav_upper_expired();
                pc_vel_seen = pc_injecting = 0;
            }
            else board_cancel_pc_velocity();
        }
        if (enabled && pc_vel_seen)
        {
            /* 遥控器优先：摇杆离开中位（会产生真实平移速度）时，PC 让位，
             * 摇杆原值直通；摇杆回中后才注入 PC 速度。
             * 阈值用中位死区——反正死区内的摇杆输出本来就是零速。 */
            const int16_t d0 = (int16_t)snapshot.ch0 - 1024;
            const int16_t d1 = (int16_t)snapshot.ch1 - 1024;
            const int16_t idle = (int16_t)CHASSIS_RC_CENTER_DEADBAND;
            /* 遥控缺席（不开机/不接）时没有"摇杆"可让位，必须视为中位，
             * 否则 key.ch0/ch1 恒为 0（偏移 -1024）会把 PC 速度永久挡在门外，
             * 表现就是 CMD05 回 0x00「已接受」但底盘纹丝不动。
             * rc_online_link 在外层已按 input_tick 判过，这里复用同一个口径。 */
            const uint8_t rc_online = rc_online_link;
            const uint8_t sticks_idle =
                (rc_online == 0u) ||
                ((d0 <= idle && d0 >= -idle && d1 <= idle && d1 >= -idle) ? 1u : 0u);
            if (sticks_idle != 0u)
            {
                snapshot.ch1 = pc_ch1;
                snapshot.ch0 = pc_ch0;
                /* bit4 告诉下板：这两路通道是 PC 速度，
                 * bit5 告诉下板按哪个坐标系解释（见 chassis_task.c）。 */
                pc_vel_active = 1;
                pc_vel_active_latch = 1;
                pc_vel_active_tick = HAL_GetTick();
                pc_vel_gimbal = (uint8_t)(pc_get_velocity_frame() != 0u);
            }
        }
        /* 2026-12-18 RC 避障守护（CMD 0x0B）：上位机用雷达/地图判定"行驶方向有障碍"
         * 时下发 block=1。只把遥控平移通道钳回中位 —— 上面刚注入的 PC 速度
         * （pc_vel_active=1）不受影响，自主导航有自己的保护；遥控离线时本来就已经
         * 钳过中位，这里不重复。守护超时/上位机不在 → 自动退回纯遥控。 */
        if (pc_vel_active == 0u && rc_online_link != 0u && board_rc_guard_active() != 0u)
        {
            snapshot.ch0 = (uint16_t)RC_CH_CENTER_CNT;
            snapshot.ch1 = (uint16_t)RC_CH_CENTER_CNT;
        }
#endif
        /* SwC alone selects the chassis mode. VTM pause/btn_l and SwD
         * must never start rotation or extend the life of a radio command. */
        switches_live = enabled && rc_online_link && board_rc_switches_valid() &&
                        !reset && !can_recovery[0].stage;
        if (!switches_live) disarm_manual_rotation();
        if (snapshot.sw_patrol) inhibit_follow(FOLLOW_HOLD_PATROL);
        if (pc_vel_active) inhibit_follow(FOLLOW_HOLD_PC);
        spin = switches_live && spin_ready && snapshot.sw_spin;
        follow = switches_live && !spin && !follow_hold && follow_selected && snapshot.rc8 < 0;
        board_diag.follow_hold = follow_hold;
        board_diag.follow_middle_ready = middle_ready;
        if (!enabled || reset) board_diag.rotation_mode = ROTATION_DISABLED;
        else if (spin) board_diag.rotation_mode = ROTATION_SPIN;
        else if (pc_vel_active) board_diag.rotation_mode = ROTATION_PC;
        else if (follow) board_diag.rotation_mode = ROTATION_FOLLOW;
        else if (snapshot.sw_patrol) board_diag.rotation_mode = ROTATION_PATROL_HOLD;
        else if (follow_hold & FOLLOW_HOLD_PC) board_diag.rotation_mode = ROTATION_NAV_HOLD;
        else if (follow_hold & FOLLOW_HOLD_PATROL) board_diag.rotation_mode = ROTATION_PATROL_HOLD;
        else if (!switches_live || snapshot.rc8 != 0) board_diag.rotation_mode = ROTATION_RESELECT;
        else board_diag.rotation_mode = ROTATION_FREE;
        /* v5 bit6 also requests negotiation at idle. Never send a paired
         * command as a legacy one if negotiation or authority was lost. */
        flags = (BOARD_PROTOCOL_VERSION << 12) | (enabled << 11) | ((reset != 0) << 10) |
                (enabled && !reset && autonomy_allow ? nav_upper_flags(pc_vel_active) : 0u) |
                ((pc_vel_gimbal != 0u) << 5) | ((pc_vel_active != 0u) << 4) |
                (follow ? BOARD_CHASSIS_FOLLOW_FLAG : 0u) |
                (spin ? BOARD_CHASSIS_SPIN_FLAG : 0u) |
                /* ch6(SwA) 已改作上板巡逻开关，不能再用它切换下板模式：
                 * SwA 默认位会把下板切进键鼠模式，摇杆和小陀螺全部失效。
                 * 强制 sw=0（遥控模式），下板始终响应摇杆。 */
                (0u & 3u); /* v5 sampled flags already carry rx_seq[1:0]. */
        put16(data, (int16_t)snapshot.ch0); put16(data + 2, (int16_t)snapshot.ch1);
        put16(data + 4, (int16_t)flags); data[6] = input_seq + 1u; data[7] = checksum(data);
        /* Never start 0x322 ahead of a failed takeover snapshot. */
        pc_injecting = 0;
        if (transmit(&hcan1, BOARD_CHASSIS_INPUT_ID, data))
        {
            pc_injecting = pc_vel_active && !spin && !reset && !autonomy_allow;
            if (flags & NAV_PAIR) nav_upper_sent(data);
            uint32_t gap = (uint32_t)(now - input_tx_tick);
            if (input_started && gap > board_diag.chassis_tx_max_gap_ms)
                board_diag.chassis_tx_max_gap_ms = gap;
            board_diag.chassis_tx_last_tick_ms = now;
            ++board_diag.chassis_tx_queued_count;
            input_seq++; input_tx_tick = now; input_started = 1;
        }
        unlock_irq(mask);
    }
    /* Only the RC-authorized legacy path uses 0x322. In sampled mode
     * wz travels atomically with the selected translation in 0x323. */
    uint32_t omega_mask = lock_irq();
    const uint8_t omega_en_now = pc_injecting && board_motion_enabled() && board_pc_vel_seen();
    if (omega_en_now == 0u) omega_started = 0;   /* 下次需要时立刻发 */
    /* Flush the first nonzero -> zero edge without waiting for the 20 ms slot. */
    const uint8_t zero_edge = omega_nonzero && pc_wz_rps == 0.0f;
    if (omega_en_now && (!omega_started || (uint32_t)(now - omega_tx_tick) >= 20u ||
                         (zero_edge && (!omega_zero_retry || (uint32_t)(now - omega_tx_tick) >= 2u))))
    {
        /* PC 角速度：CMD05 的 wz 走独立帧（0x320 的 8 字节已经占满）。
         * 只在 PC 速度新鲜期内使能，超时不恢复跟随。 */
        uint8_t data[8] = {0};
        float w = pc_wz_rps;
        if (w > PC_OMEGA_LIMIT_RPS) w = PC_OMEGA_LIMIT_RPS;
        if (w < -PC_OMEGA_LIMIT_RPS) w = -PC_OMEGA_LIMIT_RPS;
        put16(data, (int16_t)(w * 1000.0f));
        data[2] = 1u;   /* 进到这里就说明 board_motion_enabled() 成立；急停时停发 */
        data[3] = omega_seq + 1u;
        data[4] = BOARD_PROTOCOL_VERSION; data[5] = 0x5C; data[6] = 0x3A;
        data[7] = checksum(data);
        if (transmit(&hcan1, BOARD_CHASSIS_OMEGA_ID, data))
        {
            omega_seq++; omega_started = 1;
            omega_nonzero = get16(data) != 0;
            omega_zero_retry = 0;
        }
        else omega_zero_retry = zero_edge;
        /* A full mailbox did not queue the zero. Retry only this transition
         * ahead of the next periodic slot until a zero is queued. */
        omega_tx_tick = now;
    }
    unlock_irq(omega_mask);
    if (!yaw_started || (uint32_t)(now - yaw_tx_tick) >= BOARD_YAW_PERIOD_MS)
    {
        uint8_t data[8] = {0};
        put16(data, yaw_command);
        /* 急停必须同时切断云台：0x320 的使能位只管底盘平移/小陀螺/跟随，
         * 云台走独立的 0x321。之前这里只用了 board_yaw_enabled()，
         * 急停时 yaw 仍以约 1100 的指令堵转（实测 0rpm、约 1.1~1.3A，
         * 长期发热），下板侧 yaw_enable=0 后才会把输出清零。 */
        data[2] = (uint8_t)(board_yaw_enabled() && (rc_estop == 0u));
        data[3] = yaw_seq + 1u;
        data[4] = BOARD_PROTOCOL_VERSION; data[5] = 0x55; data[6] = 0xAA;
        data[7] = checksum(data);
        if (transmit(&hcan1, BOARD_YAW_COMMAND_ID, data))
        { yaw_seq++; yaw_tx_tick = now; yaw_started = 1; }
    }
#else
    static uint8_t yaw_started, status_started, status_seq, feedback_started;
    static uint32_t yaw_tx_tick, status_tx_tick, feedback_due;
#if BOARD_ROLE == BOARD_LOWER
    {
        uint32_t mask = lock_irq();
        (void)expire_can1_tx_locked();
        unlock_irq(mask);
    }
    lower_diag.motion_enabled = board_motion_enabled();
    lower_diag.yaw_enabled = board_yaw_enabled();
    lower_diag.can2_state = hcan2.State; lower_diag.can2_error = hcan2.ErrorCode;
    lower_diag.can2_mcr = hcan2.Instance->MCR; lower_diag.can2_msr = hcan2.Instance->MSR;
    lower_diag.can2_tsr = hcan2.Instance->TSR; lower_diag.can2_esr = hcan2.Instance->ESR;
#endif
    if (!yaw_started || (uint32_t)(now - yaw_tx_tick) >= BOARD_YAW_PERIOD_MS)
    {
        yaw_started = 1; yaw_tx_tick = now;
        CAN_cmd_yaw(yaw_command);
        /* No chassis current here: the original local CHASSIS_TASK is its sole writer. */
    }
    /* Give status the first available slot and retry on the next poll if
     * busy. Phase the raw yaw feedback away from the status deadline. */
    if (!status_started || (uint32_t)(now - status_tx_tick) >= BOARD_STATUS_PERIOD_MS)
    {
        uint8_t data[8] = {0}, i;
        uint32_t mask = lock_irq();
        data[0] = BOARD_PROTOCOL_VERSION; data[1] = status_seq + 1u;
        for (i = 0; i < 5; ++i)
            if (feedback_seen[i] && fresh(feedback_tick[i], BOARD_MOTOR_TIMEOUT_MS))
                data[2] |= 1u << i;
        data[3] = 0x4C; data[4] = 0x4F; data[5] = 0x57;
        data[7] = checksum(data); board_remote_motor_mask = data[2];
        ++board_diag.status_attempt;
        if (transmit(&hcan1, BOARD_STATUS_ID, data))
        {
            uint32_t gap = now - status_tx_tick;
            if (status_started && gap > board_diag.status_max_gap_ms)
                board_diag.status_max_gap_ms = gap;
            ++board_diag.status_queued;
            board_diag.status_seq = ++status_seq;
            board_diag.status_last_ms = now;
            status_started = 1; status_tx_tick = now;
            if (!feedback_started)
            { feedback_started = 1; feedback_due = now + BOARD_STATUS_PERIOD_MS / 2u; }
        }
        else if (!HAL_CAN_GetTxMailboxesFreeLevel(&hcan1)) ++board_diag.status_busy;
        else ++board_diag.status_error;
        unlock_irq(mask);
    }
    if (feedback_started && (int32_t)(now - feedback_due) >= 0)
    {
        uint8_t data[8], valid;
        uint32_t mask = lock_irq();
        valid = feedback_seen[4] && fresh(feedback_tick[4], BOARD_MOTOR_TIMEOUT_MS);
        memcpy(data, feedback_data[4], 8);
        if (!valid || transmit(&hcan1, BOARD_YAW_FEEDBACK_ID, data))
            feedback_due = now + BOARD_STATUS_PERIOD_MS;
        unlock_irq(mask);
    }
#endif
#if BOARD_ROLE != BOARD_SINGLE
    {
        uint32_t mask = lock_irq();
        nav_service();
        unlock_irq(mask);
    }
#endif
}
void BOARD_LINK_TASK(void const *argument)
{
    uint32_t wake = osKernelSysTick();
    for (;;)
    {
        board_link_poll(); osDelayUntil(&wake, 1);
    }
}
