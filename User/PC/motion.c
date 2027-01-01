#include "motion.h"
#include "board_link.h"
#include "control_task.h"
#include "control_config.h"
#include "control_geometry.h"

/* 板载 IMU 访问器（Task/ins_task.c 实现）。
 * 这里只放原型、不引入 CMSIS-DSP / Mahony 头：协议层不该依赖 DSP 头链，
 * 主机测试（tests/protocol_arm.c）也只需要一个桩。 */
extern void ins_get_imu_sample(float gyro[3], float accel[3], float *yaw_deg);
#include <string.h>

usb_t usb;
static uint8_t usb_mode = PC_MODE_PATROL;   /* 默认巡逻 */
/* CMD08：PC 速度坐标系。0=车体系（默认，掉电复位），1=云台系。
 * 只由 CMD08 改写，不参与 200ms 指令超时清理。 */
static uint8_t usb_vel_frame = PC_VEL_FRAME_BODY;
/* CMD09：自主授权（无遥控也能执行 PC 速度）。掉电复位 0。 */
static volatile uint8_t usb_autonomy;
motion_t motion;
volatile pc_diag_t pc_diag;
static volatile uint8_t stop_latched, reset_pending, command_seen, aim_pending;
static volatile uint32_t command_tick;
static uint8_t rx_ring[PC_RX_CAPACITY];
static uint32_t rx_time[PC_RX_CAPACITY];
static volatile uint16_t rx_head, rx_tail;
static uint8_t frame[PC_FRAME_CAPACITY], frame_used;
static uint32_t partial_tick, parser_tick;
static uint8_t replies[PC_REPLY_CAPACITY][PC_REPLY_MAX];
static uint8_t reply_len[PC_REPLY_CAPACITY], reply_head, reply_tail, reply_count;
static pc_referee_status_t referee_status = {0, 0, 0, 0, 1};
static float startup_yaw, relative_yaw;
static uint8_t attitude_seen, effective_fire;

static uint32_t pc_lock(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq(); return mask;
}
static void pc_unlock(uint32_t mask) { __set_PRIMASK(mask); }
static uint8_t finite_float(float value)
{
    uint32_t bits; memcpy(&bits, &value, 4);
    return (bits & 0x7F800000u) != 0x7F800000u;
}
static void put32le(uint8_t *p, uint32_t value)
{
    uint8_t i;
    for (i = 0; i < 4; ++i) p[i] = (uint8_t)(value >> (8u * i));
}
static uint32_t get32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put_float(uint8_t *p, float value)
{
    uint32_t bits; memcpy(&bits, &value, 4); put32le(p, bits);
}
static float get_float(const uint8_t *p)
{
    uint32_t bits = get32le(p); float value;
    memcpy(&value, &bits, 4); return value;
}
/* 协议唯一的累加和实现：对 [2, end) 即 CMD..DATA 做 8 位回绕累加。
 * 组帧与校验共用，避免两处公式漂移。 */
static uint8_t frame_sum(const uint8_t *f, uint8_t end)
{
    uint8_t i, sum = 0;
    for (i = 2u; i < end; ++i) sum += f[i];
    return sum;
}
static void clear_command_locked(void)
{
    command_seen = aim_pending = 0;
    usb.deltaYaw = usb.deltaPitch = 0;
    usb.yaw_omega = usb.pitch_omega = 0;
    usb.auto_fire_flag = false; motion.auto_fire_detect = 0;
}
void pc_clear_command(void)
{
    uint32_t mask = pc_lock(); clear_command_locked(); pc_unlock(mask);
}
/* 解除 CMD04 的急停锁存。语义与「PC 补发一条 0x04 data=0」完全一致：
 * 清 stop_latched + 清缓存的运动指令（含自动开火标志）。
 * 调用约束见 motion.h：只在 SwD 释放上升沿清一次，不能每帧清。
 * 加锁的理由与 pc_clear_command() 相同：stop_latched 会在 USBRECEIVE_TASK
 * 的 0x04 分支里被写，cross-task 必须走同一把锁。 */
void pc_clear_stop(void)
{
    uint32_t mask = pc_lock();
    stop_latched = 0;
    board_cancel_pc_velocity();
    clear_command_locked();
    ++pc_diag.stop_clears;
    pc_unlock(mask);
}
uint8_t pc_get_mode(void) { return usb_mode; }
uint8_t pc_get_velocity_frame(void) { return usb_vel_frame; }
uint8_t pc_stop_active(void) { return stop_latched; }
void pc_poll(void)
{
    uint32_t mask = pc_lock();
    if (command_seen && (uint32_t)(HAL_GetTick() - command_tick) > PC_COMMAND_TIMEOUT_MS) {
        clear_command_locked(); ++pc_diag.command_timeouts;
    }
    pc_unlock(mask);
}
uint8_t pc_fire_requested(void)
{
    uint8_t result;
    uint32_t mask = pc_lock();
    result = !stop_latched && command_seen && usb.auto_fire_flag &&
             (uint32_t)(HAL_GetTick() - command_tick) <= PC_COMMAND_TIMEOUT_MS;
    pc_unlock(mask); return result;
}
uint8_t pc_take_aim(float *yaw_deg, float *pitch_deg)
{
    uint8_t fresh;
    return pc_take_aim_snapshot(yaw_deg, pitch_deg, &fresh);
}
uint8_t pc_take_aim_snapshot(float *yaw_deg, float *pitch_deg, uint8_t *fresh)
{
    float yaw_omega, pitch_omega;
    return pc_take_aim_snapshot_ex(yaw_deg, pitch_deg, &yaw_omega, &pitch_omega, fresh);
}
uint8_t pc_take_aim_snapshot_ex(float *yaw_deg, float *pitch_deg,
                                float *yaw_omega_dps, float *pitch_omega_dps,
                                uint8_t *fresh)
{
    uint8_t result;
    uint32_t mask = pc_lock();
    *fresh = !stop_latched && command_seen &&
             (uint32_t)(HAL_GetTick() - command_tick) <= PC_COMMAND_TIMEOUT_MS;
    result = aim_pending && *fresh;
    *yaw_deg = result ? usb.deltaYaw : 0;
    *pitch_deg = result ? usb.deltaPitch : 0;
    *yaw_omega_dps = result ? usb.yaw_omega : 0;
    *pitch_omega_dps = result ? usb.pitch_omega : 0;
    aim_pending = 0;
    usb.deltaYaw = usb.deltaPitch = 0;
    usb.yaw_omega = usb.pitch_omega = 0;
    pc_unlock(mask); return result;
}
void pc_set_referee_status(const pc_referee_status_t *status)
{
    uint32_t mask = pc_lock(); referee_status = *status; pc_unlock(mask);
}
void pc_note_attitude(float measured_yaw_deg)
{
    uint32_t mask;
    if (!finite_float(measured_yaw_deg) ||
        measured_yaw_deg < -PC_ATTITUDE_LIMIT_DEG || measured_yaw_deg > PC_ATTITUDE_LIMIT_DEG) return;
    mask = pc_lock();
    if (!attitude_seen) { startup_yaw = measured_yaw_deg; attitude_seen = 1; }
    relative_yaw = measured_yaw_deg - startup_yaw;
    while (relative_yaw > PC_HALF_TURN_DEG) relative_yaw -= PC_FULL_TURN_DEG;
    while (relative_yaw < -PC_HALF_TURN_DEG) relative_yaw += PC_FULL_TURN_DEG;
    pc_unlock(mask);
}
void pc_note_fire(uint8_t enabled) { effective_fire = enabled != 0; }
static void reply(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint8_t *p, i;
    if (len > PC_REPLY_MAX - PC_FRAME_OVERHEAD) { ++pc_diag.tx_dropped; return; }
    if (reply_count == PC_REPLY_CAPACITY) { ++pc_diag.tx_dropped; return; }
    p = replies[reply_head]; p[0] = PC_HEAD0; p[1] = PC_HEAD1; p[2] = cmd; p[3] = len;
    for (i = 0; i < len; ++i) p[4 + i] = payload[i];
    p[4 + len] = frame_sum(p, (uint8_t)(4u + len));
    reply_len[reply_head] = (uint8_t)(len + PC_FRAME_OVERHEAD);
    reply_head = (reply_head + 1u) % PC_REPLY_CAPACITY;
    ++reply_count; ++pc_diag.tx_queued;
}
/* 应答队列的生产者(reply)与消费者(pc_tx_peek/pc_tx_pop)都只运行在
 * USBRECEIVE_TASK 上下文，因此无需加锁；只要保证两者不在别的任务里调用。 */
uint8_t pc_tx_peek(uint8_t **data, uint16_t *len)
{
    if (!reply_count) return 0;
    *data = replies[reply_tail]; *len = reply_len[reply_tail]; return 1;
}
void pc_tx_pop(void)
{
    if (!reply_count) return;
    reply_tail = (reply_tail + 1u) % PC_REPLY_CAPACITY;
    --reply_count; ++pc_diag.tx_sent;
}
static uint8_t request_length(uint8_t cmd)
{
    switch (cmd) {
        case 1: return 17;   /* 协议 v3：yaw/pitch/fire + yaw_omega/pitch_omega */
        case 2: case 3: case 6: return 0;
        case 4: return 1;
        case 5: return 12;
        case 7: return 1;
        case 8: return 1;
        case 9: return 1;
        case 10: return 0;
        case 11: return 1;
        default: return PC_LEN_INVALID;
    }
}
static uint8_t dispatch(void)
{
    uint8_t data[16]; uint32_t mask;
    switch (frame[2]) {
        case 1: {
            /* 协议 v3 DATA（17 字节，小端）：
             * [0..3] yaw 度 [4..7] pitch 度 [8] fire_status
             * [9..12] yaw_omega 度/秒 [13..16] pitch_omega 度/秒。 */
            float yaw_deg = get_float(frame + 4), pitch_deg = get_float(frame + 8);
            float yaw_omega = get_float(frame + 13), pitch_omega = get_float(frame + 17);
            if (!finite_float(yaw_deg) || !finite_float(pitch_deg) ||
                !finite_float(yaw_omega) || !finite_float(pitch_omega) ||
                yaw_deg < -PC_AIM_LIMIT_DEG || yaw_deg > PC_AIM_LIMIT_DEG ||
                pitch_deg < -PC_AIM_LIMIT_DEG || pitch_deg > PC_AIM_LIMIT_DEG ||
                yaw_omega < -PC_AIM_OMEGA_LIMIT_DPS || yaw_omega > PC_AIM_OMEGA_LIMIT_DPS ||
                pitch_omega < -PC_AIM_OMEGA_LIMIT_DPS || pitch_omega > PC_AIM_OMEGA_LIMIT_DPS ||
                frame[12] > 1) return 0;
            mask = pc_lock();
            if (!stop_latched) {
                usb.deltaYaw = yaw_deg; usb.deltaPitch = pitch_deg;
                usb.yaw_omega = yaw_omega; usb.pitch_omega = pitch_omega;
                usb.auto_fire_flag = frame[12] != 0; motion.auto_fire_detect = frame[12];
                command_tick = parser_tick; command_seen = aim_pending = 1;
            }
            pc_unlock(mask);
            ++pc_diag.aim_commands; reply(1, data, 0); break;
        }
        case 2:
            mask = pc_lock();
            put32le(data, (uint32_t)referee_status.health);
            put32le(data + 4, (uint32_t)referee_status.fire_number);
            put_float(data + 8, referee_status.heat);
            data[12] = referee_status.zone_is_ours != 0; data[13] = referee_status.stop != 0;
            pc_unlock(mask); reply(2, data, 14); break;
        case 3:
            mask = pc_lock(); put_float(data, relative_yaw);
            data[4] = effective_fire && !stop_latched;
            pc_unlock(mask); reply(3, data, 5); break;
        case 4:
            /* 协议 v3：回传 [uint8 result]，0x00=已执行，0x01=参数非法（状态不变）。 */
            if (frame[4] > 1) { data[0] = 0x01; reply(4, data, 1); break; }
            mask = pc_lock(); stop_latched = frame[4]; clear_command_locked();
            board_cancel_pc_velocity();
            effective_fire = 0; pc_unlock(mask); ++pc_diag.stop_commands;
            data[0] = 0x00; reply(4, data, 1); break;
        case 5: {
            /* 0x320 平移与 0x323 自主样本原子关联，旧遥控授权路径仍用 0x322。
             * 返回值：0=已接受，1=超范围，3=保护拒绝或自主条件未满足；
             * 0x02 = 本平台不支持 PC 速度（SINGLE / LOWER，见下方 BOARD_ROLE 分支）。 */
            float vx = get_float(frame + 4);
            float vy = get_float(frame + 8);
            float wz = get_float(frame + 12);
            if (!finite_float(vx) || !finite_float(vy) || !finite_float(wz)) return 0;
            if (!pc_velocity_in_range(vx, vy) ||
                wz < -PC_OMEGA_LIMIT_RPS || wz > PC_OMEGA_LIMIT_RPS)
            {
                data[0] = 0x01; reply(5, data, 1); break;   /* 超范围 */
            }
            /* dispatch() already holds pc_lock. */
            if (stop_latched) { data[0] = 0x03; reply(5, data, 1); break; }
#if BOARD_ROLE != BOARD_UPPER
            /* 单板 / 下板没有 PC 速度通道：明确回"平台不支持"，
             * 不要回 0x00 让上位机以为指令生效了。 */
            data[0] = 0x02;
#else
            if (board_set_pc_velocity(vx, vy, wz, parser_tick))
            {
                ++pc_diag.velocity_commands;
                data[0] = 0x00;
            }
            else data[0] = 0x03;
#endif
            reply(5, data, 1); break;
        }
        case 7:
            /* 模式切换：DATA[0] = 模式号。返回 0=已切换，1=模式号非法。 */
            if (frame[4] > PC_MODE_MAX) { data[0] = 0x01; reply(7, data, 1); break; }
            mask = pc_lock();
            usb_mode = frame[4];
            pc_unlock(mask);
            data[0] = 0x00; reply(7, data, 1); break;
        case 8:
            /* 速度坐标系：DATA[0] = 0 车体系（默认）/ 1 云台系。
             * 返回 0=已生效，1=模式号非法。掉电复位回 0。 */
            if (frame[4] > PC_VEL_FRAME_MAX) { data[0] = 0x01; reply(8, data, 1); break; }
            mask = pc_lock();
            /* A previously accepted velocity belongs to its original frame. */
            if (usb_vel_frame != frame[4]) board_cancel_pc_velocity();
            usb_vel_frame = frame[4];
            pc_unlock(mask);
            data[0] = 0x00; reply(8, data, 1); break;
        case 9:
            /* 自主授权：DATA[0]=1 允许无遥控执行 PC 速度，0 恢复原厂门控。
             * 只改门控，不解除急停锁存（CMD04 仍然优先）。 */
            if (frame[4] > 1) { data[0] = 0x01; reply(9, data, 1); break; }
            mask = pc_lock();
            usb_autonomy = frame[4] != 0u;
            board_set_autonomy(usb_autonomy);
            pc_unlock(mask);
            data[0] = 0x00; reply(9, data, 1); break;
        case 10: {
            /* IMU 快照（主动推送的同一份布局）。
             * gyro 单位 rad/s、accel 单位 g —— 与 fastlio2 里 x9.81 的约定一致。 */
            uint8_t imu[32]; float yaw, gyro[3], accel[3];
            ins_get_imu_sample(gyro, accel, &yaw);
            mask = pc_lock();
            put_float(imu + 0, gyro[0]);
            put_float(imu + 4, gyro[1]);
            put_float(imu + 8, gyro[2]);
            put_float(imu + 12, accel[0]);
            put_float(imu + 16, accel[1]);
            put_float(imu + 20, accel[2]);
            pc_unlock(mask);
            put_float(imu + 24, yaw);
            put32le(imu + 28, HAL_GetTick());
            reply(10, imu, 32); break;
        }
        case 6:
            /* 底盘反馈帧，布局按协议 v2。偏移 0/4/8（actual_vx/vy/wz）恒 0
             * 占位：板间链路 v5 不携带轮速，固件没有实测底盘速度；旧版塞的
             * ch6/7/8 开关原始值会被上位机当假速度，已删除。
             * fault_flags（DATA[13..14]，uint16 小端）只含故障位：
             * bit6 = 速度反馈无效（线上 40 00 = 0x0040）；ch9 调试已删除，
             * 不再混入高字节（旧实测 0x0140/0x0240 与文档矛盾即源于此）。
             * chassis_state 取值域：0x02=急停锁存（优先）；0x01=遥控接管中
             * （底盘摇杆 ch0/ch1 任一偏离中位死区——上板/单板的底盘速度正
             * 由这两通道直接驱动，见 chassis_task rc_control；LOWER 的
             * ch0/ch1 来自板间链路，可能是 PC 速度注入值，语义不可靠，
             * 恒 UNKNOWN）；0xFF=其余（自主/无输入）。 */
            memset(data, 0, sizeof(data));
            if (pc_stop_active()) data[12] = PC_CHASSIS_STATE_ESTOP;
#if BOARD_ROLE == BOARD_LOWER
            else data[12] = PC_CHASSIS_STATE_UNKNOWN;
#else
#if BOARD_ROLE == BOARD_UPPER
            else if (board_autonomy_enabled() && !board_rc_input_valid())
                data[12] = PC_CHASSIS_STATE_UNKNOWN;
#endif
            else if (control_rc_delta(key.ch0, RC_CH_CENTER_CNT, RC_CH_DEADBAND) != 0 ||
                     control_rc_delta(key.ch1, RC_CH_CENTER_CNT, RC_CH_DEADBAND) != 0)
                data[12] = PC_CHASSIS_STATE_RC_TAKEOVER;
            else data[12] = PC_CHASSIS_STATE_UNKNOWN;
#endif
            data[13] = PC_VELOCITY_FEEDBACK_INVALID;
            /* data[15] 原为保留 0，2026-11-28 起用来诊断"PC 速度为何没执行"：
             * bit0 运动使能、bit1 自主授权、bit2 PC 速度新鲜、bit3 注入中、bit4 急停、
             * bit5 下板在线，bit6 云台系单次变换已确认，bit7 高速就绪。 */
            data[15] = (uint8_t)((board_motion_enabled() ? 0x01u : 0u) |
                                 (board_autonomy_enabled() ? 0x02u : 0u) |
                                 (board_pc_vel_seen() ? 0x04u : 0u) |
                                 (board_pc_vel_active() ? 0x08u : 0u) |
                                 ((pc_stop_active() || board_rc_estop_active()) ? 0x10u : 0u) |
                                 (board_chassis_link_ok() ? 0x20u : 0u) | board_nav_bits());
            reply(6, data, sizeof(data)); break;
        case 11: {
            /* CMD 0x0B：RC 避障守护（上位机 rc_guard_node 20Hz 下发）。
             * DATA[0] = 1 禁止遥控平移（0=放行，其它值忽略不改现值）。
             * 应答固定 5 字节：[0..1]=ch0、[2..3]=ch1（本拍摇杆通道原值）、
             * [4]=flags（bit0 遥控在线/有效、bit1 守护当前生效）。
             * 上位机靠回传的摇杆通道算"行驶方向"，不依赖 chassis_feedback 布局。 */
            uint8_t flags = 0;
            if (frame[4] <= 1) board_set_rc_guard(frame[4]);
            if (board_rc_input_valid() != 0u) flags |= 0x01u;
            if (board_rc_guard_active() != 0u) flags |= 0x02u;
            data[0] = (uint8_t)(key.ch0 & 0xFFu);
            data[1] = (uint8_t)((key.ch0 >> 8) & 0xFFu);
            data[2] = (uint8_t)(key.ch1 & 0xFFu);
            data[3] = (uint8_t)((key.ch1 >> 8) & 0xFFu);
            data[4] = flags;
            reply(11, data, 5); break;
        }
        default: return 0;
    }
    return 1;
}
static void discard_byte(void)
{
    uint8_t i; --frame_used;
    for (i = 0; i < frame_used; ++i) frame[i] = frame[i + 1u];
}
static uint8_t parse_bytes(const uint8_t *data, uint16_t len, uint32_t received_tick)
{
    uint16_t n; uint8_t accepted = 0;
    if (!data || !len || reset_pending) return 0;
    parser_tick = received_tick;
    if (frame_used && (uint32_t)(received_tick - partial_tick) > PC_PARTIAL_TIMEOUT_MS)
    { frame_used = 0; ++pc_diag.partial_timeouts; }
    partial_tick = received_tick;
    for (n = 0; n < len; ++n) {
        uint8_t needed;
        if (reset_pending) break;
        /* 防御性上界：request_length 已把 LEN 限制在 PC_MAX_DATA 以内，
         * 这里再挡一次，避免将来新增命令时越界写 frame[]。 */
        if (frame_used >= sizeof(frame)) { frame_used = 0; ++pc_diag.format_errors; }
        frame[frame_used++] = data[n];
        while (frame_used) {
            uint8_t i, total;
            if (frame[0] != PC_HEAD0 || (frame_used >= 2 && frame[1] != PC_HEAD1))
            { discard_byte(); continue; }
            if (frame_used < 4) break;
            needed = request_length(frame[2]);
            if (needed == PC_LEN_INVALID || needed != frame[3])
            { ++pc_diag.format_errors; discard_byte(); continue; }
            total = (uint8_t)(frame[3] + PC_FRAME_OVERHEAD);
            if (frame_used < total) break;
            if (frame_sum(frame, (uint8_t)(total - 1u)) != frame[total - 1u])
            { ++pc_diag.checksum_errors; discard_byte(); continue; }
            {
                uint32_t mask = pc_lock();
                if (!reset_pending) {
                    if (dispatch()) { accepted = 1; ++pc_diag.valid_frames; }
                    else ++pc_diag.format_errors;
                }
                pc_unlock(mask);
            }
            for (i = total; i < frame_used; ++i) frame[i - total] = frame[i];
            frame_used -= total;
        }
    }
    return accepted;
}
uint8_t usbreceive(const uint8_t *data, uint16_t len)
{
    return parse_bytes(data, len, HAL_GetTick());
}
void pc_link_reset_isr(void)
{
    uint32_t mask = pc_lock(); reset_pending = 1; rx_tail = rx_head;
    clear_command_locked(); board_cancel_pc_velocity(); effective_fire = 0; pc_unlock(mask);
}
void pc_receive_isr(const uint8_t *data, uint16_t len)
{
    uint16_t i, free_bytes;
    uint32_t mask = pc_lock();
    if (!data || reset_pending) { pc_unlock(mask); return; }
    free_bytes = (rx_tail + PC_RX_CAPACITY - rx_head - 1u) % PC_RX_CAPACITY;
    if (len > free_bytes) {
        ++pc_diag.rx_overflows; reset_pending = 1; rx_tail = rx_head;
        clear_command_locked(); board_cancel_pc_velocity(); effective_fire = 0; pc_unlock(mask); return;
    }
    for (i = 0; i < len; ++i) {
        rx_ring[rx_head] = data[i]; rx_time[rx_head] = HAL_GetTick();
        rx_head = (rx_head + 1u) % PC_RX_CAPACITY;
    }
    pc_diag.rx_bytes += len; pc_unlock(mask);
}
void pc_process_rx(void)
{
    uint16_t budget = PC_RX_CAPACITY;
    while (budget) {
        uint8_t chunk[64]; uint16_t count = 0; uint32_t received_tick;
        uint32_t mask = pc_lock();
        if (reset_pending) {
            frame_used = reply_head = reply_tail = reply_count = 0;
            rx_tail = rx_head; reset_pending = 0; ++pc_diag.link_resets;
        }
        received_tick = rx_time[rx_tail];
        while (rx_tail != rx_head && count < sizeof(chunk) && count < budget &&
               rx_time[rx_tail] == received_tick) {
            chunk[count++] = rx_ring[rx_tail]; rx_tail = (rx_tail + 1u) % PC_RX_CAPACITY;
        }
        pc_unlock(mask);
        if (!count) break;
        if ((uint32_t)(HAL_GetTick() - received_tick) > PC_COMMAND_TIMEOUT_MS) {
            frame_used = 0; pc_clear_command(); ++pc_diag.rx_expired;
        } else parse_bytes(chunk, count, received_tick);
        budget -= count;
    }
    pc_poll();
    pc_imu_push();
}

/* CMD10：200Hz 主动推送板载 IMU（BMI088，经 Kalman 滤波后的 GYRO.Out/ACCEL.Out）。
 * 为什么不用 livox 内置 IMU：实测那颗 IMU 有恒定零偏，LIO 在云台转动窗口里
 * 会把零偏当角速度积分，位姿持续漂。板载 IMU 由电控统一标定，是唯一可信源。
 * 为什么是 200Hz 而不是原来的 100Hz：FAST-LIO2 的 IMU 初始化与快速旋转跟踪
 * 对采样率极其敏感（离线 A/B：194.7Hz/97Hz 通过，49Hz 初始化都过不去）。
 * 上位机侧 serial_node 的轮询周期同步改到 5ms，否则固件推得再快也接不住。 */
void pc_imu_push(void)
{
    static uint32_t last_tick;
    uint32_t now = HAL_GetTick();
    uint8_t imu[32]; float yaw, gyro[3], accel[3];
    /* 只在 CMD09 授权后推送：未授权时保持总线安静，避免旧上位机
     * （不认识 CMD10）在状态轮询里收到不请自来的帧。 */
    if (!usb_autonomy) return;
    if ((uint32_t)(now - last_tick) < PC_IMU_PERIOD_MS) return;
    last_tick = now;
    ins_get_imu_sample(gyro, accel, &yaw);
    /* 200Hz 直发：滤波一旦发散出 NaN/Inf，LIO 会整帧跳飞。任一分量非有限
     * （finite_float 判 (bits & 0x7F800000) != 0x7F800000，覆盖 NaN 与 Inf）
     * 就整帧丢弃，宁可少推一拍也不要把坏数据送进 /board/imu。 */
    if (!finite_float(gyro[0]) || !finite_float(gyro[1]) || !finite_float(gyro[2]) ||
        !finite_float(accel[0]) || !finite_float(accel[1]) || !finite_float(accel[2]) ||
        !finite_float(yaw)) return;
    put_float(imu + 0, gyro[0]);
    put_float(imu + 4, gyro[1]);
    put_float(imu + 8, gyro[2]);
    put_float(imu + 12, accel[0]);
    put_float(imu + 16, accel[1]);
    put_float(imu + 20, accel[2]);
    put_float(imu + 24, yaw);
    put32le(imu + 28, now);
    reply(10, imu, 32);
}

uint8_t pc_autonomy_active(void)
{
    return usb_autonomy;
}
