/* Two independent Cortex-M4 instances. No host variables are shared between
 * boards: the harness relays only the CAN bytes captured by the HAL stub. */
#include <stdint.h>
static void nav_fixture_tx(uint32_t id, const uint8_t *d);
#define CAPTURE_NAV_BUS 1
#include <protocol_arm.c>

uint8_t bridge_in[224], bridge_out[256];

static void nav_fixture_tx(uint32_t id, const uint8_t *d)
{
    uint8_t n = bridge_out[0]++;
    if (n >= 10 || id < 0x300 || id >= 0x400) return;
    bridge_out[64 + n*9] = (uint8_t)id;
    memcpy(bridge_out + 65 + n*9, d, 8);
}
static void inject(CAN_HandleTypeDef *bus, uint32_t id, const uint8_t *d)
{
    rx_header.StdId = id; rx_header.IDE = CAN_ID_STD;
    rx_header.RTR = CAN_RTR_DATA; rx_header.DLC = 8;
    memcpy(rx_data, d, 8);
    rx_pending = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(bus);
}
void bridge_step(void)
{
    uint8_t op = bridge_in[4], i;
    tick = get32le(bridge_in);
    nav_fixture_qualified = bridge_in[7];
    if (get32le(bridge_in + 216)) nav_fixture_seed = get32le(bridge_in + 216);
    memset(bridge_out, 0, sizeof(bridge_out));
    bridge_out[2] = 255;
    mailbox_free = (op & 8) ? 0 : 3;
    test_can1.ESR = bridge_in[212] == 1 ? CAN_ESR_BOFF : 0;
    test_can1.MSR = bridge_in[212] == 2 ? CAN_MSR_INAK : 0;
    calibrate.flag = bridge_in[213];
    for (i = 0; i < bridge_in[6]; ++i)
        inject(&hcan1, 0x300u + bridge_in[100 + 9*i], bridge_in + 101 + 9*i);
#if BOARD_ROLE == BOARD_UPPER
    {
        uint16_t n;
        uint8_t *data;
        if (op & 1)
        {
            memcpy(sbus_rx_buf[rc_rx_buf_index], bridge_in + 8, 25);
            test_uart_idle = 1;
            test_dma_remaining = SBUS_RX_BUF_NUM - 25;
            RC_USART3_IRQHandler();
        }
        if (op & 2) pc_link_reset_isr();
        if (bridge_in[5]) pc_receive_isr(bridge_in + 36, bridge_in[5]);
        if (!(op & 128)) pc_process_rx();
        while (pc_tx_peek(&data, &n))
        {
            if (n == 6 && data[2] == 5) bridge_out[2] = data[4];
            if (n == 21 && data[2] == 6) memcpy(bridge_out + 156, data, n);
            pc_tx_pop();
        }
        if (!(op & 4)) board_set_yaw_command(0);
        if (!(op & 64)) board_link_poll();
        bridge_out[1] = board_nav_bits() | (board_lower_online() ? 32 : 0);
        bridge_out[3] = board_pc_vel_seen();
        bridge_out[4] = board_diag.rotation_mode;
        bridge_out[5] = board_diag.follow_hold;
        bridge_out[6] = pc_stop_active();
        bridge_out[7] = board_motion_enabled();
        put32le(bridge_out + 184, board_diag.status_rx);
        put32le(bridge_out + 188, board_diag.status_bad_format);
        put32le(bridge_out + 192, board_diag.status_bad_checksum);
        put32le(bridge_out + 196, board_diag.status_old_seq);
        put32le(bridge_out + 200, board_diag.status_timeouts);
    }
#elif BOARD_ROLE == BOARD_LOWER
    {
        static uint8_t started;
        uint8_t packet[8] = {0};
        uint8_t sensors = bridge_in[192];
        if (!started)
        {
            PID_Init(&follow_pid, FOLLOW_KP, FOLLOW_KI, 0, 0, 1, FOLLOW_OUT_MAX, FOLLOW_DEAD_ZONE);
            started = 1;
        }
        nav_fixture_body_rate = get_float(bridge_in + 208);
        if (sensors & 16)
        {
            memcpy(packet, bridge_in + 194, 4);
            inject(&hcan2, 0x205, packet);
        }
        for (i = 0; i < 4; ++i)
            if (sensors & (1u << i))
                feedback(&hcan2, 0x201u + i, get16(bridge_in + 198 + i*2));
        if (!(op & 64)) board_link_poll();
        lower_diag.feedback_age_ms[4] = board_motor_feedback_age(4);
        if (!(op & 32))
        {
            if (board_prepare_chassis_input())
            {
                chassis_motion.now_ecd = get_yaw_gimbal_motor_measure_point()->ecd;
                theta_calculate(&chassis_motion);
                rc_control();
                chassis_select_rotation();
                gimbal_coordinate_resolution(chassis_motion.theta, &chassis_motion);
                if (op & 16) gimbal_coordinate_resolution(chassis_motion.theta, &chassis_motion);
                nav_lower_output(chassis_motion.chassis_target_vx, chassis_motion.chassis_target_vy,
                                 bridge_in[214]);
            }
            else chassis_disable();
        }
        bridge_out[1] = nav_cycle.selected;
        bridge_out[2] = nav_cycle.valid;
        bridge_out[3] = nav_diag.ready;
        bridge_out[4] = lower_diag.omega_source;
        bridge_out[5] = chassis_follow_enabled;
        bridge_out[6] = nav_diag.neutral_required;
        bridge_out[7] = board_motion_enabled();
        put_float(bridge_out + 8, nav_cycle.x);
        put_float(bridge_out + 12, nav_cycle.y);
        put_float(bridge_out + 16, chassis_motion.chassis_target_vx);
        put_float(bridge_out + 20, chassis_motion.chassis_target_vy);
        put_float(bridge_out + 24, chassis_motion.chassis_target_omega);
        put_float(bridge_out + 28, nav_diag.live.theta_deg);
        put_float(bridge_out + 32, nav_diag.live.body_rate);
        put_float(bridge_out + 36, follow_pid.Integral_Error);
        put32le(bridge_out + 184, board_diag.status_attempt);
        put32le(bridge_out + 188, board_diag.status_queued);
        put32le(bridge_out + 192, board_diag.status_busy);
        put32le(bridge_out + 196, board_diag.status_error);
        put32le(bridge_out + 200, board_diag.status_expired);
        memcpy(bridge_out + 224, (const void *)nav_diag.live.rpm, 8);
        bridge_out[232] = nav_diag.live.wheel_mask;
        bridge_out[233] = nav_diag.live.saturated;
        bridge_out[234] = nav_diag.stable_rate;
        bridge_out[235] = nav_diag.angle_valid;
        put32le(bridge_out + 236, nav_diag.trace_count);
    }
#endif
    put32le(bridge_out + 40, nav_diag.transform_count);
    put32le(bridge_out + 44, nav_diag.commit_count);
    put32le(bridge_out + 48, nav_diag.live.usb_ms);
    put32le(bridge_out + 52, nav_diag.live.effective_ms);
    put32le(bridge_out + 56, nav_diag.live.latch_ms);
    bridge_out[60] = nav_diag.fault;
    bridge_out[61] = nav_diag.sync_locked;
    bridge_out[62] = nav_diag.raw_repeat;
    bridge_out[63] = nav_diag.high;
    put32le(bridge_out + 180, board_diag.status_max_gap_ms);
    put32le(bridge_out + 204, nav_diag.crc_fail);
    put32le(bridge_out + 208, nav_diag.old_seq);
    put32le(bridge_out + 212, nav_diag.rx_count);
    put32le(bridge_out + 216, nav_diag.target_count);
    put32le(bridge_out + 220, nav_diag.repeat_count);
    put32le(bridge_out + 240, nav_diag.upper_session);
    put32le(bridge_out + 244, nav_diag.lower_session);
    put32le(bridge_out + 248, nav_diag.sync_bad);
    put32le(bridge_out + 252, nav_diag.live.rx);
}
