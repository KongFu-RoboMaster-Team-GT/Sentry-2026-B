/* Host fixture. Run in two independent Cortex-M4 emulators, no hardware.
 * Reuse HAL stubs, production sources and the normal protocol test build. */
#include <protocol_arm.c>

#if BOARD_PROTOCOL_VERSION == 3
/* The unmodified pre-change test stub did not capture 0x322. */
static uint8_t sent_omega[8];
#endif

uint8_t bridge_in[128], bridge_out[64];

void bridge_step(void)
{
    uint8_t op = bridge_in[4];
    tick = get32le(bridge_in);
    memset(bridge_out, 0, sizeof(bridge_out));
#if BOARD_ROLE == BOARD_UPPER
    {
        uint8_t *data;
        uint16_t len;
        uint32_t before = input_tx_count;
        memset(sent_omega, 0, sizeof(sent_omega));
        if (op & 1u)
        {
            memcpy(sbus_rx_buf[rc_rx_buf_index], bridge_in + 8, 25);
            test_uart_idle = 1;
            test_dma_remaining = SBUS_RX_BUF_NUM - 25;
            RC_USART3_IRQHandler();
        }
        if (op & 16u) pc_link_reset_isr();
        if (op & 2u) usbreceive(bridge_in + 40, bridge_in[5]);
        if (op & 4u) pc_receive_isr(bridge_in + 40, bridge_in[5]);
        if (op & 8u) pc_process_rx();
        if (op & 32u) board_link_poll();
        if (input_tx_count != before) memcpy(bridge_out, sent_input, 8);
        memcpy(bridge_out + 8, sent_omega, 8);
        bridge_out[16] = 0xFF;
        while (pc_tx_peek(&data, &len))
        {
            if (len == 6 && data[2] == 5 && data[3] == 1 && data[5] == frame_sum(data, 5))
                bridge_out[16] = data[4];
            pc_tx_pop();
        }
        bridge_out[17] = board_pc_vel_seen();
        bridge_out[18] = board_motion_enabled();
        bridge_out[19] = pc_stop_active();
        put32le(bridge_out + 20, pc_vel_tick);
        put32le(bridge_out + 24, pc_diag.velocity_commands);
    }
#elif BOARD_ROLE == BOARD_LOWER
    if (op & 1u) board_link_receive(BOARD_CHASSIS_INPUT_ID, bridge_in + 8);
    if (op & 2u) board_link_receive(BOARD_CHASSIS_OMEGA_ID, bridge_in + 16);
    bridge_out[0] = board_prepare_chassis_input();
    bridge_out[1] = (uint8_t)board_diag.chassis_reject_reason;
    put32le(bridge_out + 4, lower_diag.input_age_ms);
    if (!bridge_out[0]) { chassis_stop(); return; }
    bridge_out[2] = key.pc_vel;
    bridge_out[3] = key.pc_vel_gimbal;
    chassis_motion.theta = get_float(bridge_in + 24);
    rc_control();
    chassis_select_rotation();
    put_float(bridge_out + 8, chassis_motion.gimbal_target_vx);
    put_float(bridge_out + 12, chassis_motion.gimbal_target_vy);
    put_float(bridge_out + 16, chassis_motion.chassis_target_omega);
    gimbal_coordinate_resolution(chassis_motion.theta, &chassis_motion);
    put_float(bridge_out + 20, chassis_motion.chassis_target_vx);
    put_float(bridge_out + 24, chassis_motion.chassis_target_vy);
    memcpy(bridge_out + 28, chassis_motion.wheel_target_omega, 16);
    if (op & 4u)
    {
        /* Independent one-cycle stall check using the actual PI and limiter. */
        uint8_t i;
        for (i = 0; i < 4; ++i)
        {
            PID_Init(&chassis[i], CHASSIS_WHEEL_KP, 0.1f, 0, 0, 10, 10, 0);
            PID_Set_Values(&chassis[i], chassis_motion.wheel_target_omega[i], 0);
            chassis_speed_pid(&chassis[i], &chassis_motion.motor_output_value[i]);
            output_map(&chassis_motion.motor_output_value[i]);
        }
        put_float(bridge_out + 44, chassis_motion.motor_output_value[0]);
        chassis_power_limit();
        put_float(bridge_out + 48, lower_diag.power_est_w);
        put_float(bridge_out + 52, lower_diag.power_limit_scale);
        put_float(bridge_out + 56, chassis_motion.motor_output_value[0]);
        put_float(bridge_out + 60, chassis_motion.motor_output_value[1]);
    }
#endif
}
