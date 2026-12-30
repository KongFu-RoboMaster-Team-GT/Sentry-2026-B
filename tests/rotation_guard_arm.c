/* Offline only. Drive the production UART ISR, USB parser and 1 ms poll
 * on UPPER. Feed the actual CAN byte arrays to a separate LOWER CPU. */
#include <protocol_arm.c>

uint8_t bridge_in[128], bridge_out[64];

void bridge_step(void)
{
    const uint8_t op = bridge_in[4];
    tick = get32le(bridge_in);
    memset(bridge_out, 0, sizeof(bridge_out));
    calibrate.flag = bridge_in[6];
    test_can1.ESR = bridge_in[7] == 1 ? CAN_ESR_BOFF : 0;
    test_can1.MSR = bridge_in[7] == 2 ? CAN_MSR_INAK : 0;
#if BOARD_ROLE == BOARD_UPPER
    {
        uint8_t *data;
        uint16_t n;
        mailbox_free = (op & 8) ? 0 : 3;
        memset(sent_input, 0, 8);
        memset(sent_omega, 0, 8);
        memset(sent_yaw, 0, 8);
        if (op & 1)
        {
            memcpy(sbus_rx_buf[rc_rx_buf_index], bridge_in + 8, 25);
            test_uart_idle = 1;
            test_dma_remaining = SBUS_RX_BUF_NUM - 25;
            RC_USART3_IRQHandler();
        }
        if (op & 2) pc_link_reset_isr();
        if (bridge_in[5]) pc_receive_isr(bridge_in + 40, bridge_in[5]);
        if (bridge_in[5] || (op & 2)) pc_process_rx();
        while (pc_tx_peek(&data, &n)) pc_tx_pop();
        if (!(op & 4)) board_set_yaw_command(0);
        board_link_poll();
        memcpy(bridge_out, sent_input, 8);
        memcpy(bridge_out + 8, sent_omega, 8);
        memcpy(bridge_out + 16, sent_yaw, 8);
        bridge_out[24] = board_pc_vel_seen();
        bridge_out[25] = pc_stop_active();
#ifdef BOARD_CHASSIS_SPIN_FLAG
        bridge_out[26] = board_diag.rotation_mode;
        bridge_out[27] = board_diag.follow_hold;
        bridge_out[28] = board_diag.follow_middle_ready;
#endif
    }
#elif BOARD_ROLE == BOARD_LOWER
    {
        static uint8_t started;
        if (!started)
        {
            PID_Init(&follow_pid, FOLLOW_KP, FOLLOW_KI, 0, 0, 1, FOLLOW_OUT_MAX, FOLLOW_DEAD_ZONE);
            started = 1;
        }
        if (op & 1) board_link_receive(BOARD_CHASSIS_INPUT_ID, bridge_in + 8);
        if (op & 2) board_link_receive(BOARD_CHASSIS_OMEGA_ID, bridge_in + 16);
        if (op & 4) board_link_receive(BOARD_YAW_COMMAND_ID, bridge_in + 24);
        if (op & 8) feedback_yaw_ecd((uint16_t)get16(bridge_in + 32));
        board_link_poll();
        lower_diag.feedback_age_ms[4] = board_motor_feedback_age(4);
        bridge_out[0] = board_prepare_chassis_input();
        if (bridge_out[0])
        {
            chassis_motion.now_ecd = get_yaw_gimbal_motor_measure_point()->ecd;
            theta_calculate(&chassis_motion);
            rc_control();
            chassis_select_rotation();
            put_float(bridge_out + 8, chassis_motion.chassis_target_omega);
            gimbal_coordinate_resolution(chassis_motion.theta, &chassis_motion);
        }
#ifdef BOARD_CHASSIS_SPIN_FLAG
        else chassis_disable();
#else
        else chassis_stop();
#endif
        bridge_out[1] = chassis_follow_enabled;
#ifdef BOARD_CHASSIS_SPIN_FLAG
        bridge_out[2] = lower_diag.omega_source;
        bridge_out[3] = lower_diag.rotation_reselect;
#endif
        bridge_out[4] = key.pc_vel;
        bridge_out[5] = key.pc_vel_gimbal;
        bridge_out[6] = follow_pid.Target != 0 || follow_pid.Now != 0 ||
                        follow_pid.Pre_Target != 0 || follow_pid.Pre_Now != 0 ||
                        follow_pid.Pre_Error != 0 || follow_pid.Pre_Out != 0 ||
                        follow_pid.Integral_Error != 0;
        put_float(bridge_out + 12, chassis_omega_applied);
        put_float(bridge_out + 16, follow_pid.Integral_Error);
        put_float(bridge_out + 20, chassis_motion.chassis_target_vx);
        put_float(bridge_out + 24, chassis_motion.chassis_target_vy);
        put_float(bridge_out + 28, chassis_motion.theta);
        memcpy(bridge_out + 32, chassis_motion.wheel_target_omega, 16);
    }
#endif
}
