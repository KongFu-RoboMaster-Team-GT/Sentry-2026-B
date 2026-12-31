#ifndef BOARD_LINK_H
#define BOARD_LINK_H

#include "board_config.h"
#include "can.h"
#include "control_task.h"

#define BOARD_CHASSIS_INPUT_ID 0x320u
#define BOARD_CHASSIS_SPIN_FLAG (1u << 2)
#define BOARD_CHASSIS_FOLLOW_FLAG (1u << 3)
#define BOARD_CHASSIS_OMEGA_ID 0x322u
#define BOARD_YAW_COMMAND_ID 0x321u
#define BOARD_YAW_FEEDBACK_ID 0x324u
#define BOARD_STATUS_ID 0x32Fu

/* Watch only. These values are never put on the wire. */
typedef enum {
    ROTATION_DISABLED = 0, ROTATION_FREE, ROTATION_FOLLOW, ROTATION_SPIN,
    ROTATION_PC, ROTATION_NAV_HOLD, ROTATION_PATROL_HOLD, ROTATION_RESELECT,
    ROTATION_PC_WAIT, ROTATION_YAW_INVALID
} board_rotation_t;

#define FOLLOW_HOLD_PC     1u
#define FOLLOW_HOLD_PATROL 2u

/* Read-only diagnostics for Keil Watch. Queued TX is not proof of bus delivery. */
typedef enum {
    BOARD_CHASSIS_ACCEPTED = 0,
    BOARD_CHASSIS_BAD_VERSION = 1,
    BOARD_CHASSIS_BAD_CHECKSUM = 2,
    BOARD_CHASSIS_BAD_CHANNEL = 3,
    BOARD_CHASSIS_OLD_SEQUENCE = 4
} board_chassis_reject_t;

typedef struct {
    uint32_t busoff_count;
    uint32_t start_retry_count;
    uint32_t recovered_count;
    uint32_t stage; /* 0=normal, 1=waiting for init ACK, 2=waiting for bus recovery */
    uint32_t last_error_esr;
    uint32_t last_hal_error;
    uint32_t abort_fail_count;
    uint32_t notify_fail_count;
} board_can_diag_t;

typedef struct {
    uint32_t role;
    uint32_t protocol_version;
    uint32_t poll_count;
    uint32_t can1_rx_count;
    uint32_t last_can1_id;
    uint32_t can1_invalid_frame_count;
    uint32_t can1_rx_error_count;
    uint32_t chassis_frame_count;
    uint32_t chassis_rx_version;
    uint32_t chassis_reject_reason;
    uint32_t chassis_tx_queued_count;
    uint32_t can1_esr;
    uint32_t can1_hal_error;
    board_can_diag_t can1;
    board_can_diag_t can2;
    /* UPPER CAN1 motor feedback only: indices are feedback ID minus 0x201.
     * Includes friction 0/1, trigger 2 and pitch 6; never board-link frames. */
    uint32_t motor_can1_rx_count[7];
    uint32_t motor_can1_last_tick_ms[7];
    uint32_t motor_can1_age_ms[7];
    uint32_t shooter_tx_queued_count, shooter_tx_fail_count;
    uint32_t can1_tx_expired_count, can1_tx_abort_fail_count;
    uint32_t can1_tx_error, can1_tx_arbitration, can1_error_events;
    uint32_t status_attempt, status_queued, status_busy, status_error, status_expired;
    uint32_t status_tx_ok, status_tx_failure, status_tx_arbitration;
    uint32_t status_bad_format, status_bad_checksum, status_old_seq, status_rx;
    uint32_t status_timeouts, status_last_ms, status_max_gap_ms;
    uint8_t status_seq;
#if BOARD_ROLE == BOARD_UPPER
    uint32_t chassis_tx_fail_count, chassis_tx_last_tick_ms, chassis_tx_max_gap_ms;
    uint32_t poll_max_gap_ms, can1_mcr, can1_tsr;
    uint8_t rotation_mode, follow_hold, follow_middle_ready;
#endif
} board_link_diag_t;

extern volatile board_link_diag_t board_diag;

#if BOARD_ROLE == BOARD_LOWER
/* LOWER output path. A queued frame is not an acknowledged transmission. */
typedef struct {
    uint32_t chassis_loop_count;
    uint16_t ch0, ch1;
    uint8_t mode, motion_enabled, yaw_enabled;
    int16_t chassis_command[4];
    int16_t yaw_received, yaw_command;
    uint32_t can2_rx_count, last_can2_id;
    uint32_t motor_rx_count[5];
    uint32_t can2_tx_queued_count, can2_tx_fail_count;
    uint32_t can2_rx_error_count, can2_invalid_frame_count;
    uint32_t can2_state, can2_error;
    uint32_t can2_mcr, can2_msr, can2_tsr, can2_esr;
    /* UINT32_MAX means no feedback yet. Saturation counts are per 1ms loop. */
    uint32_t feedback_age_ms[5];
    uint32_t wheel_saturation_count[4];
    uint8_t stale_wheel_mask, braking;
    uint8_t idle_latched;
    uint32_t brake_timeout_count;
    /* Read-only stutter diagnosis. Input reason: 0=ready, 1=never seen,
     * 2=UPPER disabled input, 3=CAN1 input timed out. Counts survive recovery. */
    uint32_t diagnostic_version;
    uint32_t input_age_ms, input_loss_count, last_input_loss_tick_ms;
    uint32_t last_input_loss_age_ms, input_max_gap_ms;
    uint8_t input_reason, last_input_loss_reason;
    uint32_t feedback_stale_count[4], feedback_max_gap_ms[5];
    uint32_t wheel_output_sign_flip_count[4];
    uint32_t zero_request_count, calibration_reset_count, control_max_gap_ms;
    uint32_t send_gate_drop_count;
    /* Chassis power limit (diagnostic_version 2). source: 0=referee
     * Chassis_Power_Max, 1=fallback default. fallback_count counts edges
     * into the default source only. scale is the applied output factor. */
    float power_est_w, power_limit_scale;
    uint16_t power_limit_w;
    uint8_t power_limit_source;
    uint32_t power_limit_fallback_count, power_limit_active_count;
    /* Per-ms counter: ++ every loop while the referee Chassis_Power_Max is
     * clamped to CHASSIS_POWER_REFEREE_MAX_W (diagnostic_version 3). Chosen
     * over edge counting because a *sustained* mis-clamp (e.g. 2026 rules
     * raising the limit above 300W) keeps growing linearly and is obvious in
     * a diag dump, while an edge count would stay at 1 and look like a
     * one-off glitch. */
    uint32_t power_clamp_hit_count;
    /* Selected before slew, actual wheel-mix reference after slew. */
    uint8_t omega_source, rotation_reselect;
    float omega_applied;
} board_lower_diag_t;

extern volatile board_lower_diag_t lower_diag;
#endif

/* Fresh original input on UPPER / fresh chassis input on LOWER.
 * Telemetry only: no additional arming procedure or switch mapping. */
extern volatile uint8_t board_armed;
extern volatile uint32_t board_rx_count;
extern volatile uint32_t board_tx_fail_count;
extern volatile uint8_t board_remote_motor_mask;
extern volatile uint32_t board_chassis_rx_count;
extern volatile uint32_t board_yaw_rx_count;

void BOARD_LINK_TASK(void const *argument);
void board_link_poll(void);
uint8_t board_link_receive(uint32_t id, const uint8_t data[8]);
void board_note_input(void);
#if BOARD_ROLE == BOARD_UPPER
/* Only physical receiver frames renew SwB and SwC. */
void board_note_rc_switches(uint8_t valid, uint8_t swc_valid);
uint8_t board_rc_switches_valid(void);
#endif
/* CMD05 / v5. Only a fresh, enabled input can be injected into 0x320. */
uint8_t board_set_pc_velocity(float vx, float vy, float wz, uint32_t received_tick);
void board_cancel_pc_velocity(void);
/* LOWER: PC yaw rate in the most recent board_prepare_chassis_input snapshot. */
uint8_t board_pc_omega_fresh(float *out);
uint8_t board_motion_enabled(void);
/* SwD 急停是否当前有效（遥控在线 且 ch9 在急停位）。急停优先于 CMD09 授权；
 * CMD06 data[15] bit4 与 board_motion_enabled() 共用这一个口径。 */
uint8_t board_rc_estop_active(void);
uint8_t board_rc_input_valid(void);
/* CMD 0x0B：RC 避障守护。上位机（rc_guard_node）用雷达/地图判定"当前行驶方向
 * 有障碍"时置 block=1；生效期间 0x320 帧里的遥控平移通道（ch0/ch1）被钳回中位，
 * 只拦遥控摇杆、不拦 PC 速度注入（自主导航有自己的保护）。超时
 * PC_RC_GUARD_TIMEOUT_MS 没有新帧即自动失效 → 退回纯遥控。 */
void board_set_rc_guard(uint8_t block);
uint8_t board_rc_guard_active(void);
/* CMD09 自主授权：置位后 motion_enabled 不再要求遥控在线（急停仍然优先）。 */
void board_set_autonomy(uint8_t on);
uint8_t board_autonomy_enabled(void);
/* 诊断：PC 速度是否新鲜（200ms 内）、是否正在顶替摇杆注入 0x320。 */
uint8_t board_pc_vel_seen(void);
uint8_t board_pc_vel_active(void);
uint8_t board_chassis_link_ok(void);
uint8_t board_nav_bits(void);
uint8_t board_yaw_enabled(void);
uint8_t board_lower_online(void);
uint8_t board_prepare_chassis_input(void);
uint8_t board_take_chassis_reset(void);
void board_set_yaw_command(int16_t current);
void board_capture_feedback(uint8_t index, const uint8_t data[8]);
uint32_t board_motor_feedback_age(uint8_t index);
void board_send_motor(CAN_HandleTypeDef *can, uint32_t id, int16_t a,
                      int16_t b, int16_t c, int16_t d);
#endif
