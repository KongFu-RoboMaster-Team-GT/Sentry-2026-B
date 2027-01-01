/* Actual receiver, CAN routing, transport, PID and local chassis task under ARM. */
/* 记录调用方是否命令行显式传入 CHASSIS_SPEED_UNLIMITED：
 * LOWER_DEFAULT 不传任何宏，用来确认"默认编译"就是限速基线。 */
#ifdef CHASSIS_SPEED_UNLIMITED
#define TEST_CHASSIS_SPEED_UNLIMITED_EXPLICIT 1
#else
#define TEST_CHASSIS_SPEED_UNLIMITED_EXPLICIT 0
#endif
#include "../User/PC/motion.c"
#include "../User/board_link.c"
#include "../User/Middleware/drv_CAN_receive.c"
#include "../User/remote_control.c"
#define CONTROL_TASK_H
#define CALIBRATE_TASK_H
#include "../User/Algorithm/alg_pid.c"
#include "../Task/chassis_task.c"
#define NAV_OFFLINE_FIXTURE 1
uint32_t nav_fixture_seed;
uint8_t nav_fixture_qualified;
float nav_fixture_body_rate;
#include "../User/nav_sample.c"
#include "../User/Algorithm/SMC.c"
#include "../User/Algorithm/ZeroCheck.c"
/* Keep hardware/USB/INS outside this unit test, run the actual gimbal task. */
#define GIMBAL_TASK_H
#define MOUSE_X_MAP (-1.0f)
#define MOUSE_Y_MAP (-1.0f)
typedef struct { float YAW, PITCH, g_smc[3]; } test_mahony_t;

/* CMD10 的板载 IMU 桩：固定已知样本，供字节级断言。 */
void ins_get_imu_sample(float gyro[3], float accel[3], float *yaw_deg)
{
    gyro[0] = 0.01f; gyro[1] = -0.02f; gyro[2] = 0.03f;
    accel[0] = 0.0f; accel[1] = 0.0f; accel[2] = 1.0f;
    if (yaw_deg) *yaw_deg = 12.5f;
}
#include "../User/PC/motion.h"
typedef struct {
    float target_yaw, target_pitch, yaw_output, pitch_output, measured_yaw, yaw_error;
} gimbal_t;
test_mahony_t mahony;
#define rc_control test_gimbal_rc_control
#define pc_aim_suppressed test_gimbal_pc_aim_suppressed
#define rc_delta_with_deadband test_gimbal_rc_delta_with_deadband
#include "../Task/gimbal_task.c"
#undef rc_control
#undef pc_aim_suppressed
#undef rc_delta_with_deadband
#if BOARD_ROLE == BOARD_UPPER
#include "../User/Heat/heat_control.c"
#define output_map test_shooter_output_map
#define shooter_gate_update test_shooter_gate_update
#include "../Task/shooter_task.c"
#undef output_map
#undef shooter_gate_update
#endif
/* LOWER 的功率限制读裁判系统（stub）；SINGLE 不引用 referee，不定义。 */
#if BOARD_ROLE == BOARD_UPPER || BOARD_ROLE == BOARD_LOWER
Referee_System_t referee;
#endif

CAN_TypeDef test_can1 = {0, 0, 0, CAN_TSR_TME}, test_can2 = {0, 0, 0, CAN_TSR_TME};
CAN_HandleTypeDef hcan1 = {CAN1, 0, HAL_CAN_STATE_LISTENING}, hcan2 = {CAN2, 0, HAL_CAN_STATE_LISTENING};
VTM_Data_t key;
test_calibrate_t calibrate;
static USART_TypeDef test_uart;
UART_HandleTypeDef huart3 = {&test_uart};
DMA_HandleTypeDef hdma_usart3_rx;
uint32_t test_uart_idle, test_dma_remaining;
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *u, uint8_t *p, uint16_t n) { return HAL_OK; }
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u) { return HAL_OK; }
HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *u) { return HAL_OK; }
void HAL_UART_IRQHandler(UART_HandleTypeDef *u) {}

volatile uint32_t test_failed_line, test_assertions;
static uint32_t tick, tx_count, last_id, mailbox_free = 3;
static CAN_HandleTypeDef *last_bus;
static uint8_t last_data[8], sent_input[8], sent_yaw[8], sent_chassis[8], sent_omega[8];
static uint32_t input_tx_count, yaw_tx_count, chassis_tx_count;
static uint8_t test_mailbox_consumes;
static uint32_t last_abort_mask;
static uint8_t rx_pending, rx_data[8], test_local_loop, test_gimbal_loop;
static CAN_RxHeaderTypeDef rx_header;
static int rx_status = HAL_OK;
static uint32_t abort_count[2], notify_count[2];
static int abort_status = HAL_OK, notify_status = HAL_OK;
static uint32_t local_steps, local_tx_start;
#if BOARD_ROLE == BOARD_UPPER
static uint32_t gimbal_steps, gimbal_previous_tick;
static uint32_t shooter_steps;
static uint8_t test_shooter_loop;
static uint32_t jam_steps;
static uint8_t test_jam_loop;
static void test_jam_hook(void);
#endif
#if BOARD_ROLE == BOARD_LOWER
static uint32_t local_input_loss_start;
static uint8_t test_chassis_stop_loop;
static uint32_t chassis_stop_steps;
static uint8_t test_chassis_spin_loop, spin_sequence;
static uint32_t spin_steps;
static uint16_t spin_flags, spin_ch1, spin_encoder;
static float previous_spin_omega;
static uint8_t test_power_loop, test_follow_loop;
static uint32_t follow_steps;
static void yaw_frame(uint8_t seq, uint8_t enable, uint8_t corrupt);
static uint32_t power_steps, power_seq, power_fallback_base, power_active_base;
static uint16_t power_flags, power_ch1;
static int16_t power_next_speed;
static float power_prev_scale;
static void input_frame(uint8_t seq, uint16_t flags, uint8_t corrupt);
static void input_frame_xy(uint8_t seq, uint16_t flags, uint8_t corrupt, uint16_t ch0, uint16_t ch1);
static float test_power_sent_w(void);
#endif

void test_done(void) { for (;;) {} }
#define CHECK(expr) do { ++test_assertions; if (!(expr)) { test_failed_line = __LINE__; test_done(); } } while (0)
/* 失败探针：宿主脚本在断言失败时打印这些变量，便于定位到具体 step。 */
uint32_t test_probe_step, test_probe_fric0, test_probe_fric1, test_probe_trigger;
void *memcpy(void *dst, const void *src, size_t n)
{
    uint8_t *d = dst; const uint8_t *s = src;
    while (n--) *d++ = *s++;
    return dst;
}
void *memset(void *dst, int value, size_t n)
{
    uint8_t *d = dst; while (n--) *d++ = (uint8_t)value; return dst;
}
void __aeabi_memclr(void *p, size_t n)
{
    volatile uint8_t *d = p; while (n--) *d++ = 0;
}
void __aeabi_memclr4(void *p, size_t n) { __aeabi_memclr(p, n); }
void __aeabi_memcpy(void *p, const void *q, size_t n)
{
    volatile uint8_t *d = p; const volatile uint8_t *s = q;
    while (n--) *d++ = *s++;
}
void __aeabi_memcpy4(void *d, const void *s, size_t n) { __aeabi_memcpy(d, s, n); }
uint32_t HAL_GetTick(void) { return tick; }
uint32_t osKernelSysTick(void) { return tick; }
void osDelay(uint32_t n)
{
    tick += n;
#if BOARD_ROLE == BOARD_UPPER
    if (test_gimbal_loop) { board_note_input(); gimbal_previous_tick = tick; }
#endif
}
void arm_sin_cos_f32(float theta, float *s, float *c)
{
    float angle = control_wrap_deg(theta);
    if (control_abs(angle) < 0.0001f) { *s = 0; *c = 1; }
    else if (control_abs(angle - 90.0f) < 0.0001f) { *s = 1; *c = 0; }
    else if (control_abs(angle + 90.0f) < 0.0001f) { *s = -1; *c = 0; }
    else if (control_abs(angle + 180.0f) < 0.0001f) { *s = 0; *c = -1; }
    /* 非直角：用级数算，别用 CHECK(0) 把"测试用了非直角"变成"测试失败"。
     * 直角分支在上面，仍保证 0/±90/180/270 的精确值。 */
    else
    {
        float rad = angle * 0.017453292519943295f;
        float x2;
        if (rad > 3.14159265f) rad -= 6.28318531f;
        if (rad < -3.14159265f) rad += 6.28318531f;
        float sign = 1.0f;
        if (rad > PI/2) { rad = PI - rad; sign = -1.0f; }
        if (rad < -PI/2) { rad = -PI - rad; sign = -1.0f; }
        x2 = rad * rad;
        *s = rad * (1.0f - x2/6 * (1.0f - x2/20 * (1.0f - x2/42 * (1.0f - x2/72 *
             (1.0f - x2/110 * (1.0f - x2/156))))));
        *c = sign * (1.0f - x2/2 * (1.0f - x2/12 * (1.0f - x2/30 * (1.0f - x2/56 *
             (1.0f - x2/90 * (1.0f - x2/132))))));
    }
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
    uint32_t i, n = 0;
    if (!test_mailbox_consumes || can != &hcan1) return mailbox_free;
    for (i = 0; i < 3; ++i) if (can->Instance->TSR & (CAN_TSR_TME0 << i)) ++n;
    return n;
}
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailboxes)
{
    ++abort_count[can->Instance == CAN1 ? 0 : 1];
    CHECK(mailboxes != 0 && (mailboxes & ~7u) == 0);
    last_abort_mask = mailboxes;
    return abort_status;
}
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *can, uint32_t notifications)
{
    ++notify_count[can->Instance == CAN1 ? 0 : 1];
    CHECK(notifications == CAN_IT_RX_FIFO0_MSG_PENDING);
    return notify_status;
}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *h, uint8_t *data, uint32_t *box)
{
    uint32_t slot = 0;
    if (test_mailbox_consumes && can == &hcan1)
    {
        while (slot < 3 && !(can->Instance->TSR & (CAN_TSR_TME0 << slot))) ++slot;
        if (slot == 3) return 1;
        can->Instance->TSR &= ~(CAN_TSR_TME0 << slot);
    }
#ifdef CAPTURE_NAV_BUS
    if (can == &hcan1) nav_fixture_tx(h->StdId, data);
#endif
    ++tx_count; last_id = h->StdId; last_bus = can;
    memcpy(last_data, data, 8); *box = 1u << slot;
    if (can == &hcan1 && h->StdId == BOARD_CHASSIS_INPUT_ID)
    { memcpy(sent_input, data, 8); ++input_tx_count; }
    if (can == &hcan1 && h->StdId == BOARD_CHASSIS_OMEGA_ID)
        memcpy(sent_omega, data, 8);
    if (can == &hcan1 && h->StdId == BOARD_YAW_COMMAND_ID)
    { memcpy(sent_yaw, data, 8); ++yaw_tx_count; }
    if (can == &hcan2 && h->StdId == 0x200)
    { memcpy(sent_chassis, data, 8); ++chassis_tx_count; }
    return HAL_OK;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *can, uint32_t fifo) { return rx_pending; }
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *can, uint32_t fifo, CAN_RxHeaderTypeDef *h, uint8_t *data)
{
    if (rx_status != HAL_OK) { rx_pending = 0; return rx_status; }
    *h = rx_header; memcpy(data, rx_data, 8); rx_pending = 0; return HAL_OK;
}
static void feedback(CAN_HandleTypeDef *can, uint32_t id, int16_t speed)
{
    rx_header.StdId = id; rx_header.IDE = CAN_ID_STD;
    rx_header.RTR = CAN_RTR_DATA; rx_header.DLC = 8;
    memset(rx_data, 0, 8);
#if BOARD_ROLE == BOARD_LOWER
    put16(rx_data, CHASSIS_YAW_ZERO_ECD);
#else
    put16(rx_data, 6128);
#endif
    put16(rx_data + 2, speed);
    rx_pending = 1; HAL_CAN_RxFifo0MsgPendingCallback(can);
}
#if BOARD_ROLE == BOARD_UPPER
/* 拨弹电机反馈（可注入 given_current，用于堵转 / 热量场景） */
static void feedback_trigger(int16_t speed, int16_t current)
{
    rx_header.StdId = 0x203; rx_header.IDE = CAN_ID_STD;
    rx_header.RTR = CAN_RTR_DATA; rx_header.DLC = 8;
    memset(rx_data, 0, 8);
    put16(rx_data, 6128);
    put16(rx_data + 2, speed);
    put16(rx_data + 4, current);
    rx_pending = 1; HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
}
#endif
#if BOARD_ROLE == BOARD_LOWER
static void feedback_yaw_ecd(uint16_t encoder)
{
    rx_header.StdId = 0x205; rx_header.IDE = CAN_ID_STD;
    rx_header.RTR = CAN_RTR_DATA; rx_header.DLC = 8;
    memset(rx_data, 0, 8); put16(rx_data, encoder);
    rx_pending = 1; HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
}
#endif
void osDelayUntil(uint32_t *wake, uint32_t period)
{
    *wake += period; tick = *wake;
    if (test_local_loop)
    {
        ++local_steps;
        CHECK(period == 1);
        CHECK(chassis_tx_count == local_tx_start + local_steps);
#if BOARD_ROLE == BOARD_LOWER
        CHECK(lower_diag.chassis_loop_count == local_steps);
        CHECK(lower_diag.ch1 == 1354 && lower_diag.mode == 0);
        CHECK(lower_diag.chassis_command[0] == get16(sent_chassis));
        CHECK(lower_diag.diagnostic_version == 3 && lower_diag.control_max_gap_ms <= 1);
        if (local_steps >= 102 && local_steps <= 110)
        {
            CHECK(lower_diag.input_reason == 3 && lower_diag.last_input_loss_reason == 3);
            CHECK(lower_diag.input_loss_count == local_input_loss_start + 1);
            CHECK(lower_diag.last_input_loss_age_ms == 101);
        }
        if (local_steps == 111)
        {
            CHECK(lower_diag.input_reason == 0 && lower_diag.last_input_loss_reason == 3);
            CHECK(lower_diag.input_loss_count == local_input_loss_start + 1);
        }
        if (local_steps == 120) CHECK(lower_diag.wheel_output_sign_flip_count[2] > 10); /* ID 1 = LR */
        if (local_steps == 1)
        {
            uint8_t wheel;
            for (wheel = 0; wheel < 4; ++wheel)
                CHECK(chassis[wheel].K_P == 0.25f && chassis[wheel].K_I == 0.1f && chassis[wheel].K_D == 0.0f);
        }
#else
        CHECK(chassis[0].K_P == 0.45f && chassis[0].K_I == 0.1f && chassis[0].K_D == 0.0f);
#endif
#if BOARD_ROLE == BOARD_LOWER
        if (local_steps >= 102 && local_steps <= 110)
        {
            CHECK(chassis_motion.gimbal_target_vx == 0 && chassis_motion.gimbal_target_vy == 0);
            CHECK(chassis_motion.chassis_target_omega == 0 && chassis_omega_applied == 0);
        }
        else
#endif
        CHECK(control_abs(chassis_motion.gimbal_target_vx -
                               (310.0f / 763.0f * CHASSIS_RC_MAX_SPEED_MPS)) < 0.00001f);
        if (local_steps >= 102 && local_steps <= 110)
        {
            CHECK(get16(sent_chassis) == 0);
            CHECK(chassis[0].Integral_Error == 0.0f);
        }
        else if (local_steps & 1u) CHECK(get16(sent_chassis) > 0);
        else CHECK(get16(sent_chassis) < 0);
        /* New local feedback arrives every ms; NO new CAN1 input is injected.
         * This verifies the real PID reacts before any 10/20ms transport cycle. */
        feedback(&hcan2, 0x201, (local_steps & 1u) ? 2000 : 0);
#if BOARD_ROLE == BOARD_LOWER
        if (local_steps == 110) input_frame_xy(41, 0x0800, 0, 1024, 1354);
#endif
        if (local_steps >= 120)
        {
#if BOARD_ROLE == BOARD_LOWER
            uint8_t i;
            test_local_loop = 0; test_chassis_stop_loop = 1;
            input_frame_xy(42, 0x0800, 0, 1024, 1024);
            gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
            for (i = 0; i < 4; ++i) feedback(&hcan2, 0x201 + i, i == 0 ? 200 : 0);
            return;
#else
            test_done();
#endif
        }
    }
#if BOARD_ROLE == BOARD_LOWER
    if (test_chassis_stop_loop)
    {
        ++chassis_stop_steps;
        if (chassis_stop_steps == 1)
        {
            CHECK(get16(sent_chassis) < 0 && lower_diag.braking);
            feedback(&hcan2, 0x201, 0);
        }
        else if (chassis_stop_steps == 2)
        {
            CHECK(get16(sent_chassis) == 0 && !lower_diag.braking);
            CHECK(lower_diag.zero_request_count == 1);
            CHECK(chassis_motion.wheel_target_omega[2] == 0);
            CHECK(chassis_motion.motor_output_value[2] == 0 && chassis[2].Integral_Error == 0);
            feedback(&hcan2, 0x201, 200); /* Neutral feedback disturbance must not re-arm. */
        }
        else if (chassis_stop_steps == 3)
        {
            CHECK(get16(sent_chassis) == 0 && !lower_diag.braking);
            feedback(&hcan2, 0x201, 0);
            input_frame_xy(43, 0x0800, 0, 1024, 1354);
        }
        else if (chassis_stop_steps == 4)
        {
            CHECK(get16(sent_chassis) > 0);
            /* Only motor 1 loses feedback; other wheels remain controllable. */
            feedback_tick[0] = tick - BOARD_MOTOR_TIMEOUT_MS - 1;
        }
        else if (chassis_stop_steps == 5)
        {
            CHECK(lower_diag.stale_wheel_mask == 1 && get16(sent_chassis) == 0);
            CHECK(lower_diag.feedback_stale_count[0] == 1);
            CHECK(get16(sent_chassis + 2) < 0 && chassis[2].Integral_Error == 0);
            CHECK(get16(sent_chassis + 4) < 0 && get16(sent_chassis + 6) > 0);
            feedback(&hcan2, 0x201, 0);
        }
        else if (chassis_stop_steps == 6)
        {
            CHECK(lower_diag.stale_wheel_mask == 0 && get16(sent_chassis) > 0);
            CHECK(lower_diag.feedback_stale_count[0] == 1 && lower_diag.feedback_max_gap_ms[0] > 100);
            input_frame_xy(44, 0, 0, 1024, 1354);
            feedback(&hcan2, 0x201, 200);
        }
        else if (chassis_stop_steps == 7)
        {
            CHECK(get16(sent_chassis) == 0 && get16(sent_chassis + 2) == 0);
            CHECK(chassis[0].Integral_Error == 0); /* Link loss bypasses braking. */
            CHECK(lower_diag.input_reason == 2 && lower_diag.last_input_loss_reason == 2);
            CHECK(lower_diag.input_loss_count == local_input_loss_start + 2);
            input_frame_xy(45, 0x0800, 0, 1024, 1354);
            {
                uint8_t i;
                for (i = 0; i < 4; ++i) feedback(&hcan2, 0x201 + i, 0);
            }
        }
        else
        {
            uint8_t i;
            /* Hold the stick for 1s with fresh 10ms CAN1 input and 1ms CAN2
             * feedback. No autonomous release or intermittent zero is allowed.
             * The motor plant is NOT simulated; this tests gating/timing only. */
            CHECK(lower_diag.input_reason == 0 && lower_diag.motion_enabled);
            CHECK(lower_diag.input_loss_count == local_input_loss_start + 2);
            CHECK(!lower_diag.idle_latched && !lower_diag.braking);
            CHECK(lower_diag.stale_wheel_mask == 0);
            if (chassis_stop_steps <= 1007)
            {
                CHECK(get16(sent_chassis) > 0 && get16(sent_chassis + 2) < 0);
                CHECK(get16(sent_chassis + 4) < 0 && get16(sent_chassis + 6) > 0);
            }
            /* Same forward stick at left, rear, right and front headings.
             * Check actual CAN 0x200 bytes, not just the internal wheel targets. */
            if (chassis_stop_steps >= 1007 && chassis_stop_steps <= 1011)
            {
                static const uint16_t ecd[] = {0x0883, 4244, 6292, 148};
                static const int8_t signs[4][4] = {
                    { 1,  1, -1, -1}, {-1,  1,  1, -1},
                    {-1, -1,  1,  1}, { 1, -1, -1,  1}
                };
                uint32_t sample = chassis_stop_steps - 1007;
                if (sample > 0)
                {
                    CHECK(chassis_motion.chassis_target_omega == 0);
                    for (i = 0; i < 4; ++i)
                        CHECK(get16(sent_chassis + 2 * i) * signs[sample - 1][i] > 0);
                }
                if (sample < 4) feedback_yaw_ecd(ecd[sample]);
            }
            for (i = 0; i < 4; ++i) feedback(&hcan2, 0x201 + i, 0);
            if ((chassis_stop_steps - 7) % 10 == 0)
                input_frame_xy((uint8_t)(45 + (chassis_stop_steps - 7) / 10), 0x0800, 0, 1024, 1354);
            if (chassis_stop_steps >= 1011)
            {
                test_chassis_stop_loop = 0; test_chassis_spin_loop = 1;
                spin_sequence = 146; spin_flags = 0x080Cu; spin_ch1 = 1120;
                spin_encoder = CHASSIS_YAW_ZERO_ECD;
                previous_spin_omega = 0;
                follow_pid.Integral_Error = 5;
                input_frame_xy(spin_sequence, spin_flags, 0, 1024, spin_ch1);
                feedback_yaw_ecd(spin_encoder);
                return;
            }
        }
    }
    if (test_chassis_spin_loop)
    {
        uint8_t i;
        float forward = chassis_rc_axis(1120);
        ++spin_steps;
        CHECK(period == 1);
        if (spin_steps <= 2101)
        {
            CHECK(lower_diag.input_reason == 0 && lower_diag.stale_wheel_mask == 0);
            CHECK(lower_diag.input_loss_count == local_input_loss_start + 2);
            CHECK(control_abs(chassis_omega_applied - previous_spin_omega) <=
                  CHASSIS_ANGULAR_ACCEL_RPS2 * 0.001f + 0.00001f);
            previous_spin_omega = chassis_omega_applied;
            CHECK(lower_diag.omega_applied == chassis_omega_applied);
        }
        if (spin_steps <= 900)
        {
            CHECK(!lower_diag.idle_latched && !lower_diag.braking);
            CHECK(!chassis_follow_enabled && follow_pid.Integral_Error == 0); /* Spin wins. */
            CHECK(control_abs(chassis_motion.gimbal_target_vx - forward) < 0.00001f);
            if (spin_steps == 900)
            {
                CHECK(chassis_motion.chassis_target_omega == CHASSIS_SPIN_OMEGA_RPS);
                spin_encoder = CHASSIS_YAW_ZERO_ECD + 2048;
            }
        }
        if (spin_steps >= 901 && spin_steps <= 904)
        {
            float expected_x[4] = {0, -1, 0, 1};
            float expected_y[4] = {1, 0, -1, 0};
            uint16_t next_encoder[4] = {CHASSIS_YAW_ZERO_ECD + 4096,
                (CHASSIS_YAW_ZERO_ECD + 8192u - 2048u) % 8192u, CHASSIS_YAW_ZERO_ECD, CHASSIS_YAW_ZERO_ECD};
            uint8_t direction = (uint8_t)(spin_steps - 901);
            CHECK(control_abs(chassis_motion.chassis_target_vx - expected_x[direction] * forward) < 0.0001f);
            CHECK(control_abs(chassis_motion.chassis_target_vy - expected_y[direction] * forward) < 0.0001f);
            CHECK(chassis_motion.chassis_target_omega == CHASSIS_SPIN_OMEGA_RPS);
            CHECK(!lower_diag.idle_latched);
            spin_encoder = next_encoder[direction];
        }
        if (spin_steps == 905)
        {
            spin_ch1 = 1024; spin_flags = 0x0804u;
            input_frame_xy(++spin_sequence, spin_flags, 0, 1024, spin_ch1);
        }
        if (spin_steps == 1300)
        {
            CHECK(chassis_motion.chassis_target_vx == 0 && chassis_motion.chassis_target_vy == 0);
            CHECK(chassis_motion.chassis_target_omega == CHASSIS_SPIN_OMEGA_RPS);
            CHECK(!lower_diag.idle_latched); /* Centered sticks still spin. */
            /* Inspect the CAN frame after mapping and power limiting, with
             * stationary simulated wheels. SwC spin must not reproduce forward. */
            CHECK(get16(sent_chassis) > 0);
            for (i = 1; i < 4; ++i)
            {
                CHECK(chassis_motion.wheel_target_omega[i] == chassis_motion.wheel_target_omega[0]);
                CHECK(get16(sent_chassis + 2 * i) == get16(sent_chassis));
            }
            spin_flags = 0x0800u;
        }
        if (spin_steps == 2100)
        {
            CHECK(lower_diag.idle_latched && chassis_motion.chassis_target_omega == 0);
            for (i = 0; i < 4; ++i) CHECK(get16(sent_chassis + 2 * i) == 0);
            spin_flags = 0x0804u; spin_ch1 = 1120;
        }
        if (spin_steps == 2101)
        {
            CHECK(!lower_diag.idle_latched && chassis_motion.chassis_target_omega < 0);
            input_frame_xy(++spin_sequence, 0x0004u, 0, 1024, spin_ch1);
        }
        if (spin_steps == 2102)
        {
            CHECK(lower_diag.input_reason == 2 && lower_diag.idle_latched);
            CHECK(lower_diag.input_loss_count == local_input_loss_start + 3);
            CHECK(gimbal_vx_applied == 0 && gimbal_vy_applied == 0 && chassis_omega_applied == 0);
            for (i = 0; i < 4; ++i)
                CHECK(get16(sent_chassis + 2 * i) == 0 && chassis[i].Integral_Error == 0);
            /* Hand over to the power-limit phase: the referee stub is still
             * zeroed (offline), so the 60W default source must engage.
             * Feed CAN ID 1..4 with +v, -v, -v, +v
             * (matching the forward command signs). v=3000 puts |omega|
             * far above the wheel target -> PID commands reverse -> all
             * four wheels regenerate (the false-limit regression case).
             * v=720 keeps omega below target with equal signs -> driving.
             * v=0 is stall, covered only by the copper-loss term. */
            test_chassis_spin_loop = 0;
            test_power_loop = 1;
            power_steps = 0;
            power_seq = ++spin_sequence;
            power_flags = 0x0800u;
            power_ch1 = 1807; /* Full forward in the simulated power-limit phase. */
            power_next_speed = 3000;
            power_fallback_base = lower_diag.power_limit_fallback_count;
            power_active_base = lower_diag.power_limit_active_count;
            power_prev_scale = 0;
            input_frame_xy((uint8_t)spin_sequence, 0x0800u, 0, 1024, power_ch1);
        }
        for (i = 0; i < 4; ++i) feedback(&hcan2, 0x201 + i, 0);
        feedback_yaw_ecd(spin_encoder);
        if (spin_steps % 10 == 0)
            input_frame_xy(++spin_sequence, spin_flags, 0, 1024, spin_ch1);
    }
    if (test_follow_loop)
    {
        uint8_t i;
        uint16_t flags = 0x0808u, forward = 1024;
        uint16_t ecd = CHASSIS_YAW_ZERO_ECD + 2048;
        ++follow_steps;
        CHECK(period == 1);
        /* Check the previous 1 ms cycle, then send the next pair of
         * command frames and CAN2 feedback to the live chassis task. */
        switch (follow_steps)
        {
        case 1:
            CHECK(!chassis_follow_enabled && chassis_omega_applied == 0);
            /* One enabled, free 0x320 after disable before selecting follow. */
            input_frame_xy((uint8_t)++power_seq, 0x0800u, 0, 1024, 1024);
            ecd = 0x0883; /* Measured left turn. No stick input. */
            break;
        case 2:
            CHECK(chassis_follow_enabled && !lower_diag.idle_latched);
            CHECK(chassis_motion.chassis_target_omega > 0 && chassis_motion.theta > 89);
            CHECK(chassis_motion.chassis_target_vx == 0 && chassis_motion.chassis_target_vy == 0);
            for (i = 0; i < 4; ++i) CHECK(get16(sent_chassis + 2 * i) < 0);
            ecd = CHASSIS_YAW_ZERO_ECD;
            break;
        case 3:
            CHECK(chassis_follow_enabled && lower_diag.idle_latched);
            CHECK(chassis_omega_applied == 0 && follow_pid.Integral_Error == 0);
            ecd = 6292; /* Right turn across encoder zero. */
            break;
        case 4:
            CHECK(chassis_follow_enabled && chassis_motion.chassis_target_omega < 0);
            for (i = 0; i < 4; ++i) CHECK(get16(sent_chassis + 2 * i) > 0);
            break; /* Expire yaw motor data below. */
        case 5:
            CHECK(!chassis_follow_enabled && chassis_omega_applied == 0);
            CHECK(follow_pid.Integral_Error == 0 && lower_diag.idle_latched);
            for (i = 0; i < 4; ++i) CHECK(get16(sent_chassis + 2 * i) == 0);
            break; /* 0x321 disabled below. */
        case 6:
            CHECK(!chassis_follow_enabled && chassis_motion.chassis_target_omega == 0);
            forward = 1354;
            break;
        case 7:
            CHECK(chassis_follow_enabled && chassis_motion.chassis_target_omega > 0);
            CHECK(chassis_motion.chassis_target_vx == 0 && chassis_motion.chassis_target_vy > 0);
            flags = 0x0800u; /* Free, even with a 90 degree offset. */
            break;
        case 8:
            CHECK(!chassis_follow_enabled && chassis_omega_applied == 0);
            CHECK(follow_pid.Integral_Error == 0);
            flags = 0x0818u; /* Conflicting PC and follow bits. */
            break;
        case 9:
            CHECK(!chassis_follow_enabled && chassis_motion.chassis_target_omega == 0);
            break;
        case 10:
            CHECK(chassis_follow_enabled && chassis_omega_applied > 0);
            gimbal_vx_applied = 0.10f; /* Release the stick mid-turn. */
            break;
        case 11:
            CHECK(chassis_follow_enabled && chassis_omega_applied > 0);
            CHECK(control_abs(gimbal_vx_applied - (0.10f - CHASSIS_RC_STOP_DECEL_MPS2 * 0.001f)) < 0.00001f);
            flags = 0x0008u; /* Disable while still misaligned. */
            break;
        case 12:
            CHECK(!chassis_follow_enabled && chassis_omega_applied == 0);
            for (i = 0; i < 4; ++i) CHECK(get16(sent_chassis + 2 * i) == 0);
            test_done();
            break;
        }
        for (i = 0; i < 4; ++i) feedback(&hcan2, 0x201 + i, 0);
        feedback_yaw_ecd(ecd);
        if (follow_steps == 4) feedback_tick[4] = tick - BOARD_MOTOR_TIMEOUT_MS - 1u;
        yaw_frame((uint8_t)(last_yaw_sequence + 1u), follow_steps != 5, 0);
        input_frame_xy((uint8_t)++power_seq, flags, 0, 1024, forward);
        return;
    }
    if (test_power_loop)
    {
        uint8_t i;
        float p;
        ++power_steps;
        CHECK(period == 1);
        if (power_steps == 1)
        {
            /* Skip the 1.5 m/s^2 input slew: pre-apply the full stick. */
            gimbal_vx_applied = chassis_rc_axis(power_ch1);
            gimbal_vy_applied = 0;
            chassis_omega_applied = 0;
        }
#if CHASSIS_SPEED_UNLIMITED
        /* 解除限速配置：功率缩放被旁路，scale 恒为 1，输出不再被 60 W 默认值或
         * 裁判值缩小；功率估计仍按原模型更新。驱动同样的轮速阶段，只核对旁路。 */
        if (power_steps >= 2) CHECK(lower_diag.input_reason == 0);
        if (power_steps == 31) power_next_speed = 720;
        if (power_steps == 61) power_next_speed = 0;
        if (power_steps >= 33 && power_steps <= 58)
        {
            /* 720 rpm 顺向驱动：原 60 W 限制会缩到约 0.4，解除后保持满输出。 */
            CHECK(lower_diag.power_est_w > 150.0f && lower_diag.power_est_w < 200.0f);
            CHECK(lower_diag.power_limit_scale == 1.0f);
            CHECK(lower_diag.power_limit_active_count == power_active_base);
            CHECK(control_abs(get16(sent_chassis)) > 8000 &&
                  control_abs(get16(sent_chassis + 2)) > 8000);
        }
        if (power_steps >= 63 && power_steps <= 78)
        {
            /* 堵转：铜损项估计 80 W，但仍不缩放。 */
            CHECK(control_abs(lower_diag.power_est_w - 80.0f) < 5.0f);
            CHECK(lower_diag.power_limit_scale == 1.0f);
        }
        if (power_steps == 1124)
        {
            test_power_loop = 0;
            test_follow_loop = 1;
            input_frame_xy((uint8_t)++power_seq, 0, 0, 1024, 1024);
            return;
        }
#else
        if (power_steps >= 2) CHECK(lower_diag.input_reason == 0);
        if (power_steps >= 3 && power_steps <= 29)
        {
            /* Phase A - plug/reversal: I and omega oppose on all four
             * wheels (pure regeneration). Ke*I*omega sums to ~-312W and
             * the copper term adds +80W, so the signed model floors the
             * estimate at 0 and must NOT clamp the outputs; scale only
             * recovers from the 0.75 stall steady state. */
            CHECK(lower_diag.power_est_w == 0.0f);
            CHECK(lower_diag.power_limit_scale > power_prev_scale);
            CHECK(lower_diag.power_limit_source == 1 && lower_diag.power_limit_w == 60);
            CHECK(lower_diag.power_limit_fallback_count == power_fallback_base);
        }
        if (power_steps == 30)
        {
            /* The old double-abs model would clamp scale to ~0.16 here.
             * Braking reverses the CAN ID 1..4 forward signs to -++-. */
            CHECK(lower_diag.power_limit_scale > 0.9f);
            CHECK(get16(sent_chassis) < -7000 && get16(sent_chassis + 2) > 7000);
            CHECK(get16(sent_chassis + 4) > 7000 && get16(sent_chassis + 6) < -7000);
        }
        if (power_steps == 31) power_next_speed = 720;
        if (power_steps >= 33 && power_steps <= 58)
        {
            /* Phase B - driving over the 60W default: omega=720rpm
             * (75.38 rad/s) aligned with saturated +/-10A commands.
             * Full-stick wheel target is ~215 rad/s, so the PID saturates
             * even with the lower speed-loop gain.
             * Raw estimate = 4*(Ke*10*75.38) + 0.2*4*10^2 = 154.8W.
             * Scaling the current also shrinks the quadratic copper
             * term, so the sent commands land BELOW the limit
             * (~41W), which is still a hard cap at 60W. */
            p = test_power_sent_w();
            CHECK(p <= CHASSIS_POWER_DEFAULT_W * 1.01f && p > 30.0f);
            CHECK(lower_diag.power_est_w > 150.0f && lower_diag.power_est_w < 200.0f);
            CHECK(lower_diag.power_limit_scale < 0.5f);
            CHECK(lower_diag.power_limit_source == 1 && lower_diag.power_limit_w == 60);
            CHECK(lower_diag.power_limit_fallback_count == power_fallback_base);
            CHECK(lower_diag.power_limit_active_count > power_active_base);
        }
        if (power_steps == 61) power_next_speed = 0;
        if (power_steps >= 63 && power_steps <= 78)
        {
            /* Phase C - stall: back-EMF term is zero, the copper term
             * alone bounds the estimate at R*sum(I^2) = 80W, which is
             * correctly limited (the old model estimated 0 here). */
            p = test_power_sent_w();
            CHECK(p <= CHASSIS_POWER_DEFAULT_W * 1.01f && p > 40.0f);
            CHECK(control_abs(lower_diag.power_est_w - 80.0f) < 5.0f);
            CHECK(lower_diag.power_limit_scale > 0.70f && lower_diag.power_limit_scale < 0.80f);
            CHECK(lower_diag.power_limit_source == 1 && lower_diag.power_limit_w == 60);
        }
        if (power_steps == 81)
        {
            /* Referee online: 120W limit must replace the default. */
            referee.Referee_Status = Referee_Status_ENABLE;
            referee.Robot_Status.Chassis_Power_Max = 120;
            referee.Last_Rx_Tick = tick;
            power_next_speed = 720;
        }
        if (power_steps >= 83 && power_steps <= 98)
        {
            p = test_power_sent_w();
            CHECK(p <= 120.0f * 1.01f && p > 80.0f);
            CHECK(lower_diag.power_est_w > 150.0f && lower_diag.power_est_w < 200.0f);
            CHECK(lower_diag.power_limit_scale > 0.6f && lower_diag.power_limit_scale < 0.8f);
            CHECK(lower_diag.power_limit_source == 0 && lower_diag.power_limit_w == 120);
            CHECK(lower_diag.power_limit_fallback_count == power_fallback_base);
        }
        if (power_steps == 101)
        {
            referee.Referee_Status = Referee_Status_DISABLE;
            referee.Robot_Status.Chassis_Power_Max = 0;
        }
        if (power_steps >= 103 && power_steps <= 104)
        {
            /* Back offline: default source returns and counts one edge. */
            p = test_power_sent_w();
            CHECK(p <= CHASSIS_POWER_DEFAULT_W * 1.01f);
            CHECK(lower_diag.power_limit_scale < 0.5f);
            CHECK(lower_diag.power_limit_source == 1 && lower_diag.power_limit_w == 60);
            CHECK(lower_diag.power_limit_fallback_count == power_fallback_base + 1);
        }
        if (power_steps == 105)
        {
            /* Garbage referee value: 65535 must clamp to the 300W macro. */
            referee.Referee_Status = Referee_Status_ENABLE;
            referee.Robot_Status.Chassis_Power_Max = 65535;
            referee.Last_Rx_Tick = tick;
            power_next_speed = 720;
        }
        if (power_steps >= 107 && power_steps <= 108)
        {
            p = test_power_sent_w();
            CHECK(p <= CHASSIS_POWER_REFEREE_MAX_W * 1.01f);
            CHECK(lower_diag.power_limit_source == 0 && lower_diag.power_limit_w == 300);
        }
        if (power_steps == 110)
            referee.Robot_Status.Chassis_Power_Max = 120;
        if (power_steps >= 110 && power_steps <= 120)
            referee.Last_Rx_Tick = tick; /* Packets keep arriving. */
        if (power_steps >= 112 && power_steps <= 120)
            CHECK(lower_diag.power_limit_source == 0 && lower_diag.power_limit_w == 120);
        if (power_steps >= 121 && power_steps <= 1121)
        {
            /* No packet refresh since step 120: still inside the 1s window.
             * The body runs one tick behind this hook, so the flip lands
             * at hook step 1122. */
            CHECK(referee.Referee_Status == Referee_Status_ENABLE);
            CHECK(lower_diag.power_limit_source == 0 && lower_diag.power_limit_w == 120);
        }
        if (power_steps >= 1122)
        {
            /* >1s without packets: offline detection fires and the 60W
             * default source returns (second fallback edge). */
            CHECK(referee.Referee_Status == Referee_Status_DISABLE);
            p = test_power_sent_w();
            CHECK(p <= CHASSIS_POWER_DEFAULT_W * 1.01f);
            CHECK(lower_diag.power_limit_source == 1 && lower_diag.power_limit_w == 60);
            CHECK(lower_diag.power_limit_fallback_count == power_fallback_base + 2);
        }
        if (power_steps == 1124)
        {
            test_power_loop = 0;
            test_follow_loop = 1;
            input_frame_xy((uint8_t)++power_seq, 0, 0, 1024, 1024);
            return;
        }
#endif
        power_prev_scale = lower_diag.power_limit_scale;
        /* Forward in CAN ID order: +--+. */
        feedback(&hcan2, 0x201, power_next_speed);
        feedback(&hcan2, 0x202, (int16_t)-power_next_speed);
        feedback(&hcan2, 0x203, (int16_t)-power_next_speed);
        feedback(&hcan2, 0x204, power_next_speed);
        feedback_yaw_ecd(CHASSIS_YAW_ZERO_ECD);
        if (power_steps % 10 == 0)
            input_frame_xy((uint8_t)(++power_seq), power_flags, 0, 1024, power_ch1);
    }
#endif
#if BOARD_ROLE == BOARD_UPPER
    if (test_jam_loop)
    {
        board_note_rc_switches(1u, 1u);
        test_jam_hook();
        return;
    }
    if (test_shooter_loop)
    {
        board_note_rc_switches(1u, 1u);
        ++shooter_steps;
        CHECK(last_bus == &hcan1 && last_id == 0x200);
        CHECK(get16(last_data + 6) == 0);
        CHECK(shooter[0].K_P == 0.15f && shooter[0].K_I == 0.3f && shooter[0].K_D == 0.002f);
        CHECK(shooter[1].Out_Max == 10 && shooter[2].K_P == 0.1f && shooter[2].K_I == 0.02f);
        if (shooter_steps == 1 || shooter_steps == 4)
        {
            CHECK(get16(last_data) == 0 && get16(last_data + 2) == 0 && get16(last_data + 4) == 0);
        }
        else
        {
            test_probe_step = shooter_steps;
            test_probe_fric0 = (uint32_t)(int16_t)get16(last_data);
            test_probe_fric1 = (uint32_t)(int16_t)get16(last_data + 2);
            test_probe_trigger = (uint32_t)(int16_t)get16(last_data + 4);
            CHECK(get16(last_data) < 0 && get16(last_data + 2) > 0 && get16(last_data + 4) > 0);
        }
        /* SwB manual request from step 2, calibration inhibits it on step 4. */
        if (shooter_steps == 1) key.sw_friction = 1;
        if (shooter_steps == 2)
        {
            CHECK(get16(last_data) == -8192 && get16(last_data + 2) == 8192);
            CAN_cmd_pitch(500);
            CHECK(last_id == 0x1FE && get16(last_data + 4) == 500);
        }
        if (shooter_steps == 3) calibrate.flag = 1;
        if (shooter_steps == 4) { CHECK(shooter_control.shoot_flag == 0); calibrate.flag = 0; }
        board_note_input();
        if (shooter_steps == 207)
        {
            test_shooter_loop = 0;
            tick = 3000; key.sw = 1; key.ch2 = key.ch3 = 1024;
            calibrate.flag = 0; mahony.YAW = 179; mahony.PITCH = 0;
            mahony.g_smc[0] = mahony.g_smc[1] = mahony.g_smc[2] = 0;
            board_note_input(); test_gimbal_loop = 1;
            GIMBAL_TASK(0);
        }
        return;
    }
    if (test_gimbal_loop)
    {
        ++gimbal_steps;
        CHECK(tick == gimbal_previous_tick + 1u); /* No post-delay catch-up burst. */
        gimbal_previous_tick = tick;
        if (gimbal_steps > 344)
        {
            /* SwA: ramp, steady clockwise scan, stick takeover, restart and stop.
             * Feed the commanded angle back as an ideal plant each millisecond. */
            static float cruise_start;
            uint32_t elapsed = gimbal_steps - 344;
            float rate = yaw_diag.target_rate_dps;
            if (elapsed <= 250)
                CHECK(control_abs(rate + 0.572958f * elapsed) < 0.05f);
            if (elapsed == 250) cruise_start = gimbal.target_yaw;
            if (elapsed == 450)
            {
                CHECK(control_abs(gimbal.target_yaw - cruise_start + 28.64789f) < 0.01f);
                CHECK(yaw_diag.fault == YAW_FAULT_NONE);
                key.ch3 = 1684;
            }
            if (elapsed == 451)
            {
                CHECK(control_abs(rate + 120.0f) < 0.05f);
                key.ch3 = 1024;
            }
            if (elapsed == 452)
            {
                CHECK(control_abs(rate + 0.572958f) < 0.05f);
                key.sw_patrol = 0;
            }
            if (elapsed == 453)
            {
                CHECK(control_abs(rate) < 0.01f);
                key.sw_patrol = 1;
            }
            if (elapsed == 454)
            {
                CHECK(control_abs(rate + 0.572958f) < 0.05f);
                calibrate.flag = 1;
            }
            if (elapsed == 455)
            {
                CHECK(yaw_command == 0 && gimbal.yaw_output == 0);
                calibrate.flag = 0;
            }
            if (elapsed == 456)
            {
                CHECK(control_abs(rate + 0.572958f) < 0.05f);
                test_done();
            }
            mahony.YAW = control_wrap_deg(gimbal.target_yaw);
            mahony.g_smc[2] = rate / CONTROL_RAD_TO_DEG;
            board_note_input();
            return;
        }
        /* 74~76 是 CMD01 门控步：CMD01 增量按 120°/s 逐毫秒写入目标角，
         * 目标差分在写入期间为 ±120°/s，不适用"目标差分为零"的稳态断言。 */
        if (gimbal_steps != 64 && !(gimbal_steps >= 74 && gimbal_steps <= 76))
            CHECK(control_abs(yaw.error.tar_differential) < 0.001f);
        if (gimbal_steps == 1)
        {
            CHECK(yaw.param.J == 0.8f && yaw.param.K == 120 && yaw.param.c == 8);
            CHECK(control_abs(gimbal.yaw_output) < 0.001f);
            mahony.YAW = -179.0f;
        }
        else if (gimbal_steps == 2)
        {
            CHECK(control_abs(gimbal.measured_yaw - 181.0f) < 0.001f);
            CHECK(control_abs(gimbal.yaw_error + 2.0f) < 0.001f);
            CHECK(gimbal.yaw_output < -120.0f); /* No old positive command during braking. */
            CHECK(control_abs(gimbal.yaw_output) <= YAW_OUTPUT_LIMIT);
            CHECK(yaw_diag.raw_output == yaw.u && yaw_diag.fault == YAW_FAULT_NONE);
            mahony.YAW = 179.0f;
        }
        else if (gimbal_steps == 3)
        {
            CHECK(control_abs(gimbal.yaw_output) < 0.001f);
            key.sw = 0; mahony.YAW = -179.0f;
        }
        else if (gimbal_steps == 4)
        {
            CHECK(control_abs(gimbal.yaw_output) < 0.001f); /* Bumpless mode change. */
            calibrate.flag = 1; mahony.YAW = 90.0f;
        }
        else if (gimbal_steps == 5)
        {
            CHECK(gimbal.yaw_output == 0 && yaw_command == 0);
            CHECK(last_id == 0x200 && get16(last_data) == 0 &&
                  get16(last_data + 2) == 0 && get16(last_data + 4) == 0);
            calibrate.flag = 0;
        }
        else if (gimbal_steps == 6)
        {
            CHECK(control_abs(gimbal.yaw_output) < 0.001f);
            mahony.YAW = 150.0f; key.ch2 = 1354;
        }
        else if (gimbal_steps >= 7 && gimbal_steps <= 56)
        {
            CHECK(yaw_diag.fault == YAW_FAULT_NONE);
            CHECK(gimbal.yaw_output == -YAW_OUTPUT_LIMIT);
        }
        else if (gimbal_steps == 57)
        {
            uint32_t input_count_before = input_tx_count;
#if YAW_MOTION_GUARD_ENABLE
            CHECK(yaw_diag.fault == YAW_FAULT_TRACKING);
            CHECK(gimbal.yaw_output == 0 && yaw_command == 0);
            CHECK(yaw_diag.fault_error_deg == -60 && yaw_diag.fault_rate_dps == 0);
#else
            CHECK(yaw_diag.fault == YAW_FAULT_NONE);
            CHECK(gimbal.yaw_output == -YAW_OUTPUT_LIMIT && yaw_command == -16384);
#endif
            CHECK(gimbal.pitch_output != 0 && get16(last_data + 4) != 0); /* Pitch remains independent. */
            board_link_poll();
            CHECK(board_motion_enabled() && board_armed == 1);
            CHECK(input_tx_count == input_count_before + 1);
            CHECK(get16(sent_input + 2) == (int16_t)key.ch1 && key.ch1 != 1024);
            CHECK(((uint16_t)get16(sent_input + 4) & 0x0800u) != 0);
            CHECK(get16(sent_yaw) == yaw_command && sent_yaw[2] == 1);
            mahony.YAW = 90;
        }
        else if (gimbal_steps == 58)
        {
#if YAW_MOTION_GUARD_ENABLE
            CHECK(yaw_diag.fault == YAW_FAULT_TRACKING && gimbal.yaw_output == 0);
            CHECK(yaw_diag.fault_error_deg == -60); /* Snapshot survives later normal data. */
#else
            CHECK(yaw_diag.fault == YAW_FAULT_NONE && gimbal.yaw_output == 0);
#endif
            key.sw = 1;
        }
        else if (gimbal_steps == 59)
        {
            CHECK(yaw_diag.fault == YAW_FAULT_NONE && gimbal.yaw_output == 0);
            mahony.YAW = 95;
        }
        else if (gimbal_steps == 60)
        {
            CHECK(yaw_diag.fault == YAW_FAULT_NONE);
            CHECK(gimbal.yaw_output < -3800 && gimbal.yaw_output > -3900);
            mahony.YAW = 85;
        }
        else if (gimbal_steps == 61)
        {
            CHECK(yaw_diag.fault == YAW_FAULT_NONE);
            CHECK(gimbal.yaw_output > 3800 && gimbal.yaw_output < 3900);
            CHECK(yaw_command == (int16_t)gimbal.yaw_output); /* Immediate reversal in the next iteration. */
            mahony.YAW = 90;
        }
        else if (gimbal_steps == 62)
        {
            CHECK(gimbal.yaw_output == 0 && yaw_command == 0);
            /* Synchronous observation corrected the old -1 gyro sign. */
            mahony.YAW = 90.1f; mahony.g_smc[2] = 1.0f;
        }
        else if (gimbal_steps == 63)
        {
            CHECK(yaw_diag.gyro_z_dps > 0 && yaw_diag.rate_dps > 0);
            CHECK(yaw.error.v_error > 0 && gimbal.yaw_output < 0);
            CHECK(control_abs(gimbal.yaw_output) <= YAW_OUTPUT_LIMIT);
            key.sw = 0; key.ch3 = 1807; mahony.YAW = 90; mahony.g_smc[2] = 0;
        }
        else if (gimbal_steps == 64)
        {
            CHECK(yaw_diag.fault == 0 && yaw.error.tar_differential < -119.9f && yaw.error.tar_differential > -120.1f);
            CHECK(gimbal.target_yaw < 89.881f && gimbal.target_yaw > 89.879f);
            mahony.YAW = 89.99f; key.ch3 = 1022;
        }
        else if (gimbal_steps == 65)
        {
            CHECK(gimbal.target_yaw == mahony.YAW); /* Release latches the current heading. */
            mahony.YAW = 90.99f;
        }
        else if (gimbal_steps == 66)
        {
            union { uint32_t bits; float value; } invalid;
            CHECK(control_abs(gimbal.target_yaw - 89.99f) < 0.001f);
            CHECK(gimbal.yaw_error < -0.99f && gimbal.yaw_output < 0 && yaw_diag.fault == 0);
            invalid.bits = 0x7FC00000u;
            mahony.YAW = invalid.value;
        }
        else if (gimbal_steps == 67)
        {
            CHECK(gimbal.yaw_output == 0 && yaw_command == 0);
            CHECK(control_finite(gimbal.pitch_output) && gimbal.pitch_output != 0);
            CHECK(last_id == 0x1FE && get16(last_data + 4) != 0);
            mahony.YAW = 90.99f;
        }
        else if (gimbal_steps == 68)
        {
            union { uint32_t bits; float value; } invalid;
            CHECK(control_finite(gimbal.yaw_output) && control_abs(gimbal.yaw_output) < 0.001f);
            CHECK(gimbal.pitch_output != 0);
            invalid.bits = 0x7FC00000u;
            mahony.g_smc[2] = invalid.value;
        }
        else if (gimbal_steps == 69)
        {
            CHECK(gimbal.yaw_output == 0 && yaw_command == 0);
            CHECK(control_finite(gimbal.pitch_output) && gimbal.pitch_output != 0);
            mahony.g_smc[2] = 0;
            mahony.YAW = 91.99f;
        }
        else if (gimbal_steps == 70)
        {
            union { uint32_t bits; float value; } invalid;
            CHECK(control_finite(gimbal.yaw_output));
            CHECK(control_finite(gimbal.pitch_output) && gimbal.pitch_output != 0);
            invalid.bits = 0x7FC00000u;
            mahony.PITCH = invalid.value;
            mahony.YAW += 1;
        }
        else if (gimbal_steps == 71)
        {
            union { uint32_t bits; float value; } invalid;
            CHECK(gimbal.pitch_output == 0 && get16(last_data + 4) == 0);
            CHECK(control_finite(gimbal.yaw_output) && gimbal.yaw_output < 0);
            invalid.bits = 0x7FC00000u;
            mahony.PITCH = 0; mahony.g_smc[1] = invalid.value;
        }
        else if (gimbal_steps == 72)
        {
            CHECK(gimbal.pitch_output == 0 && get16(last_data + 4) == 0);
            CHECK(control_finite(gimbal.yaw_output) && gimbal.yaw_output < 0);
            mahony.g_smc[1] = 0;
        }
        else if (gimbal_steps >= 73 && gimbal_steps <= 77)
        {
            /* ch2 仍在手动位，ch3 回中时只接受 yaw；ch3 偏离或急停则整帧丢弃。 */
            static const uint8_t aim_frame[] = {0xAA,0x55,1,0x11, 0,0,0x48,0x41, 0,0,0x70,0xC0, 1, 0,0,0,0, 0,0,0,0, 0xCC};
            static float base_yaw, base_pitch;
            CHECK(control_finite(gimbal.pitch_output) && gimbal.pitch_output != 0);
            if (gimbal_steps == 73)
            {
                /* CMD01 尚未消费：target 落后于 measured，yaw 输出为负 */
                CHECK(control_finite(gimbal.yaw_output) && gimbal.yaw_output < 0);
                key.ch3 = 1024; key.sw_estop = 0u; calibrate.flag = 0;
                CHECK(!pc_stop_active());
                base_yaw = gimbal.target_yaw; base_pitch = gimbal.target_pitch;
                usbreceive(aim_frame, sizeof(aim_frame));
            }
            else if (gimbal_steps == 74)
            {
                /* ch3 回中但 ch2 仍为 1354：yaw 增量开始按 120°/s 写入（首步 0.12°），
                 * pitch 服从手动绝对角。 */
                CHECK(!test_gimbal_pc_aim_suppressed());
                CHECK(control_abs(gimbal.target_yaw - base_yaw - PC_AIM_TARGET_STEP_DEG) < 0.001f);
                /* 目标角速度与遥控满杆同量级：不再是整帧 12.5° 的单周期阶跃。 */
                CHECK(control_abs(yaw.error.tar_differential - PC_AIM_TARGET_RATE_DPS) < 0.1f);
                CHECK(control_abs(gimbal.target_pitch - base_pitch) < 0.001f);
                key.ch3 = 1807;   /* 遥控 yaw 摇杆接管 */
                usbreceive(aim_frame, sizeof(aim_frame));
            }
            else if (gimbal_steps == 75)
            {
                float y = 1, p = 1;
                /* 遥控在控制：CMD01 被忽略且待执行量被清空（不补执行） */
                CHECK(test_gimbal_pc_aim_suppressed());
                CHECK(!pc_take_aim(&y, &p) && y == 0 && p == 0);
                key.ch3 = 1024;   /* 回中恢复 */
                usbreceive(aim_frame, sizeof(aim_frame));
            }
            else if (gimbal_steps == 76)
            {
                /* 恢复后 CMD01 重新生效：相对当前姿态 +12.5（rc 释放锁已把
                 * target 归位 measured，本周期只写入首步 0.12°）。 */
                CHECK(!test_gimbal_pc_aim_suppressed());
                CHECK(control_abs(gimbal.target_yaw - gimbal.measured_yaw - PC_AIM_TARGET_STEP_DEG) < 0.001f);
                CHECK(control_abs(gimbal.target_pitch - base_pitch) < 0.001f);
                key.sw_estop = 1u;   /* SwD 急停 */
                usbreceive(aim_frame, sizeof(aim_frame));
            }
            else
            {
                float y = 1, p = 1;
                /* SwD 急停：CMD01 恒被忽略（本步收到的指令也被清空） */
                CHECK(test_gimbal_pc_aim_suppressed());
                CHECK(!pc_take_aim(&y, &p) && y == 0 && p == 0);
                /* Simulate the board task refreshing SwD after release. */
                key.sw_estop = rc_estop = 0u;
                key.ch2 = key.ch3 = 1024;
            }
        }
        /* CMD01 at 20 Hz, real GIMBAL_TASK + SMC + CAN at 1 kHz.
         * Inject after the iteration: step 78 consumed at age 0 ms, before osDelayUntil. */
        if (gimbal_steps >= 77)
        {
            static uint8_t delta[] = {0xAA,0x55,1,0x11, 0,0,0,0, 0,0,0x80,0xBF, 0, 0,0,0,0, 0,0,0,0, 0};
            if (gimbal_steps == 77 || gimbal_steps == 127 || gimbal_steps == 329 ||
                gimbal_steps == 331 || gimbal_steps == 333)
            {
                delta[21] = frame_sum(delta, 21); /* yaw 0, pitch -1 degree, fire off */
                usbreceive(delta, sizeof(delta));
            }
            if (gimbal_steps >= 78 && gimbal_steps <= 328)
            {
                /* CMD01 增量按 120°/s 逐毫秒写入：-1° 第 9 个周期（步 86）到位，
                 * 第二帧 -1° 后 -2° 在步 136 到位。 */
                float expected;
                if (gimbal_steps <= 127)
                    expected = gimbal_steps < 86 ? -PC_AIM_TARGET_STEP_DEG * (float)(gimbal_steps - 77) : -1.0f;
                else
                    expected = gimbal_steps < 136 ? -1.0f - PC_AIM_TARGET_STEP_DEG * (float)(gimbal_steps - 127) : -2.0f;
                CHECK(control_abs(gimbal.target_pitch - expected) < 0.001f);
                /* 步 78 同时发生遥控 ch2 回中的 16°→0 目标切换（原路径保留），
                 * 从步 79 起只考察 CMD01 增量写入期间的目标角速度。 */
                if (gimbal_steps >= 79)
                    CHECK(control_abs(pitch.error.tar_differential) <= PC_AIM_TARGET_RATE_DPS + 0.1f);
                CHECK(pitch.flag == EISMC && pitch.error.tar_now == gimbal.target_pitch);
                CHECK(control_abs(gimbal.pitch_output) <= PITCH_CMD_LIMIT);
                CHECK(last_bus == &GIMBAL_PITCH_CAN && last_id == CAN_GIMBAL_ALL_ID);
                CHECK(get16(last_data + 4) == (int16_t)gimbal.pitch_output);
                if (gimbal_steps == 127 || gimbal_steps == 328)
                    CHECK(get16(last_data + 4) != 0);
            }
            if (gimbal_steps == 329) CHECK(gimbal.target_pitch == 0); /* age 201 ms */
            if (gimbal_steps == 330)
            {
                CHECK(control_abs(gimbal.target_pitch + PC_AIM_TARGET_STEP_DEG) < 0.001f);
                key.ch2 = 1354;
            }
            if (gimbal_steps == 331 || gimbal_steps == 332)
            {
                CHECK(control_abs(gimbal.target_pitch + 16.0f) < 0.001f);
                if (gimbal_steps == 332) key.ch2 = 1024;
            }
            if (gimbal_steps == 333) CHECK(gimbal.target_pitch == 0); /* no replay */
            if (gimbal_steps == 334)
            {
                CHECK(control_abs(gimbal.target_pitch + PC_AIM_TARGET_STEP_DEG) < 0.001f);
                calibrate.flag = 1;
            }
            if (gimbal_steps == 335)
            {
                CHECK(gimbal.pitch_output == 0);
                calibrate.flag = 0;
            }
            if (gimbal_steps == 336)
            {
                CHECK(gimbal.target_pitch == 0);
                delta[11] = 0x3F; /* +1 degree */
                delta[21] = frame_sum(delta, 21);
                usbreceive(delta, sizeof(delta));
            }
            if (gimbal_steps == 337)
            {
                CHECK(control_abs(gimbal.target_pitch - PC_AIM_TARGET_STEP_DEG) < 0.001f);
                delta[10] = delta[11] = 0; /* zero delta is not an absolute reset */
                delta[21] = frame_sum(delta, 21);
                usbreceive(delta, sizeof(delta));
            }
            if (gimbal_steps == 338)
            {
                union { uint32_t bits; float value; } invalid;
                CHECK(control_abs(gimbal.target_pitch - 2.0f * PC_AIM_TARGET_STEP_DEG) < 0.001f);
                invalid.bits = 0x7FC00000u;
                mahony.g_smc[1] = invalid.value;
            }
            if (gimbal_steps == 339)
            {
                CHECK(gimbal.pitch_output == 0 && get16(last_data + 4) == 0);
                mahony.g_smc[1] = 0;
            }
            if (gimbal_steps == 340)
            {
                CHECK(gimbal.target_pitch == 0); /* no stale target on recovery */
                key.ch2 = 1043; /* +19: RC must not add a bias to the PC reference. */
                delta[10] = 0x80; delta[11] = 0x3F;
                delta[21] = frame_sum(delta, 21);
                usbreceive(delta, sizeof(delta));
            }
            if (gimbal_steps == 341)
            {
                CHECK(control_abs(gimbal.target_pitch - PC_AIM_TARGET_STEP_DEG) < 0.001f);
                key.ch2 = 1044; /* +20: immediate takeover, discard same-tick increment. */
                usbreceive(delta, sizeof(delta));
            }
            if (gimbal_steps == 342)
            {
                CHECK(control_abs(gimbal.target_pitch + 32.0f * 20 / 660) < 0.001f);
                key.ch2 = 1005; /* -19: back in deadband, no replay. */
            }
            if (gimbal_steps == 343)
            {
                CHECK(gimbal.target_pitch == 0);
                key.ch2 = 1004;
            }
            if (gimbal_steps == 344)
            {
                CHECK(control_abs(gimbal.target_pitch - 32.0f * 20 / 660) < 0.001f);
                key.ch2 = key.ch3 = 1024;
                key.sw ^= 1u; /* Reset yaw target and guard as on a switch edge. */
                key.sw_patrol = 1;
            }
        }
        board_note_input();
    }
#endif
}
static void receiver_frame(uint16_t mode_raw, uint16_t swb, uint16_t swc, uint8_t length, uint8_t flags)
{
    uint8_t *frame = sbus_rx_buf[rc_rx_buf_index];
    uint16_t channels[10], channel, bit;
    for (channel = 0; channel < 10; ++channel) channels[channel] = 1024;
    channels[6] = mode_raw; channels[7] = swb; channels[8] = swc;
    memset(frame, 0, SBUS_RX_BUF_NUM); frame[0] = 0x0F;
    for (channel = 0; channel < 10; ++channel)
        for (bit = 0; bit < 11; ++bit)
            if (channels[channel] & (1u << bit))
            {
                uint16_t offset = channel * 11 + bit;
                frame[1 + offset / 8] |= (1u << (offset % 8));
            }
    frame[RC_SBUS_FLAGS_INDEX] = flags;
    test_uart_idle = 1; test_dma_remaining = SBUS_RX_BUF_NUM - length;
    RC_USART3_IRQHandler();
}
#if BOARD_ROLE == BOARD_LOWER
static void input_frame(uint8_t seq, uint16_t flags, uint8_t corrupt)
{
    input_frame_xy(seq, flags, corrupt, 1354, 1024);
}
static void input_frame_xy(uint8_t seq, uint16_t flags, uint8_t corrupt, uint16_t ch0, uint16_t ch1)
{
    uint8_t d[8] = {0};
    put16(d, (int16_t)ch0); put16(d + 2, (int16_t)ch1);
    put16(d + 4, (BOARD_PROTOCOL_VERSION << 12) | flags);
    d[6] = seq; d[7] = checksum(d) ^ corrupt;
    rx_header.StdId = BOARD_CHASSIS_INPUT_ID; rx_header.IDE = CAN_ID_STD;
    rx_header.RTR = CAN_RTR_DATA; rx_header.DLC = 8;
    memcpy(rx_data, d, 8); rx_pending = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
}
static void yaw_frame(uint8_t seq, uint8_t enable, uint8_t corrupt)
{
    uint8_t d[8] = {0};
    put16(d, -500); d[2] = enable; d[3] = seq;
    d[4] = BOARD_PROTOCOL_VERSION; d[5] = 0x55; d[6] = 0xAA;
    d[7] = checksum(d) ^ corrupt;
    board_link_receive(BOARD_YAW_COMMAND_ID, d);
}
/* Independent re-estimate of chassis power from the actually sent CAN
 * commands and the injected feedback, mirroring the signed model. */
static float test_power_sent_w(void)
{
    uint8_t i;
    float p = 0;
    for (i = 0; i < 4; ++i)
    {
        /* 线上指令未经 chassis_wheel_sign 处理，反馈 wheel_now_omega 已乘过符号；
         * 两者不在同一符号系，必须在这里补上同一个符号才能相乘。 */
        float amp = (float)(int16_t)get16(sent_chassis + 2 * chassis_wheel_map[i]) * chassis_wheel_sign[i] / 819.2f;
        p += CHASSIS_POWER_BACK_EMF_K * amp * chassis_motion.wheel_now_omega[i] +
             CHASSIS_MOTOR_RESISTANCE_OHM * amp * amp;
    }
    return p;
}
#endif
#include "usb_cdc_arm.c"
#include "serial_protocol_arm.c"
#if BOARD_ROLE == BOARD_UPPER
static void test_heat_dynamic(void)
{
    HeatPredict_t hp;
    memset(&referee, 0, sizeof referee);

    /* 裁判在线：Qmax/Qcd 必须跟随 Robot_Status 刷新（等级 / 热量冷却 Buff 生效） */
    referee.Referee_Status = Referee_Status_ENABLE;
    referee.Robot_Status.Booster_Heat_Max = 400;
    referee.Robot_Status.Booster_Heat_CD = 60;
    HeatPredict_Init(&hp, ROBOT_INFANTRY, INFANTRY_HEAT_MODE_BURST, 0.001f, 7000);
    HeatPredict_Update(&hp, &referee, 0.0f, 0.0f, 800.0f);
    CHECK(hp.Qmax == 400.0f && hp.Qcd == 60.0f);

    /* 裁判离线：保持 Init 默认值，不允许被 0 覆盖 */
    referee.Referee_Status = Referee_Status_DISABLE;
    referee.Robot_Status.Booster_Heat_Max = 0;
    referee.Robot_Status.Booster_Heat_CD = 0;
    HeatPredict_Init(&hp, ROBOT_INFANTRY, INFANTRY_HEAT_MODE_BURST, 0.001f, 7000);
    HeatPredict_Update(&hp, &referee, 0.0f, 0.0f, 800.0f);
    CHECK(hp.Qmax == 230.0f && hp.Qcd == 14.0f);
}

/* 热量→射速三段线性映射：Q 扫描单调性 / 无阶跃 / Q>=Qmax 归零 / 冷却恢复 */
static void test_heat_ramp(void)
{
    HeatPredict_t hp;
    const float desire = 30.0f, max_rate = 30.0f;
    const float step = 0.5f;
    /* 步兵爆发模式: d=10, Qcd=14, Qmax=230, W = d + Qcd*T_ramp = 24,
     * 降速区斜率 = (30 - 14/10) / 14 ≈ 2.04 点热量每 1 发/秒，
     * 相邻调用最大合法差值 = 斜率*step + 底部回滞跳变 r_balance(1.4) < 2.5 */
    float prev, r, r_balance;
    int i;

    HeatPredict_Init(&hp, ROBOT_INFANTRY, INFANTRY_HEAT_MODE_BURST, 0.001f, 7000);

    /* 1. Q 从 0 扫到 Qmax：输出单调不增、有界、不越限 */
    hp.Qnow = 0.0f;
    prev = HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate);
    CHECK(prev == desire); /* 热量为空 → 满速 */
    for (i = 1; i <= 460; ++i)
    {
        hp.Qnow = step * (float)i; /* 0.5 → 230 = Qmax */
        r = HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate);
        CHECK(r <= prev + 1e-4f);            /* 单调不增 */
        CHECK(r >= 0.0f && r <= max_rate);   /* 输出范围 */
        float drop = prev - r;
        if (drop < 0.0f) drop = 0.0f;
        float rise = r - prev;
        if (rise < 0.0f) rise = 0.0f;
        CHECK(rise <= 2.5f && drop <= 2.5f); /* 无阶跃（相邻差值双向有界） */
        prev = r;
    }
    CHECK(prev == 0.0f); /* 扫到 Qmax 必须停射 */

    /* 2. Q >= Qmax 时为 0（含超限） */
    hp.Qnow = 230.0f;
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == 0.0f);
    hp.Qnow = 500.0f;
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == 0.0f);

    /* 3. 段边界连续：room = W 处满速，room = d 处降至冷却平衡射速（回滞下限） */
    r_balance = 14.0f / 10.0f;
    hp.Qnow = 230.0f - 24.0f; /* room = W → t = 1 → 满速 */
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == desire);
    hp.Qnow = 230.0f - 10.0f; /* room = d → t = 0 → 冷却平衡射速，热量不再增长 */
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == r_balance);

    /* 4. 冷却后恢复：从 Q=229 停射开始，按 Qcd 自然衰减至余量 >= W 后满速 */
    hp.Qnow = 229.0f;
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == 0.0f);
    for (i = 0; i < 2000; ++i) /* 2000ms 衰减 28 点，229 → 201 < Qmax - W */
        HeatPredict_Update(&hp, &referee, 0.0f, 0.0f, 800.0f);
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == desire);

    /* 5. 英雄 42mm：d=100, Qcd=24, Qmax=200，W = 124 */
    HeatPredict_Init(&hp, ROBOT_HERO, INFANTRY_HEAT_MODE_BURST, 0.001f, 7000);
    hp.Qnow = 100.0f; /* room = 100 = d → 冷却平衡射速 24/100 */
    r = HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate);
    CHECK(r == 24.0f / 100.0f);
    hp.Qnow = 199.0f; /* room < d → 停射 */
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == 0.0f);
    hp.Qnow = 60.0f;  /* room = 140 >= W → 满速 */
    CHECK(HeatPredict_ComputeSafeFireRate(&hp, desire, max_rate) == desire);
}

/* 拨弹堵转反转退弹：真实 SHOOTER_TASK 循环驱动（osDelayUntil 钩子逐步推进）。
 * 场景：正常射弹（热量机进 PRECHECK，无热量增长）→ 堵转 150ms（电流超限、
 * 转速 0）→ 进入反转（输出 -2000、热量检测被屏蔽不虚增）→ 反转 300ms 后回
 * NORMAL 重新正转 → 反转中关 SwB 立即退出并清零输出。 */
static void test_jam_hook(void)
{
    ++jam_steps;
    CHECK(last_id == 0x200);
    if (jam_steps == 1)
    {
        CHECK(shooter_control.shoot_flag == 1);
        CHECK(shooter_control.jam_state == SHOOTER_TRIGGER_NORMAL);
        feedback_trigger(4800, 0); /* 正常射弹：转速 800rpm(/6) 跟上目标 */
    }
    else if (jam_steps <= 159)
    {
        CHECK(shooter_control.jam_state == SHOOTER_TRIGGER_NORMAL);
        CHECK(get16(last_data) == -8192 && get16(last_data + 2) == 8192);
        if (jam_steps >= 11) CHECK(get16(last_data + 4) > 0); /* 堵转中拨弹仍正转饱和 */
        if (jam_steps == 2) CHECK(hp.state == HEAT_PRECHECK);
        if (jam_steps == 10)
        {
            CHECK(hp.Qnow == 0.0f); /* 正常射弹阶段无热量虚增 */
            feedback_trigger(0, (int16_t)(SHOOTER_JAM_CURRENT_TH + 500)); /* 堵转：转速 0、电流超限 */
        }
        if (jam_steps == 11) CHECK(hp.state == HEAT_SUSPECT); /* 电流超限进嫌疑 */
        if (jam_steps == 159) CHECK(shooter_control.jam_timer == SHOOTER_JAM_DETECT_MS - 1);
    }
    else if (jam_steps == 160)
    {
        /* 堵转持续满 150ms → 进入反转：拨弹通道输出小幅负电流，摩擦轮仍闭环 */
        CHECK(shooter_control.jam_state == SHOOTER_TRIGGER_REVERSE);
        CHECK(get16(last_data) == -8192 && get16(last_data + 2) == 8192);
        CHECK(get16(last_data + 4) == SHOOTER_REVERSE_CURRENT);
        CHECK(hp.Qnow == 0.0f && hp.state == HEAT_SUSPECT); /* 屏蔽：状态冻结、无虚增 */
        feedback_trigger(0, (int16_t)SHOOTER_REVERSE_CURRENT); /* 反转期注入负电流反馈 */
    }
    else if (jam_steps <= 459)
    {
        /* 反转 300ms 期间：热量检测整次跳过，状态机与热量完全冻结 */
        CHECK(shooter_control.jam_state == SHOOTER_TRIGGER_REVERSE);
        CHECK(get16(last_data + 4) == SHOOTER_REVERSE_CURRENT);
        CHECK(hp.Qnow == 0.0f && hp.state == HEAT_SUSPECT);
        if (jam_steps == 459)
        {
            CHECK(shooter_control.reverse_timer == SHOOTER_JAM_REVERSE_MS - 1);
            feedback_trigger(0, (int16_t)(SHOOTER_JAM_CURRENT_TH + 500)); /* 解冻第一拍：正转浪涌仍超阈值 */
        }
    }
    else if (jam_steps == 460)
    {
        /* 反转 300ms 满 → 回 NORMAL：热控状态机复位、从 STOP 干净起步 */
        CHECK(shooter_control.jam_state == SHOOTER_TRIGGER_NORMAL);
        CHECK(shooter_control.jam_timer == 0 && shooter_control.reverse_timer == 0);
        CHECK(get16(last_data + 4) > 0);
        CHECK(hp.Qnow == 0.0f && hp.state == HEAT_STOP && hp.suspect_time == 0.0f);
        feedback_trigger(0, (int16_t)(SHOOTER_JAM_CURRENT_TH + 500)); /* 浪涌再保持 1ms */
    }
    else if (jam_steps == 461)
    {
        /* 转速仍 0：电流超限也不进检测（PRECHECK 需先见转速） */
        CHECK(hp.state == HEAT_STOP && hp.suspect_time == 0.0f && hp.Qnow == 0.0f);
        feedback_trigger(0, 0); /* 退弹成功：电流回落（旧缺陷在此 15ms 后误 CONFIRM） */
    }
    else if (jam_steps == 462)
    {
        CHECK(hp.state == HEAT_STOP && hp.Qnow == 0.0f);
        feedback_trigger(4800, 0); /* 转速回升 + 电流回落：STOP→PRECHECK 干净起步 */
    }
    else if (jam_steps <= 480)
    {
        /* 解冻后 20ms：无 CONFIRM 虚增、热量为 0（旧实现此时已误 CONFIRM +10） */
        CHECK(hp.state == HEAT_PRECHECK && hp.Qnow == 0.0f);
    }
    else if (jam_steps == 481)
    {
        CHECK(hp.state == HEAT_PRECHECK && hp.Qnow == 0.0f);
        /* 关断打断路径：反转中关 SwB，退出反转时热控状态机同样复位 */
        shooter_control.jam_state = SHOOTER_TRIGGER_REVERSE;
        shooter_control.reverse_timer = 0;
        feedback_trigger(0, 0); /* 关断后反转电流消失 = 电流回落（旧缺陷触发条件） */
        key.sw_friction = 0;
    }
    else if (jam_steps <= 497)
    {
        /* 关断后 16ms：旧实现冻结 SUSPECT + 电流回落 → 误 CONFIRM；修复后 STOP 不动 */
        CHECK(shooter_control.shoot_flag == 0);
        CHECK(shooter_control.jam_state == SHOOTER_TRIGGER_NORMAL);
        CHECK(get16(last_data) == 0 && get16(last_data + 2) == 0 && get16(last_data + 4) == 0);
        CHECK(hp.state != HEAT_CONFIRM && hp.Qnow == 0.0f);
    }
    else
    {
        CHECK(shooter_control.shoot_flag == 0);
        CHECK(shooter_control.jam_state == SHOOTER_TRIGGER_NORMAL);
        CHECK(get16(last_data) == 0 && get16(last_data + 2) == 0 && get16(last_data + 4) == 0);
        CHECK(hp.state == HEAT_STOP && hp.suspect_time == 0.0f && hp.Qnow == 0.0f);
        /* 结束：链回常规 shooter 场景测试（模式同 shooter 钩子 207 步后的接力） */
        test_jam_loop = 0;
        feedback(&hcan1, 0x201, 0); feedback(&hcan1, 0x202, 0); feedback(&hcan1, 0x203, 0);
        key.sw = 0; rc_ctrl.rc.ch[7] = 0; key.sw_friction = 0;
        board_note_input(); test_shooter_loop = 1;
        SHOOTER_TASK(0);
    }
    board_note_input();
}
#endif /* BOARD_ROLE == BOARD_UPPER */

void test_main(void)
{
    uint32_t count;
    test_usb_transport();
    test_serial_protocol();
    /* CMD01 yaw 增量按包周期均摊：1.5°/包（20 Hz, 30°/s）→ 每毫秒恒定 +0.03°，
     * 不再 120°/s 突发 12.5 ms 再停 37.5 ms（云台 yaw 转动的 20 Hz 抖动源）；
     * 大增量仍受 120°/s 单步上限约束。 */
    {
        float pending = 1.5f, total = 0.0f, hi = -1e9f, lo = 1e9f;
        uint16_t ms;
        for (ms = 0; ms < 50; ++ms)
        {
            float s = pc_yaw_aim_step(&pending, 50.0f, (float)ms, PC_AIM_TARGET_STEP_DEG);
            total += s;
            if (s > hi) hi = s;
            if (s < lo) lo = s;
        }
        CHECK(control_abs(total - 1.5f) < 0.001f && pending == 0.0f);
        CHECK(control_abs(hi - 0.03f) < 0.0005f && control_abs(lo - 0.03f) < 0.0005f);
        CHECK(control_abs(hi * 1000.0f - 30.0f) < 0.5f);
        pending = 12.5f;
        CHECK(control_abs(pc_yaw_aim_step(&pending, 50.0f, 0.0f, PC_AIM_TARGET_STEP_DEG)
                          - PC_AIM_TARGET_STEP_DEG) < 0.00001f);
        pending = -0.03f;
        CHECK(control_abs(pc_yaw_aim_step(&pending, 50.0f, 49.0f, PC_AIM_TARGET_STEP_DEG) + 0.03f) < 0.00001f);
        pending = 0.0f;
        CHECK(pc_yaw_aim_step(&pending, 50.0f, 10.0f, PC_AIM_TARGET_STEP_DEG) == 0.0f);
    }
    /* 协议 v3 CMD01 omega 前馈：30°/s、1.5° 增量 → 每毫秒 0.03° 连续写入；
     * 过大 omega 仍被 120°/s 单步限幅；omega=0 或与增量反向时回退旧均摊路径。 */
    {
        float pending = 1.5f, total = 0.0f, hi = -1e9f, lo = 1e9f;
        uint16_t ms;
        for (ms = 0; ms < 50; ++ms)
        {
            float s = pc_yaw_aim_step_omega(&pending, 50.0f, (float)ms,
                                            30.0f, PC_AIM_TARGET_STEP_DEG);
            total += s;
            if (s > hi) hi = s;
            if (s < lo) lo = s;
        }
        CHECK(control_abs(total - 1.5f) < 0.001f && control_abs(pending) < 0.001f);
        CHECK(control_abs(hi - 0.03f) < 0.0005f && control_abs(lo - 0.03f) < 0.0005f);
        pending = 12.5f;
        CHECK(control_abs(pc_yaw_aim_step_omega(&pending, 50.0f, 0.0f,
            500.0f, PC_AIM_TARGET_STEP_DEG) - PC_AIM_TARGET_STEP_DEG) < 0.00001f);
        pending = 1.5f;
        CHECK(control_abs(pc_yaw_aim_step_omega(&pending, 50.0f, 0.0f,
            -30.0f, PC_AIM_TARGET_STEP_DEG) - 0.03f) < 0.0005f);
        pending = 1.5f;
        CHECK(control_abs(pc_yaw_aim_step_omega(&pending, 50.0f, 0.0f,
            0.0f, PC_AIM_TARGET_STEP_DEG) - 0.03f) < 0.0005f);
        CHECK(control_abs(pc_pitch_slew_step(20.0f) - 0.02f) < 0.00001f);
        CHECK(control_abs(pc_pitch_slew_step(0.0f) - PC_AIM_TARGET_STEP_DEG) < 0.00001f);
        CHECK(control_abs(pc_pitch_slew_step(500.0f) - PC_AIM_TARGET_STEP_DEG) < 0.00001f);
    }
#if BOARD_ROLE == BOARD_UPPER
    test_heat_dynamic();
    test_heat_ramp();
#endif
    tick = 1000;
    CHECK(board_diag.role == BOARD_ROLE && board_diag.protocol_version == 5);
    /* CMD09 自主授权（无遥控也能执行 PC 速度）+ CMD10 板载 IMU 快照。 */
    {
        static const uint8_t autonomy_on[]  = {0xAA, 0x55, 9, 1, 1, 0x0B};
        static const uint8_t autonomy_off[] = {0xAA, 0x55, 9, 1, 0, 0x0A};
        static const uint8_t autonomy_bad[] = {0xAA, 0x55, 9, 1, 2, 0x0C};
        static const uint8_t imu_req[]      = {0xAA, 0x55, 10, 0, 0x0A};
        uint8_t *reply_data; uint16_t reply_size, guard = 0;
        union { float f; uint32_t u; } rd;

        CHECK(!pc_autonomy_active());
        usbreceive(autonomy_on, sizeof(autonomy_on));
        CHECK(pc_autonomy_active() && board_autonomy_enabled() == 1);
        usbreceive(autonomy_bad, sizeof(autonomy_bad));
        CHECK(pc_autonomy_active());            /* 非法值不改变现值 */
        usbreceive(autonomy_off, sizeof(autonomy_off));
        CHECK(!pc_autonomy_active() && board_autonomy_enabled() == 0);

#if BOARD_ROLE == BOARD_UPPER
        /* 授权的核心目的：遥控器零偏/不开机时也要能动，但急停仍然优先。 */
        CHECK(!board_motion_enabled());
        usbreceive(autonomy_on, sizeof(autonomy_on));
        CHECK(board_motion_enabled());
        usbreceive(autonomy_off, sizeof(autonomy_off));
        CHECK(!board_motion_enabled());
#endif

        usbreceive(imu_req, sizeof(imu_req));
        reply_size = 0;
        while (guard++ < 16 && pc_tx_peek(&reply_data, &reply_size))
        {
            if (reply_size >= 5 && reply_data[2] == 10)
            {
                CHECK(reply_size == 37);        /* CMD10 的 32B DATA + 5B 开销 */
                CHECK(reply_data[3] == 32);
                rd.u = (uint32_t)reply_data[4] | ((uint32_t)reply_data[5] << 8) |
                       ((uint32_t)reply_data[6] << 16) | ((uint32_t)reply_data[7] << 24);
                CHECK(rd.f == 0.01f);           /* 桩 gyro[0] */
                rd.u = (uint32_t)reply_data[8] | ((uint32_t)reply_data[9] << 8) |
                       ((uint32_t)reply_data[10] << 16) | ((uint32_t)reply_data[11] << 24);
                CHECK(rd.f == -0.02f);          /* 桩 gyro[1] */
                rd.u = (uint32_t)reply_data[24] | ((uint32_t)reply_data[25] << 8) |
                       ((uint32_t)reply_data[26] << 16) | ((uint32_t)reply_data[27] << 24);
                CHECK(rd.f == 1.0f);            /* 桩 accel[2]（g 单位） */
                rd.u = (uint32_t)reply_data[28] | ((uint32_t)reply_data[29] << 8) |
                       ((uint32_t)reply_data[30] << 16) | ((uint32_t)reply_data[31] << 24);
                CHECK(rd.f == 12.5f);           /* 桩 yaw(deg) */
                break;
            }
            pc_tx_pop();
        }
        CHECK(reply_size == 37);
    }
#if BOARD_ROLE != BOARD_SINGLE
    {
        uint32_t i, queued;
        board_send_motor(&hcan1, 0x555, 111, 0, 0, 0);
        queued = tx_count;
        test_can1.ESR = 0x00F80007u; test_can1.TSR = 0;
        board_send_motor(&hcan1, 0x555, 222, 0, 0, 0);
        CHECK(tx_count == queued); /* Reject a new request as soon as hardware reports Bus-Off. */
        service_can(&hcan1, &can_recovery[0], &board_diag.can1);
        CHECK(board_diag.can1.busoff_count == 1 && board_diag.can1.stage == 1);
        CHECK(board_diag.can1.last_error_esr == 0x00F80007u && abort_count[0] == 1);
        CHECK(test_can1.MCR & CAN_MCR_INRQ);
        for (i = 0; i < 10; ++i) service_can(&hcan1, &can_recovery[0], &board_diag.can1);
        CHECK(board_diag.can1.busoff_count == 1 && abort_count[0] == 1);
        board_send_motor(&hcan2, 0x555, 333, 0, 0, 0);
        CHECK(tx_count == queued + 1); /* The other CAN controller remains usable. */
        test_can1.MSR = CAN_MSR_INAK;
        service_can(&hcan1, &can_recovery[0], &board_diag.can1);
        CHECK(board_diag.can1.stage == 2 && !(test_can1.MCR & CAN_MCR_INRQ));
        service_can(&hcan1, &can_recovery[0], &board_diag.can1);
        CHECK(board_diag.can1.recovered_count == 0); /* Still Bus-Off / init ACK not cleared. */
        test_can1.ESR = 0; test_can1.MSR = 0;
        service_can(&hcan1, &can_recovery[0], &board_diag.can1);
        CHECK(board_diag.can1.stage == 2); /* Abort completion is asynchronous. */
        board_send_motor(&hcan1, 0x555, 444, 0, 0, 0);
        CHECK(tx_count == queued + 1);
        test_can1.TSR = CAN_TSR_TME; notify_status = 1;
        service_can(&hcan1, &can_recovery[0], &board_diag.can1);
        CHECK(board_diag.can1.notify_fail_count == 1 && board_diag.can1.stage == 2);
        notify_status = HAL_OK;
        service_can(&hcan1, &can_recovery[0], &board_diag.can1);
        CHECK(board_diag.can1.recovered_count == 1 && board_diag.can1.stage == 0);
        CHECK(tx_count == queued + 1); /* Recovery did not replay an old payload. */
        board_send_motor(&hcan1, 0x555, 555, 0, 0, 0);
        CHECK(tx_count == queued + 2 && get16(last_data) == 555);
        /* A boot-time HAL_CAN_Start timeout is retried without requiring MCU reset. */
        hcan2.State = HAL_CAN_STATE_ERROR; hcan2.ErrorCode = HAL_CAN_ERROR_TIMEOUT;
        test_can2.MSR = CAN_MSR_INAK; abort_status = 1;
        service_can(&hcan2, &can_recovery[1], &board_diag.can2);
        CHECK(board_diag.can2.start_retry_count == 1 && board_diag.can2.busoff_count == 0);
        CHECK(board_diag.can2.abort_fail_count == 1 && board_diag.can2.stage == 1);
        CHECK(test_can2.MCR & CAN_MCR_INRQ);
        abort_status = HAL_OK;
        service_can(&hcan2, &can_recovery[1], &board_diag.can2);
        CHECK(board_diag.can2.stage == 2 && hcan2.State == HAL_CAN_STATE_LISTENING);
        test_can2.MSR = 0;
        service_can(&hcan2, &can_recovery[1], &board_diag.can2);
        CHECK(board_diag.can2.stage == 0 && board_diag.can2.recovered_count == 1);
        CHECK(hcan2.ErrorCode == 0 && notify_count[1] == 1);
        tx_count = 0; board_tx_fail_count = 0;
#if BOARD_ROLE == BOARD_LOWER
        memset((void *)&lower_diag, 0, sizeof(lower_diag));
#endif
    }
#endif
#if BOARD_ROLE != BOARD_SINGLE
    feedback(&hcan1, 0x201, 0);
    CHECK(board_diag.can1_rx_count == 1 && board_diag.last_can1_id == 0x201);
    rx_header.DLC = 7; rx_pending = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
    CHECK(board_diag.can1_rx_count == 2 && board_diag.can1_invalid_frame_count == 1);
    rx_status = 1; rx_pending = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1); rx_status = HAL_OK;
    CHECK(board_diag.can1_rx_count == 2 && board_diag.can1_rx_error_count == 1);
#endif
#if BOARD_ROLE == BOARD_UPPER
    {
        uint32_t i;
        float locked, previous;
        SMC_Init(&yaw);
        SMC_SetParam_Exponent(&yaw, YAW_SMC_J, YAW_SMC_K, YAW_SMC_C, YAW_SMC_EPSILON,
                              2.0f, 16384.0f, 0.0f);
        reset_yaw_fault();
        gimbal.measured_yaw = gimbal.target_yaw = 0;
        key.ch2 = 1024; key.ch3 = 1807;
        /* 2026-12-05 测试桩修正（不是固件改动）：这一段直接写 key.ch3、循环只自增 tick，
         * 而 gimbal_task.c 的 rc_control 自 799092c 起用 board_rc_input_valid()
         * （input_seen && fresh(input_tick, BOARD_RC_TIMEOUT_MS=100ms)）给摇杆把关。
         * 桩里没有任何帧到达，tick 走满 100ms 之后就被判成「无有效遥控」→ 按中位处理
         * → target_yaw 不涨 → :1306 的「满杆 1s 转 120°」断言必红。
         * 修正方式：每拍补一次 board_note_input()（等价真实 SBUS 帧刷新 input_tick），
         * 只改桩的取数方式，不动任何断言期望值。 */
        for (i = 0; i < 1000; ++i)
        {
            board_note_input(); ++tick; previous = gimbal.target_yaw;
            test_gimbal_rc_control(&gimbal);
            CHECK(control_abs(gimbal.target_yaw - previous) <= 0.1201f);
            gimbal.measured_yaw = gimbal.target_yaw; /* Ideal tracking, not a plant simulation. */
        }
        CHECK(control_abs(gimbal.target_yaw + 120.0f) < 0.01f); /* Full stick: 120 deg over one second. */
        gimbal.measured_yaw += 0.2f; key.ch3 = 1022; board_note_input(); ++tick;
        test_gimbal_rc_control(&gimbal); locked = gimbal.target_yaw;
        CHECK(locked == gimbal.measured_yaw);
        gimbal.measured_yaw += 1.0f;
        for (i = 0; i < 50; ++i)
        {
            board_note_input(); ++tick; key.ch3 = (i & 1u) ? 1026 : 1022;
            test_gimbal_rc_control(&gimbal);
            CHECK(gimbal.target_yaw == locked); /* Do not follow a disturbance while centered. */
        }
        SMC_ErrorUpdate(&yaw, locked, gimbal.measured_yaw, 0);
        CHECK(SMC_Calculate(&yaw) < 0); /* Restoring command at the fixed hold reference. */
        reset_yaw_fault();
        gimbal.measured_yaw = gimbal.target_yaw = 0; key.ch3 = 2047;
        board_note_input(); ++tick; test_gimbal_rc_control(&gimbal); previous = gimbal.target_yaw;
        SMC_ErrorUpdate(&yaw, gimbal.target_yaw, gimbal.measured_yaw, 0);
        for (i = 0; i < 100; ++i)
        {
            test_gimbal_rc_control(&gimbal);
            SMC_ErrorUpdate(&yaw, gimbal.target_yaw, gimbal.measured_yaw, 0);
        }
        CHECK(gimbal.target_yaw == previous); /* Same tick cannot replay stick displacement. */
        tick += 1000; board_note_input(); test_gimbal_rc_control(&gimbal);   /* 暂停期间帧仍在到达 */
        SMC_ErrorUpdate(&yaw, gimbal.target_yaw, gimbal.measured_yaw, 0);
        CHECK(control_abs(gimbal.target_yaw - previous) <= 0.1201f); /* Debug pause is not a one-second turn. */
        for (i = 0; i < 1000; ++i)
        {
            board_note_input(); ++tick; test_gimbal_rc_control(&gimbal);
            SMC_ErrorUpdate(&yaw, gimbal.target_yaw, gimbal.measured_yaw, 0);
            CHECK(control_abs(yaw.error.tar_differential) < 120.1f);
        }
        CHECK(control_abs(gimbal.target_yaw) <= 30.001f && control_abs(gimbal.target_yaw) > 29.99f);
        gimbal.measured_yaw = 40; board_note_input(); ++tick; test_gimbal_rc_control(&gimbal);
        SMC_ErrorUpdate(&yaw, gimbal.target_yaw, gimbal.measured_yaw, 0);
        CHECK(control_abs(yaw.error.tar_differential) < 120.1f); /* Lead projection has no derivative spike. */
        reset_yaw_fault();
        gimbal.measured_yaw = gimbal.target_yaw = 0; key.ch3 = 0;
        tick = 0xFFFFFFF0u;
        for (i = 0; i < 40; ++i) { board_note_input(); ++tick; test_gimbal_rc_control(&gimbal); }
        CHECK(control_abs(gimbal.target_yaw - 4.8f) < 0.001f); /* Reverse stick and clock wrap. */
        reset_yaw_fault(); tick = 1000;
        /* 复位「遥控在线」状态：别让本段补的 board_note_input() 泄漏到后面依赖
         * 「遥控离线」的 0x320/0x321 门控用例（:1487 起那一组）。 */
        input_seen = 0;
    }
    /* 连续目标角不再按 measured 重折 ±180°：误差 190° 保持 190°（旧实现会跳到
     * 等效的 -170°，连续扫描/视觉增量会被迫反转），非有限数仍锁到当前姿态。 */
    {
        union { uint32_t bits; float value; } invalid;
        gimbal.measured_yaw = 10.0f;
        gimbal.target_yaw = 200.0f;
        yaw_constraint(&gimbal);
        CHECK(gimbal.target_yaw == 200.0f);
        gimbal.target_yaw = -175.0f;
        yaw_constraint(&gimbal);
        CHECK(gimbal.target_yaw == -175.0f);
        invalid.bits = 0x7FC00000u;
        gimbal.target_yaw = invalid.value;
        yaw_constraint(&gimbal);
        CHECK(gimbal.target_yaw == gimbal.measured_yaw);
        gimbal.measured_yaw = gimbal.target_yaw = 0.0f;
    }
    {
        control_yaw_rate_observer_t observer;
        control_yaw_tracker_t tracker = {0};
        Sliding provisional;
        uint32_t i;
        union { uint32_t bits; float value; } invalid;
        invalid.bits = 0x7FC00000u;
        control_yaw_rate_reset(&observer);
        for (i = 0; i <= 20; ++i)
            control_yaw_rate_observe(&observer,
                control_unwrap_yaw(&tracker, control_wrap_deg(179.0f + (float)i * 0.1f)),
                100.0f, 1000u + i);
        CHECK(observer.direction == YAW_RATE_DIRECTION_SAME);
        CHECK(control_abs(observer.angle_rate_dps - 100.0f) < 0.1f);
        CHECK(control_abs(observer.gyro_mean_dps - 100.0f) < 0.1f);
        for (i = 21; i <= 50; ++i)
            control_yaw_rate_observe(&observer, 181.0f, 0, 1000u + i);
        CHECK(observer.direction == YAW_RATE_DIRECTION_UNKNOWN);
        CHECK(observer.last_direction == YAW_RATE_DIRECTION_SAME);
        CHECK(control_abs(observer.last_angle_rate_dps - 100) < 0.1f);
        CHECK(control_abs(observer.last_gyro_mean_dps - 100) < 0.1f); /* Retained after stopping for Watch. */
        control_yaw_rate_reset(&observer);
        for (i = 0; i <= 20; ++i)
            control_yaw_rate_observe(&observer, (float)i * 0.1f, -100.0f, 1100u + i);
        CHECK(observer.direction == YAW_RATE_DIRECTION_OPPOSITE);
        CHECK(observer.angle_rate_dps > 0 && observer.gyro_mean_dps < 0);
        control_yaw_rate_reset(&observer);
        for (i = 0; i <= 20; ++i)
            control_yaw_rate_observe(&observer, -(float)i * 0.1f, -100.0f, 0xFFFFFFF0u + i);
        CHECK(observer.direction == YAW_RATE_DIRECTION_SAME);
        control_yaw_rate_observe(&observer, 100.0f, 100.0f, 1000);
        CHECK(observer.direction == YAW_RATE_DIRECTION_UNKNOWN); /* Debug/scheduling gap is not a rate. */
        control_yaw_rate_observe(&observer, invalid.value, 100, 1001);
        CHECK(!observer.initialized && observer.direction == YAW_RATE_DIRECTION_UNKNOWN);
        control_yaw_rate_reset(&observer);
        for (i = 0; i <= 20; ++i)
            control_yaw_rate_observe(&observer, 0, 0.037f, 1200u + i);
        CHECK(observer.direction == YAW_RATE_DIRECTION_UNKNOWN); /* Stationary noise does not choose a sign. */
        control_yaw_rate_reset(&observer);
        for (i = 0; i <= 20; ++i)
        {
            float rate = i < 10u ? 100.0f : (i == 10u ? 0.0f : -100.0f);
            float angle = (float)(i <= 10u ? i : 20u - i) * 0.1f;
            control_yaw_rate_observe(&observer, angle, rate, 1300u + i);
        }
        CHECK(observer.direction == YAW_RATE_DIRECTION_UNKNOWN); /* Net-zero reversal window. */
        SMC_Init(&provisional);
        SMC_SetParam_Exponent(&provisional, YAW_SMC_J, YAW_SMC_K, YAW_SMC_C, YAW_SMC_EPSILON,
                              2.0f, 16384.0f, 0.0f);
        SMC_ErrorUpdate(&provisional, 0, 5, 0);
        CHECK(SMC_Calculate(&provisional) < -3800 && provisional.u > -3900);
        SMC_Clear(&provisional);
        SMC_ErrorUpdate(&provisional, 0, 0, 20);
        CHECK(SMC_Calculate(&provisional) < -1800 && provisional.u > -2100);
    }
    {
        control_yaw_guard_t guard;
        union { uint32_t bits; float value; } invalid;
        invalid.bits = 0x7FC00000u;
        CHECK(control_slew(-4000, 4000, 120) > 0); /* Regression: previous torque would persist. */
        CHECK(control_yaw_command(-16384) == -YAW_OUTPUT_LIMIT);
        CHECK(control_yaw_command(16384) == YAW_OUTPUT_LIMIT);
        CHECK(control_yaw_command(12000) == 12000); /* Old 4000 commissioning cap is gone. */
        CHECK(control_yaw_command(50000) == 16384);
        CHECK(control_yaw_command(invalid.value) == 0);
        control_yaw_guard_reset(&guard);
#if YAW_MOTION_GUARD_ENABLE
        CHECK(control_yaw_guard_update(&guard, 0, 181, 0, 0xFFFFFFF0u) == 0);
        CHECK(control_yaw_guard_update(&guard, 0, 181, 0, 33) == 0);
        CHECK(control_yaw_guard_update(&guard, 0, 181, 0, 34) == YAW_FAULT_OVERSPEED);
        CHECK(control_yaw_guard_update(&guard, 0, 0, 0, 35) == YAW_FAULT_OVERSPEED);
        control_yaw_guard_reset(&guard);
        CHECK(control_yaw_guard_update(&guard, 46, 0, 4000, 100) == 0);
        control_yaw_guard_pause(&guard); /* Loss of input cannot accumulate fault duration. */
        CHECK(control_yaw_guard_update(&guard, 46, 0, 4000, 1000) == 0);
        CHECK(control_yaw_guard_update(&guard, 0, 0, 0, 1049) == 0);
        CHECK(control_yaw_guard_update(&guard, 46, 0, 4000, 1050) == 0);
        CHECK(control_yaw_guard_update(&guard, 46, 0, 4000, 1099) == 0);
        CHECK(control_yaw_guard_update(&guard, 46, 0, 4000, 1100) == YAW_FAULT_TRACKING);
#else
        {
            uint32_t i;
            /* Crossing both old thresholds for a full second must keep control active. */
            for (i = 0; i <= 1000; ++i)
                CHECK(control_yaw_guard_update(&guard, 90, 250, 12000, i) == YAW_FAULT_NONE);
            guard.fault = YAW_FAULT_OVERSPEED;
            CHECK(control_yaw_guard_update(&guard, 0, 0, 0, 1001) == YAW_FAULT_NONE);
            guard.fault = YAW_FAULT_TRACKING;
            CHECK(control_yaw_guard_update(&guard, 0, 0, 0, 1002) == YAW_FAULT_NONE);
        }
#endif
        control_yaw_guard_reset(&guard);
        CHECK(control_yaw_guard_update(&guard, 0, 0, invalid.value, 1101) == YAW_FAULT_INVALID);
        CHECK(control_yaw_guard_update(&guard, 0, 0, 0, 1102) == YAW_FAULT_INVALID);
    }
#endif
    {
        control_yaw_tracker_t tracker = {0};
        union { uint32_t bits; float value; } invalid;
        invalid.bits = 0x7FC00000u;
        CHECK(control_unwrap_yaw(&tracker, invalid.value) == 0 && !tracker.initialized);
        CHECK(control_unwrap_yaw(&tracker, 179) == 179);
        CHECK(control_unwrap_yaw(&tracker, -179) == 181);
        CHECK(control_unwrap_yaw(&tracker, invalid.value) == 181);
        CHECK(control_unwrap_yaw(&tracker, 179) == 179);
    }
    CHECK(control_wrap_deg(358) == -2 && control_wrap_deg(-358) == 2);
    /* Measured alignment and left turn, plus a right turn across ECD 0. */
    CHECK(control_encoder_yaw(0x0094, CHASSIS_YAW_ZERO_ECD, CHASSIS_YAW_ECD_SIGN) == 0);
    CHECK(control_abs(control_encoder_yaw(0x0883, CHASSIS_YAW_ZERO_ECD, CHASSIS_YAW_ECD_SIGN)
                      - 89.25293f) < 0.001f);
    CHECK(control_encoder_yaw(6292, CHASSIS_YAW_ZERO_ECD, CHASSIS_YAW_ECD_SIGN) == -90);
    CHECK(control_encoder_yaw(2, 8190, 1) < 1.0f && control_encoder_yaw(2, 8190, 1) > 0);
    CHECK(!board_motion_enabled());
    receiver_frame(364, 240, 1024, 25, 0); CHECK(rc_ctrl.rc.ch[6] == 0 && key.sw == 0);
    receiver_frame(1811, 240, 240, 25, 0); CHECK(rc_ctrl.rc.ch[6] == 1 && key.sw == 0 && rc_ctrl.rc.ch[8] == -1);
    receiver_frame(240, 240, 1811, 25, 0); CHECK(rc_ctrl.rc.ch[6] == -1 && key.sw == 1 && rc_ctrl.rc.ch[8] == 1);
#if BOARD_ROLE == BOARD_UPPER
    CHECK(board_motion_enabled());
    CAN_cmd_pitch(500);
    CHECK(last_bus == &hcan1 && last_id == 0x1FE);
    CHECK(get16(last_data) == 0 && get16(last_data + 2) == 0 &&
          get16(last_data + 4) == 500 && get16(last_data + 6) == 0);
    feedback(&hcan1, 0x207, -321);
    feedback(&hcan1, 0x206, 123);
    CHECK(get_pitch_gimbal_motor_measure_point()->speed_rpm == -321);
    CHECK(board_diag.motor_can1_rx_count[6] == 1 && board_diag.motor_can1_rx_count[5] == 0);
    CAN_cmd_shoot(-100, 200, 700); CHECK(last_id == 0x200 && get16(last_data + 4) == 700);
    count = tx_count; CAN_cmd_chassis(1, 2, 3, 4); CAN_cmd_yaw(-500); CHECK(tx_count == count);
    key.ch0 = 1354; key.ch1 = 800; key.sw = 1; key.pause = 1; key.btn_l = 1;
    calibrate.flag = 1;
    test_can1.ESR = 0x12340000u; hcan1.ErrorCode = 0x10u;
    board_link_poll(); CHECK(board_armed == 1);
    CHECK(board_diag.poll_count == 1 && board_diag.chassis_tx_queued_count == 1);
    CHECK(board_diag.can1_esr == 0x12340000u && board_diag.can1_hal_error == 0x10u);
    test_can1.ESR = 0; hcan1.ErrorCode = 0;
    CHECK(input_tx_count == 1 && yaw_tx_count == 1);
    CHECK(get16(sent_input) == 1354 && get16(sent_input + 2) == 800);
    /* Neither btn_l nor pause may select rotation during calibration. */
    CHECK(((uint16_t)get16(sent_input + 4) & 0x0FFFu) == 0x0C00u);
    CHECK(get16(sent_yaw) == -500 && sent_yaw[2] == 1);
    tick = 1001; board_link_poll(); CHECK(input_tx_count == 1 && yaw_tx_count == 1);
    tick = 1002; board_link_poll(); CHECK(input_tx_count == 1 && yaw_tx_count == 2);
    tick = 1010; board_link_poll(); CHECK(input_tx_count == 2);
    tick = 1022; board_link_poll(); CHECK(sent_yaw[2] == 0 && board_motion_enabled());
    /* SwD 急停必须同时切断云台：底盘的 0x320 使能位早已清零，
     * 但云台走独立的 0x321，之前漏了 rc_estop 这个与条件，
     * 结果急停时 yaw 仍以约 1100 的指令堵转（实测 0rpm、约 1.1A）发热。
     * 2026-11-28 补：急停现在把整条使能通路一起拉低 —— 遥控在线时
     * board_motion_enabled() 也必须为 0（board_rc_estop_active() 门控），
     * 否则授权（CMD09）态下 0x320 bit11 仍会是 1，车不停。 */
    rc_estop = 1u; key.sw_estop = 1u;   /* 桩修正：12-02 起 rc_estop 每 2ms 由 key.sw_estop 刷新，只写 rc_estop 是空操作 */
    CAN_cmd_yaw(-500);  /* 刷新 yaw 缓存，本次只看急停门控 */
    /* 1022 那拍刚发过 0x320，按 10ms 周期推到 1032 才到期；
     * 否则断言读到的是上一帧（那时还没按急停）的使能位。 */
    tick = 1022 + BOARD_CHASSIS_INPUT_PERIOD_MS;
    board_link_poll();
    CHECK(sent_yaw[2] == 0 && !board_motion_enabled());
    CHECK(((uint16_t)get16(sent_input + 4) & 0x0800u) == 0);
    rc_estop = 0u; key.sw_estop = 0u;
    CAN_cmd_yaw(-500);
    tick += BOARD_YAW_PERIOD_MS;
    board_link_poll(); CHECK(sent_yaw[2] == 1);
    feedback(&hcan1, BOARD_YAW_FEEDBACK_ID, 789);
    CHECK(get_yaw_gimbal_motor_measure_point()->speed_rpm == 789);
    feedback(&hcan1, 0x201, -123); CHECK(get_friction_motor_measure_point(0)->speed_rpm == -123);
    tick = 1101; CHECK(!board_motion_enabled());
    CAN_cmd_pitch(500); CHECK(get16(last_data + 4) == 0);
    CAN_cmd_shoot(100, 200, 700); CHECK(get16(last_data + 4) == 0);
    board_link_poll(); CHECK(!((uint16_t)get16(sent_input + 4) & 0x0800u));
    count = board_tx_fail_count; mailbox_free = 0;
    tick = 1112; board_link_poll(); CHECK(board_tx_fail_count > count);
    CHECK(board_diag.chassis_tx_queued_count == input_tx_count);
    mailbox_free = 3; tick = 1113; board_link_poll(); CHECK(input_tx_count > 2);
    {
        uint32_t saved_input_count = input_tx_count;
        /* Both are due, only one mailbox remains. Chassis must take it. */
        test_mailbox_consumes = 1; test_can1.TSR = CAN_TSR_TME0;
        tick = 1123; board_note_input(); board_link_poll();
        CHECK(input_tx_count == saved_input_count + 1);
        test_mailbox_consumes = 0; test_can1.TSR = CAN_TSR_TME;
    }
    {
        uint8_t d[8] = {BOARD_PROTOCOL_VERSION, 1, 0, 0x4C, 0x4F, 0x57, 0, 0};
        d[7] = checksum(d); board_link_receive(BOARD_STATUS_ID, d);
        CHECK(board_lower_online() && board_remote_motor_mask == 0);
    }
    /* Separate motor feedback freshness from CAN1 board-link traffic. */
    tick = 2000;
    feedback(&hcan1, 0x202, 0);
    count = board_diag.motor_can1_rx_count[1];
    CHECK(count != 0 && board_diag.motor_can1_last_tick_ms[1] == 2000);
    tick = 2010; board_link_poll();
    CHECK(board_diag.motor_can1_age_ms[1] == 10);
    CHECK(board_diag.motor_can1_age_ms[3] == UINT32_MAX);
    count = board_diag.shooter_tx_queued_count;
    CAN_cmd_shoot(0, 0, 0);
    CHECK(board_diag.shooter_tx_queued_count == count + 1);
    count = board_diag.shooter_tx_fail_count;
    mailbox_free = 0; CAN_cmd_shoot(0, 0, 0); mailbox_free = 3;
    CHECK(board_diag.shooter_tx_fail_count == count + 1);
    {
        uint8_t i;
        uint8_t payload[8] = {0};
        uint32_t expired, queued, aborts;
        /* Actual deadline code: every mailbox, timer wrap, asynchronous abort,
         * fresh-only resumption, cancellation failure and hardware completion. */
        test_mailbox_consumes = 1;
        for (i = 0; i < 3; ++i)
        {
            memset(can1_tx_lifetime, 0, sizeof(can1_tx_lifetime));
            test_can1.TSR = CAN_TSR_TME0 << i;
            tick = 0xFFFFFFF8u;
            CHECK(transmit(&hcan1, BOARD_CHASSIS_INPUT_ID, payload));
            CHECK(can1_tx_lifetime[i].active && can1_tx_lifetime[i].tick == tick);
            expired = board_diag.can1_tx_expired_count;
            aborts = abort_count[0];
            tick += BOARD_CAN1_TX_LIFETIME_MS - 1;
            CHECK(expire_can1_tx_locked() && abort_count[0] == aborts);
            ++tick;
            CHECK(!expire_can1_tx_locked() && last_abort_mask == (1u << i));
            CHECK(board_diag.can1_tx_expired_count == expired + 1);
            queued = tx_count;
            CHECK(!transmit(&hcan1, 0x1FE, payload) && tx_count == queued);
            CHECK(abort_count[0] == aborts + 1); /* No repeated abort while pending. */
            test_can1.TSR = CAN_TSR_TME;
            CHECK(expire_can1_tx_locked() && !can1_tx_lifetime[i].active);
            payload[0] = i + 1;
            CHECK(transmit(&hcan1, 0x1FE, payload) && last_data[0] == i + 1);
        }
        memset(can1_tx_lifetime, 0, sizeof(can1_tx_lifetime));
        test_can1.TSR = CAN_TSR_TME0;
        tick = 100;
        CHECK(transmit(&hcan1, BOARD_CHASSIS_INPUT_ID, payload));
        abort_status = 1; tick += BOARD_CAN1_TX_LIFETIME_MS;
        aborts = board_diag.can1_tx_abort_fail_count;
        CHECK(!expire_can1_tx_locked());
        CHECK(board_diag.can1_tx_abort_fail_count == aborts + 1 && !can1_tx_lifetime[0].aborting);
        abort_status = HAL_OK;
        CHECK(!expire_can1_tx_locked() && can1_tx_lifetime[0].aborting);
        test_can1.TSR = CAN_TSR_TME;
        CHECK(expire_can1_tx_locked());
        CHECK(transmit(&hcan1, BOARD_CHASSIS_INPUT_ID, payload));
        expired = board_diag.can1_tx_expired_count;
        test_can1.TSR = CAN_TSR_TME; tick += 100;
        CHECK(expire_can1_tx_locked() && board_diag.can1_tx_expired_count == expired);
        test_mailbox_consumes = 0; tick = 2010;
    }
    /* —— CMD09 授权只豁免「遥控器缺席」，不豁免「人按下 SwD 急停」 ——
     * 2026-11-28 实测缺陷：授权态下把 SwD 拨到急停位，车不停。
     * 四组组合逐字节钉死：board_motion_enabled() 必须与 0x320 帧 flags
     * bit11（enabled）同口径 —— bit11 才是下板真正看到的使能位。
     * 判「遥控在线」的唯一依据是 input_tick 新鲜度（BOARD_RC_TIMEOUT_MS），
     * 与 board_link_poll() 内部使用同一个口径。 */
    {
        static const uint8_t autonomy_on[]  = {0xAA, 0x55, 9, 1, 1, 0x0B};
        static const uint8_t autonomy_off[] = {0xAA, 0x55, 9, 1, 0, 0x0A};
        uint32_t sent_inputs;

        CHECK(!pc_stop_active());              /* CMD04 锁存未介入本组用例 */
        tick = 3000;
        board_note_input();                    /* 遥控在线：input_tick = 3000 */
        usbreceive(autonomy_on, sizeof(autonomy_on));
        CHECK(board_autonomy_enabled() == 1);

        /* 1) 授权=1 + 遥控在线 + key.sw_estop=1 → 必须禁能，0x320 bit11=0。
         *    授权豁免的是"遥控器缺席"，不是"人按了急停"。 */
        rc_estop = 1u; key.sw_estop = 1u;
        CHECK(!board_motion_enabled());
        sent_inputs = input_tx_count;
        board_link_poll();                     /* tick 3000，0x320 到期 */
        CHECK(input_tx_count == sent_inputs + 1u);
        CHECK(((uint16_t)get16(sent_input + 4) & 0x0800u) == 0);
        CHECK(!board_armed);                   /* 诊断量与帧使能位同源 */

        /* 2) 授权=1 + 遥控在线 + sw_estop=0 → 使能，0x320 bit11=1。 */
        rc_estop = 0u; key.sw_estop = 0u;
        board_note_input();                    /* 遥控持续在线 */
        CHECK(board_motion_enabled());
        sent_inputs = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        board_link_poll();
        CHECK(input_tx_count == sent_inputs + 1u);
        CHECK(((uint16_t)get16(sent_input + 4) & 0x0800u) != 0);

        /* 3) 授权=1 + 遥控离线（input_tick 过期 > BOARD_RC_TIMEOUT_MS）
         *    + sw_estop 残留 1 → 在线时急停仍要生效；一旦离线，残留值
         *    必须由 board_link_poll() 清掉，保住"不开遥控器也能跑"。 */
        rc_estop = 1u; key.sw_estop = 1u;
        CHECK(!board_motion_enabled());        /* 此刻仍在超时窗口内 */
        tick += BOARD_RC_TIMEOUT_MS + 1u;      /* 越过遥控超时窗口 */
        CHECK(board_motion_enabled());         /* 授权对"遥控缺席"生效 */
        sent_inputs = input_tx_count;
        board_link_poll();                     /* 0x320 到期，走离线清除分支 */
        CHECK(input_tx_count == sent_inputs + 1u);
        CHECK(key.sw_estop == 0u);             /* 残留急停被清 */
        CHECK(board_motion_enabled());
        CHECK(((uint16_t)get16(sent_input + 4) & 0x0800u) != 0);

        /* 4) 授权=0：原有行为不变，SwD 急停仍然禁用底盘（bit11=0）。 */
        usbreceive(autonomy_off, sizeof(autonomy_off));
        CHECK(board_autonomy_enabled() == 0);
        rc_estop = 1u; key.sw_estop = 1u;
        board_note_input();                    /* 遥控在线 */
        sent_inputs = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        board_link_poll();
        CHECK(input_tx_count == sent_inputs + 1u);
        CHECK(((uint16_t)get16(sent_input + 4) & 0x0800u) == 0);
        /* 解除急停后恢复使能：不要为了修急停把正常通路一起锁死。 */
        rc_estop = 0u; key.sw_estop = 0u;
        CHECK(board_motion_enabled());
    }
    /* —— 2026-12-18 CMD 0x0B：RC 避障守护（遥控平移闸）——
     * 现场需求：遥控开进新区域时，雷达/地图判定"行驶方向有障碍"→ 只拦遥控平移，
     * 允许云台/自转；守护超时或上位机不在自动退回纯遥控；PC 速度注入不受影响。 */
    {
        static const uint8_t guard_on[]  = {0xAA, 0x55, 11, 1, 1, 0x0D};
        static const uint8_t guard_off[] = {0xAA, 0x55, 11, 1, 0, 0x0C};
        static const uint8_t guard_bad[] = {0xAA, 0x55, 11, 1, 2, 0x0E};
        uint8_t *reply_data; uint16_t reply_size, guard = 0;
        uint32_t before;
        uint16_t saved_ch0 = key.ch0, saved_ch1 = key.ch1;

        tick = 20000;
        rc_estop = 0u; key.sw_estop = 0u;
        key.ch0 = 1024; key.ch1 = 1354;         /* 右摇杆推前：ch1=前进轴 */
        board_note_input();                      /* 遥控在线 */
        /* 1) 未下守护：摇杆原值直通 0x320 */
        before = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS; board_link_poll();
        CHECK(input_tx_count == before + 1u);
        CHECK(get16(sent_input) == 1024 && get16(sent_input + 2) == 1354);

        /* 2) 守护 block=1：应答回传摇杆通道 + 有效/生效标志，0x320 平移通道钳回中位 */
        usbreceive(guard_on, sizeof(guard_on));
        CHECK(board_rc_guard_active() == 1u);
        reply_size = 0;
        while (guard++ < 16 && pc_tx_peek(&reply_data, &reply_size))
        {
            if (reply_size >= 5 && reply_data[2] == 11) break;
            pc_tx_pop();
        }
        CHECK(reply_size == 10);                 /* 5B DATA + 5B 开销 */
        CHECK(reply_data[3] == 5);
        CHECK(reply_data[4] == (uint8_t)(1024 & 0xFF) && reply_data[5] == (uint8_t)(1024 >> 8));
        CHECK(reply_data[6] == (uint8_t)(1354 & 0xFF) && reply_data[7] == (uint8_t)(1354 >> 8));
        CHECK(reply_data[8] == 0x03);            /* bit0 遥控有效 + bit1 守护生效 */
        before = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS; board_link_poll();
        CHECK(input_tx_count == before + 1u);
        CHECK(get16(sent_input) == 1024 && get16(sent_input + 2) == 1024);
        CHECK(((uint16_t)get16(sent_input + 4) & 0x0800u) != 0);   /* 使能位不变 */

        /* 3) 非法值不改现值；守护保持 */
        usbreceive(guard_bad, sizeof(guard_bad));
        CHECK(board_rc_guard_active() == 1u);

        /* 4) 守护超时（250ms 没新帧）自动失效 → 摇杆恢复直通 */
        tick += PC_RC_GUARD_TIMEOUT_MS + 1u;
        board_note_input();
        CHECK(board_rc_guard_active() == 0u);
        before = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS; board_link_poll();
        CHECK(input_tx_count == before + 1u);
        CHECK(get16(sent_input + 2) == 1354);

        /* 5) 守护生效时 PC 速度注入不受影响（摇杆中位时自主导航照常注入） */
        key.ch0 = 1024; key.ch1 = 1024; board_note_input();
        CHECK(board_set_pc_velocity(0.20f, 0.0f, 0.0f, tick));
        usbreceive(guard_on, sizeof(guard_on));
        CHECK(board_rc_guard_active() == 1u);
        before = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS; board_link_poll();
        CHECK(input_tx_count == before + 1u);
        CHECK(((uint16_t)get16(sent_input + 4) & 0x0010u) != 0);   /* bit4 PC 速度注入 */
        CHECK(get16(sent_input + 2) > 1024 + 20);                  /* 前进速度已注入 */
        usbreceive(guard_off, sizeof(guard_off));
        CHECK(board_rc_guard_active() == 0u);
        key.ch0 = saved_ch0; key.ch1 = saved_ch1;
    }

    /* Decode both accepted lengths through the real UART handler. */
    {
        uint8_t format, fire, mode;
        const uint16_t raw[3] = {240, 1024, 1811};
        const uint16_t expected[3] = {0x0808u, 0x0800u, 0x0804u};
        tick += PC_COMMAND_TIMEOUT_MS + 1u;
        calibrate.flag = 0;
        for (format = 0; format < 2; ++format)
        for (fire = 0; fire < 2; ++fire)
        for (mode = 0; mode < 3; ++mode)
        {
            tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
            if (mode == 0)
            {
                receiver_frame(240, fire ? 1811 : 240, 1024, format ? RC_FRAME_LENGTH_DBUS : 25, 0);
                board_link_poll();
                CHECK(!(get16(sent_input + 4) & 0x0Cu));
                tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
            }
            receiver_frame(240, fire ? 1811 : 240, raw[mode], format ? RC_FRAME_LENGTH_DBUS : 25, 0);
            CHECK(key.sw_friction == fire && key.sw_spin == (mode == 2));
            CHECK(key.rc8 == (int16_t)(mode - 1) && key.pause == key.sw_spin);
            board_link_poll();
            CHECK(((uint16_t)get16(sent_input + 4) & 0x081Cu) == expected[mode]);
            test_shooter_gate_update(&shooter_control);
            CHECK(shooter_control.shoot_flag == fire);
        }
        /* Tolerate endpoint jitter, ignore VTM pause and btn_l. */
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(240, 1788, 266, 25, 0);
        board_link_poll();
        CHECK((get16(sent_input + 4) & 0x080Cu) == 0x0800u); /* Down -> up alone. */
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(240, 1788, 1024, 25, 0);
        board_link_poll();
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(240, 1788, 266, 25, 0);
        key.pause = key.btn_l = 1;
        board_link_poll();
        CHECK(key.sw_friction && (get16(sent_input + 4) & 0x080Cu) == 0x0808u);
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        key.sw_estop = 1;
        board_link_poll();
        CHECK((get16(sent_input + 4) & 0x080Cu) == 0);
        test_shooter_gate_update(&shooter_control); CHECK(!shooter_control.shoot_flag);
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(1811, 240, 240, 25, 0);
        board_link_poll();
        CHECK(key.sw_patrol && !(get16(sent_input + 4) & BOARD_CHASSIS_FOLLOW_FLAG));
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(240, 240, 240, 25, 0);
        CHECK(board_set_pc_velocity(0.20f, 0.0f, 0.0f, tick));
        board_link_poll();
        CHECK((get16(sent_input + 4) & 0x001Cu) == 0x0010u);
        tick += PC_COMMAND_TIMEOUT_MS + 1u;
        board_set_autonomy(1);
        receiver_frame(240, 1811, 1811, 25, 0);
        board_link_poll();
        CHECK((get16(sent_input + 4) & 0x080Cu) == 0x0800u); /* Held down after loss. */
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(240, 1811, 1024, 25, 0);
        board_link_poll();
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(240, 1811, 1811, 25, 0);
        board_link_poll();
        CHECK((get16(sent_input + 4) & 0x080Cu) == 0x0804u);
        tick += BOARD_RC_TIMEOUT_MS + 1u;
        board_note_input(); /* VTM cannot prolong physical switches. */
        board_link_poll();
        CHECK(!board_rc_switches_valid() && (get16(sent_input + 4) & 0x080Cu) == 0x0800u);
        test_shooter_gate_update(&shooter_control); CHECK(!shooter_control.shoot_flag);
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        receiver_frame(240, 1811, 240, 25, 0);
        receiver_frame(240, 1811, 240, 25, RC_SBUS_FLAG_FAILSAFE);
        board_link_poll();
        CHECK(!board_rc_switches_valid() && !key.sw_friction && !key.sw_spin);
        CHECK((get16(sent_input + 4) & 0x080Cu) == 0x0800u);
        board_set_autonomy(0);
    }
    tick = 3000;
    receiver_frame(240, 240, 1024, 25, 0);
    key.ch0 = 1354; key.ch1 = 800; /* Nonzero translation for the yaw guard test. */
    calibrate.flag = 0; mahony.YAW = 179; mahony.PITCH = 0;
    mahony.g_smc[0] = mahony.g_smc[1] = mahony.g_smc[2] = 0;
    key.sw = 0; key.sw_friction = 0;
    /* 拨弹场景前清零三路电机反馈，保证摩擦轮/拨弹从静止起动、且无发弹热量注入 */
    feedback(&hcan1, 0x201, 0); feedback(&hcan1, 0x202, 0); feedback(&hcan1, 0x203, 0);
    /* 先跑拨弹堵转反转退弹场景（test_jam_loop 驱动），结束后由钩子链回常规 shooter 场景 */
    key.sw_friction = 1;
    board_note_input(); test_jam_loop = 1;
    SHOOTER_TASK(0);
#elif BOARD_ROLE == BOARD_LOWER
    CHECK(!board_motion_enabled());
    CHECK(!board_prepare_chassis_input() && lower_diag.input_reason == 1);
    CHECK(lower_diag.input_age_ms == UINT32_MAX && lower_diag.input_loss_count == 0);
    CAN_cmd_pitch(1); CAN_cmd_shoot(1, 2, 3); CHECK(tx_count == 0);
    input_frame(1, 0x0800, 1);
    CHECK(board_diag.chassis_reject_reason == BOARD_CHASSIS_BAD_CHECKSUM && board_chassis_rx_count == 0);
    input_frame_xy(1, 0x0800, 0, 2048, 1024);
    CHECK(board_diag.chassis_reject_reason == BOARD_CHASSIS_BAD_CHANNEL && board_chassis_rx_count == 0);
    {
        uint8_t d[8] = {0};
        put16(d, 1024); put16(d + 2, 1024); put16(d + 4, 0x2800);
        d[6] = 1; d[7] = checksum(d);
        rx_header.DLC = 8; memcpy(rx_data, d, 8); rx_pending = 1;
        HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
        CHECK(board_diag.chassis_frame_count == 3 && board_diag.chassis_rx_version == 2);
        CHECK(board_diag.chassis_reject_reason == BOARD_CHASSIS_BAD_VERSION && !board_motion_enabled());
    }
    input_frame(1, 0x0FCD, 0); /* v5: invalid sampled flags + reset. */
    CHECK(!board_motion_enabled() && board_diag.chassis_reject_reason == BOARD_CHASSIS_BAD_CHANNEL);
    input_frame(1, 0x0C0D, 0); CHECK(board_motion_enabled() && !board_yaw_enabled());
    CHECK(board_diag.chassis_reject_reason == BOARD_CHASSIS_ACCEPTED && board_diag.chassis_rx_version == 5);
    CHECK(board_prepare_chassis_input());
    CHECK(lower_diag.input_reason == 0 && lower_diag.input_age_ms == 0);
    CHECK(lower_diag.ch0 == 1354 && lower_diag.ch1 == 1024 && lower_diag.mode == 1);
    CHECK(key.ch0 == 1354 && key.ch1 == 1024 && key.sw == 1);
    CHECK(chassis_input.pause && chassis_input.btn_l); /* Raw decode. */
    CHECK(!key.pause && !key.btn_l && lower_diag.rotation_reselect); /* Boot + calibration. */
    /* Manual reset snapshot without the v5 sampled extension. */
    CHECK(key.pc_vel == 0);
    CHECK(key.pc_vel_gimbal == 0);
    CHECK(board_take_chassis_reset()); CHECK(!board_take_chassis_reset());
    CAN_cmd_chassis(100, -200, 300, -400);
    CHECK(last_bus == &hcan2 && last_id == 0x200 && get16(last_data + 6) == -400);
    CHECK(lower_diag.chassis_command[0] == 100 && lower_diag.chassis_command[3] == -400);
    CHECK(lower_diag.can2_tx_queued_count == 1 && lower_diag.can2_tx_fail_count == 0);
    mailbox_free = 0;
    CAN_cmd_chassis(100, -200, 300, -400);
    CHECK(lower_diag.can2_tx_queued_count == 1 && lower_diag.can2_tx_fail_count == 1);
    CHECK(lower_diag.chassis_command[0] == 100 && test_can2.ESR == 0); /* ESR=0 does not prove TX. */
    mailbox_free = 3;
    yaw_frame(1, 1, 0); CHECK(board_yaw_enabled());
    CAN_cmd_yaw(-500); CHECK(last_id == 0x1FE && get16(last_data) == -500);
    CHECK(lower_diag.yaw_received == -500 && lower_diag.yaw_command == -500);
    test_can2.MCR = 0x10; test_can2.MSR = 0;
    test_can2.TSR = 0x1C000000u; hcan2.State = 2; hcan2.ErrorCode = 0x20;
    count = chassis_tx_count; board_link_poll(); CHECK(chassis_tx_count == count);
    CHECK(board_diag.poll_count == 1 && board_diag.chassis_tx_queued_count == 0);
    CHECK(lower_diag.motion_enabled == 1 && lower_diag.yaw_enabled == 1);
    CHECK(lower_diag.can2_state == 2 && lower_diag.can2_error == 0x20);
    CHECK(lower_diag.can2_mcr == 0x10 && lower_diag.can2_msr == 0);
    CHECK(lower_diag.can2_tsr == 0x1C000000u && lower_diag.can2_esr == 0);
    hcan2.ErrorCode = 0;
    count = board_chassis_rx_count; input_frame(2, 0x0800, 1); CHECK(board_chassis_rx_count == count);
    input_frame(2, 0, 0); CHECK(!board_motion_enabled() && board_yaw_enabled());
    count = lower_diag.send_gate_drop_count;
    CAN_cmd_chassis(1, 2, 3, 4); CHECK(get16(last_data) == 0);
    CHECK(lower_diag.send_gate_drop_count == count + 1);
    input_frame(3, 0x0800, 0); yaw_frame(2, 0, 0); CHECK(board_motion_enabled() && !board_yaw_enabled());
    CAN_cmd_yaw(-500); CHECK(get16(last_data) == 0);
    CHECK(lower_diag.yaw_received == -500 && lower_diag.yaw_command == 0);
    count = board_chassis_rx_count; tick = 1050; input_frame(3, 0x0800, 0); CHECK(board_chassis_rx_count == count);
    CHECK(board_diag.chassis_reject_reason == BOARD_CHASSIS_OLD_SEQUENCE);
    tick = 1101; CHECK(!board_motion_enabled()); /* Duplicate cannot refresh. */
    tick = 0xFFFFFFF0u; input_frame(4, 0x0800, 0); yaw_frame(3, 1, 0);
    tick = 20; CHECK(board_motion_enabled() && board_yaw_enabled());
    tick = 200; CHECK(!board_motion_enabled() && !board_yaw_enabled());
    /* LOWER-specific control regression, using actual PID and task helpers. */
    {
        PID_t pid;
        float out;
        uint32_t i;
        PID_Init(&pid, 0.95f, 0.1f, 0, 0, 10, 10, 0);
        PID_Set_Values(&pid, 100, 0);
        for (i = 0; i < 2000; ++i) chassis_speed_pid(&pid, &out);
        CHECK(out == 10 && pid.Integral_Error == 0);
        PID_Set_Values(&pid, -100, 0);
        for (i = 0; i < 2000; ++i) chassis_speed_pid(&pid, &out);
        CHECK(out == -10 && pid.Integral_Error == 0);
        PID_Clear_Error(&pid);
        PID_Set_Values(&pid, 5, 0); chassis_speed_pid(&pid, &out);
        CHECK(out > 4.75f && pid.Integral_Error > 0); /* I still works below saturation. */
        pid.Integral_Error = -100; pid.Pre_Target = 100;
        PID_Set_Values(&pid, 100, 80); chassis_speed_pid(&pid, &out);
        CHECK(pid.Integral_Error > -100); /* Opposing integral unwinds. */
        pid.Integral_Error = 80; pid.Pre_Target = 100;
        PID_Set_Values(&pid, 0, 5); chassis_speed_pid(&pid, &out);
        CHECK(out < 0 && control_abs(pid.Integral_Error) < 0.01f);
        pid.Integral_Error = 80; pid.Pre_Target = 100;
        PID_Set_Values(&pid, -1, 0); chassis_speed_pid(&pid, &out);
        CHECK(out < 0 && control_abs(pid.Integral_Error) < 0.01f);

        PID_Init(&pid, FOLLOW_KP, FOLLOW_KI, 0, 0, 1, FOLLOW_OUT_MAX, FOLLOW_DEAD_ZONE);
        for (i = 0; i < 10000; ++i) out = chassis_follow_control(&pid, 30, 1);
        CHECK(out > 0);
        CHECK(chassis_follow_control(&pid, 0, 1) == 0 && pid.Integral_Error == 0);
        (void)chassis_follow_control(&pid, 30, 1);
        CHECK(chassis_follow_control(&pid, 30, 0) == 0 && pid.Integral_Error == 0);
        (void)chassis_follow_control(&pid, 30, 1);
        CHECK(chassis_follow_control(&pid, -3, 1) < 0 && pid.Integral_Error < 0);
        CHECK(chassis_follow_control(&pid, 179.95f, 1) == FOLLOW_OUT_MAX);
        CHECK(chassis_follow_control(&pid, -179.95f, 1) == FOLLOW_OUT_MAX);
        CHECK(chassis_follow_control(&pid, -175, 1) == -FOLLOW_OUT_MAX);
        CHECK(chassis_follow_control(&pid, -179.95f, 1) == -FOLLOW_OUT_MAX);
        CHECK(chassis_follow_control(&pid, 179.95f, 1) == -FOLLOW_OUT_MAX);
        CHECK(chassis_follow_control(&pid, FOLLOW_DEAD_ZONE, 1) == 0);
        CHECK(pid.Out_Max == FOLLOW_OUT_MAX && FOLLOW_OUT_MAX * 57.29578f > YAW_RC_MAX_RATE_DPS);
        /* An ideal chassis following the ramped command must close either
         * sign of a 90 degree step, then settle without hunting. */
        {
            int direction;
            for (direction = -1; direction <= 1; direction += 2)
            {
                float angle = direction * 90.0f, rate = 0;
                for (i = 0; i < 2000; ++i)
                {
                    out = chassis_follow_control(&pid, angle, 1);
                    rate = control_slew(out, rate, CHASSIS_ANGULAR_ACCEL_RPS2 * 0.001f);
                    angle -= rate * 0.05729578f;
                    CHECK(direction * angle >= 0 && control_abs(rate) <= FOLLOW_OUT_MAX);
                }
                CHECK(control_abs(angle) <= FOLLOW_DEAD_ZONE && rate == 0);
            }
        }

        CHECK(chassis_rc_axis(1024) == 0 && chassis_rc_axis(1044) == 0 && chassis_rc_axis(1004) == 0);
        CHECK(chassis_rc_axis(1045) > 0 &&
              chassis_rc_axis(1045) <= (1.0f / 763.0f) * CHASSIS_RC_MAX_SPEED_MPS + 0.00001f);
        CHECK(chassis_rc_axis(1003) == -chassis_rc_axis(1045));
        CHECK(chassis_rc_axis(1807) == CHASSIS_RC_MAX_SPEED_MPS);
        CHECK(chassis_rc_axis(2047) == CHASSIS_RC_MAX_SPEED_MPS);
        CHECK(chassis_rc_axis(0) == -CHASSIS_RC_MAX_SPEED_MPS);
        /* 默认配置基线：未显式传宏时必须出 2 m/s 限速实测版
         * （CHASSIS_SPEED_UNLIMITED=1, CHASSIS_SPEED_LIMIT_MPS=2.0）。 */
#if !TEST_CHASSIS_SPEED_UNLIMITED_EXPLICIT
        CHECK(CHASSIS_SPEED_UNLIMITED == 1);
        CHECK(control_abs(CHASSIS_SPEED_LIMIT_MPS - 2.0f) < 0.00001f);
        CHECK(control_abs(CHASSIS_RC_MAX_SPEED_MPS - 2.0f) < 0.00001f);
#endif
#if CHASSIS_SPEED_UNLIMITED
        CHECK(control_abs(CHASSIS_RC_MAX_SPEED_MPS - CHASSIS_SPEED_LIMIT_MPS) < 0.00001f);
        CHECK(chassis_rc_axis(1045) > 0 &&
              chassis_rc_axis(1045) <= (1.0f / 763.0f) * CHASSIS_RC_MAX_SPEED_MPS + 0.00001f);
#else
        CHECK(control_abs(CHASSIS_RC_MAX_SPEED_MPS - 783.0f / 660.0f) < 0.00001f);
        CHECK(CHASSIS_RC_MAX_SPEED_MPS > 1.185f && CHASSIS_RC_MAX_SPEED_MPS < 1.187f);
        CHECK(chassis_rc_axis(1807) == CHASSIS_RC_MAX_SPEED_MPS);
        CHECK(chassis_rc_axis(2047) == CHASSIS_RC_MAX_SPEED_MPS);
        CHECK(chassis_rc_axis(0) == -CHASSIS_RC_MAX_SPEED_MPS);
        CHECK(chassis_rc_axis(1045) > 0 &&
              chassis_rc_axis(1045) <= (1.0f / 763.0f) * CHASSIS_RC_MAX_SPEED_MPS + 0.00001f);
        CHECK(chassis_rc_axis(1045) < 0.01f);
#endif
        CHECK(board_motor_feedback_age(5) == UINT32_MAX);
        CHECK(board_motor_feedback_age(4) == UINT32_MAX);
        gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
        for (i = 0; i < 4; ++i) chassis_motion.wheel_now_omega[i] = 0;
        CHECK(chassis_can_release(1));
        chassis_motion.wheel_now_omega[3] = 2;
        CHECK(chassis_can_release(1)); /* Once released, feedback alone must not re-arm braking. */
        CHECK(!chassis_can_release(0));
        CHECK(!chassis_can_release(1)); /* Must inspect all four wheels. */
        {
            uint32_t saved_tick = tick;
            uint32_t saved_timeouts = lower_diag.brake_timeout_count;
            tick += CHASSIS_BRAKE_TIMEOUT_MS - 1;
            CHECK(!chassis_can_release(1));
            ++tick;
            CHECK(chassis_can_release(1));
            CHECK(lower_diag.brake_timeout_count == saved_timeouts + 1);
            CHECK(chassis_can_release(1));
            CHECK(lower_diag.brake_timeout_count == saved_timeouts + 1);
            tick = saved_tick;
        }
        chassis_motion.wheel_now_omega[3] = 0;
        CHECK(!chassis_can_release(0));
        gimbal_vx_applied = 0.001f;
        CHECK(!chassis_can_release(1)); /* Do not truncate the last ramp steps. */
        gimbal_vx_applied = 0;
        CHECK(!chassis_can_release(0));
        /* 回中自动减速到停：全部用 CHASSIS_BRAKE_TIMEOUT_MS / CHASSIS_STOP_MOTOR_RPS
         * 宏，不写死 300/1000。四轮任一轮 |ω|≥阈值都必须继续保持制动（返回 0），
         * 直到超时才释放并只记一次 brake_timeout_count；期间全部低于阈值则提前
         * 释放且不记超时；释放后反馈扰动不得重新武装制动；非零请求解除锁定。 */
        {
            uint8_t wheel, k;
            uint32_t base_tick = tick;
            uint32_t timeouts = lower_diag.brake_timeout_count;
            gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;

            /* 新非零请求 chassis_can_release(0) 解除锁定；低速时 stop 请求直接释放。 */
            for (k = 0; k < 4; ++k) chassis_motion.wheel_now_omega[k] = 0;
            CHECK(!chassis_can_release(0));
            CHECK(chassis_can_release(1));
            /* 已锁定后反馈扰动（哪怕远超阈值）不得重新武装制动或计数。 */
            chassis_motion.wheel_now_omega[2] = CHASSIS_STOP_MOTOR_RPS;
            CHECK(chassis_can_release(1));
            CHECK(lower_diag.brake_timeout_count == timeouts);

            /* 四轮逐一验证：只要该轮 |ω|≥阈值（正向/负向/恰好等于阈值）就必须
             * 返回 0，直到经过 CHASSIS_BRAKE_TIMEOUT_MS 才释放且只累加一次。 */
            for (wheel = 0; wheel < 4; ++wheel)
            {
                uint32_t before = lower_diag.brake_timeout_count;
                for (k = 0; k < 4; ++k)
                    chassis_motion.wheel_now_omega[k] = (k == wheel)
                        ? ((wheel & 1u) ? -CHASSIS_STOP_MOTOR_RPS : CHASSIS_STOP_MOTOR_RPS)
                        : 0.5f * CHASSIS_STOP_MOTOR_RPS;
                tick = base_tick;
                CHECK(!chassis_can_release(0)); /* 新的运动请求解除锁定 */
                CHECK(!chassis_can_release(1)); /* 开始计时，保持零目标闭环制动 */
                tick = base_tick + CHASSIS_BRAKE_TIMEOUT_MS - 1u;
                CHECK(!chassis_can_release(1)); /* 未到超时不得释放 */
                CHECK(lower_diag.brake_timeout_count == before);
                tick = base_tick + CHASSIS_BRAKE_TIMEOUT_MS;
                CHECK(chassis_can_release(1)); /* 超时兜底释放 */
                CHECK(lower_diag.brake_timeout_count == before + 1u);
                CHECK(chassis_can_release(1)); /* 已锁定：不重复计数 */
                CHECK(lower_diag.brake_timeout_count == before + 1u);
            }
            timeouts = lower_diag.brake_timeout_count;

            /* 计时途中四轮全部降到 < 阈值：提前释放且不累加 brake_timeout_count。 */
            for (k = 0; k < 4; ++k) chassis_motion.wheel_now_omega[k] = 0;
            chassis_motion.wheel_now_omega[1] = -CHASSIS_STOP_MOTOR_RPS; /* 仍高速 */
            tick = base_tick;
            CHECK(!chassis_can_release(0));
            CHECK(!chassis_can_release(1));
            tick = base_tick + CHASSIS_BRAKE_TIMEOUT_MS / 2u;
            CHECK(!chassis_can_release(1)); /* 仍有一轮超阈值，继续制动 */
            chassis_motion.wheel_now_omega[1] = CHASSIS_STOP_MOTOR_RPS - 0.01f;
            CHECK(chassis_can_release(1)); /* 全部 < 阈值，提前释放 */
            CHECK(lower_diag.brake_timeout_count == timeouts);

            /* 释放后（idle_latched）高速反馈扰动不得重新武装制动。 */
            chassis_motion.wheel_now_omega[0] = 10.0f * CHASSIS_STOP_MOTOR_RPS;
            chassis_motion.wheel_now_omega[3] = -10.0f * CHASSIS_STOP_MOTOR_RPS;
            tick = base_tick + CHASSIS_BRAKE_TIMEOUT_MS + 1u;
            CHECK(chassis_can_release(1));
            CHECK(lower_diag.brake_timeout_count == timeouts);

            /* 新非零请求解除锁定后，高速反馈重新进入制动计时（返回 0）。 */
            CHECK(!chassis_can_release(0));
            tick = base_tick;
            CHECK(!chassis_can_release(1));
            CHECK(lower_diag.brake_timeout_count == timeouts);

            /* 清理并恢复后续用例所需的静止/未锁定状态。 */
            CHECK(!chassis_can_release(0));
            for (k = 0; k < 4; ++k) chassis_motion.wheel_now_omega[k] = 0;
            tick = base_tick;
        }
    }
    /* A constant gun-relative translation must rotate with the coordinate
     * basis immediately; body-coordinate slew must not drag its direction. */
    {
        uint8_t direction;
        float angles[5] = {0, 90, 180, -90, 0};
        float expected_x[5] = {0.5f, 0, -0.5f, 0, 0.5f};
        float expected_y[5] = {0, 0.5f, 0, -0.5f, 0};
        gimbal_vx_applied = 0.5f; gimbal_vy_applied = 0;
        chassis_omega_applied = 2.0f * PI;
        chassis_motion.gimbal_target_vx = 0.5f;
        chassis_motion.gimbal_target_vy = 0;
        for (direction = 0; direction < 5; ++direction)
        {
            float turn, wx, wy, wr;
            chassis_motion.chassis_target_omega = 2.0f * PI;
            gimbal_coordinate_resolution(angles[direction], &chassis_motion);
            CHECK(control_abs(chassis_motion.chassis_target_vx - expected_x[direction]) < 0.0001f);
            CHECK(control_abs(chassis_motion.chassis_target_vy - expected_y[direction]) < 0.0001f);
            /* Forward kinematics recovers translation and spin simultaneously. */
            turn = WHEEL_RADIUS / GEAR_RATIO;
            /* Reconstruct motion in CAN ID order, independent of the slot order. */
            {
                float hw[4];
                uint8_t i;
                for (i = 0; i < 4; ++i)
                    hw[chassis_wheel_map[i]] = chassis_motion.wheel_target_omega[i] * chassis_wheel_sign[i];
                wx = turn * (hw[0] - hw[1] - hw[2] + hw[3]) / (4 * 0.707f);
                wy = turn * (hw[0] + hw[1] - hw[2] - hw[3]) / (4 * 0.707f);
                wr = -turn * (hw[0] + hw[1] + hw[2] + hw[3]) / (4 * WHEEL_TO_CORE_DISTANCE);
            }
            CHECK(control_abs(wx - expected_x[direction]) < 0.0001f);
            CHECK(control_abs(wy - expected_y[direction]) < 0.0001f);
            CHECK(control_abs(wr - 2.0f * PI) < 0.0001f);
        }
        gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
    }
    /* CMD08：速度坐标系 0=车体系（默认）/1=云台系。非法模式号不改变现值，
     * 且该设置不随 CMD05 的 200ms 超时被清掉。 */
    {
        static const uint8_t gimbal_frame[] = {0xAA, 0x55, 8, 1, 1, 0x0A};
        static const uint8_t bad_frame[]    = {0xAA, 0x55, 8, 1, 2, 0x0B};
        static const uint8_t body_frame[]   = {0xAA, 0x55, 8, 1, 0, 0x09};
        CHECK(pc_get_velocity_frame() == PC_VEL_FRAME_BODY);
        usbreceive(gimbal_frame, sizeof(gimbal_frame));
        CHECK(pc_get_velocity_frame() == PC_VEL_FRAME_GIMBAL);
        usbreceive(bad_frame, sizeof(bad_frame));
        CHECK(pc_get_velocity_frame() == PC_VEL_FRAME_GIMBAL);
        usbreceive(body_frame, sizeof(body_frame));
        CHECK(pc_get_velocity_frame() == PC_VEL_FRAME_BODY);
    }
    /* PC 速度 bit4=1 / bit5=0（车体系）：云台角再大，平移指令也不能被带偏。 */
    {
        uint8_t direction;
        float angles[4] = {0, 90, -90, 180};
        key.pc_vel = 1;
        key.pc_vel_gimbal = 0;
        chassis_motion.gimbal_target_vx = 0.5f;
        chassis_motion.gimbal_target_vy = -0.2f;
        gimbal_vx_applied = 0.5f; gimbal_vy_applied = -0.2f;
        for (direction = 0; direction < 4; ++direction)
        {
            chassis_motion.chassis_target_omega = 0;
            gimbal_coordinate_resolution(angles[direction], &chassis_motion);
            CHECK(control_abs(chassis_motion.chassis_target_vx - 0.5f) < 0.0001f);
            CHECK(control_abs(chassis_motion.chassis_target_vy + 0.2f) < 0.0001f);
        }
        key.pc_vel = 0;
        gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
    }
    /* PC 速度 bit4=1 / bit5=1（云台系）：必须等于 R(theta) 旋转结果，
     * 与遥控摇杆路径完全一致。 */
    {
        uint8_t direction;
        float angles[4] = {0, 90, -90, 180};
        float expected_x[4] = {0.5f, 0.2f, -0.2f, -0.5f};
        float expected_y[4] = {-0.2f, 0.5f, -0.5f, 0.2f};
        key.pc_vel = 1;
        key.pc_vel_gimbal = 1;
        slew_in_body_frame = 0; /* Seed the test state in the gimbal frame. */
        chassis_motion.gimbal_target_vx = 0.5f;
        chassis_motion.gimbal_target_vy = -0.2f;
        gimbal_vx_applied = 0.5f; gimbal_vy_applied = -0.2f;
        for (direction = 0; direction < 4; ++direction)
        {
            chassis_motion.chassis_target_omega = 0;
            gimbal_coordinate_resolution(angles[direction], &chassis_motion);
            CHECK(control_abs(chassis_motion.chassis_target_vx - expected_x[direction]) < 0.0001f);
            CHECK(control_abs(chassis_motion.chassis_target_vy - expected_y[direction]) < 0.0001f);
        }
        key.pc_vel = key.pc_vel_gimbal = 0;
        gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
    }
    /* Body x -> gimbal -y at theta=+90, then release to RC.
     * The existing physical x velocity must not jump to body y. */
    {
        key.pc_vel = 1; key.pc_vel_gimbal = 0;
        slew_in_body_frame = 1;
        gimbal_vx_applied = 3.0f; gimbal_vy_applied = 0;
        chassis_motion.gimbal_target_vx = chassis_motion.gimbal_target_vy = 0;
        chassis_motion.chassis_target_omega = 0;
        key.pc_vel = 0;
        gimbal_coordinate_resolution(90, &chassis_motion);
        CHECK(control_abs(chassis_motion.chassis_target_vx - 2.997f) < 0.00001f);
        CHECK(chassis_motion.chassis_target_vy == 0);
        key.pc_vel = 1;
        gimbal_coordinate_resolution(90, &chassis_motion);
        CHECK(control_abs(chassis_motion.chassis_target_vx - 2.9955f) < 0.00001f);
        CHECK(chassis_motion.chassis_target_vy == 0);
        key.pc_vel_gimbal = 1;
        gimbal_coordinate_resolution(90, &chassis_motion);
        CHECK(control_abs(chassis_motion.chassis_target_vx - 2.994f) < 0.00001f);
        CHECK(chassis_motion.chassis_target_vy == 0);
        key.pc_vel = key.pc_vel_gimbal = 0;
        gimbal_vx_applied = gimbal_vy_applied = 0;
    }
    /* LOWER: manual neutral must shorten the stop ramp without changing
     * the direction of travel, crossing zero, or accelerating faster. */
    {
        uint16_t steps;
        const float normal = CHASSIS_LINEAR_ACCEL_MPS2 * 0.001f;
        const float brake = CHASSIS_RC_STOP_DECEL_MPS2 * 0.001f;
        CHECK(brake > normal);
        key.pc_vel = 0;
        chassis_motion.chassis_target_omega = 0;
        chassis_motion.gimbal_target_vx = chassis_motion.gimbal_target_vy = 0;
        gimbal_vx_applied = 0.6f; gimbal_vy_applied = -0.3f;
        gimbal_coordinate_resolution(0, &chassis_motion);
        CHECK(control_abs(gimbal_vx_applied - (0.6f - brake)) < 0.00001f);
        CHECK(control_abs(gimbal_vy_applied + 0.5f * gimbal_vx_applied) < 0.00001f);
        for (steps = 1; steps < 500 && gimbal_vx_applied > 0; ++steps)
            gimbal_coordinate_resolution(0, &chassis_motion);
        CHECK(steps >= 199 && steps <= 201);
        CHECK(gimbal_vx_applied == 0 && gimbal_vy_applied == 0);
        chassis_motion.gimbal_target_vx = -0.4f;
        gimbal_coordinate_resolution(0, &chassis_motion);
        CHECK(control_abs(gimbal_vx_applied + normal) < 0.00001f);
        chassis_motion.gimbal_target_vx = 0;
        gimbal_vx_applied = -0.2f; key.pc_vel = 1;
        gimbal_coordinate_resolution(0, &chassis_motion);
        CHECK(control_abs(gimbal_vx_applied + 0.2f - normal) < 0.00001f);
        key.pc_vel = 0;
        chassis_motion.chassis_target_omega = CHASSIS_SPIN_OMEGA_RPS;
        gimbal_coordinate_resolution(0, &chassis_motion);
        CHECK(control_abs(gimbal_vx_applied + 0.2f - 2.0f * normal) < 0.00001f);
        gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
        chassis_motion.chassis_target_omega = 0;
    }
    /* Execute the actual unchanged-gain chassis PID with local CAN2 updates. */
    {
        uint16_t i;
        float angles[4] = {0, 90, -90, 180};
        float expected_x[4] = {0.5f, 0, 0, -0.5f};
        float expected_y[4] = {0, 0.5f, -0.5f, 0};
        uint8_t direction;
        for (direction = 0; direction < 4; ++direction)
        {
            chassis_motion.gimbal_target_vx = 0.5f; chassis_motion.gimbal_target_vy = 0;
            chassis_motion.chassis_target_omega = 0;
            gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
            for (i = 0; i < 400; ++i) gimbal_coordinate_resolution(angles[direction], &chassis_motion);
            CHECK(control_abs(chassis_motion.chassis_target_vx - expected_x[direction]) < 0.0001f);
            CHECK(control_abs(chassis_motion.chassis_target_vy - expected_y[direction]) < 0.0001f);
        }
        gimbal_vx_applied = gimbal_vy_applied = chassis_omega_applied = 0;
    }
    tick = 2000; input_frame_xy(40, 0x0800, 0, 1024, 1354);
    feedback(&hcan2, 0x205, 0);
    CHECK(lower_diag.can2_rx_count == 1 && lower_diag.motor_rx_count[4] == 1);
    rx_header.DLC = 7; rx_pending = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan2);
    CHECK(lower_diag.can2_invalid_frame_count == 1 && lower_diag.motor_rx_count[4] == 1);
    rx_status = 1; rx_pending = 1;
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan2); rx_status = HAL_OK;
    CHECK(lower_diag.can2_rx_error_count == 1 && lower_diag.can2_rx_count == 2);
    feedback(&hcan2, 0x201, 0); feedback(&hcan2, 0x202, 0);
    feedback(&hcan2, 0x203, 0); feedback(&hcan2, 0x204, 0); feedback(&hcan2, 0x205, 0);
    local_tx_start = chassis_tx_count; test_local_loop = 1;
    local_input_loss_start = lower_diag.input_loss_count;
    CHASSIS_TASK(0);
#else
    CAN_cmd_pitch(500);
    CHECK(last_bus == &hcan1 && last_id == 0x1FE);
    CHECK(get16(last_data) == 0 && get16(last_data + 2) == 0 &&
          get16(last_data + 4) == 500 && get16(last_data + 6) == 0);
    feedback(&hcan1, 0x207, -321);
    feedback(&hcan1, 0x206, 123);
    CHECK(get_pitch_gimbal_motor_measure_point()->speed_rpm == -321);
    CAN_cmd_shoot(-100, 200, 700); CHECK(last_bus == &hcan1 && get16(last_data + 4) == 700);
    CAN_cmd_chassis(1, 2, 3, 4); CHECK(last_bus == &hcan2 && get16(last_data + 6) == 4);
    CAN_cmd_yaw(500); CHECK(last_bus == &hcan2 && get16(last_data) == 500);
    feedback(&hcan1, 0x203, -123); CHECK(get_trigger_motor_measure_point()->speed_rpm == -123);
    feedback(&hcan2, 0x201, 456); CHECK(get_chassis_motor_measure_point(0)->speed_rpm == 456);
#endif
    #if BOARD_ROLE == BOARD_UPPER
    /* —— 2026-11-28 回归：授权态下 SwD 急停必须仍然有效 ——
     * 现场症状：授权后 key.sw_estop 每帧被清零、enabled 也不看 rc_estop，
     * 车边唯一的物理急停整条失效。放在 test_main 末尾，避免扰动前面的状态机用例。 */
    {
        static const uint8_t aut_on[]  = {0xAA, 0x55, 9, 1, 1, 0x0B};
        static const uint8_t aut_off[] = {0xAA, 0x55, 9, 1, 0, 0x0A};
        uint32_t before;
        tick = 9000;
        usbreceive(aut_on, sizeof(aut_on));
        CHECK(board_autonomy_enabled() == 1);
        board_note_input();                      /* 遥控在线：input_tick 新鲜 */
        key.sw_estop = 1u; rc_estop = 1u;        /* SwD 拨到急停（ch9>0 → 两者同源） */
        CHECK(board_rc_estop_active() == 1u);
        CHECK(!board_motion_enabled());          /* 急停优先于授权 */
        before = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        board_link_poll();
        CHECK(input_tx_count != before);         /* 这一拍必须真的发出 0x320 */
        CHECK(((get16(sent_input + 4) >> 11) & 1u) == 0);   /* enabled=0 下发 */

        key.sw_estop = 0u; rc_estop = 0u;        /* 松开急停 */
        CHECK(board_rc_estop_active() == 0u);
        CHECK(board_motion_enabled());
        before = input_tx_count;
        tick += BOARD_CHASSIS_INPUT_PERIOD_MS;
        board_link_poll();
        CHECK(input_tx_count != before);
        CHECK(((get16(sent_input + 4) >> 11) & 1u) == 1);   /* enabled=1 恢复 */

        /* 遥控离线：陈旧的 sw_estop 必须被清，否则「不开遥控器车不动」复现 */
        key.sw_estop = 1u; rc_estop = 1u;
        tick += BOARD_RC_TIMEOUT_MS + 10u;
        board_link_poll();
        CHECK(key.sw_estop == 0u);
        CHECK(board_rc_estop_active() == 0u);
        CHECK(board_motion_enabled());           /* 授权态照跑 */

        usbreceive(aut_off, sizeof(aut_off));
        key.sw_estop = 0u; rc_estop = 0u;
    }
#endif
    test_done();
}
