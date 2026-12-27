#include "drv_CAN_receive.h"
#if BOARD_ROLE != BOARD_SINGLE
#include "board_link.h"
#endif


extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
// motor data read
/* 电机回传帧是 16 位小端有符号量；这里统一按 int16_t 解析，
 * 避免先转 uint16_t 再隐式回绕（实现定义行为）。 */
#define get_motor_measure(ptr, data)                               \
  {                                                                \
    (ptr)->last_ecd = (ptr)->ecd;                                  \
    (ptr)->ecd = (uint16_t)((uint16_t)(data)[0] << 8 | (data)[1]);  \
    (ptr)->speed_rpm = (int16_t)((uint16_t)(data)[2] << 8 | (data)[3]); \
    (ptr)->given_current = (int16_t)((uint16_t)(data)[4] << 8 | (data)[5]); \
    (ptr)->temperate = (data)[6];                                  \
  }
/* Index = feedback ID - 0x201. CAN1: friction 0/1, trigger 2, pitch 6.
 * CAN2: chassis 0..3, yaw 4. */
static motor_measure_t motor_chassis_can1[7];
static motor_measure_t motor_chassis_can2[7];

static CAN_TxHeaderTypeDef gimbal_tx_message;
static CAN_TxHeaderTypeDef shoot_tx_message;
static uint8_t shoot_can_send_data[8];
static uint8_t yaw_can_send_data[8];
static uint8_t pitch_can_send_data[8];

static CAN_TxHeaderTypeDef chassis_tx_message;
static uint8_t chassis_can_send_data[8];

/**
 * @brief          hal CAN fifo call back, receive motor data
 * @param[in]      hcan, the point to CAN handle
 * @retval         none
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef rx_header_can1;
  CAN_RxHeaderTypeDef rx_header_can2;
  uint8_t rx_data_can1[8];
  uint8_t rx_data_can2[8];

  if (hcan->Instance == CAN1)
  {
#if BOARD_ROLE != BOARD_SINGLE
      if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header_can1, rx_data_can1) != HAL_OK)
      { ++board_diag.can1_rx_error_count; return; }
      ++board_diag.can1_rx_count;
      board_diag.last_can1_id = rx_header_can1.StdId;
      if (rx_header_can1.IDE != CAN_ID_STD || rx_header_can1.RTR != CAN_RTR_DATA || rx_header_can1.DLC != 8)
      { ++board_diag.can1_invalid_frame_count; return; }
      if (board_link_receive(rx_header_can1.StdId, rx_data_can1)) return;
#if BOARD_ROLE == BOARD_UPPER
      if (rx_header_can1.StdId == BOARD_YAW_FEEDBACK_ID)
      {
          get_motor_measure(&motor_chassis_can2[4], rx_data_can1);
          ++board_rx_count;
          return;
      }
#endif
#else
      HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header_can1, rx_data_can1);
#endif
      switch (rx_header_can1.StdId)
      {
		  case CAN_3508_M1_ID:
		  case CAN_3508_M2_ID:
		  case CAN_PIT_MOTOR_ID:
		  case CAN_TRIGGER_MOTOR_ID:
		  {
			uint8_t i;
			// get motor id
			i = (uint8_t)(rx_header_can1.StdId - CAN_3508_M1_ID);
			get_motor_measure(&motor_chassis_can1[i], rx_data_can1);
#if BOARD_ROLE == BOARD_UPPER
            board_diag.motor_can1_last_tick_ms[i] = HAL_GetTick();
            ++board_diag.motor_can1_rx_count[i];
#endif
			break;
		  }
		  default:
		  {
			break;
		  }
      }
  }
  else if (hcan->Instance == CAN2)
  {
#if BOARD_ROLE == BOARD_LOWER
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header_can2, rx_data_can2) != HAL_OK)
    { ++lower_diag.can2_rx_error_count; return; }
    ++lower_diag.can2_rx_count;
    lower_diag.last_can2_id = rx_header_can2.StdId;
    if (rx_header_can2.IDE != CAN_ID_STD || rx_header_can2.RTR != CAN_RTR_DATA || rx_header_can2.DLC != 8)
    { ++lower_diag.can2_invalid_frame_count; return; }
#else
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header_can2, rx_data_can2);
#endif
      switch (rx_header_can2.StdId)
      {
		  case CAN_3508_M1_ID:
		  case CAN_3508_M2_ID:
		  case CAN_3508_M3_ID:
		  case CAN_3508_M4_ID:
		  case CAN_YAW_MOTOR_ID:
		  {
			uint8_t i;
			// get motor id
			i = (uint8_t)(rx_header_can2.StdId - CAN_3508_M1_ID);
			get_motor_measure(&motor_chassis_can2[i], rx_data_can2);
#if BOARD_ROLE == BOARD_LOWER
            board_capture_feedback(i, rx_data_can2);
#endif
			break;
		  }
		  default:
		  {
			break;
		  }
      }
  }
}

/* CAN1 GM6020 ID 3: feedback 0x207, current in 0x1FE bytes 4 and 5. */
void CAN_cmd_pitch(int16_t pitch)
{
#if BOARD_ROLE == BOARD_SINGLE
  uint32_t send_mail_box;
  gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;
  gimbal_tx_message.IDE = CAN_ID_STD;
  gimbal_tx_message.RTR = CAN_RTR_DATA;
  gimbal_tx_message.DLC = 0x08;
  pitch_can_send_data[4] = (uint8_t)((uint16_t)pitch >> 8);
  pitch_can_send_data[5] = (uint8_t)pitch;
  HAL_CAN_AddTxMessage(&GIMBAL_PITCH_CAN, &gimbal_tx_message, pitch_can_send_data, &send_mail_box);
#elif BOARD_ROLE == BOARD_UPPER
  if (!board_motion_enabled()) pitch = 0;
  board_send_motor(&GIMBAL_PITCH_CAN, CAN_GIMBAL_ALL_ID, 0, 0, pitch, 0);
#endif
}

void CAN_cmd_yaw(int16_t yaw)
{
#if BOARD_ROLE == BOARD_SINGLE
  uint32_t send_mail_box;
  gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;
  gimbal_tx_message.IDE = CAN_ID_STD;
  gimbal_tx_message.RTR = CAN_RTR_DATA;
  gimbal_tx_message.DLC = 0x08;
  yaw_can_send_data[0] = (yaw >> 8);
  yaw_can_send_data[1] = yaw;
  HAL_CAN_AddTxMessage(&GIMBAL_YAW_CAN, &gimbal_tx_message, yaw_can_send_data, &send_mail_box);
#elif BOARD_ROLE == BOARD_UPPER
  board_set_yaw_command(yaw);
#else
  if (!board_yaw_enabled()) yaw = 0;
  board_send_motor(&GIMBAL_YAW_CAN, CAN_GIMBAL_ALL_ID, yaw, 0, 0, 0);
#endif
}

/**
 * @brief          send CAN packet of ID 0x700, it will set chassis motor 3508 to quick ID setting
 * @param[in]      none
 * @retval         none
 */

void CAN_cmd_chassis_reset_ID(void)
{
#if BOARD_ROLE != BOARD_UPPER
  uint32_t send_mail_box;
  chassis_tx_message.StdId = 0x700;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_can_send_data[0] = 0;
  chassis_can_send_data[1] = 0;
  chassis_can_send_data[2] = 0;
  chassis_can_send_data[3] = 0;
  chassis_can_send_data[4] = 0;
  chassis_can_send_data[5] = 0;
  chassis_can_send_data[6] = 0;
  chassis_can_send_data[7] = 0;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
#endif
}

/**
 * @brief          send control current of motor (0x201, 0x202, 0x203, 0x204)
 * @param[in]      motor1: (0x201) 3508 motor control current, range [-16384,16384]
 * @param[in]      motor2: (0x202) 3508 motor control current, range [-16384,16384]
 * @param[in]      motor3: (0x203) 3508 motor control current, range [-16384,16384]
 * @param[in]      motor4: (0x204) 3508 motor control current, range [-16384,16384]
 * @retval         none
 */
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
#if BOARD_ROLE == BOARD_SINGLE
  uint32_t send_mail_box;
  chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_can_send_data[0] = motor1 >> 8;
  chassis_can_send_data[1] = motor1;
  chassis_can_send_data[2] = motor2 >> 8;
  chassis_can_send_data[3] = motor2;
  chassis_can_send_data[4] = motor3 >> 8;
  chassis_can_send_data[5] = motor3;
  chassis_can_send_data[6] = motor4 >> 8;
  chassis_can_send_data[7] = motor4;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
#elif BOARD_ROLE == BOARD_UPPER
  /* Chassis PID runs only on LOWER; never send upper-local CAN2 currents. */
#else
  if (!board_motion_enabled())
  {
      if (motor1 || motor2 || motor3 || motor4) ++lower_diag.send_gate_drop_count;
      motor1 = motor2 = motor3 = motor4 = 0;
  }
  board_send_motor(&CHASSIS_CAN, CAN_CHASSIS_ALL_ID, motor1, motor2, motor3, motor4);
#endif
}

void CAN_cmd_shoot(int16_t motor1, int16_t motor2, int16_t shoot)
{
#if BOARD_ROLE == BOARD_SINGLE
  uint32_t send_mail_box;
  gimbal_tx_message.StdId = 0x200;
  gimbal_tx_message.IDE = CAN_ID_STD;
  gimbal_tx_message.RTR = CAN_RTR_DATA;
  gimbal_tx_message.DLC = 0x08;
	
  shoot_can_send_data[0] = motor1 >> 8;
  shoot_can_send_data[1] = motor1;
  shoot_can_send_data[2] = motor2 >> 8;
  shoot_can_send_data[3] = motor2;
  shoot_can_send_data[4] = shoot >> 8;
  shoot_can_send_data[5] = shoot;
  shoot_can_send_data[6] = 0;
  shoot_can_send_data[7] = 0;
  HAL_CAN_AddTxMessage(&SHOOT_CAN, &gimbal_tx_message, shoot_can_send_data, &send_mail_box);
#elif BOARD_ROLE == BOARD_UPPER
  /* Preserve the original calibration stop even when SHOOTER_TASK runs next. */
  if (!board_motion_enabled() || calibrate.flag == 1) motor1 = motor2 = shoot = 0;
  board_send_motor(&SHOOT_CAN, CAN_CHASSIS_ALL_ID, motor1, motor2, shoot, 0);
#endif
}


/**
 * @brief          return the yaw 6020 motor data point
 * @param[in]      none
 * @retval         motor data point
 */

const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
  return &motor_chassis_can2[4];
}

/**
 * @brief          return the pitch 6020 motor data point
 * @param[in]      none
 * @retval         motor data point
 */
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
  return &motor_chassis_can1[CAN_PIT_MOTOR_ID - CAN_3508_M1_ID];
}

/**
 * @brief          return the trigger 2006 motor data point
 * @param[in]      none
 * @retval         motor data point
 */

const motor_measure_t *get_trigger_motor_measure_point(void)
{
  return &motor_chassis_can1[2];
}


/**
 * @brief          return the chassis 3508 motor data point
 * @param[in]      i: motor number,range [0,3]
 * @retval         motor data point
 */
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
  return &motor_chassis_can2[(i & 0x03)];
}
	

const motor_measure_t *get_friction_motor_measure_point(uint8_t i)
{
  return &motor_chassis_can1[(i & 0x03)];
}
