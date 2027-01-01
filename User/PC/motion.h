#ifndef __PROTOCOL_H
#define __PROTOCOL_H
#include "main.h"
#include "pc_velocity.h"
#include <stdbool.h>

/* ---------------- USB CDC 上位机协议参数 ----------------
 * 帧格式固定为 [0xAA][0x55][CMD][LEN][DATA...][SUM]，
 * SUM = CMD+LEN+DATA 按 8 位回绕累加。CMD/LEN/DATA 布局一律不得改动，
 * 上位机已按此实现。 */
#define PC_COMMAND_TIMEOUT_MS 200u     /* CMD01 与 CMD05 各自按收到完整帧的时间计时 */
/* CMD 0x0B RC 避障守护标志的有效期：上位机 20Hz 发，连续 5 帧没到就当守护不在，
 * 自动退回纯遥控（上位机/守护节点挂掉不能把车永久锁死）。 */
#define PC_RC_GUARD_TIMEOUT_MS 250u
#define PC_PARTIAL_TIMEOUT_MS 50u      /* 半帧最长等待，超时丢弃残帧并重新同步 */
#define PC_HEAD0 0xAAu                 /* 帧头第 1 字节 */
#define PC_HEAD1 0x55u                 /* 帧头第 2 字节 */
#define PC_LEN_INVALID 0xFFu           /* request_length() 的"未知命令"返回值 */
#define PC_MAX_DATA 17u                /* 接收方向最大 DATA 长度（CMD01 云台角度+前馈角速度） */
#define PC_FRAME_OVERHEAD 5u           /* 帧头2 + CMD1 + LEN1 + SUM1 */
/* 收到的一整帧最长 PC_MAX_DATA+PC_FRAME_OVERHEAD = 22 字节。
 * 注意 CMD06 的 16 字节 DATA 只出现在应答方向，走 reply 队列，不经过本缓冲。 */
#define PC_FRAME_CAPACITY (PC_MAX_DATA + PC_FRAME_OVERHEAD)
#define PC_REPLY_MAX 37u               /* 最大应答帧：CMD10 的 32B DATA + 5B 开销 */
#define PC_REPLY_CAPACITY 64u          /* 应答队列深度；满则丢新帧并计数。
                                        * 200Hz 的 IMU 推送 + 状态轮询，32 深在大约
                                        * 160ms 就会顶满并开始丢帧（表现为 IMU 抖）。 */
#define PC_RX_CAPACITY 512u            /* ISR 与任务之间的接收环形缓冲（字节） */
/* CMD10 推送周期。BMI088 陀螺 ODR 是 1000Hz（BMI088_GYRO_1000_116_HZ），
 * 所以 5ms 的推送步长不会重复采样。频率的选择依据是 FAST-LIO2 的初始化与
 * 旋转跟踪：离线 A/B 实测 194.7Hz / 97Hz 能跟住 16°/s 持续旋转，49Hz 连初始化
 * 都过不去。5ms → 200Hz 落在安全区。 */
#define PC_IMU_PERIOD_MS 5u

/* 数值合法性边界：拒绝 NaN/Inf 与离谱值，避免异常指令直接驱动执行器。 */
#define PC_AIM_LIMIT_DEG 180.0f        /* CMD01 yaw/pitch 绝对值上限 */
#define PC_AIM_OMEGA_LIMIT_DPS 720.0f  /* CMD01 yaw_omega/pitch_omega 绝对值上限（度/秒） */
/* PC_VEL_LIMIT_MPS and its 340-count channel codec are shared with LOWER. */
#define PC_OMEGA_LIMIT_RPS 10.0f       /* CMD05 wz absolute limit, 0x322 legacy or 0x323 paired */
#define PC_ATTITUDE_LIMIT_DEG 10000.0f /* 姿态可信范围，粗筛 IMU 异常 */
#define PC_HALF_TURN_DEG 180.0f
#define PC_FULL_TURN_DEG 360.0f

/* CMD06 底盘状态字节 */
#define PC_CHASSIS_STATE_ESTOP 0x02u
#define PC_CHASSIS_STATE_RC_TAKEOVER 0x01u   /* 遥控接管中（底盘摇杆偏离中位，仅上板/单板可判） */
#define PC_CHASSIS_STATE_UNKNOWN 0xFFu
#define PC_VELOCITY_FEEDBACK_INVALID 0x40u

typedef struct {
    float deltaYaw, deltaPitch;          /* CMD01 角度增量（度） */
    float yaw_omega, pitch_omega;        /* CMD01 角速度前馈（度/秒） */
    bool auto_fire_flag;
} usb_t;
/* 仅保留给 Watch 观察的调试字段。 */
typedef struct { uint8_t auto_fire_detect; } motion_t;
typedef struct {
    int32_t health, fire_number;
    float heat;
    uint8_t zone_is_ours, stop;
} pc_referee_status_t;
typedef struct {
    uint32_t rx_bytes, valid_frames, checksum_errors, format_errors;
    uint32_t partial_timeouts, rx_overflows, rx_expired, tx_dropped, tx_queued, tx_sent;
    uint32_t aim_commands, velocity_commands, stop_commands, command_timeouts, link_resets;
    /* 由 pc_clear_stop() 自增：SwD 从急停位拨回（遥控在线 + 摇杆中位）主动
     * 解除 CMD04 锁存的次数。只在 Keil Watch 看，不进任何应答帧。 */
    uint32_t stop_clears;
} pc_diag_t;
extern usb_t usb;
extern motion_t motion;
extern volatile pc_diag_t pc_diag;

/* ISR 只负责把字节拷进环形缓冲；解析与应答都在 USBRECEIVE_TASK 里做。 */
void pc_receive_isr(const uint8_t *data, uint16_t len);
void pc_link_reset_isr(void);
void pc_process_rx(void);
uint8_t usbreceive(const uint8_t *data, uint16_t len);
void pc_poll(void);
uint8_t pc_tx_peek(uint8_t **data, uint16_t *len);
void pc_tx_pop(void);
void pc_set_referee_status(const pc_referee_status_t *status);
void pc_note_attitude(float measured_yaw_deg);
void pc_note_fire(uint8_t enabled);
/* 云台工作模式（CMD07 切换）。默认巡逻：开机即匀速旋转扩大视野。 */
enum {
    PC_MODE_PATROL = 0,   /* 巡逻：匀速旋转 */
    PC_MODE_MANUAL = 1,   /* 手动：只响应遥控/上位机角度 */
    PC_MODE_MAX = 1
};

uint8_t pc_get_mode(void);
/* CMD08 速度坐标系。车体系=按车头方向执行，云台系=按云台朝向执行。 */
enum {
    PC_VEL_FRAME_BODY = 0,     /* 默认；旧上板不带 CMD08 时也是这个 */
    PC_VEL_FRAME_GIMBAL = 1,   /* 自主 v5 在接收时刻变换一次 */
    PC_VEL_FRAME_MAX = 1
};
uint8_t pc_get_velocity_frame(void);

/* CMD09 自主授权：1 = 允许在无遥控输入时执行 PC 速度（遥控失联不再锁车）。
 * 掉电复位为 0（安全默认：必须显式授权）。 */
uint8_t pc_autonomy_active(void);
/* CMD10 IMU 快照推送：200Hz，[gyro xyz rad/s][accel xyz g][yaw deg][tick ms]。 */
void pc_imu_push(void);

uint8_t pc_stop_active(void);
uint8_t pc_fire_requested(void);
/* Read freshness and consume a pending CMD01 increment under one lock. */
uint8_t pc_take_aim_snapshot(float *yaw_deg, float *pitch_deg, uint8_t *fresh);
/* 协议 v3：同时取回 CMD01 的 yaw_omega/pitch_omega（度/秒前馈）；无待执行增量或
 * 超时时角度与角速度都输出 0。pc_take_aim_snapshot 等价于丢弃角速度的旧接口。 */
uint8_t pc_take_aim_snapshot_ex(float *yaw_deg, float *pitch_deg,
                                float *yaw_omega_dps, float *pitch_omega_dps,
                                uint8_t *fresh);
uint8_t pc_take_aim(float *yaw_deg, float *pitch_deg);
void pc_clear_command(void);
/* 解除 CMD04 急停锁存（等价于 PC 补发一条 0x04 data=0），并清掉已缓存的
 * 运动指令，避免解锁瞬间执行旧指令。
 * 只给「人操作优先」的那条通路用：board_link.c 的底盘帧发送处在检测到
 * 「遥控在线 + SwD 从急停位拨回 + 摇杆中位」的**释放上升沿**时调一次。
 * 不要每帧调：那样 PC 急停就形同虚设（PC 再也锁不住车）。
 * 协议不变（沿用 0x04），也不新增命令号。 */
void pc_clear_stop(void);
#endif
