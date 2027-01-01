# Sentry-2026-B：双板通信

当前改动与原版的逐项核对、确认回归及剩余限制，见[双板改动审查](docs/dual-board-change-audit.md)。

## 当前版本 v5

**高速台架配置**  [使用条件与离线测试](docs/高速台架-v5.md) · [2、3 m/s 台架固件](firmware/bench/) · [两套 HEX 校验值](firmware/SHA256SUMS.txt)

**底盘限速实测配置（当前默认 = 2 m/s 限速版）** `User/control_config.h` 默认 `CHASSIS_SPEED_UNLIMITED=1`、`CHASSIS_SPEED_LIMIT_MPS=2.0f`：手动满杆单轴目标 2.0 m/s、下板功率缩放旁路（否则 60 W 默认上限会把 2 m/s 压到约 1.7 m/s）；`CHASSIS_BRAKE_TIMEOUT_MS=1000u`（松杆回中闭环制动到停的安全上限）。改 `CHASSIS_SPEED_LIMIT_MPS` 可出 2.5/3/5 m/s 档，`CHASSIS_SPEED_UNLIMITED=0` 恢复原限速 783/660≈1.186 m/s + 60 W 功率缩放。固件：`firmware/speed2/`（默认 2 m/s 实测版，LOWER `4815816f…` 含 1000 ms 回中制动、UPPER `4c2039b7…` 含 yaw 平滑）、`firmware/speed2p5/`、`firmware/speed3/`、`firmware/unlimited/`（5 m/s 实验版）、`firmware/limited/`（原限速恢复版）、`firmware/limited-decel/`、`firmware/yaw-smooth/`。见[底盘解除限速实测](docs/底盘解除限速实测.md)、[回中自动减速](docs/回中自动减速-20270101.md)、[云台抖动修正](docs/云台抖动修正-20270101.md)。

默认工程与 `firmware/UPPER.hex`、`firmware/LOWER.hex` 保留正式配置。台架配置要求上下板同时定义 `NAV_BENCH_3MPS=1`，需要下板 BMI088 实时反馈和合格的输入节拍。原桥端到端时延尚未核验，仅限隔离驱动台架。两种配置不可混刷。

**交付版自主高速未就绪。** 上下板配套升级。CMD09=1 申请协商，CMD08=1 选择云台系。下板按 USB 收齐速度的时刻插值 yaw，只对新的非零平移目标做一次旋转，然后在底盘系按合加减速度 0.8 m/s² 缓变。CMD08=0 在自主通路直接使用底盘向量。未协商时禁止回退注入。

协议保留合速 3.00 m/s 和 340 计数每 m/s 的量程。现有固件没有经过验证的独立底盘角速度测量，也没有原桥时延实测。自主指令超过 1 m/s 会被拒绝并制动。CMD06 的 DATA[15] bit6 表示已确认云台系单次变换，bit7 在本交付版固定不放行。没有有效实测速度时 DATA[13..14] 保持 0x0040。

[本版依据、测试、HEX 校验值、台架计划和回退](docs/PC速度链路-v5.md) · [板间 CAN v5](docs/板间CAN协议.md) · [串口协议](docs/串口协议.md)

## 遥控开关与底盘跟随

沿用 [v4 旋转仲裁及重选规则](docs/chassis-rotation-v4.md)。该历史文档和 [v4 速度链路](docs/PC速度链路-v4.md) 中的 HEX、协议版本及斜坡数据仅对应旧版。

使用本版时请配套更新 UPPER 与 LOWER。上板解析实体开关，下板按云台相对车头的 yaw 角控制底盘旋转。

| 开关 | 上档 | 中档 | 下档 |
|---|---|---|---|
| SwB（两档，`key.rc7`） | 停止手动发射 | — | 请求摩擦轮和拨弹同时工作 |
| SwC（三档，`key.rc8`） | 有效中档→上档选择跟随 | 自由 | 明确拨入顺时针小陀螺 |

**SwB 上档仅撤销手动请求。** MiniPC 的 CMD01 发射请求仍可独立生效。SwD 急停、CMD04 停机和校准仍可阻止发射。SwA 巡逻和 SwD 急停的通道及判定保持原样。

- 跟随时，平移杆回中也会主动转动车头。前推时沿云台朝向平移，车头同时追随云台。回中平移减速沿用 3 m/s²。自由档保持云台坐标系平移，车头不主动对正。小陀螺维持约每秒一圈。
- 现用开关约定为上负、下正，SwC 中档为零。核对实车极性时应隔离执行机构、禁用自主指令，只观察上板 `key.rc7`、`key.rc8`。切勿以 SwB 上档代替急停。
- 下板以编码器 148 为正前方，正角表示云台偏左。跟随死区为 ±2°，角速度上限 3 rad/s，角加速度上限 8 rad/s²。退出跟随或进入死区后清除积分。切换档位时保留角速度缓变。
- SwA 或 PC 接管（含零速）锁住自动跟随。停车、静默、200 ms 超时或关闭 SwA 后继续保持。关闭巡逻、无新鲜 PC 速度且遥控有效时，重新从中档拨到上档。上电、校准、急停和失联恢复后也要重新选择手动旋转。实体遥控帧丢失保护触发，或超过 100 ms 没收到新帧，上板撤销手动发射和 SwC 旋转请求。下板在 yaw 使能无效、反馈过期时退出跟随。
- 上板看 `board_diag.rotation_mode` 和 `board_diag.follow_hold`。下板看 `lower_diag.omega_source`、斜坡后 `lower_diag.omega_applied`、`chassis_follow_enabled`、`chassis_motion.theta`、`chassis_motion.chassis_target_omega` 和 `lower_diag.feedback_age_ms[4]`，角度单位为度，角速度单位为 rad/s。

## 工程与双板目标

- 工程：`MDK-ARM/dual_board.uvprojx`，分别选择 `UPPER` 和 `LOWER` 编译、烧录。
- 旧单板工程 `FINAL-2026.uvprojx` 已删除（其历史版本见 git 首个提交）；`BOARD_SINGLE`/`BOARD_ROLE=0` 分支仍保留在源码中，但不再有对应工程，改动需保证其可编译。
- 上板 `remote_control.c` 从接收机读取 SwB 和 SwC。VTM 帧只更新自身携带的字段，无法延长实体开关的有效期。
- 下板 `Task/chassis_task.c` 每 1 ms 读取四轮和 yaw 反馈，计算跟随角速度与全向轮目标。四轮速度环增益和电机映射保持原设置。
- 撤回上一版新增的中立 500ms 解锁、模式 0 停机、VTM 合并/强制在线、所有电机与 IMU 就绪门槛、pitch 相对角参考，以及额外 PID 清零等改动。
- 原单板工程的调试设置与 FreeRTOS 文件改动已并入双板工程的两个 Target，不再单独维护。

## 接线与执行位置

| 项目 | 上板 | 下板 |
|---|---|---|
| 接收机 | 保持原接口 USART3 | 不接收机 |
| CAN1 | 共享总线上的 pitch、摩擦轮、拨弹由上板控制，同时连接下板 CAN1 | 接收板间命令、转发 CAN2 电机反馈 |
| CAN2 | 不接本方案下板电机 | 四个底盘电机和 yaw |
| 控制算法 | 原云台、发射、IMU 任务；读取原遥控/VTM 数据 | 原底盘 PID 任务每 1ms 使用本地 CAN2 转速和 yaw 编码器，执行上板转发的 yaw 电流 |

上板与下板 CAN1 的 H/H、L/L 对接并共地。上下板 CAN2 不互连。
上板必须随云台运动，原云台任务继续使用上板自身 IMU。
CAN1 共享总线只允许上板发送电机控制帧，避免两块板互相覆盖。

| 总线 | 电机反馈 ID | 原电机控制帧 |
|---|---|---|
| CAN1 | 摩擦轮 0x201、0x202，拨弹 0x203 | 0x200 的第 1、2、3 槽 |
| CAN1 | pitch 0x207 | 0x1FE 第 3 槽 |
| 下板 CAN2 | 底盘 0x201–0x204 | 0x200 第 1–4 槽 |
| 下板 CAN2 | yaw 0x205 | 0x1FE 第 1 槽 |

拨弹 C610 ID 3 与底盘 ID 3 在不同总线上，不冲突，不用改号。

## 烧录

需要 Keil MDK 5、ARM Compiler 5、STM32F4xx DFP 2.8.0；芯片 STM32F407IGHx。

1. 经授权后隔离执行器、整车禁能，停止上位机下发，核对当前配套 HEX 哈希。
2. 使用配套的 `firmware/LOWER.hex` 更新下板。
3. 使用配套的 `firmware/UPPER.hex` 更新上板。
4. 两板均校验通过后保持执行器隔离，按 [v5 验收顺序](docs/PC速度链路-v5.md) 核对通信和保护。

也可在根目录执行 `scripts/build_dual_board.ps1`，只编译并复制，不自动烧录：
`firmware/UPPER.hex` 给上板，`firmware/LOWER.hex` 给下板。

**本版板间通信协议为 v5，需要成对使用上下板固件。**
不要把同一份 HEX 烧到两块板。

## 遥控与 Watch

手动旋转按文首的 SwC 重选规则执行。遥控字节解码和通道定义保持原样。已根据实测将双板底盘前进速度取自 ch1 正方向、横移取自 ch0；这发生在解码后的速度坐标映射处，不改变接收机通道数据。
原代码中 `rc_ctrl.rc.ch[6]` 是有符号通道值，可以是 -1；Watch 十六进制的 `0xFFFF` 就是 short 的 -1。
原有转换函数将负通道值映射为 `key.sw=1`，非负值映射为 `key.sw=0`。
因此观察原程序的 **0/1 模式变化应添加 `key.sw`**，不能把原始 ch6 强行改成 0/1 来修复显示。

在 Keil Debug 模式下勾选 **View → Periodic Window Update**，使 Watch 在 Run 时周期刷新。
若不勾选，Stop 后才刷新是界面行为，不表示遥控接收中断停止。这个设置不通过修改固件实现。

`board_armed` 只作兼容调试指示：
上板表示近期收到了原遥控/VTM 数据，下板表示近期收到了有效且启用的底盘操作快照，
不再是需要另外解锁的状态机，也不再等待全部电机反馈或 IMU 温度。

`board_rx_count` 是有效板间数据累计数，`board_tx_fail_count` 是发送邮箱未排入的累计数。
`board_remote_motor_mask` 的 bit0–4 对应下板底盘 1–4 和 yaw 是否有近期反馈，仅用于排查，不作为全车使能门槛。

### 下板控制数据始终为 0 时

两板都上电并 Run，在各自 Keil Watch 添加 `board_diag` 并展开。
本诊断不改变协议版本、使能条件、遥控映射或控制器参数；CAN1 接收读取失败时直接丢弃，避免处理未初始化数据。

| 字段 | 含义与预期 |
|---|---|
| `role` | 上板必须为1，下板必须为2；用来核对实际运行固件角色 |
| `protocol_version` | 两板均应为5 |
| `poll_count` | 板间任务执行次数，运行时应持续增加 |
| `chassis_tx_queued_count` | 上板0x320成功排入发送邮箱的次数；不表示对端已收到 |
| `can1_rx_count` | CAN1成功从接收FIFO读取的全部报文数，尚未做协议校验 |
| `last_can1_id` | 最近成功读取的CAN1报文ID，建议十六进制观察 |
| `can1_invalid_frame_count` | 非标准8字节数据帧计数 |
| `can1_rx_error_count` | HAL读取CAN1接收FIFO失败的次数 |
| `chassis_frame_count` | 下板收到0x320标准8字节数据帧的次数，包括协议校验失败的帧 |
| `chassis_rx_version` | 下板最近收到0x320帧中的版本字段，应为5 |
| `chassis_reject_reason` | 最近0x320帧处理结果：0接受、1版本错、2校验错、3通道越界、4序号未前进；只有帧计数非零时才有意义 |
| `can1_esr` | 每次板间任务采样的CAN1 ESR原值，保留十六进制值用于后续诊断 |
| `can1_hal_error` | 每次板间任务采样的HAL累计错误码；不能单独当作当前故障判据 |

下板`can1_rx_count`始终0，需继续查上板是否发送、CAN1物理链路、控制器状态及接收中断；
若该数增长但`chassis_frame_count`为0，则CAN1在收数据，却没收到0x320控制帧。
若`chassis_frame_count`增长而有效计数`board_chassis_rx_count`不增长，根据拒收原因区分固件版本、校验、通道或序号问题。
调试时保持另一块板运行；暂停上板会让下板约100ms后停止输出，但不会把已累计的接收计数清零。

### 收到指令但下板电机不动作，或进入 Debug 后才恢复

下板新增只读诊断`lower_diag`，需要下载包含该变量的LOWER版本；上板固件、协议3、遥控映射和电机控制参数不变。
诊断字段本身只读，不解除yaw保护、不强行发送非零测试指令。运行期CAN故障恢复见下一节。
CAN2读取失败或非标准8字节数据帧直接丢弃并计数，避免拿无效反馈更新电机数据。

| 字段 | 含义 |
|---|---|
| `chassis_loop_count` | 实际底盘任务循环次数；持续增加才说明任务在执行 |
| `ch0`、`ch1`、`mode` | 底盘任务实际采用的操作快照；手动模式mode=0，摇杆回中约1024 |
| `motion_enabled`、`yaw_enabled` | 最近板间任务采样的底盘/yaw通信使能；两者独立 |
| `chassis_command[4]` | 限制通信使能后，最近请求发往CAN2的四轮指令；邮箱失败时仍保留请求值 |
| `yaw_received`、`yaw_command` | 最近收到的上板yaw指令，以及下板最终请求发送的yaw指令 |
| `can2_rx_count`、`last_can2_id` | CAN2成功读取的全部帧次数及最近ID |
| `motor_rx_count[5]` | 底盘ID1–4和yaw五路有效电机反馈累计次数 |
| `can2_tx_queued_count`、`can2_tx_fail_count` | CAN2成功排入邮箱/未排入次数；入队不代表总线发送完成或收到ACK |
| `can2_rx_error_count`、`can2_invalid_frame_count` | CAN2读取失败/帧格式无效次数 |
| `can2_state`、`can2_error` | HAL状态和累计错误码；正常已启动CAN的HAL状态为2(LISTENING) |
| `can2_mcr`、`can2_msr`、`can2_tsr`、`can2_esr` | 每毫秒板间任务采样的CAN2控制/状态/发送/错误寄存器，保留十六进制用于诊断 |

`ESR=0`不能单独证明CAN2在发送或电机已收到指令；必须结合任务、指令值、HAL状态、发送寄存器和反馈判断。
状态是在采样时取得，不能用进入Debug并复位之后的正常值，证明复位前无故障。

当前LOWER保存的Keil设置启用了Update Flash Before Debugging、Load Application at Startup及Run to main()，
因此进入Debug可能重新下载并改变复位/执行时序；Run to main()只是运行到main并暂停，不代表独立上电自动运行已经验证。
若“平时不动、进Debug再Run就恢复”，先在摇杆回中、发射关闭时对比：
不进入Debug，只按下板硬件RESET能否恢复；再检查Flash Download中的Reset and Run、正常下载的目标是否为LOWER、
以及移除调试器供电后的真实冷启动行为。还未通过这些实机检查前，不认定是CAN初始化时序、BOOT配置或下载设置中的某一项。
参考：[Keil Debug执行顺序](https://www.keil.com/support/man/docs/uv4cl/uv4cl_dg_debug.htm)。

### 运行中CAN离线后的恢复

以下至“CAN1 协议版本 5”前为历史调试记录。旧记录中的协议 3、单板刷新建议和哈希不适用于当前配套固件。

再次失控的实机记录：上板role=1、board_armed=1、遥控和板间任务计数仍增长，但CAN1 ESR=0x00F80007，Bus-Off位为1。
这说明输入/任务仍在运行，CAN1已因通信错误离线。无法仅凭该快照确定接线、节点、同ID发送、终端、供电等哪一项触发错误。

双板角色在`board_link_poll()`逐毫秒服务CAN1/CAN2，原单板路径不启用该恢复。
保持现有波特率、滤波分配及AutoBusOff设置；UPPER CAN1现开启自动重发并配套10ms待发帧取消期限，CAN2及其他角色的自动重发设置保持原值。按RM0090的软件恢复要求，申请进入初始化、等待INAK、清除INRQ并等待硬件恢复。
该状态机不调用阻塞等待、不重置CAN1共享滤波块；首先申请取消三个发送邮箱，恢复过程中拒绝新帧，等所有旧请求退出邮箱且接收通知成功恢复后，才允许发送新生成的指令。
CAN启动超时导致的HAL错误状态，或已初始化但仍停在初始化模式的控制器，也由该路径完成启动及接收通知恢复。
恢复不能绕过既有遥控/板间超时、不能清除yaw故障锁定，不能自动修复持续存在的物理总线错误。
恢复后，新鲜有效的遥控/板间指令会继续控制电机；验证前应摇杆回中、发射关闭。

Watch展开`board_diag.can1`、`board_diag.can2`：

| 字段 | 含义 |
|---|---|
| `busoff_count` | 本次上电检测到的独立Bus-Off次数，不是每轮重复累加 |
| `start_retry_count` | CAN初次启动失败后开始恢复的次数 |
| `recovered_count` | 完成恢复、允许新指令进入邮箱的次数 |
| `stage` | 0正常，1等待初始化确认/取消请求，2等待总线和邮箱恢复 |
| `last_error_esr`、`last_hal_error` | 最近一次开始恢复时的硬件状态/HAL错误，恢复后保留 |
| `abort_fail_count`、`notify_fail_count` | 取消请求或恢复接收通知失败次数 |

`stage`长期非0表示恢复条件尚未满足，不能直接认定已修好；`busoff_count`持续增长也说明触发错误的原因仍在。
恢复功能加入上下板共用传输层，本次需要更新UPPER和LOWER两块板，并核对运行角色分别为1、2；协议仍为3。
参考：[ST RM0090 bxCAN Bus-Off软件恢复](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)。

## 本次底盘抽动修正

版本 2 在上板按 1ms 计算底盘 PID，但下板转速反馈约每 20ms 才回传一次，电流约每 10ms 才更新。
这种远程闭环改变了原控制器的时序，即使 PID 参数没改，也可能导致振荡。

版本 3 将原 `CHASSIS_TASK` 放到下板，每 1ms 直接读取 `motor_chassis_can2[]` 并发送 CAN2 四轮电流。
上板不再运行底盘 PID、不再发送四轮电流，下板板间任务也不再重复发送底盘电流。
CAN1 只传下板需要的原操作字段，约每 10ms 更新一次；期间下板仍逐毫秒处理新的本地电机反馈。
yaw电流独立按2ms转发，不需要等待底盘输入帧凑组；电机输出方向保持原值，上板yaw调试增益单独放在`control_config.h`。
上板yaw速度符号由同步方向记录核对：旧设置-1实测`last_rate_direction=2`，确认与角度变化反向，现改为`YAW_RATE_SIGN=+1`；原IMU解算和pitch速度反馈不变。

## 云台朝向与 yaw 摆动修正

2026-12-24 双板标定。云台对准车头时，上板收到的 Yaw 编码器值为 `0x0094`（148）。俯视向左转约 90° 后为 `0x0883`（2179），相差 2031 个计数，约 +89.25°。下板在 `User/control_config.h` 中采用 `CHASSIS_YAW_ZERO_ECD=148`、`CHASSIS_YAW_ECD_SIGN=+1`。编码器每圈 8192 个计数，按最近半圈计算相对角。单板旧零位不变。

右摇杆前推时底盘沿云台前方平移。满足条件时 SwC 中档拨到上档开启车头跟随。上位机 CMD05 速度默认使用车体系，需要云台系时发送 CMD08，数据为 1。下板逻辑轮位依次为左前、右前、左后、右后，分别对应电机 ID 4、3、1、2。

全向轮解算采用老工程的 45° 投影和四轮同号自转，按现车轮位排列。2026-12-24 实车反馈显示，候选版单开 SwB 时的电机组合会使车向前行驶。据此将该组合分配给前进。按 CAN 电机 ID 1、2、3、4 排列，正前方前进的轮速目标为 `+ − − +`，左移为 `+ + − −`，顺时针小陀螺为 `+ + + +`。此处的符号表示转子目标速度，制动时电流可反向。实车首次复核请架空四轮，分别确认平移、横移、自转方向。

核验角度时关闭巡逻，将 SwC 置于中档。下板输入有效且 yaw 反馈持续更新时，可查看 `chassis_motion.now_ecd` 和 `chassis_motion.theta`。对正、左转、右转约 90° 时应分别接近 0°、+90°、−90°。急停期间底盘任务可能跳过角度更新，原始编码器数据应从 CAN 反馈查看。

yaw 原代码在±180°跨界后先改写目标角，再硬钳回±180°，可能让目标差分出现一整圈跳变。
上板改用连续 yaw 测量、最近目标角表示；上电/切模式/校准恢复时同步 SMC 目标历史。
修正500ms启动等待后的任务追赶突发。用户记录：yaw曾短暂运动后触发超速保护，触发速度约-230.8°/s、误差约-5.35°；静止后约0.037°/s。
2026-11-14按实机“速度太慢”的反馈提高上板yaw响应：J=0.8、K=120、c=8（此前调试值c=4，原单板c=15），epsilon=0.8保留。
目标静止时的位置项系数从384提高为768，速度项系数从99.2变为102.4；这些是控制系数，不代表实车响应已完成验证。
原单板yaw、pitch、底盘PID参数均不因这项修改改变。
`YAW_OUTPUT_LIMIT`从±4000恢复为SMC原输出范围±16384指令单位，取消调试时额外施加的低输出上限；指令单位不是安培。
取消此前对yaw最终输出每毫秒120单位的斜率限制：从+16384降到零要约137ms，可能在控制器要求制动后仍保留旧方向输出。
保留误差0.15°、角速度1.5°/s以内的静止死区。pitch原输出限速保持不变。

上板手动yaw采用速率指令：左摇杆满杆目标进一步从90°/s提高至120°/s（`YAW_RC_MAX_RATE_DPS`），输入归一化后限在±1，不随接收机端点越界提高速度。
原摇杆方向和20通道单位死区保留；只改变解析之后的yaw控制，不改变遥控器解码、模式开关或pitch映射。
使用实际毫秒差积分目标角，同一毫秒的追赶循环不重复加角度，超过5ms的间断只补1ms，避免调试恢复后积累突转。
摇杆有效时目标允许领先当前角度30°（此前8°），防止无法运动时无限积累目标；限位修正同步移动目标差分历史，避免把参考修正算成瞬时大角速度。
从回中开始拨动时以当前角度为基准；松杆回中时只锁定一次当前角度并同步SMC历史，后续保持该参考值以产生抗扰纠偏，而不是每轮将参考跟随测量。
120°/s是满杆目标角的变化率，不是实际机械转速保证；松杆保持仍保留，尚未完成本轮实车调参。

`YAW_MOTION_GUARD_ENABLE`当前为0，按用户要求关闭此前的超速/跟踪误差锁停，不再因180°/s、45°和50ms这些调试阈值使yaw转一下就停。
改为1可重新启用原阈值锁停；锁定后仍按原模式切换/上板复位清除，遥控输入恢复不自动清除。
非有限数检查、遥控/板间断流停机和校准停机继续生效；故障隔离保持分轴处理，不让yaw异常连带关闭pitch。

上板Watch添加`yaw_diag`并展开：`target_deg`/`measured_deg`/`error_deg`是角度，`gyro_z_dps`是未经符号修正的Z轴速度，
`rate_dps`/`target_rate_dps`是控制器使用的滤波反馈/目标角速度，
`raw_output`是原SMC输出，`output`是限幅、死区和故障保护后的最终指令。
`fault`为0正常、3控制计算存在非有限数；1持续超速、2持续大角度跟踪误差仅在`YAW_MOTION_GUARD_ENABLE=1`时产生。
`fault_error_deg`、`fault_rate_dps`、`fault_raw_output`保留首次触发时的数据，不会被停机后的正常数据覆盖。

新增同一时间窗口的方向观察，仅记录、不修改控制符号，也不作为使能门槛：
`angle_rate_dps`是连续yaw角在约20ms窗口的实际变化率，`gyro_mean_dps`是同一窗口修正符号后的原始gyro积分均值。
窗口内两者绝对值均至少10°/s时，`rate_direction`为1同向、2反向；低速、静止或采样不足为0。
`last_rate_direction`及`last_angle_rate_dps`/`last_gyro_mean_dps`保留最近一次有效运动比较，停住后仍可暂停读取。
切模式、校准、输入断流、无效数据或超过10ms的采样间断会重建观察窗口，避免把调试暂停后的角差当作实际转速。
`fault_angle_rate_dps`、`fault_gyro_mean_dps`、`fault_rate_direction`记录故障时最近完成窗口的比较结果，窗口最多约20ms前完成，并非逐毫秒角度差分。

方向未核对前，先断开yaw电机动力并保留上板与接收机供电，手动转动云台小角度，读取停转后保留的`last_rate_direction`。
结果2说明当前速度符号与yaw角变化反向，仍需进一步确认；结果0说明没有足够有效运动数据。结果1只能验证测量符号一致，不能证明电机输出极性或闭环增益正确。

上板实测Roll约-1.56°、Pitch约-0.73°，接近水平。先前手动Watch得到的符号判断未被同步记录支持：
在-1设置下，用户截图`last_rate_direction=2`，并再次以约-234.8°/s反馈触发超速保护。
现将速度反馈恢复为`YAW_RATE_SIGN=+1`，`YAW_OUTPUT_SIGN=+1`保留原电机输出方向。
更新后有效运动窗口应为方向1；这不能单独证明电机输出极性和闭环稳定性正确，仍需小幅验证，不能照搬到其他安装。
本次修改不代表已完成实车SMC调参。板间协议仍为3；仅yaw修改不要求更新下板，但包含运行期CAN恢复功能的当前版本需要按恢复一节同时更新上下板。

底盘保持原1ms本地反馈闭环和PID增益，以及1.5m/s²线速度、8rad/s²角速度的目标缓变。
当前LOWER增加底盘专用抗积分饱和、单轮目标过零清旧积分、跟随进入死区/退出时清积分，修正持续误差后换向仍保留旧驱动力的问题。
遥控轴在±20死区外连续映射，按实测±783作对称端点并限幅；原限速满杆目标为783/660≈1.186m/s，前后/左右实际端点仍需实测核对。当前默认 `CHASSIS_SPEED_UNLIMITED=1`、`CHASSIS_SPEED_LIMIT_MPS=2.0f`：满杆目标 2.0 m/s 并旁路下板功率缩放（见[底盘解除限速实测](docs/底盘解除限速实测.md)）；恢复原限速把 `CHASSIS_SPEED_UNLIMITED` 改为 0。
正常回中先完成目标减速，再闭环制动；四轮电机轴速度均低于1rad/s，或目标归零后制动达到300ms，退出闭环并清积分。退出后保持零输出，只有新运动指令能恢复，防止轮速扰动反复重启制动；遥控/板间断流仍立即发零。
单轮反馈未出现或超过原100ms超时，仅该轮发零并清积分，新反馈恢复后继续控制，不新增全车上线解锁条件。
下板Watch观察`lower_diag.feedback_age_ms[5]`（前四轮及yaw，未收到为0xFFFFFFFF）、`stale_wheel_mask`（前四轮位图）、`wheel_saturation_count[4]`（输出达到上限的循环累计次数）和`braking`（正常停车闭环阶段）。
本轮停车保持修正需更新LOWER；读取新增摩擦轮反馈年龄和发射帧发送诊断需更新UPPER。协议仍为3，yaw/pitch/发射控制和通用PID算法不因本轮修复改变。详见`docs/chassis-fix.md`及`docs/esc-followup.md`。
持续前推仍走走停停的现场跟进：LOWER新增`lower_diag.diagnostic_version=1`及输入掉使能次数/原因、反馈超时次数/最大间隔、输出换向次数等持久记录。此版不改控制参数或超时逻辑，仅需更新LOWER，验证步骤和字段解释见`docs/chassis-stutter-diagnostic.md`；当前尚未确认实车顿挫根因。
随后实机记录确认有效板间输入曾超时94次、最大有效帧间隔410ms。UPPER CAN1现启用硬件自动重发，到期0x320优先于yaw入队，并对三邮箱待发指令增加10ms取消期限；协议和控制增益不变。本轮仅需更新UPPER，LOWER固件保持当前诊断版。直接停顿路径已确认，修复后实车效果仍待验证，详见`docs/can1-chassis-input-fix.md`。
SwC 下档开启小陀螺，平移缓变在坐标变换前完成。自旋目标为 −6.283 rad/s，保留原有全向轮解算和通信保护。详见 [小陀螺行进](docs/spin-moving.md)。
调试可观察上板 `gimbal.measured_yaw`、`gimbal.target_yaw`、`gimbal.yaw_error`、`gimbal.yaw_output`，
下板 `chassis_motion.now_ecd`（原始编码器，建议十进制）和 `chassis_motion.theta`（相对角，度）。
转到正前方时theta应接近0；逆时针约90°时theta应接近+90°。

## CAN1 协议版本 5

0x320 和 0x321 保留 10 ms、2 ms 的周期。0x32F 每 20 ms 上报，下板优先排队，0x324 的转发与其错开。自主通路使用 0x323 配对，0x325–328 负责协商、会话和校时。原独立 0x322 只用于非自主 PC 速度。详见[帧定义](docs/板间CAN协议.md)。

上板查看 `board_diag.status_rx`、`status_max_gap_ms` 和 `status_timeouts`。下板查看 `status_queued`、`status_busy`、`status_tx_ok` 和 `status_expired`。两板查看 `nav_diag`，按会话、USB 时刻和序号关联。两路通信保护仍为 100 ms，CMD05 有效期仍为 200 ms。

## 上位机通信协议联调分支

`test/serial-protocol` 使用上板USB CDC实现 `AA 55 CMD LEN DATA SUM8`，支持CMD01角度修正/开火、CMD02裁判查询、CMD03相对开机朝向查询、CMD04全车输出急停。上位机开火请求 200 ms 超时。ZoneIsOurs暂为false；字段定义、原文示例纠错、软件验证边界和主机工具见 [联调说明](docs/serial-protocol-integration.md)。开关映射见文首。

## 验证

`tests/run_protocol.py` 用 ARMCC 编译实际原遥控解析、CAN 路由和板间传输代码，在 Unicorn 中执行。
覆盖原单板路径、原 ch6/key.sw 映射、第三拨杆三段值、上下板发送权限、原操作字段完整传输、独立超时/序号/校验和邮箱重试。
测试还执行实际 `Task/chassis_task.c` 和原 `alg_pid.c`：20ms 内不注入新的 CAN1 输入，只逐毫秒改变 CAN2 速度反馈，检查每1ms都有对应电流输出，且使用原 PID 参数。
单元测试使用连续角度三角函数替身，正式 HEX 测试直接执行 CMSIS。验证四象限云台坐标变换、本地下板反馈执行时序、实际yaw任务跨±180°/切模式/校准恢复不产生差分尖峰，以及无效角度的恢复。
另覆盖yaw位置/速度项、实测yaw速度符号转换及制动输出符号、原16384输出范围、反向指令不保留旧方向输出。测试分别编译当前关闭运动锁停的上板，以及显式启用锁停的上板：前者验证高于旧速度/误差阈值持续一秒仍输出，后者验证持续计时、故障锁定与模式切换清除；两者均验证pitch独立控制及非有限数处理。
手动yaw回归覆盖满杆一秒120°目标、正反向端点限幅、同一毫秒追赶与调试间断、时钟回绕、30°目标领先限制及差分历史修正、松杆一次锁定和中心噪声/外部偏转后的恢复指令，并执行实际云台任务检查。
同步方向观察覆盖角度跨界、反向反馈、同一窗口往返、时钟回绕、停转保留及调试/采样间断恢复。
CAN恢复回归模拟Bus-Off、初始化确认、邮箱取消完成、接收通知失败及启动超时，检查恢复期间禁发、另一控制器继续工作、成功后只接收新发送请求；这些寄存器替身不验证真实物理总线恢复时序或ACK。
这些是程序行为检查，不是整车动力学、IMU标定或机械稳定性仿真。

```powershell
python -m pip install --target MDK-ARM/build/test_deps unicorn pyelftools
python tests/run_protocol.py
python tests/run_rotation_guard.py
python tests/run_pc_velocity.py
python tests/run_nav_sample.py --baseline ".\MDK-ARM\build\sample_v5\original"
python tests/run_nav_axf.py
python tests/run_can1_load.py
```

编译和模拟不能替代实机的电机方向、原控制器参数和机械行程验证。
