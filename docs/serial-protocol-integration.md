> 本文已由 [串口协议.md](串口协议.md) 取代，保留作历史记录。

# 上位机 AA55 协议联调

本功能在 `test/serial-protocol` 分支开发。底盘流畅行进及小陀螺行进的保存提交是 `70f229a`；随后合并远端新增的 `11.7.md`，基线为 `e859877`。

后续针对USB无设备、PCD READY/设备库SUSPENDED的现场记录，已修复PHY挂起/恢复时钟路径。该修复的固件校验值和实机验证步骤见 [USB枚举排查](usb-enumeration.md)；本文底部校验值对应首次协议实现版本。

## 接口和编码

上位机连接**上板 USB CDC 虚拟串口**。USART1/3/6 分别继续服务原图传、遥控、裁判系统，不分配给此协议。串口工具可填 115200；USB CDC 不以此设置改变 USB 传输速率。下板不处理该协议。

帧为 `AA 55 CMD LEN DATA SUM8`，SUM8 从 CMD 累加至 DATA 最后一字节，取低 8 位。所有数值显式小端编码：float32、int32、bool 单字节 0/1，无结构体填充。旧 `AA ... FF` 格式不再支持。

| CMD | 请求 DATA | 响应 DATA |
|---|---|---|
| 01 | yaw(float32)、pitch(float32)、fire_status(uint8)，LEN=9 | 空，LEN=0 |
| 02 | 空，LEN=0 | health(int32)、fire_number(int32)、heat(float32)、ZoneIsOurs(uint8)、Stop(uint8)，LEN=14 |
| 03 | 空，LEN=0 | target(float32)、fire_status(uint8)，LEN=5 |
| 04 | stop(uint8)，LEN=1 | 无回传 |
| 05 | vx(float32)、vy(float32)、wz(float32)，LEN=12 | result(uint8)，LEN=1 |
| 06 | 空，LEN=0 | 16 字节调试占位数据，LEN=16（正式字段待定，见下文） |
| 07 | mode(uint8)，LEN=1 | result(uint8)，LEN=1 |
| 09 | autonomy(uint8)，LEN=1 | result(uint8)，LEN=1 |
| 10 | 空，LEN=0 | gyro xyz(3×float32, rad/s)、accel xyz(3×float32, g)、yaw(float32, 度)、tick(uint32, ms)，LEN=32 |

CMD05/CMD06/CMD07 的语义与边界见后文新增章节；CMD01–04 的语义仍是本文原有约定。

用户已确认以下联调语义：

- yaw/pitch 是**度、相对当前控制目标的修正量**，正负号沿用原自瞄加角方向。每轴接受有限的 [-180,180]，机械俯仰限位仍由原云台代码执行。
- **键鼠模式已删除（HEAD ≥ 2026-11-21 commit，fw-del-keymouse）**：原 `key.sw=1` 键鼠档与鼠标左/右键映射不复存在，控制源只剩"遥控 / 上位机(CMD01)"。CMD01 在非遥控控制时即生效：仅当 SwD 急停或遥控 yaw 摇杆偏离中位（遥控器正在控制）时被忽略并清空，摇杆回中 / 急停解除后自动重新生效。收到 CMD01 不会绕过遥控在线、校准和急停门控。
- 同一修正量只消费一次；控制任务消费前收到多条 CMD01 时保留最新一条，不累加旧目标。手动鼠标模式会消费并丢弃角度修正，切回自瞄不会补执行旧角度。
- 自动开火仅在最近一次 CMD01 收到后 200ms 内有效；需要持续发送，建议 20–50Hz。查询和错误帧不会续期。超时只清除上位机自瞄/开火请求，不影响正常手动行进。它使能的是**整台发射机构**（摩擦轮+拨弹，见「开火语义」），不是单发脉冲。
- CMD02 health=裁判 `Robot_Status.HP`；fire_number=**剩余17mm弹量** `Robot_Remaining_Ammo.Booster_17mm`；heat=17mm当前裁判热量（转为 float32）。尚未收到相应裁判数据时数值默认0。
- ZoneIsOurs 的区域和裁判位映射尚未定义，**固定 false**，不能用于区域决策。
- Stop 仅按比赛阶段 `Game_Status.Stage_Enum != 4` 回传，与 CMD04 的锁存状态独立。未收到比赛阶段时默认 true；此字段不额外接管电机。裁判值为最近收到的缓存，当前不提供新鲜度字段。
- CMD03 target 是 IMU **实际测量**的 yaw 相对云台任务启动、500ms初始化等待后的首个有效姿态之差，单位度，范围 [-180,180]。不是控制目标角，也不是累计转圈数。USB重连或急停不会改变参考零点，重启控制板才会重新取参考。
- CMD03 fire_status 取发射任务的**发射机构使能** `shooter_control.shoot_flag`（摩擦轮与拨弹轮一起动作），不是弹丸实际离膛检测；SwD 急停、CMD04 锁存、校准或板间输入失效时为 false。它也反映键鼠/遥控手动开火的状态，细节见下文「开火语义」。
- CMD04 true 锁存全车电机输出停止：上板本地pitch/发射门控为零，通过现有 CAN1 禁用标志停止下板底盘与yaw。沿用现有周期、邮箱取消和断流保护，不新增CAN报文或改变协议版本3。USB断开/重连不会解除锁存；仅 CMD04 false 或控制板重启解除。释放时清除旧自瞄和开火请求，需新 CMD01 才能再次自动开火；原遥控有效且拨杆/摇杆仍有输入时，手动控制会恢复。
- CMD01空应答表示合法帧已处理，不表示电机已执行：急停锁存或手动模式下，仍应答，但不执行自瞄。CMD04不应答，CMD02的Stop也不是急停回读字段。

## 已纠正的原文示例

原协议示例的 -3.75 编码和校验有误。yaw=12.5、pitch=-3.75、fire=true 的正确报文：

```text
AA 55 01 09 00 00 48 41 00 00 70 C0 01 C4
```

原文 `00 00 78 C0` 实际是 -3.875；保留这组错误数据时校验应为 CC，原文 C9 不成立。固件按正确累加和校验，拒绝原文错误示例。

常用报文：

```text
查询裁判：AA 55 02 00 02
查询云台：AA 55 03 00 03
急停置位：AA 55 04 01 01 06
急停解除：AA 55 04 01 00 05
零修正、不开火：AA 55 01 09 00 00 00 00 00 00 00 00 00 0A
CMD01应答：AA 55 01 00 01
```

## 接收和发送行为

USB中断将数据复制至512字节环形缓冲区；任务在缓冲区重新用于下一包之前取得独立数据。支持拆包、粘包、噪声、错误长度/命令/校验后的重同步；错误帧不产生应答、不续期、不修改急停。半帧间隔超过50ms丢弃；排队超过200ms的接收数据不执行，防止暂停调试后追执行旧指令。

缓冲区溢出或USB重连清空半帧、待发送回复和自瞄/开火请求，保留急停锁存。回复队列64帧；BUSY保留队首，下一次任务唤醒重试；队满丢弃新回复并计数，急停仍执行。主机应限制请求速率并及时读取应答。

CDC发送复制到独立持久缓冲区，发送完成前不覆盖；断开状态/空类句柄不解引用。`pc_diag.tx_sent` 是USB栈接受发送的次数，不代表上位机已接收。

## 联调步骤

1. 烧录本分支的UPPER固件；LOWER可以保留之前已成功验证的小陀螺行进版本。板间协议仍为3，接线不变。若使用本分支两板HEX，也需分别确认下载校验成功。
2. 先用上板USB虚拟串口查询CMD02/03，确认长度、校验和字段。无裁判时应看到health/ammo/heat=0、Stop=true、ZoneIsOurs=false。
3. 先发送不带开火的零角度CMD01，检查固定空应答；然后在原右键自瞄模式下发送小角度修正，验证正负号、机械限位和“一包只修正一次”。
4. 用CMD04 true检查底盘、yaw、pitch、摩擦轮及拨弹输出均为零；USB拔插后仍停止。CMD04 false解除后，旧自瞄/自动开火不会恢复；另行检查原遥控控制恢复。
5. 最后验证持续CMD01和超过200ms不发送时的自动开火使能，检查 `pc_diag` 与上下板既有诊断；不要用原文带错误校验的报文判断接线故障。

附带主机客户端（需要Python；实时串口需先安装pyserial）：

```powershell
python scripts/serial_protocol_client.py --self-test
python -m pip install pyserial
python scripts/serial_protocol_client.py --port COM5 status
python scripts/serial_protocol_client.py --port COM5 attitude
python scripts/serial_protocol_client.py --port COM5 aim --yaw 1 --pitch 0
python scripts/serial_protocol_client.py --port COM5 stop
python scripts/serial_protocol_client.py --port COM5 release
```

`aim`默认不开火。`--fire`显式申请自动开火；`--count 20 --interval 0.05`（放在子命令前）可连续发送。持续发送非零修正会持续改变目标，不能把同一非零相对修正当作绝对角反复发送。

Watch推荐：`pc_diag`、`usb`、`motion.auto_fire_detect`、`shooter_control.shoot_flag`、`gimbal.target_yaw`、`board_diag`和`lower_diag.motion_enabled`。`shoot_flag` 是发射机构总使能（摩擦轮+拨弹），也是 CMD03 `fire_status` 的回传源。

## 软件验证

`tests/run_protocol.py`在ARM/Unicorn中执行实际串口解析、接收环形队列、回复队列、自瞄消费和发射入口，并回归原底盘/板间控制。覆盖正确示例、所有分割点、逐字节输入、单比特损坏、非法bool/NaN/Infinity、帧内重同步、字段字节序、时钟回绕、超时、急停/解除/重连、接收复制/溢出/过期和回复队满。

另执行实际 `usbd_cdc_if.c` 适配层，模拟USB栈与任务通知，检查断连/空类句柄、无任务句柄时接收重挂、接收源缓冲覆盖、发送BUSY重试与独立持久缓冲。USB CDC的物理枚举、真实USB栈BUSY/完成时序、实际裁判输入、整车制动延迟和电机响应仍需上述实机联调，软件测试不代表这些项目已完成。

本次记录：SINGLE 2207、UPPER 6727、UPPER_GUARD 5736、LOWER 20615，共35285个断言通过。测试桩编译仍有原有警告；正式UPPER/LOWER Keil工程均为0错误、0警告。Python客户端 `--self-test` 通过。

固件SHA256：

```text
UPPER.hex 71B67F9A80E1DCC6645364889C2A0E76117AE3E9207AF85090F8F8D0E0FB77B2
LOWER.hex 3BE5CBACDE31F2A29BDABC65DB6A0AD4BDDC1B8A9E571A47C89B9501B473AD15
```

## 底盘控制与模式（CMD05/CMD07）

### CMD05 底盘速度

请求 DATA 12 字节：`vx`、`vy`、`wz` 三个 float32 小端，单位 m/s、m/s、rad/s。

**实现方式不是直接下发电流或轮速。** 上板把 `vx/vy` 反解成**遥控通道原始值**，塞进每 10ms 一帧的 CAN1 `0x320` 快照的 `ch1/ch0`（`board_link.c` 的 `pc_channel_for_speed()`：中心 1024、死区 20、满量程 783），下板照原有遥控路径解释，死区、斜率、限幅全部照旧生效。`vx` 对应前进通道 `ch1`，`vy` 取反后对应左移通道 `ch0`，实际方向沿用下板既有标定。

由此带来三个上位机必须知道的后果：

- 有效最高速度受下板标定限制：`CHASSIS_RC_MAX_SPEED_MPS = 783/660 ≈ 1.186 m/s`。协议允许到 ±2.0，但超过 ≈1.186 的部分只会在通道上饱和，实车不会更快。
- 下板的死区与加速度斜率仍在链路里，速度是"请求值"而非闭环目标，阶跃响应会有斜坡和死区台阶。
- `wz` **不再被丢弃**：没有对应的摇杆通道，自 2026-11-28 起改由独立的 CAN1 `0x322` 角速度帧下发给下板（`wz`×1000 存为 int16，限幅 ±32 rad/s），下板在新鲜期内用它顶替小陀螺/跟随写入的 `chassis_target_omega`。`0x322` **只在 PC 速度新鲜期（200ms）内发，超时停发**——CAN1 已接近饱和，常发会挤掉下板的 `0x32F` 状态帧，停发后下板回落到小陀螺/跟随。`wz` 与 `vx/vy` 共用同一个 200ms 新鲜度：停止续发 CMD05 后 `wz` 也一并停止。

注入条件（全部满足才生效）：

- 最近一次 CMD05 在 200ms 内（与 CMD01 同用 `PC_COMMAND_TIMEOUT_MS`），超时自动回落遥控；
- 板间使能有效（未急停、输入在线）；急停瞬间不会把旧速度带进帧里；
- 两个遥控摇杆都在中位 ±20 计数以内，摇杆一动就由遥控接管（PC 让位）。

**底盘跟随已停用（2026-12-01）**：`key.btn_l` 与 `key.sw_estop` 同源自 ch9（同一通道同一判据），开跟随等于按急停，`board_motion_enabled()` 立刻返回 0、整车禁能；而 `board_link.c` 组 `0x320` 时 bit3（跟随位）**恒为 0**，下板永远收不到跟随请求。`chassis_task.c` 的 `rc_control()` 因此把 `chassis_follow_enabled` 固定为 0，`follow_pid` 只保留给主机单测。上位机不要把 `0x320` 的 bit3 当成可用功能位；需要跟随时应改用独立通道，并同时给 `0x320` 分配一个 flag 位。

应答 1 字节结果码：

| 码 | 含义 | 是否注入 |
|---|---|---|
| 0 | 已接受 | 是 |
| 1 | 超范围（\|vx\|或\|vy\|>2.0 m/s，或\|wz\|>10 rad/s） | 否 |
| 2 | 本平台不支持 PC 速度（SINGLE / LOWER 固件；UPPER 不会返回） | 否 |
| 3 | 急停锁存中 | 否 |

旧版"wz≠0 时结果码 4（已接受但 wz 被忽略）"已不存在：`wz` 现在经 `0x322` 真正下发，回码 0x00。非 UPPER 平台在校验通过后回 0x02，不再假装 0x00 已生效。

`vx/vy/wz` 任一为 NaN/Inf 时整帧按非法帧丢弃，**不回结果码**（计入 `pc_diag.format_errors`）。接受的 CMD05 会计入 `pc_diag.aim_commands`（历史命名如此，实际包含底盘速度命令，不要按名字理解）。

```text
vx=0.5, vy=0, wz=0：AA 55 05 0C 00 00 00 3F 00 00 00 00 00 00 00 00 50
应答（接受）：      AA 55 05 01 00 06
应答（急停）：      AA 55 05 01 03 09
```

### CMD07 模式切换

请求 DATA 1 字节模式号，模式枚举**以 `motion.h` 的 `PC_MODE_*` 为准**：

| 值 | 宏 | 含义 |
|---|---|---|
| 0 | `PC_MODE_PATROL` | 巡逻模式标记（上电默认） |
| 1 | `PC_MODE_MANUAL` | 手动模式标记 |

当前固件由遥控器 SwA 决定云台扫图，CMD07 不覆盖 SwA。顺时针目标角速度为 2.5 rad/s（约 143.2°/s），从静止升至目标速度约需 0.25 s。遥控失联、急停、校准或手动操作 yaw 摇杆时停止增加巡逻目标角。CMD01 的角度增量仍可与扫图叠加，单独跟踪时请关闭 SwA。

`PC_MODE_MAX = 1`，模式号 >1 返回 `01`（非法），不改变当前模式；合法返回 `00`。模式标记不掉电保存，USB 重连保留，控制板重启回到 0。

```text
切手动：AA 55 07 01 01 09
应答：  AA 55 07 01 00 08
非法：  AA 55 07 01 02 0A → 应答 AA 55 07 01 01 09
```

## CMD06 底盘反馈（调试占位）

请求 LEN=0，应答 LEN=16（总帧 21 字节，走 64 帧深的 reply 队列；协议里最长的一帧是 CMD10 的 37 字节，即 `PC_REPLY_MAX`）。**当前 16 字节 DATA 是调试占位，不是正式底盘反馈**：正式字段（实际 vx/vy/wz、轮速等）尚未定义，上位机不要在联调之外依赖它。

| 偏移 | 内容 | 说明 |
|---|---|---|
| 0–3 | `ch6` 原始通道值（float32 强转） | 调试用，不是速度 |
| 4–7 | `ch7` 原始通道值 | 同上 |
| 8–11 | `ch8` 原始通道值 | 同上 |
| 12 | 状态字节 | 0x02=急停锁存（`PC_CHASSIS_STATE_ESTOP`，优先）；0x01=遥控接管中（`PC_CHASSIS_STATE_RC_TAKEOVER`，底盘摇杆 ch0/ch1 偏离中位死区，仅上板/单板可判）；0xFF=其余（`PC_CHASSIS_STATE_UNKNOWN`，自主/无输入）。当前实现**从不返回"正常"码** |
| 13 | 0x40 | 固定为 `PC_VELOCITY_FEEDBACK_INVALID`，明示速度反馈无效 |
| 14 | ch9 符号 | 1=`ch9>0`，2=`ch9≤0` |
| 15 | 0 | 保留，恒 0 |

`pc_stop_active()` 为真时第 12 字节为 0x02，否则 0xFF；也就是这一帧只用于确认急停状态与通道映射，不能当作速度回读。

```text
查询：AA 55 06 00 06
应答：AA 55 06 10 + 16 字节 DATA + SUM（SUM 从 0x06 累加至 DATA[15]）
```

## 开火语义（shoot_flag）

发射任务只有一个开关 `shooter_control.shoot_flag`，语义是**发射机构使能**：置位后摩擦轮与拨弹轮**一起**进入闭环（`CAN_cmd_shoot()` 同时下发三路电流），不是一个只转摩擦轮的标志。不存在独立的"扳机/供弹"标志。

使能来源（**键鼠行已删除，HEAD ≥ 2026-11-21 commit**）：

| 档位 | 来源 | 说明 |
|---|---|---|
| 遥控 | SwC（ch8，`key.sw_friction`） | 拨上即摩擦轮+拨弹同时工作 |
| 上位机 | CMD01 fire_status | 经 `pc_fire_requested()` 请求射击，与 SwC 并联生效 |

上位机相关链路：

- CMD01 的 `fire_status` 写入 `usb.auto_fire_flag`，经 `pc_fire_requested()`（含急停锁存、200ms 时效、`command_seen` 判断）与 SwC 并联决定 `shoot_flag`。也就是说 CMD01 是"整台发射机构启停"，不是单发脉冲。
- 键鼠模式删除后，原"右键按住才让 CMD01 开火"的门控不复存在：CMD01 开火在任何档位都生效（急停/校准/锁存除外），SwC 是并联的持续开火总开关。
- CMD03 回传的 `fire_status` 与 `shoot_flag` 同源：任务每周期 `pc_note_fire(shooter_control.shoot_flag)`，应答时再与急停锁存做与运算，因此它就是"发射机构是否在工作"。
- 清零来源（任一成立即 `shoot_flag=0`，摩擦轮与拨弹一起停）：SwD 急停 `rc_estop`、CMD04 急停锁存、校准中（`calibrate.flag`）、上板输入失效（`board_motion_enabled()` 为假）。

热控保护：`HeatPredict_ComputeSafeFireRate()` 把目标射速压到 0 时，固件会清拨弹 PID 积分并直接输出 0（`trigger_output=0`），避免残留积分把电流顶在输出上限、抵消停射。此时摩擦轮仍在闭环——`shoot_flag` 不变，只是不供弹。

已知缺口：遥控档位没有独立扳机通道，SwC 一拨上就是"摩擦轮+拨弹同时工作"，操作手需自行控制弹药与热量。

## 校验与边界

- **SUM8**：从 CMD 累加至 DATA 最后一字节，8 位回绕（`frame_sum()` 遍历 `[2, 4+LEN)`），不覆盖帧头 `AA 55`。组帧与校验共用同一函数，不存在两处公式漂移。
- **接收上限**：`PC_MAX_DATA = 12`，单帧最长 17 字节（12+5）。LEN 与命令不符（CMD01 必须 9、CMD05 必须 12、CMD04/07/08/09 必须 1、CMD10 必须 0、CMD02/03/06 必须 0）直接判非法并丢 1 字节重同步。
- **应答上限**：`PC_REPLY_MAX = 37`（CMD10 的 32B DATA +5B 开销；CMD06 的 16B DATA 只占 21 字节），队列深 64；队满丢新帧并计 `pc_diag.tx_dropped`，急停等动作仍照常执行。
- **200ms 有效期**：① CMD01 的角度/开火请求 200ms 后自动失效（`pc_diag.command_timeouts`）；② 接收环形缓冲中排队超过 200ms 的数据整段丢弃不执行（`pc_diag.rx_expired`）；③ CMD05 速度注入的新鲜度同为 200ms。
- **50ms 半帧超时**：残帧等待超过 50ms 即丢弃并重新找帧头（`pc_diag.partial_timeouts`）。
- **接收环形缓冲 512 字节**：溢出会置 `reset_pending`，清半帧、待发回复和自瞄/开火请求，但**保留急停锁存**（`pc_diag.rx_overflows`）。
- 长度校验先于校验和：LEN 非法不消耗整帧，只丢 1 字节继续同步，因此坏帧后能自动与下一帧对齐。

## 文档-代码差异已修正

1. 原文只覆盖 CMD01–04，缺 CMD05/06/07 三命令——已按 `request_length()`/`dispatch()` 补齐请求长度、应答长度和语义。
2. 原文 CMD03 `fire_status` 只说"发射使能"，未说明它到底取哪个标志、什么条件清零——现明确为 `shooter_control.shoot_flag`（发射机构总使能），并列出 SwD 急停/CMD04/校准/板间断流四路清零。
3. 原文 Watch 建议里列出 `shoot_flag` 但未说明语义，容易被理解成"摩擦轮在转"——现已注明它是发射机构总使能，且就是 CMD03 `fire_status` 的回传源。
4. 原文未提 CMD06 的 16 字节 DATA 是调试占位，易被误认为速度回读——已如实记录 `data[12..15]` 的真实取值（含 0x40 无效标志、ch9 符号 1/2、恒 0 保留字节）。
5. 原文未说明 CMD05 的 `wz` 状态——2026-11-28 起 `wz` 已通过独立的 `0x322` 角速度帧真正下发（回码 0x00），且只在 PC 速度新鲜期内发、超时停发；早先"仅校验且被忽略（结果码 4）"的描述已作废。
6. 原文未说明 CMD05 是"反解成遥控通道注入 0x320"而非直接给电流，也未说明由此带来的 ≈1.186 m/s 实际速度上限与摇杆优先——已补。
7. 原文未列 CMD05 的结果码全集（0=接受、1=超范围、2=本平台不支持 PC 速度、3=急停锁存，NaN/Inf 不回码，CMD05 计入 `aim_commands`）——已补。
8. 原文未说明 CMD07 的模式枚举与掉电/重连行为——已按 `PC_MODE_*` 补全（0 巡逻 / 1 手动，重连保持、重启复位）。
9. SwC 语义由"摩擦轮开关"更正为"发射机构总开关"（摩擦轮 + 拨弹轮一起动作）。此前源码注释写作"摩擦轮"，属注释错误，代码行为一直是同时驱动两者；文档按更正后的语义描述，并补上热控压射速到 0 时清拨弹积分的新保护。

更新时间：2026-11-21（2026-12-01 修订：应答缓冲 37/64、CMD05 wz 与结果码、CMD09/CMD10 长度、底盘跟随停用）
