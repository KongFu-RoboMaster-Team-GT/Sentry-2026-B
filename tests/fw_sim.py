#!/usr/bin/env python3
"""电控（下位机）模拟器：把固件的串口协议 + 全向轮底盘模型挂到一个 pty 上。

为什么不是 QEMU：本项目 MCU 是 STM32F407，而 QEMU 不模拟 USB OTG FS，也不模拟 bxCAN，
真把固件跑在 qemu-system-arm 里，串口和底盘通路都不存在 —— 接了也没东西可测。
所以这里按 `电控-fw-build/User/PC/motion.c` 与 `Task/chassis_task.c` 的**逐条语义**
实现一个设备级模拟器：帧格式、命令、结果码、量程、门控都与固件一致，
底盘用同一套全向轮逆解 + 一阶轮速响应，IMU 由积分位姿合成。

用法：
    python3 fw_sim.py --selftest                   # 只跑模型自测（不需要 pty，Windows 也行）
    python3 fw_sim.py --link /tmp/ttyRM.link        # 把 pty 从设备路径写进文件
    python3 fw_sim.py --link-json /tmp/fw.json      # 同上，json 里带 pid / 路径

    # 上位机侧（另开终端）：
    ros2 launch serial serial.launch.py \\
        device:=$(python3 -c "import json;print(json.load(open('/tmp/fw.json'))['slave'])")

固件对照表（改协议时两边一起改）：
    CMD 0x01 [yaw f32, pitch f32, fire u8]      -> 空应答
    CMD 0x02 []                                 -> [health i32, ammo i32, heat f32, zone u8, stop u8]
    CMD 0x03 []                                 -> [target f32, fire u8]
    CMD 0x04 [stop u8]                          -> 空应答；stop=1 锁存，stop=0 由 PC 自己解除。
                                                   **另外**：SwD 从急停位拨回（遥控在线 +
                                                   摇杆在中位）的那一拍，固件也会主动解除这个
                                                   锁存（见 User/board_link.c 的释放边沿检测）。
                                                   协议没变，命令号没变。
    CMD 0x05 [vx f32, vy f32, wz f32]           -> [result u8]  0=ok 1=超范围 2=本平台不支持 3=急停
    CMD 0x06 []                                 -> [vx f32, vy f32, wz f32, state u8, faults u16, diag u8]
    CMD 0x07 [mode u8]                          -> [result u8]
    CMD 0x08 [frame u8]                         -> [result u8]
    CMD 0x09 [autonomy u8]                      -> [result u8]
    CMD 0x0A [] 或主动推送                       -> 32B [gyro xyz, accel xyz(g), yaw deg, tick ms]
"""
import argparse
import json
import math
import os
import struct
import sys
import time

# pty 模式依赖 POSIX 的 termios/tty。--selftest 只跑协议与急停边沿模型，
# 不碰 pty，所以在没有 termios 的机器（Windows）上也能跑。
try:
    import termios
    import tty as ttymod
except ImportError:          # pragma: no cover - 取决于平台，不是逻辑分支
    termios = None
    ttymod = None

HEAD = b"\xAA\x55"

# ---- 与固件一致的物理常数（Task/chassis_task.h + User/control_config.h）----
WHEEL_TO_CORE = 0.22873      # m
WHEEL_RADIUS = 0.075         # m
GEAR_RATIO = 19.20320856
CHASSIS_RC_MAX_SPEED = 783.0 / 660.0     # m/s，摇杆满量程对应的平移速度
PC_VEL_LIMIT = 2.0           # CMD05 vx/vy 上限
PC_OMEGA_LIMIT = 10.0        # CMD05 wz 上限
SPIN_OMEGA = -6.28318530718   # rad/s，小陀螺
IMU_PERIOD_S = 0.005         # 200Hz（固件 PC_IMU_PERIOD_MS = 5）
CMD_TIMEOUT_S = 0.200        # CMD05 200ms 后回落
# ---- 遥控器 / 0x320 底盘帧相关（User/control_config.h + User/board_link.h）----
RC_CENTER = 1024             # RC_CH_CENTER_CNT
RC_DEADBAND = 20             # CHASSIS_RC_CENTER_DEADBAND
CHASSIS_INPUT_PERIOD_S = 0.010   # BOARD_CHASSIS_INPUT_PERIOD_MS = 10（User/board_config.h）
POWER_LIMIT_W = 60.0         # 裁判默认底盘功率上限
POWER_CMD_PER_AMP = 819.2
POWER_BACK_EMF = 0.0248
POWER_RESISTANCE = 0.2

def checksum(cmd, data):
    return (cmd + len(data) + sum(data)) & 0xFF

def frame(cmd, data=b""):
    return HEAD + bytes([cmd, len(data)]) + bytes(data) + bytes([checksum(cmd, data)])

class Chassis:
    """全向轮底盘：逆解 -> 轮速一阶响应 -> 正解 -> 位姿积分。

    逆解公式与 chassis_task.c: chassis_wheel_inverse_resolution 完全一致
    （含 0.707 系数、GEAR_RATIO/WHEEL_RADIUS 换到转子量纲）。
    """

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.wheel = [0.0, 0.0, 0.0, 0.0]   # 转子角速度 rad/s
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

    def inverse(self, vx, vy, wz):
        k = GEAR_RATIO / WHEEL_RADIUS
        d = wz * WHEEL_TO_CORE
        # 与固件相同的逻辑轮位顺序：左前、右前、左后、右后。
        x, y = 0.707 * vx, 0.707 * vy
        return [k * (x - y - d), k * (-x - y - d),
                k * (x + y - d), k * (-x + y - d)]

    def forward(self, wheel):
        k = WHEEL_RADIUS / GEAR_RATIO
        w0, w1, w2, w3 = [w * k for w in wheel]
        vx = (w0 - w1 + w2 - w3) / (4.0 * 0.707)
        vy = (-w0 - w1 + w2 + w3) / (4.0 * 0.707)
        wz = -(w0 + w1 + w2 + w3) / (4.0 * WHEEL_TO_CORE)
        return vx, vy, wz

    def step(self, dt):
        # 一阶轮速响应：时间常数取 40ms，接近 M3508 速度环实测跟随
        alpha = min(1.0, dt / 0.040)
        for i in range(4):
            self.wheel[i] += (self.target[i] - self.wheel[i]) * alpha
        vx, vy, wz = self.forward(self.wheel)
        self.vx, self.vy, self.wz = vx, vy, wz
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * vx - s * vy) * dt
        self.y += (s * vx + c * vy) * dt
        self.yaw += wz * dt

    target = [0.0, 0.0, 0.0, 0.0]

class Firmware:
    def __init__(self, chassis):
        self.c = chassis
        self.t0 = time.monotonic()
        self.stop_latched = False
        self.autonomy = 0
        self.mode = 0
        self.vel_frame = 0
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_tick = 0.0
        self.cmd_seen = False
        self.aim = (0.0, 0.0, 0)
        self.fire = 0
        self.last_imu = 0.0
        self.sim_t = 0.0          # 仿真时钟，IMU 推送按它节拍，不看墙钟
        self.out = bytearray()
        # ---- 遥控器状态：只用于复刻 board_link.c 的门控与 SwD 释放边沿 ----
        # 默认「在线 + SwD 在非急停位 + 摇杆中位」：pty 模式下跑的是上位机
        # 单机场景（没有真遥控器），固件侧靠 CMD09 授权 + 在线判定放行；
        # 这里若默认离线，motion_enabled() 恒 0，CMD05 就永远推不动底盘。
        self.rc_online = True
        self.rc_estop = 0             # SwD：1=急停位（ch9>0），0=非急停位
        self.rc_ch0 = RC_CENTER       # 右摇杆水平
        self.rc_ch1 = RC_CENTER       # 右摇杆竖直
        self.rc_estop_last = 0        # 上一拍看到的 SwD
        self.rc_estop_last_valid = 0  # 上一拍遥控是否在线（= 上一拍是否可信）
        self.estop_release_count = 0          # = 固件 rc_estop_release_count
        self.estop_release_blocked_count = 0  # = 固件 rc_estop_release_blocked_count
        self.chassis_enabled = True   # 上一拍算出的 0x320 bit11
        self.last_poll_t = 0.0

    # ---------------- 以下逐条对齐 User/board_link.c（BOARD_ROLE == UPPER）----
    def rc_estop_active(self):
        """board_rc_estop_active()：遥控在线 且 SwD 在急停位。离线时不算。"""
        return bool(self.rc_online and self.rc_estop)

    def motion_enabled(self):
        """board_motion_enabled()：PC 急停 > SwD 急停 > 授权 / 遥控在线。"""
        if self.stop_latched:
            return False
        if self.rc_estop_active():
            return False
        if self.autonomy:
            return True
        return bool(self.rc_online)

    def pc_clear_stop(self):
        """pc_clear_stop()（User/PC/motion.c）：清 CMD04 锁存 + 清缓存的 CMD01 指令。

        对齐 clear_command_locked()：清的是**瞄准指令**（deltaYaw/deltaPitch/
        auto_fire）与 command_seen，不是 CMD05 的速度缓存 —— 固件里速度缓存是
        board_link.c 的 pc_vel_*，另一套状态。所以解锁不会顺手抹掉 PC 速度：
        仍在 200ms 新鲜期内的速度，解锁当拍就恢复注入。
        """
        self.stop_latched = False
        self.aim = (0.0, 0.0, 0.0)
        self.fire = 0

    def chassis_poll(self):
        """0x320 底盘输入帧的发送节拍，只复刻与急停/边沿/注入相关的部分。

        与 board_link_poll() 的 UPPER 分支同序：
          判遥控在线 → 授权态下离线时清残留 sw_estop → SwD 释放边沿
          → 取使能 → PC 速度注入。
        释放边沿的三条前提（与固件注释一一对应）：
          1) 遥控在线（离线时 rc_estop 是陈旧值，一律不清）；
          2) 本拍 SwD=非急停 且上一拍=急停（只在真正的上升沿清一次，
             每拍都清就等于把 PC 急停废掉）；
          3) 两个摇杆都在中位死区内（解除瞬间不叠加平移指令，防窜车）。
        """
        rc_online = 1 if self.rc_online else 0
        rc_estop = 1 if self.rc_estop else 0
        if self.autonomy and not rc_online:
            self.rc_estop = 0        # SBUS failsafe 残留，离线时清（固件同）
        d0 = self.rc_ch0 - RC_CENTER
        d1 = self.rc_ch1 - RC_CENTER
        centered = abs(d0) <= RC_DEADBAND and abs(d1) <= RC_DEADBAND
        if (rc_online and not rc_estop and
                self.rc_estop_last_valid and self.rc_estop_last):
            if centered:
                self.pc_clear_stop()
                self.estop_release_count += 1
            else:
                self.estop_release_blocked_count += 1
        self.rc_estop_last = rc_estop
        self.rc_estop_last_valid = rc_online
        enabled = self.motion_enabled()
        if rc_online and rc_estop:
            enabled = False
        self.chassis_enabled = enabled
        return enabled

    def tick(self, dt):
        self.sim_t += dt
        now = time.monotonic()
        # 0x320 每 10ms 一拍（BOARD_CHASSIS_INPUT_PERIOD_MS）
        if self.sim_t - self.last_poll_t >= CHASSIS_INPUT_PERIOD_S:
            self.last_poll_t = self.sim_t
            self.chassis_poll()
        # CMD05 超时回落（与固件 PC_COMMAND_TIMEOUT_MS 一致）
        if self.cmd_seen and (now - self.cmd_tick) > CMD_TIMEOUT_S:
            self.cmd = (0.0, 0.0, 0.0)
            self.cmd_seen = False
        vx, vy, wz = self.cmd if self.cmd_seen else (0.0, 0.0, 0.0)
        # 使能位是唯一的物理门：急了停就一点速度都不给（摇杆直通模型不在这里复刻，
        # 本模拟器只模拟 PC 速度通道，摇杆离中位的意义是"PC 让位"，见 chassis_poll）
        if not self.chassis_enabled:
            vx = vy = wz = 0.0
        self.c.target = self.c.inverse(vx, vy, wz)
        self.c.step(dt)
        # 0x0A 200Hz 推送（授权后）
        if self.autonomy and (self.sim_t - self.last_imu) >= IMU_PERIOD_S:
            self.last_imu = self.sim_t
            self.out += frame(0x0A, self.imu_payload())

    def imu_payload(self):
        g = 9.80665
        gz = self.c.wz
        # 向心加速度：a = w x v（平面近似，只算水平两轴）
        ax = -self.c.wz * self.c.vy / g
        ay = self.c.wz * self.c.vx / g
        az = 1.0
        return struct.pack("<7fI", 0.0, 0.0, gz, ax, ay, az,
                           math.degrees(self.c.yaw) % 360.0 - 180.0,
                           int(self.sim_t * 1000) & 0xFFFFFFFF)

    def handle(self, cmd, data):
        n = len(data)
        if cmd == 0x01 and n == 9:
            yaw, pitch, fire = struct.unpack("<ffB", data)
            if abs(yaw) <= 180.0 and abs(pitch) <= 180.0:
                self.aim = (yaw, pitch, fire)
                self.fire = fire
            return frame(0x01)
        if cmd == 0x02 and n == 0:
            return frame(0x02, struct.pack("<iifBB", 200, 100, 0.0, 0, 1 if self.stop_latched else 0))
        if cmd == 0x03 and n == 0:
            return frame(0x03, struct.pack("<fB", self.aim[0], self.fire))
        if cmd == 0x04 and n == 1:
            self.stop_latched = bool(data[0])
            # 与固件 case 4 一致：只存锁存 + 清「瞄准指令」缓存（clear_command_locked）。
            # CMD05 的速度缓存（固件里在 board_link.c 的 pc_vel_*）**不**抹掉：
            # 注入是由使能位门控的，不是靠删指令，所以 200ms 新鲜期内的速度
            # 在解锁那一拍会立刻恢复注入（board_link.c 也正因为这个才必须用
            # enabled 做与条件，否则解除急停的瞬间会顶着旧指令窜出去）。
            self.aim = (0.0, 0.0, 0.0)
            self.fire = 0
            return b""
        if cmd == 0x05 and n == 12:
            vx, vy, wz = struct.unpack("<fff", data)
            if not all(map(math.isfinite, (vx, vy, wz))):
                return b""
            if abs(vx) > PC_VEL_LIMIT or abs(vy) > PC_VEL_LIMIT or abs(wz) > PC_OMEGA_LIMIT:
                return frame(0x05, b"\x01")
            if self.stop_latched:
                return frame(0x05, b"\x03")
            self.cmd = (vx, vy, wz)
            self.cmd_seen = True
            self.cmd_tick = time.monotonic()
            return frame(0x05, b"\x00")
        if cmd == 0x06 and n == 0:
            state = 0x02 if self.stop_latched else 0x00
            fault = 0x0000          # 真实固件是 0x0040（速度反馈无效）；这里是模型真值
            diag = 0
            if not self.stop_latched:
                diag |= 0x01
            if self.autonomy:
                diag |= 0x02
            if self.cmd_seen:
                diag |= 0x04
            payload = struct.pack("<fffBHB", self.c.vx, self.c.vy, self.c.wz, state, fault, diag)
            return frame(0x06, payload)
        if cmd == 0x07 and n == 1:
            if data[0] > 1:
                return frame(0x07, b"\x01")
            self.mode = data[0]
            return frame(0x07, b"\x00")
        if cmd == 0x08 and n == 1:
            if data[0] > 1:
                return frame(0x08, b"\x01")
            self.vel_frame = data[0]
            return frame(0x08, b"\x00")
        if cmd == 0x09 and n == 1:
            self.autonomy = 1 if data[0] else 0
            return frame(0x09, b"\x00")
        if cmd == 0x0A and n == 0:
            return frame(0x0A, self.imu_payload())
        return b""      # 未知/长度不符：按固件行为静默丢弃

# --------------------------------------------------------------------------
# 自测入口（--selftest）：不碰 pty，纯模型断言。
# 针对 2026-12-02 的固件改动：SwD 从急停位拨回时主动解除 PC 的 CMD04 锁存
# （User/board_link.c 的释放边沿检测 + User/PC/motion.c 的 pc_clear_stop）。
# 固件里的三条安全前提在这里逐条钉死：只在上升沿清、摇杆不在中位不清、
# 遥控离线不清。
# --------------------------------------------------------------------------
def _vel_frame(vx, vy=0.0, wz=0.0):
    return struct.pack("<fff", vx, vy, wz)


class _Checks:
    def __init__(self, title):
        print(title)
        self.ok = 0
        self.bad = []

    def check(self, cond, name):
        if cond:
            self.ok += 1
            print("  ok   " + name)
        else:
            self.bad.append(name)
            print("  FAIL " + name)


def _new_fw(autonomy=1):
    """建一个「遥控在线 + SwD 非急停位 + 摇杆中位」的干净模型。"""
    fw = Firmware(Chassis())
    fw.autonomy = autonomy
    fw.rc_online = True
    fw.rc_estop = 0
    fw.chassis_poll()          # 建立 baseline：上一拍 = 非急停位且可信
    return fw


def _case_release_clears_pc_stop(ck):
    """用例 1（主路径）：0x04 stop=1 → SwD 释放 → 锁存清零、CMD05/CMD06 有速度。"""
    fw = _new_fw()
    ck.check(fw.handle(0x05, _vel_frame(0.5))[4] == 0x00, "解锁前 CMD05 先被接受、速度进缓存")
    fw.rc_estop = 1
    fw.chassis_poll()                        # 上一拍 = 急停位（可信）
    fw.handle(0x04, b"\x01")                 # PC 软件急停
    ck.check(fw.stop_latched, "0x04 stop=1 锁存 PC 急停")
    ck.check(not fw.chassis_poll(), "锁存期间 0x320 使能位 = 0")
    ck.check(fw.handle(0x05, _vel_frame(0.5))[4] == 0x03, "锁存期间 CMD05 回 0x03（急停）")

    # SwD 一直按着：没有释放边沿，锁存必须保持（否则 PC 急停形同虚设）
    for _ in range(25):
        fw.chassis_poll()
    ck.check(fw.stop_latched, "SwD 一直按着（无上升沿）时锁存保持")
    ck.check(fw.estop_release_count == 0, "没有释放动作 → 解锁计数仍为 0")

    # 释放 SwD：ch9 由 1 变 0
    fw.rc_estop = 0
    enabled = fw.chassis_poll()
    ck.check(not fw.stop_latched, "SwD 释放边沿 → stop_latched 清零")
    ck.check(fw.estop_release_count == 1, "解锁计数 = 1（只清了一次）")
    ck.check(bool(enabled), "解锁当拍 0x320 使能位就恢复 1（不用等下一帧）")
    ck.check(fw.cmd_seen, "解锁不会顺手抹掉 CMD05 速度缓存（只清锁存与瞄准指令）")

    ck.check(fw.handle(0x05, _vel_frame(0.5))[4] == 0x00, "解锁后 CMD05 回 0x00（已接受）")
    for _ in range(150):
        fw.tick(0.001)
    ck.check(fw.c.vx > 0.1, "解锁后底盘真的动起来（vx=%.3f m/s）" % fw.c.vx)
    vx = struct.unpack_from("<f", fw.handle(0x06, b""), 4)[0]
    ck.check(abs(vx) > 0.1, "CMD06 回非零实测速度（vx=%.3f m/s）" % vx)
    ck.check(fw.handle(0x06, b"")[16] != 0x02, "CMD06 chassis_state 不再是急停 0x02")


def _case_stable_switch_keeps_pc_stop(ck):
    """用例 2：SwD 稳定在非急停位（没有边沿）时 PC 急停必须锁得住。"""
    fw = _new_fw()
    fw.chassis_poll()
    fw.handle(0x04, b"\x01")
    for _ in range(40):
        fw.chassis_poll()
    ck.check(fw.stop_latched, "无释放边沿时锁存不被每帧清掉（PC 急停仍然有效）")
    ck.check(fw.estop_release_count == 0, "解锁计数保持 0")
    # 协议没变：PC 自己发 0x04 stop=0 还是能解锁（原通路不受影响）
    fw.handle(0x04, b"\x00")
    ck.check(not fw.stop_latched, "PC 发 0x04 stop=0 仍然能解锁（沿用 0x04，无新命令号）")


def _case_sticks_not_centered(ck):
    """用例 3：释放边沿那一拍摇杆没回中 → 不解锁，重新按一次才解。"""
    fw = _new_fw()
    fw.rc_estop = 1
    fw.chassis_poll()
    fw.handle(0x04, b"\x01")
    fw.rc_ch1 = 1600                          # 推着前进杆
    fw.rc_estop = 0
    fw.chassis_poll()                         # 边沿落在"摇杆未回中"那一拍
    ck.check(fw.stop_latched, "释放边沿那一拍摇杆不在中位 → 不解锁（防解除瞬间窜车）")
    ck.check(fw.estop_release_blocked_count == 1, "blocked 计数 = 1")
    fw.rc_ch1 = 1024
    fw.chassis_poll()
    ck.check(fw.stop_latched, "边沿已经过去，事后再回中不会补做解锁")
    fw.rc_estop = 1
    fw.chassis_poll()                         # 重新拨到急停位
    fw.rc_estop = 0
    fw.chassis_poll()                         # 再拨回，这次摇杆在中位
    ck.check(not fw.stop_latched, "摇杆回中后重新「按下 + 拨回」才解锁")


def _case_offline_never_clears(ck):
    """用例 4：遥控离线时 rc_estop 是陈旧值，一律不清。"""
    fw = _new_fw(autonomy=0)      # 不授权，避免离线分支先把残留 sw_estop 清掉
    fw.rc_estop = 1
    fw.chassis_poll()
    fw.handle(0x04, b"\x01")
    fw.rc_online = False
    fw.chassis_poll()                         # 这一拍 valid 归 0
    fw.rc_estop = 0
    for _ in range(10):
        fw.chassis_poll()
    ck.check(fw.stop_latched, "遥控离线一律不清（陈旧值不能当人松手）")
    fw.rc_online = True
    for _ in range(10):
        fw.chassis_poll()
    ck.check(fw.stop_latched, "重新连上的第一拍不算释放边沿")
    ck.check(fw.estop_release_count == 0, "整个过程解锁计数 = 0")


def _case_omni(ck):
    chassis = Chassis()
    for velocity, signs in [((1, 0, 0), (1, -1, -1, 1)),
                            ((0, 1, 0), (1, 1, -1, -1)),
                            ((0, 0, SPIN_OMEGA), (1, 1, 1, 1))]:
        wheels = chassis.inverse(*velocity)
        can = [wheels[i] for i in (2, 3, 1, 0)]
        ck.check(all(w * sign > 0 for w, sign in zip(can, signs)), f"CAN 方向 {velocity}")
    for velocity in [(0.45, -0.3, 2.5), (0.65, 0.2, SPIN_OMEGA)]:
        recovered = chassis.forward(chassis.inverse(*velocity))
        ck.check(all(abs(a - b) < 1e-6 for a, b in zip(velocity, recovered)), f"复合运动 {velocity}")


def run_selftest():
    cases = [
        ("全向轮平移与自转", _case_omni),
        ("用例1  PC 0x04 stop=1 → SwD 释放 → 解锁并恢复速度", _case_release_clears_pc_stop),
        ("用例2  SwD 稳定在非急停位 → 不能被每帧清", _case_stable_switch_keeps_pc_stop),
        ("用例3  释放边沿那一拍摇杆不在中位 → 不解锁", _case_sticks_not_centered),
        ("用例4  遥控离线 → 一律不清", _case_offline_never_clears),
    ]
    total_ok, failures = 0, []
    print("fw_sim --selftest（急停边沿 / 协议回归）")
    print("")
    for title, func in cases:
        ck = _Checks(title)
        func(ck)
        total_ok += ck.ok
        failures += ck.bad
        print("")
    if failures:
        print("fw_sim --selftest: FAILED  %d 项断言通过 / %d 项失败" % (total_ok, len(failures)))
        for name in failures:
            print("  - " + name)
        return 1
    print("fw_sim --selftest: PASSED  %d 项断言全部通过" % total_ok)
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--link", default="", help="把 pty 从设备路径写到这个文件")
    ap.add_argument("--link-json", default="", help="同上，但写成 json")
    ap.add_argument("--realtime", type=float, default=1.0, help="仿真倍速")
    ap.add_argument("--selftest", action="store_true",
                    help="只跑急停边沿/协议模型自测，不需要 pty（Windows 也能跑）")
    args = ap.parse_args()

    if args.selftest:
        return run_selftest()

    if termios is None or ttymod is None:
        ap.error("本机没有 termios（非 POSIX）：pty 模式不可用，请改用 --selftest")

    master, slave = os.openpty()
    ttymod.setraw(slave)
    ttymod.setraw(master)
    # 必须非阻塞：否则 os.read(master) 会一直等到上位机发字节，
    # 物理推进和 200Hz 的 IMU 推送一起被挂死（实测 IMU 只剩 1 帧/秒）。
    os.set_blocking(master, False)
    slave_name = os.ttyname(slave)
    if args.link:
        with open(args.link, "w") as f:
            f.write(slave_name + "\n")
    if args.link_json:
        with open(args.link_json, "w") as f:
            json.dump({"pid": os.getpid(), "slave": slave_name, "master": os.ttyname(master)}, f)
    print(f"fw_sim: pty slave = {slave_name}  (Ctrl-C 结束)", flush=True)

    fw = Firmware(Chassis())
    rx = bytearray()
    SUB = 0.001                 # 固定 1ms 子步
    acc = 0.0
    last = time.monotonic()
    try:
        while True:
            # 物理与 IMU 一律按真实经过时间推进：用累加器 + 固定子步才不会
            # 被调度抖动带偏（旧写法用 next_t += 1ms，一旦卡顿就整段跳过，
            # 实测 IMU 只剩 1 帧/秒）。
            # 1) 收字节
            try:
                chunk = os.read(master, 256)
            except BlockingIOError:
                chunk = b""
            except OSError:
                break
            if chunk:
                rx += chunk
                # 2) 拆帧（与 serial_node 的 resync 行为一致：丢头直到 AA 55）
                while True:
                    i = rx.find(HEAD)
                    if i < 0:
                        if len(rx) > 512:
                            del rx[:-2]
                        break
                    if i:
                        del rx[:i]
                    if len(rx) < 5:
                        break
                    need = rx[3] + 5
                    if len(rx) < need:
                        break
                    one = bytes(rx[:need])
                    del rx[:need]
                    cmd = one[2]
                    data = one[4:4 + one[3]]
                    if checksum(cmd, data) != one[-1]:
                        continue
                    try:
                        out = fw.handle(cmd, data)
                    except Exception as exc:      # 模拟器自身不能被一条坏帧打死
                        print('fw_sim: handle 0x%02X failed: %s' % (cmd, exc), flush=True)
                        out = b''
                    if out:
                        os.write(master, out)
            # 3) 推进物理与 IMU 推送
            now = time.monotonic()
            acc += min(0.100, max(0.0, now - last)) * max(args.realtime, 1e-6)
            last = now
            while acc >= SUB:
                fw.tick(SUB)
                acc -= SUB
            if fw.out:
                try:
                    os.write(master, bytes(fw.out))
                except OSError:
                    break
                fw.out.clear()
            time.sleep(0.0002)
    except KeyboardInterrupt:
        pass
    finally:
        print("fw_sim: bye", flush=True)

if __name__ == "__main__":
    sys.exit(main())