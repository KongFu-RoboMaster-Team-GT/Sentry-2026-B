#!/usr/bin/env python3
"""电控（下位机）模拟器：把固件的串口协议 + 全向轮底盘模型挂到一个 pty 上。

模型覆盖 CMD05 的校验及板间量化、遥控抢占、急停、坐标切换和斜坡。
协议版本不匹配、坏帧及 CAN 帧级测试由 protocol_arm.c 覆盖。
轮速为一阶响应模型，没有模拟功率环、轮胎打滑或实际制动。
CMD06 保留 0x40 无效标记。仅通过 fw.c 访问模型速度，不能代替实车反馈。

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
    CMD 0x04 [stop u8]                          -> 无应答。stop=1 锁存，stop=0 由 PC 自己解除。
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

if __package__:
    from .pc_rotation import codec, f32, slew
else:
    from pc_rotation import codec, f32, slew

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
CHASSIS_RC_MAX_SPEED = 5.0               # m/s，摇杆满量程对应的平移速度（CHASSIS_SPEED_UNLIMITED=1）
PC_VEL_LIMIT = 3.0           # CMD05 平面合速
PC_NORM_SQ_TOL = 3 * 2.0**-20  # User/pc_velocity.h 在 9.0 处的 3 个 float32 ULP
PC_OMEGA_LIMIT = 10.0        # CMD05 wz 上限
SPIN_OMEGA = -6.28318530718   # rad/s，小陀螺
IMU_PERIOD_S = 0.005         # 200Hz（固件 PC_IMU_PERIOD_MS = 5）
CMD_TIMEOUT_MS = 200
LINK_TIMEOUT_MS = 100
OMEGA_PERIOD_MS = 20
# ---- 遥控器 / 0x320 底盘帧相关（User/control_config.h + User/board_link.h）----
RC_CENTER = 1024             # RC_CH_CENTER_CNT
RC_DEADBAND = 20             # CHASSIS_RC_CENTER_DEADBAND
CHASSIS_INPUT_PERIOD_MS = 10
POWER_LIMIT_W = 60.0         # 裁判默认底盘功率上限
POWER_CMD_PER_AMP = 819.2
POWER_BACK_EMF = 0.0248
POWER_RESISTANCE = 0.2

def checksum(cmd, data):
    return (cmd + len(data) + sum(data)) & 0xFF

def frame(cmd, data=b""):
    return HEAD + bytes([cmd, len(data)]) + bytes(data) + bytes([checksum(cmd, data)])

def in_disk(x, y):
    # Inputs are unpacked float32. Round after both multiplies and the add.
    return (max(abs(x), abs(y)) <= PC_VEL_LIMIT and
            f32(f32(x*x) + f32(y*y)) <= PC_VEL_LIMIT**2 + PC_NORM_SQ_TOL)


def manual_axis(channel):
    delta = channel - RC_CENTER
    mag = min(abs(delta), 783)
    if mag <= RC_DEADBAND:
        return 0.0
    value = f32(f32((mag - RC_DEADBAND) / (783 - RC_DEADBAND)) * f32(CHASSIS_RC_MAX_SPEED))
    return math.copysign(value, delta)


def rotate(angle, x, y):
    c, s = math.cos(angle), math.sin(angle)
    return c*x - s*y, s*x + c*y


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
        # 一阶轮速响应：时间常数假设为 40ms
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
        self.stop_latched = False
        self.autonomy = 0
        self.mode = 0
        self.vel_frame = 0
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_tick = 0
        self.cmd_seen = False
        self.aim = (0.0, 0.0, 0)
        self.fire = 0
        self.last_imu = 0.0
        self.sim_t = 0.0          # IMU、命令时效、板间超时均使用同一仿真时钟
        self.stop_barrier_ms = None
        self.radio_stop = False
        self.last_injection_ms = None
        self.guard_ms = None
        self.can_link_up = True
        self.last_link_ms = None
        self.last_omega_ms = None
        self.pc_injecting = False
        self.pc_vel = self.body = self.slew_body = False
        self.theta = 0.0  # radians, gimbal relative to chassis, supplied by test
        self.held_xy = self.applied_xy = (0.0, 0.0)
        self.held_wz = self.applied_wz = 0.0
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
        self.last_poll_ms = 0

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

    @property
    def now_ms(self):
        return round(1000 * self.sim_t)

    def cmd_fresh(self):
        return self.cmd_seen and self.now_ms - self.cmd_tick <= CMD_TIMEOUT_MS

    def guard_active(self):
        return self.guard_ms is not None and self.now_ms - self.guard_ms <= 250

    def link_fresh(self):
        return self.last_link_ms is not None and self.now_ms - self.last_link_ms <= LINK_TIMEOUT_MS

    def cancel_velocity(self):
        self.cmd_seen = self.pc_injecting = False
        self.cmd = (0.0, 0.0, 0.0)

    def pc_clear_stop(self):
        self.stop_latched = False
        self.cancel_velocity()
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
        if rc_online:
            if rc_estop or self.radio_stop:
                self.stop_barrier_ms = self.now_ms
                self.cancel_velocity()
            self.radio_stop = bool(rc_estop)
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
        if not enabled or not self.cmd_fresh():
            self.cancel_velocity()
        self.pc_injecting = self.cmd_seen and (not rc_online or centered)
        if self.pc_injecting:
            self.last_injection_ms = self.now_ms
        if self.can_link_up:
            if not self.link_fresh() or not self.pc_vel or not self.pc_injecting:
                self.held_wz = 0.0
            self.last_link_ms = self.now_ms
            self.chassis_enabled = enabled
            self.pc_vel = self.pc_injecting
            self.body = self.pc_vel and self.vel_frame == 0
            if self.pc_vel:
                self.held_xy = self.cmd[:2]
            elif enabled and rc_online and not self.guard_active():
                self.held_xy = manual_axis(self.rc_ch1), -manual_axis(self.rc_ch0)
            else:
                self.held_xy = (0.0, 0.0)
        return enabled

    def _target(self, dt):
        if not self.chassis_enabled or not self.link_fresh():
            self.applied_xy = (0.0, 0.0)
            self.applied_wz = self.held_wz = 0.0
            self.slew_body = False
            return 0.0, 0.0, 0.0
        # Re-express the previous slew state once on a change of basis.
        if self.body != self.slew_body:
            self.applied_xy = rotate(self.theta if self.body else -self.theta, *self.applied_xy)
            self.slew_body = self.body
        vx, vy = self.held_xy
        ax, ay = self.applied_xy
        manual_stop = not self.pc_vel and vx == vy == 0
        if dt == 0.001 and not manual_stop:
            self.applied_xy = slew(ax, ay, vx, vy)
        else:
            dx, dy = vx - ax, vy - ay
            largest = max(abs(dx), abs(dy))
            step = dt * (3.0 if manual_stop else 1.5)
            self.applied_xy = (vx, vy) if largest <= step else (
                ax + dx * step / largest, ay + dy * step / largest)
        x, y = self.applied_xy if self.body else rotate(self.theta, *self.applied_xy)
        self.applied_wz += min(8 * dt, max(-8 * dt, self.held_wz - self.applied_wz))
        return x, y, self.applied_wz

    def tick(self, dt):
        self.sim_t += dt
        if self.now_ms - self.last_poll_ms >= CHASSIS_INPUT_PERIOD_MS:
            self.last_poll_ms = self.now_ms
            self.chassis_poll()
        # 0x322 is sampled independently, only during active PC takeover.
        if not (self.pc_injecting and self.motion_enabled() and self.cmd_fresh()):
            self.last_omega_ms = None
        elif self.last_omega_ms is None or self.now_ms - self.last_omega_ms >= OMEGA_PERIOD_MS:
            self.last_omega_ms = self.now_ms
            if self.can_link_up and self.pc_vel:
                self.held_wz = f32(int(f32(self.cmd[2] * 1000.0)) * f32(0.001))
        self.c.target = self.c.inverse(*self._target(dt))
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

    def handle(self, cmd, data, received_ms=None):
        if received_ms is None:
            received_ms = self.now_ms
        if self.now_ms - received_ms > CMD_TIMEOUT_MS:
            return b""  # Expired queued bytes are dropped before dispatch.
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
            if data[0] <= 1:
                self.pc_clear_stop()
                self.stop_latched = bool(data[0])
            return b""
        if cmd == 0x05 and n == 12:
            vx, vy, wz = struct.unpack("<fff", data)
            if not all(map(math.isfinite, (vx, vy, wz))):
                return b""
            if not in_disk(vx, vy) or abs(wz) > PC_OMEGA_LIMIT:
                return frame(0x05, b"\x01")
            if (self.stop_latched or self.rc_estop_active() or
                    (self.stop_barrier_ms is not None and received_ms <= self.stop_barrier_ms)):
                return frame(0x05, b"\x03")
            if self.motion_enabled():
                self.cmd = (*codec(vx, vy), wz)
                self.cmd_seen = True
                self.cmd_tick = received_ms
            else:
                self.cancel_velocity()
            return frame(0x05, b"\x00")
        if cmd == 0x06 and n == 0:
            # CMD06 uses control_rc_delta's strict deadband, while motion
            # takeover uses the inclusive endpoint in chassis_rc_axis.
            moved = max(abs(self.rc_ch0 - RC_CENTER), abs(self.rc_ch1 - RC_CENTER)) >= RC_DEADBAND
            state = 0x02 if self.stop_latched else (0x01 if moved else 0xFF)
            recent = self.last_injection_ms is not None and self.now_ms - self.last_injection_ms <= 2000
            diag = (int(self.motion_enabled()) | (self.autonomy << 1) |
                    (self.cmd_fresh() << 2) | (recent << 3) |
                    ((self.stop_latched or self.rc_estop_active()) << 4) |
                    (self.link_fresh() << 5))
            return frame(0x06, struct.pack("<fffBHB", 0.0, 0.0, 0.0, state, 0x0040, diag))
        if cmd == 0x07 and n == 1:
            if data[0] > 1:
                return frame(0x07, b"\x01")
            self.mode = data[0]
            return frame(0x07, b"\x00")
        if cmd == 0x08 and n == 1:
            if data[0] > 1:
                return frame(0x08, b"\x01")
            if self.vel_frame != data[0]:
                self.cancel_velocity()
            self.vel_frame = data[0]
            return frame(0x08, b"\x00")
        if cmd == 0x09 and n == 1:
            if data[0] > 1:
                return frame(0x09, b"\x01")
            if self.autonomy != data[0]:
                self.cancel_velocity()
            self.autonomy = data[0]
            return frame(0x09, b"\x00")
        if cmd == 0x0A and n == 0:
            return frame(0x0A, self.imu_payload())
        if cmd == 0x0B and n == 1:
            if data[0] <= 1:
                self.guard_ms = self.now_ms if data[0] else None
            flags = int(self.rc_online) | (self.guard_active() << 1)
            return frame(0x0B, struct.pack("<HHB", self.rc_ch0, self.rc_ch1, flags))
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
    """解锁后必须收到新的 CMD05 才能恢复 PC 速度。"""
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
    ck.check(not fw.cmd_seen and not fw.pc_vel, "解锁不恢复急停前的 CMD05")
    ck.check(fw.handle(5, _vel_frame(0.5))[4] == 3, "SwD 释放同毫秒的旧帧被拒绝")
    for _ in range(10):
        fw.tick(0.001)
    ck.check(fw.c.vx == 0 and fw.handle(5, _vel_frame(0.5), received_ms=0)[4] == 3,
             "释放前排队的请求不会重新生效")

    ck.check(fw.handle(0x05, _vel_frame(0.5))[4] == 0x00, "解锁后 CMD05 回 0x00（已接受）")
    for _ in range(150):
        fw.tick(0.001)
    ck.check(fw.c.vx > 0.1, "新请求驱动一阶模型，vx=%.3f m/s" % fw.c.vx)
    vx, vy, wz, _, faults, diag = struct.unpack_from("<fffBHB", fw.handle(6, b""), 4)
    ck.check((vx, vy, wz) == (0, 0, 0) and faults == 0x40 and diag & 0x0C == 0x0C,
             "CMD06 的速度无效标记与零占位保持独立，模型速度仅供内部检查")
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


def _case_cmd05(ck):
    fw = _new_fw()
    for value in (0, -1, 1, -2, 2, -3, 3):
        for x, y in ((value, 0), (0, value)):
            ck.check(fw.handle(5, _vel_frame(x, y))[4] == 0 and fw.cmd[:2] == (x, y),
                     f"轴向原值 {x}, {y}")
    diag = 3 / math.sqrt(2)
    for x, y in ((1.8, 2.4), (-diag, diag), (-1.8, -2.4), (diag, -diag), (3.0, 0.001)):
        ok = fw.handle(5, _vel_frame(x, y, -10))[4] == 0
        u, v, _ = fw.cmd
        ck.check(ok and math.hypot(u, v) <= 3.0 and math.hypot(u-x, v-y) < 0.00466,
                 f"合速边界和量化 {x:.6f}, {y:.6f}")
    saved = fw.cmd, fw.cmd_tick
    fw.tick(0.001)
    for values in ((3, 3, 0), (3.00000024, 0, 0), (3, 0.002, 0), (0, 0, 10.01)):
        ck.check(fw.handle(5, _vel_frame(*values))[4] == 1, f"超范围 {values}")
    for values in ((math.nan, 0, 0), (0, math.inf, 0), (0, 0, -math.inf)):
        ck.check(fw.handle(5, _vel_frame(*values)) == b"", f"非有限数无应答 {values}")
    ck.check(saved == (fw.cmd, fw.cmd_tick), "非法帧不续期也不改值")
    for _ in range(199):
        fw.tick(0.001)
    ck.check(fw.cmd_fresh() and fw.pc_vel, "200 ms 仍有效")
    fw.tick(0.001)
    ck.check(not fw.cmd_fresh() and not fw.handle(5, _vel_frame(1), received_ms=0),
             "201 ms 过期且丢弃排队旧帧")
    for _ in range(9):
        fw.tick(0.001)
    ck.check(not fw.pc_vel and fw.held_wz == 0, "下一拍取消平移和角速度")
    fw.handle(5, _vel_frame(1), received_ms=fw.now_ms - 199)
    fw.tick(0.001)
    fw.tick(0.001)
    ck.check(not fw.cmd_fresh(), "时效从接收时刻计算")


def _case_transfer(ck):
    fw = _new_fw(0)
    fw.handle(5, _vel_frame(3, 0, 1.2345))
    fw.rc_ch1 = RC_CENTER + RC_DEADBAND
    for _ in range(100):
        fw.tick(0.001)
    ck.check(fw.pc_vel and fw.held_xy == (3, 0) and abs(fw.held_wz-1.234) < 1e-6,
             "死区边界可注入，角速度按 0.001 rad/s 编码")
    ck.check(abs(fw.applied_xy[0] - 0.1365) < 1e-5, "第一帧后 91 个周期遵守平移斜坡")
    fw.rc_ch1 += 1
    fw.chassis_poll()
    ck.check(not fw.pc_vel and 0 < fw.held_xy[0] < (1.0/763.0)*CHASSIS_RC_MAX_SPEED + 1e-6 and fw.held_wz == 0,
             "摇杆离开死区，旧 PC 角速度失效")
    fw.rc_ch1 = RC_CENTER + 783
    fw.chassis_poll()
    ck.check(abs(fw.held_xy[0] - CHASSIS_RC_MAX_SPEED) < 1e-6, "手动满杆量程保持原值")
    fw.handle(11, b"\x01")
    fw.chassis_poll()
    ck.check(fw.held_xy == (0, 0) and not fw.pc_vel, "手动守护不触发 PC 抢占")
    fw.rc_ch1 = RC_CENTER
    fw.chassis_poll()
    ck.check(fw.pc_vel and fw.held_xy == (3, 0), "回中后允许仍在时效内的 PC 速度")
    fw.handle(8, b"\x00")
    ck.check(fw.cmd_seen, "同一 CMD08 幂等")
    fw.theta = math.pi / 2
    fw.handle(8, b"\x01")
    fw.chassis_poll()
    fw.tick(0.001)
    vx, vy, _ = fw.c.forward(fw.c.target)
    ck.check(not fw.cmd_seen and abs(vy) < 1e-6 and abs(vx - 0.1335) < 1e-5,
             "切换坐标系撤销旧请求，斜坡保持原物理方向")
    fw.handle(5, _vel_frame(1))
    for _ in range(199):
        fw.tick(0.001)
    vx, vy, _ = fw.c.forward(fw.c.target)
    ck.check(vy > 0.2, "新云台系指令随 90 度相对角旋转")
    fw.handle(4, b"\x01")
    fw.handle(4, b"\x00")
    fw.chassis_poll()
    ck.check(not fw.cmd_seen and not fw.pc_vel, "CMD04 手动解锁不重放旧指令")
    fw.handle(5, _vel_frame(1))
    fw.rc_online = False
    fw.chassis_poll()
    ck.check(not fw.chassis_enabled and not fw.cmd_seen, "未授权遥控失联禁能并清缓存")
    ck.check(fw.handle(5, _vel_frame(1))[4] == 0 and not fw.cmd_seen, "禁能时 ACK 不预存指令")
    fw.handle(9, b"\x01")
    fw.chassis_poll()
    ck.check(fw.chassis_enabled and not fw.pc_vel, "授权后等待新 CMD05")
    fw.handle(5, _vel_frame(1))
    fw.handle(9, b"\x01")
    ck.check(fw.cmd_seen and fw.handle(9, b"\x02")[4] == 1 and fw.autonomy, "重复授权和非法值均保持原状态")
    fw.chassis_poll()
    fw.can_link_up = False
    for _ in range(100):
        fw.tick(0.001)
    ck.check(fw.link_fresh() and fw.applied_xy != (0, 0), "板间短时丢包保持最后一帧至 100 ms")
    fw.tick(0.001)
    ck.check(not fw.link_fresh() and not any(fw.c.target), "板间断链 101 ms 清零模型目标")
    fw.handle(9, b"\x00")
    ck.check(not fw.cmd_seen, "变更授权撤销缓存")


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
        ("CMD05 合速、量化和接收时效", _case_cmd05),
        ("手动抢占、坐标切换、失能与断链", _case_transfer),
        ("用例1  PC 急停 → SwD 释放 → 解锁并等待新请求", _case_release_clears_pc_stop),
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