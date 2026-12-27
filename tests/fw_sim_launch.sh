#!/usr/bin/env bash
# 在一个终端里起"电控模拟器"，把 pty 路径打印出来；另一个终端拿这个路径当 /dev/ttyRM。
#
#   bash 电控-fw-build/tests/fw_sim_launch.sh            # 前台，Ctrl-C 结束
#   # 另开终端：
#   ros2 launch serial serial.launch.py device:=$(cat /tmp/fw_sim.dev)
#
# 为什么不用 QEMU：本机 MCU 是 STM32F407，而 qemu-system-arm 不模拟 USB OTG FS、
# 也不模拟 bxCAN。真把固件塞进 QEMU，串口和底盘通路都不存在，接了也没东西可测。
# 所以这里退一步做"设备级模拟"：按 User/PC/motion.c 与 Task/chassis_task.c 的
# 逐条语义实现协议 + 麦轮底盘模型，挂在 pty 上，对 serial_node 完全透明。
#
# 已验证（2026-12-01，NUC）：
#   serial port opened: /dev/pts/N
#   CMD 0x09 自主授权应答: 已生效
#   /board/imu  ≈148 Hz（>97Hz 即可满足 FAST-LIO2 的初始化与旋转跟踪）
#   /chassis_feedback  vx=0.300（与发出的 chassis_speed.vx 一致）
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
DEV_FILE=${DEV_FILE:-/tmp/fw_sim.dev}
JSON_FILE=${JSON_FILE:-/tmp/fw_sim.json}

rm -f "$DEV_FILE" "$JSON_FILE"
echo "启动电控模拟器（Ctrl-C 结束）..."
python3 "$HERE/fw_sim.py" --link "$DEV_FILE" --link-json "$JSON_FILE" &
PID=$!
trap 'kill -9 $PID 2>/dev/null' EXIT INT TERM

for _ in $(seq 1 50); do
  [ -s "$DEV_FILE" ] && break
  sleep 0.1
done
if [ ! -s "$DEV_FILE" ]; then
  echo "模拟器没起来，看上面的报错" >&2
  exit 1
fi
DEV=$(cat "$DEV_FILE")
echo
echo "===================================================="
echo " 电控模拟器就绪：$DEV"
echo
echo " 上位机这样接："
echo "   ros2 launch serial serial.launch.py device:=$DEV"
echo " 或者只起节点："
echo "   ros2 run serial serial_node --ros-args -p device:=$DEV -p poll_period_ms:=5 -p autonomy:=1"
echo "===================================================="
echo
wait $PID