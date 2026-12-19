#!/bin/bash
# 后台稳定启动 PX4 headless: tail 占住 stdin 防止 nsh 读到 EOF 退出
DST=/home/adl/offboard_pid
mkdir -p "$DST/logs"

pkill -f gzserver 2>/dev/null
pkill -f gzclient 2>/dev/null
pkill -f 'bin/px4' 2>/dev/null
sleep 3

cd /home/adl/PX4-Autopilot || exit 1
nohup bash -c "tail -f /dev/null | HEADLESS=1 make -C /home/adl/PX4-Autopilot px4_sitl gazebo" \
  > "$DST/logs/px4_fyp.log" 2>&1 &
echo $! > "$DST/logs/px4_launcher.pid"
echo "PX4_LAUNCHER_PID=$(cat "$DST/logs/px4_launcher.pid")"
sleep 2
echo "launched, log=$DST/logs/px4_fyp.log"
