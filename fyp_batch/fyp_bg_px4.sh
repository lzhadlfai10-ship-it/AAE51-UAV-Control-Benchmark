#!/bin/bash
# 后台稳定启动 PX4 headless: tail 占住 stdin 防止 nsh 读到 EOF 退出
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DST="${FYP_RUNTIME_DIR:-$SCRIPT_DIR}"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
mkdir -p "$DST/logs"

pkill -f gzserver 2>/dev/null
pkill -f gzclient 2>/dev/null
pkill -f 'bin/px4' 2>/dev/null
sleep 3

cd "$PX4_DIR" || exit 1
nohup bash -c "tail -f /dev/null | HEADLESS=1 make -C '$PX4_DIR' px4_sitl gazebo" \
  > "$DST/logs/px4_fyp.log" 2>&1 &
echo $! > "$DST/logs/px4_launcher.pid"
echo "PX4_LAUNCHER_PID=$(cat "$DST/logs/px4_launcher.pid")"
sleep 2
echo "launched, log=$DST/logs/px4_fyp.log"
