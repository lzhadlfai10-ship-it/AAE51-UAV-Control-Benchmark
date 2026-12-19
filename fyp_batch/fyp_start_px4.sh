#!/bin/bash
# FYP 批量补测: 无头启动 PX4 SITL + Gazebo(server), 不弹 GUI
export DISPLAY="${DISPLAY:-:0}"
export HEADLESS=1
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
cd "$PX4_DIR" || exit 1
exec make px4_sitl gazebo
