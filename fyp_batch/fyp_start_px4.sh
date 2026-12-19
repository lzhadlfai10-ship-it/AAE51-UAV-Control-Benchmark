#!/bin/bash
# FYP 批量补测: 无头启动 PX4 SITL + Gazebo(server), 不弹 GUI
export DISPLAY=:0
export HEADLESS=1
cd /home/adl/PX4-Autopilot || exit 1
exec make px4_sitl gazebo
