#!/bin/bash
# 后台启动 MAVROS
DST=/home/adl/offboard_pid
mkdir -p "$DST/logs"
source /opt/ros/noetic/setup.bash
source /home/adl/catkin_ws/devel/setup.bash 2>/dev/null
export ROS_MASTER_URI=http://127.0.0.1:11311
nohup roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580" \
  > "$DST/logs/mavros_fyp.log" 2>&1 &
echo $! > "$DST/logs/mavros_launcher.pid"
echo "MAVROS_LAUNCHER_PID=$(cat "$DST/logs/mavros_launcher.pid")"
