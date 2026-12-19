#!/bin/bash
# 后台启动 MAVROS
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DST="${FYP_RUNTIME_DIR:-$SCRIPT_DIR}"
CATKIN_SETUP="${CATKIN_SETUP:-$HOME/catkin_ws/devel/setup.bash}"
mkdir -p "$DST/logs"
source /opt/ros/noetic/setup.bash
if [ -f "$CATKIN_SETUP" ]; then
  source "$CATKIN_SETUP"
fi
export ROS_MASTER_URI=http://127.0.0.1:11311
nohup roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580" \
  > "$DST/logs/mavros_fyp.log" 2>&1 &
echo $! > "$DST/logs/mavros_launcher.pid"
echo "MAVROS_LAUNCHER_PID=$(cat "$DST/logs/mavros_launcher.pid")"
