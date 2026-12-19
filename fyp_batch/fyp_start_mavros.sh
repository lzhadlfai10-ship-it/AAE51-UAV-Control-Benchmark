#!/bin/bash
# FYP 批量补测: 启动 MAVROS 连接本机 PX4 SITL
CATKIN_SETUP="${CATKIN_SETUP:-$HOME/catkin_ws/devel/setup.bash}"
source /opt/ros/noetic/setup.bash
if [ -f "$CATKIN_SETUP" ]; then
  source "$CATKIN_SETUP"
fi
export ROS_MASTER_URI=http://127.0.0.1:11311
exec roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
