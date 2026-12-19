#!/bin/bash
# FYP 批量补测: 启动 MAVROS 连接本机 PX4 SITL
source /opt/ros/noetic/setup.bash
source /home/adl/catkin_ws/devel/setup.bash 2>/dev/null
export ROS_MASTER_URI=http://127.0.0.1:11311
exec roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580"
