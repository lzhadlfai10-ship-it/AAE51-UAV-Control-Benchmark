#!/bin/bash
pkill -f gzserver 2>/dev/null
pkill -f gzclient 2>/dev/null
pkill -f 'bin/px4' 2>/dev/null
pkill -f roslaunch 2>/dev/null
pkill -f mavros_node 2>/dev/null
sleep 4
echo "REMAINING:"
pgrep -af 'bin/px4|gzserver|roslaunch' | grep -v pgrep || echo none
