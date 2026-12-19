#!/bin/bash
set -e
SRC=/mnt/c/Users/adl/Doubao/chats/2026-09-16/new-chat/fyp_batch
DST=/home/adl/offboard_pid
cp "$SRC/fyp_flight.py" "$DST/"
cp "$SRC/fyp_start_px4.sh" "$SRC/fyp_start_mavros.sh" "$SRC/run_batch.sh" "$DST/"
cd "$DST"
sed -i 's/\r$//' fyp_start_px4.sh fyp_start_mavros.sh run_batch.sh
chmod +x fyp_start_px4.sh fyp_start_mavros.sh run_batch.sh
python3 -m py_compile fyp_flight.py && echo PY_COMPILE_OK
echo DEPLOY_OK
ls -la fyp_flight.py fyp_start_px4.sh fyp_start_mavros.sh run_batch.sh
