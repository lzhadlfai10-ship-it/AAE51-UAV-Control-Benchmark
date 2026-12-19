#!/bin/bash
set -e
SRC="${FYP_SRC_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"
DST="${FYP_RUNTIME_DIR:-$HOME/offboard_pid}"
mkdir -p "$DST"
cp "$SRC/fyp_flight.py" "$DST/"
cp "$SRC/fyp_start_px4.sh" "$SRC/fyp_start_mavros.sh" "$SRC/run_batch.sh" "$DST/"
cd "$DST"
sed -i 's/\r$//' fyp_start_px4.sh fyp_start_mavros.sh run_batch.sh
chmod +x fyp_start_px4.sh fyp_start_mavros.sh run_batch.sh
python3 -m py_compile fyp_flight.py && echo PY_COMPILE_OK
echo DEPLOY_OK
ls -la fyp_flight.py fyp_start_px4.sh fyp_start_mavros.sh run_batch.sh
