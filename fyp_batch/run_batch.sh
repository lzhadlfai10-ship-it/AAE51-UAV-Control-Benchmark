#!/bin/bash
# FYP 批量补测: 7 组控制器 x (height,square) x REP 次
# 每次 fyp_flight.py 自动完成 起飞->任务->降落->disarm, 独立高频 CSV。
# 用法: bash run_batch.sh [每任务重复次数, 默认3]
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CATKIN_SETUP="${CATKIN_SETUP:-$HOME/catkin_ws/devel/setup.bash}"
source /opt/ros/noetic/setup.bash
if [ -f "$CATKIN_SETUP" ]; then
  source "$CATKIN_SETUP"
fi
export ROS_MASTER_URI=http://127.0.0.1:11311
cd "${FYP_RUNTIME_DIR:-$SCRIPT_DIR}" || exit 1
mkdir -p fyp_data logs

REP="${1:-3}"
SLEEP_BETWEEN="${SLEEP_BETWEEN:-15}"

run_one () {
  local task="$1"; local tag="$2"; shift 2
  for r in $(seq 1 "$REP"); do
    local lf="logs/${task}_${tag}_r${r}_$(date +%Y%m%d_%H%M%S).log"
    echo "=== $(date +%H:%M:%S) START $task $tag rep=$r ==="
    python3 -u fyp_flight.py "$@" --task "$task" --rep "$r" 2>&1 | tee "$lf"
    echo "=== $(date +%H:%M:%S) DONE  $task $tag rep=$r (py_exit=${PIPESTATUS[0]}) ==="
    sleep "$SLEEP_BETWEEN"
  done
}

for task in height square; do
  run_one "$task" pid       --ctrl pid
  run_one "$task" dob       --ctrl dob
  run_one "$task" smc_sign  --ctrl smc   --switch sign
  run_one "$task" smc_sat   --ctrl smc   --switch sat
  run_one "$task" smc_tanh  --ctrl smc   --switch tanh
  run_one "$task" stsmc     --ctrl stsmc --k1 0.5 --k2 2.0 --wmax 0.8 --phi 0.25 --q 0.3 --compmax 0.2
  run_one "$task" mpc       --ctrl mpc   --tau 0.35 --horizon 10 --qa 1.0 --ra 0.3
done

echo "ALL_BATCH_DONE $(date +%H:%M:%S)"
