#!/bin/bash
# 最多等待约 280s, 返回正式架次 CSV 计数与按配置分布
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
D="${FYP_DATA_DIR:-${FYP_RUNTIME_DIR:-$SCRIPT_DIR}/fyp_data}"
n=0
for i in $(seq 1 28); do
  n=$(ls "$D"/*_r[123]_*.csv 2>/dev/null | wc -l)
  if [ "$n" -ge 42 ]; then
    echo REACHED_42
    break
  fi
  sleep 10
done
echo "COUNT=$n/42"
ls "$D"/*_r[123]_*.csv 2>/dev/null | xargs -n1 basename 2>/dev/null \
  | sed -E 's/_[0-9]{8}_[0-9]{6}.*//' | sort | uniq -c
