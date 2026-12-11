#!/bin/bash
# Headless Dynablox evaluation on one (or more) DOALS sequence(s).
# Expects the DOALS data mounted at /data/DOALS/<scene>/sequence_<n>/{bag.bag,indices.csv}
# (see docker/fetch_doals_sequence.sh) and writes results to /output.
#
# Env: DEMO_SEQUENCES="hauptgebaeude/sequence_1 ..."  (default: all present under /data/DOALS)
#      DEMO_RATE=1 (rosbag play rate)  DEMO_CONFIG=motion_detector/default.yaml
#      DEMO_TIMEOUT=1800 (s per sequence)  DEMO_MIN_IOU=70 (PASS threshold, object IoU %)
#      ROS_DOMAIN_ID -> ROS master port 11300+ROS_DOMAIN_ID
set -u
source /workspace/dynablox_ws/devel/setup.bash
PORT=$((11300 + ${ROS_DOMAIN_ID:-0}))
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
export USER=${USER:-root}   # launch-file defaults use $(env USER)
DATA=${DEMO_DATA:-/data/DOALS}
OUT=${DEMO_OUTPUT:-/output}
RATE=${DEMO_RATE:-1}
CONFIG=${DEMO_CONFIG:-motion_detector/default.yaml}
TIMEOUT=${DEMO_TIMEOUT:-1800}
MIN_IOU=${DEMO_MIN_IOU:-70}
EVAL_DIR=/workspace/dynablox_ws/src/dynablox/dynablox_ros/src/evaluation

if [ -z "${DEMO_SEQUENCES:-}" ]; then
  DEMO_SEQUENCES=$(cd "$DATA" 2>/dev/null && ls -d */sequence_* 2>/dev/null | while read d; do
    [ -f "$d/bag.bag" ] && [ -f "$d/indices.csv" ] && echo "$d"; done)
fi
if [ -z "$DEMO_SEQUENCES" ]; then
  echo "[demo] No DOALS sequence found under $DATA (need <scene>/sequence_<n>/bag.bag + indices.csv)."
  echo "[demo] RESULT: FAIL"; exit 1
fi
echo "[demo] host: $(nproc) CPUs, load: $(cat /proc/loadavg)"
echo "[demo] ROS master port $PORT; sequences: $DEMO_SEQUENCES"

roscore -p "$PORT" > /tmp/roscore.log 2>&1 &
ROSCORE_PID=$!
for i in $(seq 1 30); do rostopic list > /dev/null 2>&1 && break; sleep 1; done

mkdir -p "$OUT"
for seq in $DEMO_SEQUENCES; do
  name=$(echo "$seq" | sed 's#/sequence_#_#')
  echo "[demo] === $seq: playing bag at rate $RATE (Dynablox stops after 10 evaluated GT frames) ==="
  t0=$(date +%s)
  timeout "$TIMEOUT" roslaunch dynablox_ros run_experiment.launch \
      bag_file:="$DATA/$seq/bag.bag" player_rate:="$RATE" \
      evaluate:=true eval_output_path:="$OUT/$name" \
      ground_truth_file:="$DATA/$seq/indices.csv" \
      config_file:="$CONFIG" visualize:=false 2>&1 \
    | grep -vE 'Integrating a pointcloud|Timings:|^\s*$' | tee "$OUT/$name.launch.log" | grep -E 'Evaluat|ERROR|FATAL|died|Error|Exception' 
  echo "[demo] $seq finished in $(( $(date +%s) - t0 )) s (load: $(cat /proc/loadavg | cut -d' ' -f1-3))"
  rosnode kill -a > /dev/null 2>&1
done

echo "[demo] === Object-level metrics (repository evaluate_data.py) ==="
cd "$EVAL_DIR"
python3 evaluate_data.py "$OUT" 2>&1 | grep -v "^/" | tee "$OUT/object_metrics.txt"
echo "[demo] === Point-level metrics ==="
python3 - "$OUT" <<'PY' 2>&1 | tee "$OUT/point_metrics.txt"
import sys, os, numpy as np
sys.path.insert(0, '.')
from evaluate_data import read_data
from data_tools import get_grid
data, names = read_data(sys.argv[1])
ms = ['point_IoU', 'point_Precision', 'point_Recall', 'cluster_IoU']
print("%-20s" % "Data" + "".join("%-22s" % m for m in ms))
for d, n in zip(data, names):
    print("%-20s" % n + "".join("%-22s" % ("%.1f +- %.1f" % (np.nanmean(get_grid(d, m)) * 100, np.nanstd(get_grid(d, m)) * 100)) for m in ms))
PY
echo "[demo] === Timings (timings.txt, ms) ==="
for t in $(find "$OUT" -name timings.txt | sort); do echo "--- $t"; cat "$t"; done

kill $ROSCORE_PID > /dev/null 2>&1; wait $ROSCORE_PID 2>/dev/null

# PASS: every sequence produced 10 evaluated frames and mean object IoU >= MIN_IOU.
python3 - "$OUT" "$MIN_IOU" <<'PY'
import sys, numpy as np
sys.path.insert(0, '.')
from evaluate_data import read_data
from data_tools import get_grid
data, names = read_data(sys.argv[1]); thr = float(sys.argv[2]); ok = len(data) > 0
for d, n in zip(data, names):
    k = len(d.get('timestamp', [])); iou = np.nanmean(get_grid(d, 'object_IoU')) * 100
    good = k >= 10 and iou >= thr; ok &= good
    print(f"[demo] {n}: {k}/10 GT frames evaluated, object IoU {iou:.1f}% -> {'ok' if good else 'BAD'}")
print("[demo] RESULT:", "PASS" if ok else "FAIL"); sys.exit(0 if ok else 1)
PY
