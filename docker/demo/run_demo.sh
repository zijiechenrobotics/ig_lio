#!/bin/bash
# Headless iG-LIO run on an NCLT bag made by nclt_to_bag.py, then ATE vs. NCLT ground truth.
#   run_demo.sh [bag] [groundtruth.csv] [rate]
# Defaults: /data/nclt_2013-01-10.bag, /data/nclt_raw/groundtruth_2013-01-10.csv, rate 1.0.
# Outputs go to $OUT_DIR (default: a new temporary directory): node.log, lio_odom.txt, play.log.
set -u
BAG=${1:-/data/nclt_2013-01-10.bag}
GT=${2:-/data/nclt_raw/groundtruth_2013-01-10.csv}
RATE=${3:-1.0}
OUT=${OUT_DIR:-$(mktemp -d)}
mkdir -p "$OUT"
for f in "$BAG" "$GT"; do
  [ -s "$f" ] || { echo "[demo] missing $f (see docker/fetch_nclt.sh)"; echo "[demo] RESULT: FAIL"; exit 1; }
done
source /ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}
export ROS_HOME=$OUT/ros_home
PORT=${ROS_MASTER_URI##*:}
PKG=$(rospack find ig_lio)
rm -f "$PKG/result/lio_odom.txt"

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
RC=$!
for _ in $(seq 100); do rosparam list > /dev/null 2>&1 && break; sleep 0.2; done
roslaunch /opt/demo/lio_nclt_headless.launch > "$OUT/node.log" 2>&1 &
LP=$!
sleep 3
echo "[demo] iG-LIO on $(basename "$BAG") at rate $RATE (outputs in $OUT)"
T0=$(date +%s)
rosbag play -q -r "$RATE" "$BAG" > "$OUT/play.log" 2>&1
echo "[demo] bag finished after $(( $(date +%s) - T0 )) s wall time"
sleep 3
kill -INT $LP; wait $LP
kill -INT $RC; wait $RC 2> /dev/null
cp "$PKG/result/lio_odom.txt" "$OUT/" 2> /dev/null
grep -E "Printing run time|average time usage" "$OUT/node.log" | sed 's/^.*\] >/>/'
if [ ! -s "$OUT/lio_odom.txt" ]; then
  echo "[demo] no trajectory written"; tail -20 "$OUT/node.log"; echo "[demo] RESULT: FAIL"; exit 1
fi
python3 /opt/demo/evaluate.py "$OUT/lio_odom.txt" "$GT" "$OUT/node.log" ${MAX_ATE:+--max-ate $MAX_ATE}
