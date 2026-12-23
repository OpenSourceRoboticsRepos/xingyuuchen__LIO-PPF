#!/bin/bash
# Headless comparison of LIO-SAM with kNN matching and with plane pre-fitting (PPF).
#   SEQ      KITTI raw drive in /data/kitti_raw (default 2011_09_26_drive_0084 = KITTI-6)
#   REPEATS  kNN/PPF pairs, run in the order kNN PPF PPF kNN ... (default 2)
#   RATE     rosbag play rate (default 1)
#   BAG, GT, CONFIG, EXTRA   run another bag (GT in TUM format) with another config
set -o pipefail
source /opt/ros/noetic/setup.bash
source /lio_ws/devel/setup.bash
SEQ=${SEQ:-2011_09_26_drive_0084}
REPEATS=${REPEATS:-2}
RATE=${RATE:-1}
CONFIG=${CONFIG:-kitti.yaml}
EXTRA=${EXTRA:-/opt/demo/empty.yaml}
OUT=${OUT_DIR:-$(mktemp -d)}/$SEQ
mkdir -p "$OUT"
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
export ROS_LOG_DIR="$OUT/roslog"

if [ -z "$BAG" ]; then
    BAG=$OUT/$SEQ.bag
    GT=$OUT/$SEQ.gt.tum
    if [ ! -s "$GT" ] || [ ! -s "$BAG" ]; then
        echo "[demo] converting $SEQ with the repository's kitti2bag.py"
        python3 /opt/demo/kitti_to_bag.py "${KITTI_RAW:-/data/kitti_raw}" "$SEQ" "$BAG" "$GT" \
            > "$OUT/convert.log" 2>&1 || { tail -20 "$OUT/convert.log"; echo "[demo] RESULT: FAIL"; exit 1; }
    fi
fi
rm -f "$OUT"/knn_* "$OUT"/ppf_*

run_one() {    # mode index
    local ppf=true
    [ "$1" = knn ] && ppf=false
    local log=$OUT/$1_$2
    echo "[demo] $1 run $2, host load $(cut -d' ' -f1 /proc/loadavg)"
    roslaunch /opt/demo/lio_ppf_headless.launch config:="$CONFIG" extra:="$EXTRA" ppf:=$ppf \
        > "$log.log" 2>&1 &
    local launch=$!
    for _ in $(seq 60); do
        rosnode list 2> /dev/null | grep -q lio_sam_mapOptmization && break
        sleep 0.5
    done
    python3 /opt/demo/record_odom.py "$log.tum" &
    local recorder=$!
    sleep 4
    rosbag play --quiet -r "$RATE" "$BAG" > "$log.play" 2>&1
    sleep 3
    kill -INT $recorder
    wait $recorder 2> /dev/null
    kill -INT $launch    # the nodes print their timers when they end
    wait $launch 2> /dev/null
}

for i in $(seq "$REPEATS"); do
    if [ $((i % 2)) = 1 ]; then order="knn ppf"; else order="ppf knn"; fi
    for mode in $order; do run_one "$mode" "$i"; done
done
python3 /opt/demo/evaluate.py "$OUT" "$SEQ" "$GT" | tee "$OUT/result.txt"
