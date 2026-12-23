#!/bin/bash
# Faster-LIO with kNN and with PPF, offline (one scan after the other, no playback).
#   BAG      NCLT bag with /points_raw and /imu_raw as config/velodyne.yaml expects
#   GT_CSV   NCLT ground truth (groundtruth_<date>.csv)
#   REPEATS  kNN/PPF pairs (default 2)
set -o pipefail
source /opt/ros/noetic/setup.bash
source /faster_ws/devel/setup.bash
: "${BAG:?set BAG}" "${GT_CSV:?set GT_CSV}"
REPEATS=${REPEATS:-2}
OUT=${OUT_DIR:-$(mktemp -d)}/faster_lio
mkdir -p "$OUT/Log"
cd "$OUT" || exit 1
CONFIG=/faster_ws/src/faster_lio/config/velodyne.yaml
# The point cloud is not accumulated for a PCD file; nothing else is changed.
sed 's/pcd_save_en: true/pcd_save_en: false/' "$CONFIG" > ppf.yaml
sed 's/^is_extract_large_planes: true/is_extract_large_planes: false/' ppf.yaml > knn.yaml
for i in $(seq "$REPEATS"); do
    if [ $((i % 2)) = 1 ]; then order="knn ppf"; else order="ppf knn"; fi
    for mode in $order; do
        echo "[demo] Faster-LIO $mode run $i, host load $(cut -d' ' -f1 /proc/loadavg)"
        rosrun faster_lio run_mapping_offline --config_file="$PWD/$mode.yaml" --bag_file="$BAG" \
            --time_log_file="$PWD/${mode}_$i.csv" --traj_log_file="$PWD/${mode}_$i.tum" \
            > "${mode}_$i.log" 2>&1
    done
done
python3 /opt/demo/evaluate_faster_lio.py "$OUT" "$GT_CSV" | tee "$OUT/result.txt"
