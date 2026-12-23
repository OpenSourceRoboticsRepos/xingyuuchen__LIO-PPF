#!/usr/bin/env python3
"""Compare the kNN and PPF runs of Faster-LIO on NCLT 2013-01-10 (NCLT-1)."""
import glob
import os
import re
import sys

import numpy as np
from evo.core import metrics, sync
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface

TIMER = re.compile(r"\[ +(.+?) \] average time usage: ([\d.e+-]+) ms , called times: (\d+)")


def ape(gt_csv, est_path):
    data = np.genfromtxt(gt_csv, delimiter=",")
    data = data[np.isfinite(data).all(axis=1)]
    quat = np.tile([1.0, 0.0, 0.0, 0.0], (len(data), 1))
    gt_all = PoseTrajectory3D(data[:, 1:4], quat, data[:, 0] / 1e6)
    gt, est = sync.associate_trajectories(
        gt_all, file_interface.read_tum_trajectory_file(est_path), max_diff=0.02)
    est.align(gt, correct_scale=False)
    metric = metrics.APE(metrics.PoseRelation.translation_part)
    metric.process_data((gt, est))
    return metric.get_statistic(metrics.StatisticsType.rmse), est.num_poses, gt.path_length


def main():
    folder, gt_csv = sys.argv[1:3]
    mean = {}
    for mode in ("knn", "ppf"):
        runs = []
        for log in sorted(glob.glob(os.path.join(folder, mode + "_*.log"))):
            with open(log, encoding="utf-8", errors="replace") as handle:
                times = {n.strip(): float(ms) for n, ms, _ in TIMER.findall(handle.read())}
            error, poses, length = ape(gt_csv, log[:-4] + ".tum")
            run = {
                "residual_ms": times.get("ObsModelOurs (Lidar Match)", times.get("ObsModel (Lidar Match)")),
                "mapping_ms": times.get("Incremental Mapping Ours", times.get("Incremental Mapping")),
                "iekf_ms": times["IEKF Solve and Update"],
                "scan_ms": times["Laser Mapping Single Run"],
                "ape_m": error,
            }
            runs.append(run)
            print("[demo] %s poses=%d length_m=%.1f %s" % (
                os.path.basename(log)[:-4], poses, length,
                " ".join("%s=%.3f" % item for item in run.items())))
        mean[mode] = {key: float(np.mean([r[key] for r in runs])) for key in runs[0]}
    knn, ppf = mean["knn"], mean["ppf"]
    for key in knn:
        print("[demo] %-12s kNN %.3f  PPF %.3f  ratio %.2f" % (key, knn[key], ppf[key], ppf[key] / knn[key]))
    checks = [
        ppf["iekf_ms"] < 0.85 * knn["iekf_ms"],
        ppf["residual_ms"] < 0.85 * knn["residual_ms"],
        ppf["ape_m"] <= max(1.2 * knn["ape_m"], knn["ape_m"] + 0.1),
        ppf["ape_m"] <= 1.5 * 1.365,
    ]
    print("[demo] checks (IEKF, residual, APE vs kNN, APE vs paper):", checks)
    print("[demo] RESULT: " + ("PASS" if all(checks) else "FAIL"))
    return 0 if all(checks) else 1


if __name__ == "__main__":
    sys.exit(main())
