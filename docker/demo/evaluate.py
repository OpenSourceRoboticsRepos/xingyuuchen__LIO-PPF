#!/usr/bin/env python3
"""Compare the kNN and PPF runs of LIO-SAM with Tables I and II of the paper.

    evaluate.py <run folder> <sequence> <ground truth, TUM format>

Reads knn_<i>.log / ppf_<i>.log (the nodes' own timers) and the *.tum
trajectories. Prints one table and "[demo] RESULT: PASS|FAIL".
"""
import copy
import glob
import os
import re
import sys

import numpy as np
from evo.core import metrics, sync
from evo.tools import file_interface

# Table I (kNN, PPF): local map points, residual ms, total ms; Table II: APE m.
PAPER = {
    "2011_09_30_drive_0034": ("KITTI-1", (40300, 19800), (3.07, 0.80), (97.18, 61.96), (2.039, 2.026)),
    "2011_09_26_drive_0002": ("KITTI-2", (41600, 15700), (3.80, 0.99), (91.25, 51.77), (1.551, 1.547)),
    "2011_09_26_drive_0061": ("KITTI-3", (37000, 19500), (2.49, 0.78), (93.05, 62.82), (1.209, 1.398)),
    "2011_09_26_drive_0064": ("KITTI-4", (37300, 17000), (2.95, 0.73), (93.96, 58.02), (1.268, 0.960)),
    "2011_09_26_drive_0084": ("KITTI-6", (44300, 15900), (4.12, 0.90), (93.23, 52.93), (0.342, 0.328)),
    "campus_small_dataset": ("LIOSAM-1", None, None, None, (0.739, 0.719)),
}
TIMER = re.compile(r"\[ (.+?) \] mean: ([\d.e+-]+) ms, n_times: (\d+)")
LOCAL_MAP = re.compile(r"mean local map points cnt: ([\d.e+-]+), n: (\d+)")


def read_log(path):
    with open(path, encoding="utf-8", errors="replace") as handle:
        text = handle.read()
    times = {name: (float(ms), int(n)) for name, ms, n in TIMER.findall(text)}
    match = LOCAL_MAP.search(text)
    if match is None:
        raise SystemExit("[demo] no local map record in %s\n[demo] RESULT: FAIL" % path)

    def ms(name):
        return times.get(name, (0.0, 0))[0]

    # Table I of the paper: total = PPF + local map + scan match + the common steps
    # (its columns differ by the same amount with kNN and with PPF).
    common = ms("project and deskew") + ms("Extract Feature")
    return {
        "scans": times["scan2MapOptimization"][1],
        "iterations": times["LMOptimization"][1] / times["scan2MapOptimization"][1],
        "ppf_ms": ms("ExtractLargePlanes"),
        "map_ms": ms("construct local map"),
        "tree_ms": ms("Other construct kd-tree") + ms("Surf construct kd-tree")
        + ms("Corner construct kd-tree"),
        "match_ms": ms("scan2MapOptimization"),
        "residual_ms": ms("surfOptimizationOurs") + ms("surfOptimization"),
        "total_ms": ms("ExtractLargePlanes") + ms("construct local map")
        + ms("scan2MapOptimization") + common,
        "map_points": float(match.group(1)),
    }


def errors(gt_path, est_path):
    gt_all = file_interface.read_tum_trajectory_file(gt_path)
    est_all = file_interface.read_tum_trajectory_file(est_path)
    gt, est = sync.associate_trajectories(gt_all, est_all, max_diff=0.05)
    raw = copy.deepcopy(est)
    est.align(gt, correct_scale=False)
    out = {"poses": est.num_poses, "length_m": gt.path_length}
    for name, traj in (("ape_m", est), ("ape_noalign_m", raw)):
        metric = metrics.APE(metrics.PoseRelation.translation_part)
        metric.process_data((gt, traj))
        out[name] = metric.get_statistic(metrics.StatisticsType.rmse)
    metric = metrics.RPE(metrics.PoseRelation.translation_part, 1, metrics.Unit.frames)
    metric.process_data((gt, est))
    out["rpe_m"] = metric.get_statistic(metrics.StatisticsType.rmse)
    return out


def main():
    folder, sequence, gt_path = sys.argv[1:4]
    label, points, residual, total, ape = PAPER.get(sequence, (sequence, None, None, None, None))
    mean = {}
    for mode in ("knn", "ppf"):
        runs = []
        for log in sorted(glob.glob(os.path.join(folder, mode + "_*.log"))):
            run = read_log(log)
            run.update(errors(gt_path, log[:-4] + ".tum"))
            runs.append(run)
            print("[demo] %s %s" % (os.path.basename(log)[:-4], " ".join(
                "%s=%.4g" % item for item in run.items())))
        if not runs:
            raise SystemExit("[demo] no %s run in %s\n[demo] RESULT: FAIL" % (mode, folder))
        mean[mode] = {key: float(np.mean([r[key] for r in runs])) for key in runs[0]}

    knn, ppf = mean["knn"], mean["ppf"]
    checks = []

    def report(name, key, ref, fmt, ok, rule):
        checks.append(ok)
        paper = "paper " + " -> ".join(fmt % v for v in ref) if ref else "not in the paper"
        print("[demo] %-22s kNN %s  PPF %s  (%s)  %s: %s" % (
            name, fmt % knn[key], fmt % ppf[key], paper, rule, "ok" if ok else "NOT MET"))

    ratio = ppf["map_points"] / knn["map_points"]
    limit = points[1] / points[0] + 0.10 if points else 0.80
    print("[demo] == %s (%s), mean of the runs ==" % (label, sequence))
    report("local map (points)", "map_points", points, "%.0f", ratio <= limit,
           "ratio %.2f <= %.2f" % (ratio, limit))
    speedup = knn["residual_ms"] / ppf["residual_ms"]
    limit = 2.0 if points else 1.5
    report("residual (ms)", "residual_ms", residual, "%.2f", speedup >= limit,
           "speed-up %.2f >= %.1f" % (speedup, limit))
    speedup = knn["total_ms"] / ppf["total_ms"]
    limit = 1.3 if points else 1.15
    report("total per scan (ms)", "total_ms", total, "%.1f", speedup >= limit,
           "speed-up %.2f >= %.2f" % (speedup, limit))
    limit = max(1.2 * knn["ape_m"], knn["ape_m"] + 0.1)
    report("APE RMSE (m)", "ape_m", ape, "%.3f", ppf["ape_m"] <= limit,
           "PPF <= %.3f" % limit)
    if ape:
        report("APE vs paper (m)", "ape_m", ape, "%.3f", ppf["ape_m"] <= 1.5 * ape[1],
               "PPF <= %.3f" % (1.5 * ape[1]))
    print("[demo] RESULT: " + ("PASS" if all(checks) else "FAIL"))
    return 0 if all(checks) else 1


if __name__ == "__main__":
    sys.exit(main())
