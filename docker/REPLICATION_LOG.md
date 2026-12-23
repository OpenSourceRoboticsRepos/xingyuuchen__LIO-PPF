---
venue: IROS
year: 2023
repo: xingyuuchen__LIO-PPF
url: https://github.com/xingyuuchen/LIO-PPF
commit: 8805d88
paper: "LIO-PPF: Fast LiDAR-Inertial Odometry via Incremental Plane Pre-Fitting and Skeleton Tracking"
languages: C++ (+ one Python tool)
ros: ROS 1 Noetic (repo era Melodic)
upstream_docker: "Dockerfile in the root is LIO-SAM's own (Kinetic): it clones TixiaoShan/LIO-SAM and does not build this repository; not built"
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/fetch_data.py, docker/cmake/ (FindGLOG, flags, OpenCV shim), docker/demo/ (run_demo.sh, evaluate.py, kitti_to_bag.py, gps_to_tum.py, record_odom.py, run_faster_lio.sh, evaluate_faster_lio.py, launch and yaml), docker/patches/thread_buffers.patch (not applied)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: KITTI raw drives 0084, 0002, 0064 of 2011_09_26 (2.0 GB, Velodyne and OXTS only, by range requests from the public S3 bucket), LIO-SAM campus_small bag (1.75 GB, Google Drive); NCLT 2013-01-10 first 329 s, from an earlier replication"
demo: "LIO-SAM with kNN and with PPF on the same KITTI drive (kNN PPF PPF kNN), local map size, residual and total time from the code's own timers and APE with evo, against Tables I and II; PASS/FAIL"
run_command: "docker build --progress=plain -f docker/Dockerfile.demo -t lio-ppf:demo . && python3 docker/fetch_data.py <data>/kitti_raw 2011_09_26_drive_0084 && docker run --rm -v <data>:/data lio-ppf:demo"
result: partial
result_detail: "KITTI-6: local map 44.3k -> 16.1k points (paper 44.3k -> 15.9k), residual 5.7x faster (paper 4.6x), total 2.3x (paper 1.76x), APE 0.235 -> 0.254 m (paper 0.342 -> 0.328): PASS; KITTI-2 PASS; LIOSAM-1 APE 0.808 -> 0.765 m (paper 0.739 -> 0.719): PASS; KITTI-4 passes in 2 of 4 batches (one PPF run diverged at host load 20-27, one batch 6 mm over the APE limit); Faster-LIO with PPF on 1/3 of NCLT-1: same APE (0.72 vs 0.70 m) but slower than kNN on 3 CPUs (residual 1.2x, whole scan 1.5x), so the speed criterion fails"
fixes: "own Noetic image (GTSAM 4.0 PPA, packages.ros.org); FindGLOG.cmake added; C++14 for PCL 1.10; opencv/cv.h shim for OpenCV 4; -DDEBUG to enable the timers; launch file without RViz; kitti2bag functions called without the camera images; in faster-lio-ppf: broken header symlinks replaced by this repo's headers, gcc-9 passed on the CMake command line (endless reconfiguration otherwise), absolute time stamps in the trajectory"
image_size: 5.2 GB
build_minutes: 6
work_minutes: 95
date: "2026-12-23"
---

## Summary

LIO-PPF builds in a ROS Noetic image without source changes. Its config has a switch, `is_extract_large_planes`, that gives the paper's kNN baseline, so both versions run from the same binary.
On KITTI-6, KITTI-2 and LIOSAM-1 the main claims hold: the local map sizes agree with Table I to within about 2 % (4 % in the first KITTI-6 batch), the residual step is 4 to 6 times faster on KITTI, and the APE is close to the baseline.

The result is **partial**, for three reasons:

- KITTI-4 meets the criteria in only two of four batches. In one PPF run the estimate diverged while other jobs loaded the host.
- PPF was slightly less accurate than kNN on KITTI-6 and KITTI-4 here. In the paper it is slightly better.
- In the second repository, faster-lio-ppf, the accuracy is kept but PPF is slower than kNN in the default setting on 3 CPUs.

Only 3 of the 11 rows of Table I and 4 of the 9 rows of Table II were run.

## Repository

- `lio_sam` catkin package, a modified LIO-SAM. The change is in `src/mapOptmization.cpp` (`surfOptimizationOurs`) and `include/plane_tracker.h`, `ransac.h`, `sac_model*.h`.
- Configs for KITTI, NCLT, ULHK and the LIO-SAM bags; every launch file starts RViz. One branch, 9 issues.
- `include/timer.h` has timers for each step of Table I, compiled only with `-DDEBUG`.
- The second repository of the paper, [faster-lio-ppf](https://github.com/xingyuuchen/faster-lio-ppf) (commit deebd6c), has the same plane tracker in Faster-LIO.
- Table IV of the paper is for FAST-LIO2 with PPF; that code is not published.

## Steps

1. Read the paper (arXiv 2302.14674v3), Tables I to V also from the page images. In Table I, total = PPF + local map + scan match + a constant that is the same with kNN and PPF. `evaluate.py` computes the total in that way, with the constant taken as "project and deskew" + "Extract Feature".
2. **Criteria, written before the first run** (kNN vs PPF, `config/kitti.yaml` unchanged, playback at 1x, mean of at least two runs):
   - C1: local map ratio PPF/kNN at most the paper's ratio + 0.10.
   - C2: residual step at least 2.0x faster.
   - C3: total per scan at least 1.3x faster.
   - C4: APE with PPF at most max(1.2 x kNN, kNN + 0.1 m).
   - C5: APE with PPF at most 1.5x the paper's.
   - LIOSAM-1, which has no row in Table I: ratio at most 0.80, 1.5x, 1.15x, C4 and C5.
   - Faster-LIO on NCLT-1: IEKF and residual time below 0.85x kNN, C4, and APE at most 1.5 x 1.365 m.

   They were not changed afterwards.
3. Build. Problems found, all solved in `docker/`:
   - `find_package(GLOG REQUIRED)` stops the configuration on Ubuntu 20.04: neither CMake nor `libgoogle-glog-dev` provides a GLOG module or configuration file. `FindGLOG.cmake` added. Issue 5 of the repo reports a related problem at the link step (undefined references to glog). That one appears with glog 0.6.0 installed from source: its configuration file does not set `GLOG_LIBRARIES`, so nothing is linked. This was reproduced with a small program that uses `src/timer.cpp`, and the same `FindGLOG.cmake` solves it.
   - PCL 1.10 needs C++14, and `opencv/cv.h` does not exist in OpenCV 4: flags and a shim header.
   - faster-lio-ppf: five headers are symbolic links to `/home/xingyuuchen/...` (its issue #1), replaced by the files of this repo.
   - faster-lio-ppf: `CMakeLists.txt` sets the compiler before `project()`. With `catkin_make` CMake then configured again and again ("You have changed variables that require your cache to be deleted") for 11 minutes until stopped. Passing the same compiler on the command line solves it.
4. Data. `fetch_data.py` reads only the Velodyne and OXTS members of the KITTI archives. The bag is made with the functions of the repo's `kitti2bag.py`; only the camera part is left out. The ground truth is the OXTS pose in the Velodyne frame. For LIOSAM-1 it is the GPS of the bag, as in the paper.
5. KITTI-6: the evaluation of the first batch crashed (evo 1.21 needs an older `rosbags`; pinned to 0.9.16). The recorded runs were evaluated afterwards: PASS. A second batch with the final image: PASS.
6. KITTI-2: PASS. KITTI-4: FAIL while the host load rose from 6 to 27. The PPF step took 53 and 83 ms instead of 1 ms, scans were dropped, and the second PPF run diverged (APE 216 m). Repeated with the same criteria at load 5 to 8: PASS. Repeated once more with `OMP_WAIT_POLICY=passive`: FAIL, by 6 mm in C4.
7. Faster-LIO on NCLT: FAIL twice on the speed criteria, at load 13-32 and again at 18-31. The plane tracker uses OpenMP with 4 fixed threads and the residual step uses TBB. With `OMP_WAIT_POLICY=passive`, so that idle OpenMP threads do not spin, the residual step takes 0.55x and the IEKF 0.61x the kNN time. The whole scan is still slower than with kNN.
8. LIOSAM-1, one pair of runs: PASS.

## Result

LIO-SAM, kNN -> PPF, mean of the runs of each batch:

| Sequence | Quantity | This run | Paper (Tables I, II) |
|---|---|---|---|
| KITTI-6 (drive 0084), final batch | local map points | 44278 -> 16103 (0.36) | 44.3k -> 15.9k (0.36) |
| | residual, ms | 7.20 -> 1.27 (5.7x) | 4.12 -> 0.90 (4.6x) |
| | total per scan, ms | 94.0 -> 41.0 (2.3x) | 93.23 -> 52.93 (1.76x) |
| | APE, m | 0.235 -> 0.254 | 0.342 -> 0.328 |
| KITTI-2 (drive 0002) | local map points | 41642 -> 16026 (0.38) | 41.6k -> 15.7k (0.38) |
| | residual, ms | 5.17 -> 1.02 (5.0x) | 3.80 -> 0.99 (3.8x) |
| | total per scan, ms | 81.5 -> 33.3 (2.4x) | 91.25 -> 51.77 (1.76x) |
| | APE, m | 0.050 -> 0.050 | 1.551 -> 1.547 |
| KITTI-4 (drive 0064), low load | local map points | 36668 -> 16734 (0.46) | 37.3k -> 17.0k (0.46) |
| | residual, ms | 4.24 -> 1.02 (4.1x) | 2.95 -> 0.73 (4.0x) |
| | total per scan, ms | 84.9 -> 44.1 (1.9x) | 93.96 -> 58.02 (1.62x) |
| | APE, m | 0.845 -> 0.959 | 1.268 -> 0.960 |
| LIOSAM-1 (campus small) | local map points | 84863 -> 64433 (0.76) | not given |
| | residual, ms | 5.28 -> 2.90 (1.8x) | not given |
| | total per scan, ms | 85.4 -> 70.1 (1.2x) | not given |
| | APE, m | 0.808 -> 0.765 | 0.739 -> 0.719 |

All batches:

| Batch | Host load at the start of each run | APE kNN, m | APE PPF, m | Result |
|---|---|---|---|---|
| KITTI-6, first | 7-15 | 0.235, 0.235 | 0.250, 0.261 | PASS |
| KITTI-6, final image | 4-9 | 0.235, 0.235 | 0.259, 0.249 | PASS |
| KITTI-2 | 5-8 | 0.050 x3 | 0.049, 0.050, 0.051 | PASS |
| KITTI-4, loaded host | 7-27 | 0.839, 0.841 | 0.875, **216.2** | FAIL (C2 to C5) |
| KITTI-4, repeated | 5-8 | 0.848, 0.841 | 1.031, 0.887 | PASS |
| KITTI-4, `OMP_WAIT_POLICY=passive` | 4-6 | 0.841, 0.841 | 0.978, 1.051 | FAIL (C4: 1.015 > 1.009) |
| LIOSAM-1 | 22-34 | 0.808 | 0.765 | PASS |

Faster-LIO on NCLT 2013-01-10 (first 329 s, 360 m of 1.14 km), kNN -> PPF, mean of two runs:

| Setting | Residual, ms | IEKF, ms | Whole scan, ms | APE, m | Result |
|---|---|---|---|---|---|
| default, first | 2.03 -> 2.51 | 9.60 -> 11.58 | 12.3 -> 20.3 | 0.721 -> 0.697 | FAIL |
| default, repeated | 1.73 -> 2.13 | 8.11 -> 9.77 | 9.9 -> 14.8 | 0.720 -> 0.697 | FAIL |
| `OMP_WAIT_POLICY=passive` (chosen after the failures) | 1.75 -> 0.95 | 8.18 -> 5.01 | 9.8 -> 13.2 | 0.729 -> 0.692 | meets the criteria |
| paper, whole sequence | 2.54 -> 1.72 (FAST-LIO2) | 11.66 -> 7.98 (FAST-LIO2) | not given | 1.239 -> 1.365 (Faster-LIO) | |

Final demo output:

```
[demo] == KITTI-6 (2011_09_26_drive_0084), mean of the runs ==
[demo] local map (points)     kNN 44278  PPF 16103  (paper 44300 -> 15900)  ratio 0.36 <= 0.46: ok
[demo] residual (ms)          kNN 7.20  PPF 1.27  (paper 4.12 -> 0.90)  speed-up 5.66 >= 2.0: ok
[demo] total per scan (ms)    kNN 94.0  PPF 41.0  (paper 93.2 -> 52.9)  speed-up 2.29 >= 1.30: ok
[demo] APE RMSE (m)           kNN 0.235  PPF 0.254  (paper 0.342 -> 0.328)  PPF <= 0.335: ok
[demo] APE vs paper (m)       kNN 0.235  PPF 0.254  (paper 0.342 -> 0.328)  PPF <= 0.492: ok
[demo] RESULT: PASS
```

### Findings in the code

1. **Out-of-bounds write when OpenMP gives fewer threads than asked.** `include/sac_model_plane.h` lines 268 and 312 size each thread's buffer as `n_pts / num_threads_ + 1`, and `FastPushBack` (`include/reducible_vector.h`) writes without a bounds check; the check in `ReductionMergeWith` comes after the write. With `OMP_THREAD_LIMIT=1` the kNN versions run normally, but with PPF:
   - Faster-LIO aborted in both runs right after the IMU initialisation (`malloc(): invalid size (unsorted)`).
   - LIO-SAM on KITTI-6: `mapOptmization` aborted with the same message or with the later check ("Array index out of bounds: (2934 / 2932)"), and roslaunch restarted it 78 times during the drive.

   `docker/patches/thread_buffers.patch` (**not applied** in the image) lets the buffer grow when it is full and removes the late check. Tested in a rebuilt copy, with 2 CPUs: with `OMP_THREAD_LIMIT=1` KITTI-6 passes (one pair, APE 0.234 -> 0.256 m) and Faster-LIO ends normally (two pairs, APE 0.730 -> 0.700 m). With the default 4 threads, three PPF runs of KITTI-6 with the patch and three without, interleaved: pre-fitting 1.3, 2.1, 1.3 ms against 1.0, 1.4, 1.3 ms, APE 0.254-0.268 m against 0.256-0.270 m. A first version of the fix, with every buffer sized for `n_pts`, also worked but took 3.6 and 3.7 ms, so it was dropped.

   This does not explain the crash in `free()` of issue 9. The address in that trace, 0x15df1, is exactly the size field (with its in-use bit) that malloc keeps before a block of 1866 points of 48 bytes, the number of points printed just before the crash. This is what happens when PCL and the program are compiled with different Eigen alignments. A small program that filters 1866 points with `pcl::ExtractIndices` crashes in the same way when it is compiled with `-mavx` against Ubuntu's PCL, and runs without that flag. How the program of the issue was compiled is not known.
2. **Fixed 4 threads in the plane tracker** (`num_parallel = 4`, `sac_model_plane.h:55`), independent of `numberOfCores`. With fewer free cores this step went from 1 ms to 53-83 ms.
3. **Skeleton matches are not reset between scans in faster-lio-ppf.** In `ObsModelOurs`, `point_selected_surf_[i]` is only ever set to true for plane points, so an old match can stay. A test with the reset gave the same APE (0.698 vs 0.692 m), so no effect was seen on this data.
4. The pre-fitting is not in the timers of faster-lio-ppf, and Table IV has no column for it. In the runs above, whole scans are slower with PPF even when the IEKF is faster. With one OpenMP thread, the patch of finding 1 and 2 CPUs they took about the same time (13.7 -> 13.1 ms, mean of two pairs that vary by up to 3 ms).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/xingyuuchen__LIO-PPF.git
cd xingyuuchen__LIO-PPF
docker build --progress=plain -f docker/Dockerfile.demo -t lio-ppf:demo .
python3 docker/fetch_data.py <data>/kitti_raw 2011_09_26_drive_0084 2011_09_26_drive_0002 2011_09_26_drive_0064
R="docker run --rm -v <data>:/data"
$R lio-ppf:demo                                   # KITTI-6
$R -e SEQ=2011_09_26_drive_0002 -e REPEATS=3 lio-ppf:demo
$R -e SEQ=2011_09_26_drive_0064 lio-ppf:demo

# LIOSAM-1: campus_small_dataset.bag from the Google Drive folder in the LIO-SAM README, in <data>
$R lio-ppf:demo bash -c "source /opt/ros/noetic/setup.bash; \
  python3 /opt/demo/gps_to_tum.py /data/campus_small_dataset.bag /tmp/gps.tum; \
  SEQ=campus_small_dataset BAG=/data/campus_small_dataset.bag GT=/tmp/gps.tum CONFIG=params.yaml \
  EXTRA=/opt/demo/campus.yaml REPEATS=1 /opt/demo/run_demo.sh"

# Faster-LIO: NCLT bag with /points_raw and /imu_raw, made as in the iG-LIO replication
# (OpenSourceRoboticsRepos/zijiechenrobotics__ig_lio, docker/fetch_nclt.sh and docker/demo/nclt_to_bag.py)
$R -e BAG=/data/nclt_2013-01-10.bag -e GT_CSV=/data/nclt_raw/groundtruth_2013-01-10.csv \
  lio-ppf:demo bash /opt/demo/run_faster_lio.sh     # also with -e OMP_WAIT_POLICY=passive
```

To keep the logs and trajectories, mount a writable folder at `/out`.

## Limitations / notes

- All runs used `--cpus=3` (builds: 3 jobs) on a machine shared with other jobs; the paper used 8 free cores. Times are indicative; the ratios are the result. The code still asks for 4 threads, as published.
- Not run: KITTI-1, 3, 5 and 7, LIOSAM-2 to 5, UTBM, ULHK, NCLT-2 and the simulation of Fig. 7 (its code is not in the repo).
- KITTI-2: our APE (0.05 m) is 30 times lower than the paper's 1.55 m over the same 79 m. Without alignment ours is 1.2 to 1.3 m. The RPE also differs (about 0.06 m per processed scan, paper 1.34 m), and the RPE does not depend on the alignment, so another alignment alone does not explain it. The association of the time stamps may differ too. Not confirmed.
- The paper does not say which topic was evaluated. `/lio_sam/mapping/odometry` is used here, with SE(3) alignment.
- The RPE of KITTI-6 is 0.040 m with both methods (paper 0.055 and 0.048 m), per processed scan. The RPE of LIOSAM-1 (2.5 -> 2.9 m; paper 6.9 -> 6.7 m) is not meaningful: the GPS has no orientation and ours was set to identity.
- The NCLT bag comes from an earlier replication, with its converter and only the first 329 s, so its APE is not comparable with Table III.
- KITTI data is under CC BY-NC-SA 3.0 and is not included.
- Upstream issues #1 to #9 and those of faster-lio-ppf were read; there are no other branches.

## Reviewer note (main session, 2026-12-23)

- Result `partial` confirmed. The speed-up of LIO-SAM with PPF is clear on every drive that was run at a normal load, but its accuracy is slightly lower than the baseline's on KITTI-4 and KITTI-6, not slightly higher as in the paper; 3 of 11 rows of Table I and 4 of 9 of Table II were run; and Faster-LIO with PPF is not faster here in its default setting.
- Fourth batch of KITTI-4, run by the reviewer with the final image and the same criteria (host load 7.6 to 9.4 at the start of each run): PASS. APE kNN 0.841 and 0.843 m, PPF 0.868 and 1.042 m; local map 36.3k -> 17.0k points. The host load rose to 18 during the last kNN run, so only the first pair is used for the times: residual 5.55 -> 1.34 ms (4.1x), total 107.8 -> 57.3 ms (1.9x), as in the second batch. The APE with PPF varies from run to run (0.87 to 1.05 m in the runs that did not diverge), while with kNN it stays at 0.84 m.
- The APE of KITTI-2, KITTI-4 and KITTI-6 was recomputed from the trajectories with a separate script (nearest time stamp, SE(3) alignment): within about 0.015 m of the table for all runs that did not diverge, and the same order between kNN and PPF for KITTI-4 and KITTI-6.
- The buffers sized by the requested number of threads and written without a bounds check were confirmed in the source (`sac_model_plane.h:268`, `:312`, `reducible_vector.h:20-41`).
- The patch `thread_buffers.patch` was read and applies cleanly to the replicated commit; its test logs (crash without it and a normal end with it, both with one OpenMP thread) were checked. It was written and tested after the first version of this log.
