# LIO-PPF

LIO-SAM with incremental plane pre-fitting (PPF) and skeleton tracking (IROS 2023,
doi 10.1109/IROS55552.2023.10341524). ROS 1 catkin package, still named `lio_sam`.

## Build and run

```bash
catkin_make                                 # needs GTSAM 4.0, PCL, OpenCV, glog
roslaunch lio_sam run.launch                # also kitti.launch, nclt.launch, ulhk.launch (all start RViz)
rosbag play <bag>
```

## Architecture

- `src/imageProjection.cpp`, `featureExtraction.cpp`, `imuPreintegration.cpp`: the LIO-SAM nodes.
- `src/mapOptmization.cpp`: scan-to-map matching. With `is_extract_large_planes: true` the surface
  points are split by `PlaneTracker` into skeleton points (matched to at most 5 tracked planes,
  `surfOptimizationOurs`) and other points (kNN, as in LIO-SAM); only the others enter the local map.
  With `false` it is the kNN baseline of the paper.
- `include/plane_tracker.h`, `ransac.h`, `sac_model*.h`: multi-plane RANSAC with PCA refinement
  and the incremental fitting (`is_incremental_fitting`, on in `config/kitti.yaml`).
- `include/timer.h`: per-step timers, active only with `-DDEBUG`; printed when a node ends.
- `config/doc/kitti2bag/kitti2bag.py`: KITTI raw to bag.

## Docker (replication)

The `Dockerfile` in the root is LIO-SAM's: it clones TixiaoShan/LIO-SAM and does not build this code.

```bash
docker build --progress=plain -f docker/Dockerfile.demo -t lio-ppf:demo .
python3 docker/fetch_data.py <data>/kitti_raw 2011_09_26_drive_0084
docker run --rm --cpus=3 -v <data>:/data lio-ppf:demo
```

- `docker/demo/run_demo.sh`: kNN and PPF runs one after the other, then `evaluate.py` (Tables I and II).
- `docker/demo/run_faster_lio.sh`: the same comparison for faster-lio-ppf on an NCLT bag.
- `docker/cmake/`: `FindGLOG.cmake`, the C++14 and `-DDEBUG` flags, and a header shim for OpenCV 4.
