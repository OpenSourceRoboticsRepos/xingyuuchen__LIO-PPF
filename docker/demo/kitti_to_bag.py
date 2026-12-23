#!/usr/bin/env python3
"""KITTI raw drive -> bag for LIO-SAM and ground truth in TUM format.

Calls the functions of the repository's config/doc/kitti2bag/kitti2bag.py (IMU at
100 Hz from the "extract" archive, GPS, Velodyne from the "sync" archive) and
leaves out the camera images. The ground truth is the OXTS (RTK GPS/INS) pose
moved to the Velodyne frame with the calibration of the day.
"""
import importlib.util
import sys

import numpy as np
import pykitti
import rosbag
from scipy.spatial.transform import Rotation

TOOL = "/lio_ws/src/lio_sam/config/doc/kitti2bag/kitti2bag.py"


def main():
    root, drive, bag_path, gt_path = sys.argv[1:5]
    spec = importlib.util.spec_from_file_location("kitti2bag", TOOL)
    k2b = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(k2b)

    kitti = pykitti.raw(root, drive[:10], drive[-4:])
    with rosbag.Bag(bag_path, "w") as bag:
        k2b.save_imu_data_raw(bag, kitti, "imu_link", "/imu_raw")
        k2b.save_gps_fix_data(bag, kitti, "imu_link", "/gps/fix")
        k2b.save_gps_vel_data(bag, kitti, "imu_link", "/gps/vel")
        k2b.save_velo_data(bag, kitti, "velodyne", "/points_raw")

    imu_from_velo = np.linalg.inv(kitti.calib.T_velo_imu)
    with open(gt_path, "w", encoding="ascii") as out:
        for stamp, oxts in zip(kitti.timestamps, kitti.oxts):
            pose = oxts.T_w_imu @ imu_from_velo
            quat = Rotation.from_matrix(pose[:3, :3]).as_quat()
            row = [float(stamp.strftime("%s.%f"))] + list(pose[:3, 3]) + list(quat)
            out.write(" ".join("%.9f" % v for v in row) + "\n")


if __name__ == "__main__":
    main()
