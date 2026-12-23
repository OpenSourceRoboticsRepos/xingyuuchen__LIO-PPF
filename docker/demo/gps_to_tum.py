#!/usr/bin/env python3
"""GPS fixes of a LIO-SAM bag -> local east/north/up positions in TUM format.

    gps_to_tum.py <bag> <output.tum> [topic]

Table II of the paper takes the GPS of the LIO-SAM bags as ground truth.
"""
import sys

import numpy as np
import rosbag

A = 6378137.0
E2 = 6.69437999014e-3


def ecef(lat, lon, alt):
    n = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    return np.array([(n + alt) * np.cos(lat) * np.cos(lon),
                     (n + alt) * np.cos(lat) * np.sin(lon),
                     (n * (1 - E2) + alt) * np.sin(lat)])


def main():
    topic = sys.argv[3] if len(sys.argv) > 3 else "/gps/fix"
    origin = rot = None
    with rosbag.Bag(sys.argv[1]) as bag, open(sys.argv[2], "w", encoding="ascii") as out:
        for _, msg, _ in bag.read_messages(topics=[topic]):
            lat, lon = np.radians([msg.latitude, msg.longitude])
            point = ecef(lat, lon, msg.altitude)
            if origin is None:
                origin = point
                rot = np.array([
                    [-np.sin(lon), np.cos(lon), 0],
                    [-np.sin(lat) * np.cos(lon), -np.sin(lat) * np.sin(lon), np.cos(lat)],
                    [np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)]])
            east, north, up = rot @ (point - origin)
            out.write("%.6f %.4f %.4f %.4f 0 0 0 1\n" % (
                msg.header.stamp.to_sec(), east, north, up))


if __name__ == "__main__":
    main()
