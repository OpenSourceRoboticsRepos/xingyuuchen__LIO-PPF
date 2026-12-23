#!/usr/bin/env python3
"""Fetch the public data used by the LIO-PPF demo (Python 3 standard library only).

    python3 docker/fetch_data.py <data>/kitti_raw 2011_09_26_drive_0084

For each KITTI raw drive, only the members that LIO-SAM needs are read from the
public ZIP archives, with HTTP range requests: the Velodyne scans and the 10 Hz
OXTS packets of the "sync" archive, the 100 Hz OXTS packets of the "extract"
archive, and the calibration of the day. No image is downloaded (drive 0084:
0.73 GB instead of 4 GB). KITTI is published under CC BY-NC-SA 3.0:
https://www.cvlibs.net/datasets/kitti/raw_data.php
"""
import argparse
import http.client
import io
import os
import shutil
import sys
import time
import zipfile

HOST = "s3.eu-central-1.amazonaws.com"
PREFIX = "/avg-kitti/raw_data/"
BLOCK = 8 << 20
TRIES = 20


class HttpFile(io.RawIOBase):
    """Read-only, seekable view of a file on the KITTI bucket."""

    def __init__(self, path):
        super().__init__()
        self.path = path
        self.pos = 0
        self.size = int(self._request("HEAD", {})[0]["content-length"])

    def _request(self, method, headers, expected=None):
        for attempt in range(TRIES):
            conn = http.client.HTTPSConnection(HOST, timeout=60)
            try:
                conn.request(method, self.path, headers=headers)
                resp = conn.getresponse()
                body = resp.read()
                if resp.status == 404:
                    raise FileNotFoundError(self.path)
                if resp.status in (200, 206) and expected in (None, len(body)):
                    return {k.lower(): v for k, v in resp.getheaders()}, body
                print("HTTP", resp.status, "try", attempt, file=sys.stderr)
            except (OSError, http.client.HTTPException) as err:
                if isinstance(err, FileNotFoundError):
                    raise
                print("retry", attempt, err, file=sys.stderr)
            finally:
                conn.close()
            time.sleep(min(30, 2 * (attempt + 1)))
        raise IOError("download failed: " + self.path)

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.pos

    def seek(self, offset, whence=0):
        self.pos = offset + (0, self.pos, self.size)[whence]
        return self.pos

    def readinto(self, buf):
        count = min(len(buf), self.size - self.pos)
        if count <= 0:
            return 0
        rng = "bytes=%d-%d" % (self.pos, self.pos + count - 1)
        buf[:count] = self._request("GET", {"Range": rng}, count)[1]
        self.pos += count
        return count


def fetch(archive, wanted, out):
    """Extract the members of the archive whose path contains one of `wanted`."""
    done = 0
    with zipfile.ZipFile(io.BufferedReader(HttpFile(PREFIX + archive), BLOCK)) as zf:
        for info in zf.infolist():
            if info.is_dir() or not any(w in info.filename for w in wanted):
                continue
            target = os.path.realpath(os.path.join(out, info.filename))
            if not target.startswith(os.path.realpath(out) + os.sep):
                raise ValueError("unsafe path in archive: " + info.filename)
            if not (os.path.exists(target) and os.path.getsize(target) == info.file_size):
                os.makedirs(os.path.dirname(target), exist_ok=True)
                with zf.open(info) as src, open(target + ".part", "wb") as dst:
                    shutil.copyfileobj(src, dst, 1 << 20)
                os.replace(target + ".part", target)
            done += 1
    print(archive, done, "files", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("out")
    parser.add_argument("drives", nargs="+", help="e.g. 2011_09_26_drive_0084")
    args = parser.parse_args()
    for drive in args.drives:
        fetch(drive[:10] + "_calib.zip", ["calib_"], args.out)
        fetch("%s/%s_extract.zip" % (drive, drive), ["/oxts/"], args.out)
        fetch("%s/%s_sync.zip" % (drive, drive), ["/oxts/", "/velodyne_points/"], args.out)


if __name__ == "__main__":
    main()
