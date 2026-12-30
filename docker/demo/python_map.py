"""Clean a map with the Python package `dufomap`, offline or scan by scan.

usage: python_map.py <sequence folder> <output.pcd> [offline|online] [d_p]

offline: integrate all scans, then ask for every point (as dufomap_run does).
online:  integrate a scan, then ask for its points at once with segment() (the
         row DUFOMap* of Table I). This uses one thread: with several threads
         segment() of version 1.1.1 misses some dynamic points, not always the same
         (threads write bits of the same std::vector<bool> word, see REPLICATION_LOG.md).
"""
import pathlib
import sys

import numpy as np
from dufomap import dufomap
from dufomap.utils import pcdpy3

RESOLUTION = 0.1  # v in the paper
D_S = 0.2  # d_s in the paper
MIN_RANGE = 0.2  # as in assets/config.toml


def scans(folder):
    """Yield the points (world frame) and the sensor pose of each scan."""
    for path in sorted(pathlib.Path(folder, "pcd").glob("*.pcd")):
        cloud = pcdpy3.PointCloud.from_path(str(path))
        points = cloud.np_data[:, :3].astype(np.float32)
        pose = list(cloud.viewpoint)
        distance = np.linalg.norm(points - np.array(pose[:3]), axis=1)
        yield points[distance >= MIN_RANGE], pose


def main():
    folder, output = sys.argv[1:3]
    mode = sys.argv[3] if len(sys.argv) > 3 else "offline"
    d_p = int(sys.argv[4]) if len(sys.argv) > 4 else 1
    threads = 1 if mode == "online" else 0  # 0: all
    method = dufomap(RESOLUTION, D_S, d_p, num_threads=threads)
    kept = []
    for points, pose in scans(folder):
        method.run(points, pose, cloud_transform=False)
        if mode == "online":
            dynamic = method.segment(points, pose, cloud_transform=False)
            points = points[dynamic == 0]
        kept.append(points)
    cloud = np.concatenate(kept)
    if mode == "online":
        intensity = np.zeros((len(cloud), 1), dtype=np.float32)
        pcdpy3.save_pcd(output, np.hstack([cloud, intensity]))
    else:
        method.oncePropagateCluster(if_propagate=True, if_cluster=False)
        method.outputMap(cloud, voxel_map=False, file_name=output[: -len(".pcd")])
    print(f"[python] {mode} d_p={d_p}: {len(cloud)} points in, output {output}")


if __name__ == "__main__":
    main()
