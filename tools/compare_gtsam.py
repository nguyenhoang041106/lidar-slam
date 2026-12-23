#!/usr/bin/env python3
"""Checks the pose graph solver against GTSAM (https://gtsam.org).

    pip install gtsam numpy
    git clone --depth 1 https://github.com/david-m-rosen/SE-Sync /tmp/SE-Sync
    python3 tools/compare_gtsam.py /tmp/SE-Sync/data/{CSAIL,intel,manhattan,kitti_00}.g2o

Both programs minimise the sum of squared, weighted errors of all measurements. They
write the error of one measurement slightly differently (GTSAM takes the logarithm of the
remaining motion, this project its x, y and angle), so their optima differ slightly too.
For a fair comparison this script measures both solutions with one formula of its own,
the second kind. GTSAM is started from this project's solution: were there a better one
nearby, it would move there.
"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import gtsam
import numpy as np

SLAM = Path(__file__).resolve().parent.parent / "build/slam"


def read_poses(path):
    lines = (line.split() for line in path.open())
    return {int(t[1]): np.array(t[2:5], float) for t in lines if t and t[0] == "VERTEX_SE2"}


def read_edges(path):
    lines = (line.split() for line in path.open())
    return np.array([t[1:] for t in lines if t and t[0] == "EDGE_SE2"], float)


def cost(poses, edges):
    """Sum of squared errors, written from the definition and not shared with the C++ code."""
    a = np.array([poses[int(i)] for i in edges[:, 0]])
    b = np.array([poses[int(i)] for i in edges[:, 1]])
    step = b[:, :2] - a[:, :2]
    z = edges[:, 2:5]

    def rotate_back(v, angle):
        c, s = np.cos(angle), np.sin(angle)
        return np.stack([c * v[:, 0] + s * v[:, 1], c * v[:, 1] - s * v[:, 0]], 1)

    x, y = rotate_back(rotate_back(step, a[:, 2]) - z[:, :2], z[:, 2]).T
    angle = b[:, 2] - a[:, 2] - z[:, 2]
    t = np.arctan2(np.sin(angle), np.cos(angle))
    xx, xy, xt, yy, yt, tt = edges[:, 5:11].T
    return float(np.sum(xx * x * x + yy * y * y + tt * t * t
                        + 2 * (xy * x * y + xt * x * t + yt * y * t)))


def main():
    print("| Graph | Poses | Measurements | Error, this solver | Error, GTSAM "
          "| Largest shift | Time, this solver |")
    print("|---|---|---|---|---|---|---|")
    for path in map(Path, sys.argv[1:]):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder) / "out.g2o"
            text = subprocess.run([SLAM, "graph", path, out], check=True, capture_output=True,
                                  text=True).stdout
            mine = read_poses(out)
            graph, start = gtsam.readG2o(str(out), False)
        edges = read_edges(path)
        # All poses together may move freely, so the first one is held.
        first = min(mine)
        graph.add(gtsam.PriorFactorPose2(first, start.atPose2(first),
                                         gtsam.noiseModel.Diagonal.Sigmas(np.full(3, 1e-6))))
        parameters = gtsam.LevenbergMarquardtParams()
        parameters.setRelativeErrorTol(1e-10)
        solved = gtsam.LevenbergMarquardtOptimizer(graph, start, parameters).optimize()
        theirs = {}
        for key in mine:
            p = solved.atPose2(key)
            theirs[key] = np.array([p.x(), p.y(), p.theta()])
        shift = max(np.hypot(*(mine[key] - theirs[key])[:2]) for key in mine)
        seconds = re.search(r"([\d.]+) s\b", text)[1]
        print(f"| {path.stem} | {len(mine)} | {len(edges)} | {cost(mine, edges):.3f} "
              f"| {cost(theirs, edges):.3f} | {1000 * shift:.1f} mm | {seconds} s |", flush=True)


if __name__ == "__main__":
    main()
