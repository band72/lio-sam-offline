#!/usr/bin/env python3
"""Compare trajectories with GPS and with each other, after the best rigid fit.

usage: evaluate.py [--bag BAG_FOLDER] TRAJECTORY...

TRAJECTORY is a map folder, a transformations.pcd, or a .csv from trajectories/.
--bag adds the horizontal GPS comparison and needs the Python packages rosbags and pyproj.
--save-csv FOLDER also writes each trajectory as .csv.
"""
import argparse
import itertools
import re
from pathlib import Path

import numpy as np

COLUMNS = ["time", "x", "y", "z", "roll", "pitch", "yaw"]


def load(path):
    if path.is_dir():
        path = next(p for p in (path / "transformations.pcd", path / "map/transformations.pcd") if p.exists())
    if path.suffix == ".csv":
        return np.loadtxt(path, delimiter=",", skiprows=1)
    header, _, data = path.read_bytes().partition(b"DATA binary\n")
    count = int(re.search(rb"POINTS (\d+)", header).group(1))
    fields = [(n, "<f4") for n in ("x", "y", "z", "intensity", "roll", "pitch", "yaw")] + [("time", "<f8")]
    points = np.frombuffer(data, np.dtype(fields), count)
    return np.stack([points[c].astype(float) for c in COLUMNS], 1)


def gps(bag):
    from pyproj import Transformer
    from rosbags.highlevel import AnyReader

    fixes = []
    with AnyReader([bag]) as reader:
        topics = [c for c in reader.connections if c.msgtype == "sensor_msgs/msg/NavSatFix"]
        for connection, _, raw in reader.messages(connections=topics):
            m = reader.deserialize(raw, connection.msgtype)
            if m.status.status >= 0 and np.isfinite(m.latitude):
                fixes.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.longitude, m.latitude))
    fixes = np.array(fixes)
    zone = int((fixes[:, 1].mean() + 180) // 6) + 32601
    east, north = Transformer.from_crs(4326, zone, always_xy=True).transform(fixes[:, 1], fixes[:, 2])
    return np.stack([fixes[:, 0], east, north], 1)


def at(trajectory, times, axes):
    return np.stack([np.interp(times, trajectory[:, 0], trajectory[:, 1 + i]) for i in range(axes)], 1)


def distances(a, b):
    """Distances left after moving `a` onto `b` by rotation and translation."""
    u, _, v = np.linalg.svd((b - b.mean(0)).T @ (a - a.mean(0)))
    flip = np.eye(a.shape[1])
    flip[-1, -1] = np.sign(np.linalg.det(u @ v))
    return np.linalg.norm(b - ((a - a.mean(0)) @ (u @ flip @ v).T + b.mean(0)), axis=1)


def gps_error(trajectory, fixes):
    """Horizontal distance from each GPS fix taken during the trajectory."""
    seen = fixes[(fixes[:, 0] >= trajectory[0, 0]) & (fixes[:, 0] <= trajectory[-1, 0])]
    return distances(at(trajectory, seen[:, 0], 2), seen[:, 1:])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("trajectories", nargs="+", type=Path)
    parser.add_argument("--bag", type=Path)
    parser.add_argument("--save-csv", type=Path)
    args = parser.parse_args()
    runs = {p.stem if p.is_file() else p.name: load(p) for p in args.trajectories}
    fixes = gps(args.bag) if args.bag else None

    print(f"{'run':16s}{'keyframes':>10s}{'path m':>9s}" + (f"{'GPS median':>12s}{'95%':>7s}{'max':>7s}" if args.bag else ""))
    for name, t in runs.items():
        steps = at(t, np.arange(t[0, 0], t[-1, 0]), 3)
        line = f"{name:16s}{len(t):10d}{np.linalg.norm(np.diff(steps, axis=0), axis=1).sum():9.1f}"
        if fixes is not None:
            error = gps_error(t, fixes)
            line += f"{np.median(error):12.2f}{np.percentile(error, 95):7.2f}{error.max():7.2f}"
        print(line)

    if len(runs) > 1:
        print("\n3D difference between runs (m): rmse / max")
    for (a, ta), (b, tb) in itertools.combinations(runs.items(), 2):
        times = np.arange(max(ta[0, 0], tb[0, 0]), min(ta[-1, 0], tb[-1, 0]), 0.5)
        d = distances(at(ta, times, 3), at(tb, times, 3))
        print(f"  {a} vs {b}: {np.sqrt((d**2).mean()):.2f} / {d.max():.2f}")

    if args.save_csv:
        args.save_csv.mkdir(parents=True, exist_ok=True)
        for name, t in runs.items():
            np.savetxt(args.save_csv / f"{name}.csv", t, "%.6f", ",", header=",".join(COLUMNS), comments="")


if __name__ == "__main__":
    main()
