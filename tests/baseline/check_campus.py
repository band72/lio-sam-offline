#!/usr/bin/env python3
"""Map the campus bag and fail if the result got worse or changed.

usage: check_campus.py BAG_FOLDER [--program build/lio-sam-offline] [--map FOLDER] [--accept]

Checks that the median GPS error is below 0.35 m, and that the path is the same as the last
accepted one, accepted.csv. After an intended change, --accept stores the new path instead of
comparing it; the GPS limit still applies. --map checks a finished map instead of making one.
Needs the Python packages numpy, rosbags and pyproj.
"""
import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

from evaluate import COLUMNS, gps, gps_error, load

HERE = Path(__file__).resolve().parent
ACCEPTED = HERE / "accepted.csv"
GPS_LIMIT = 0.35  # m, median
# Runs are identical; this only allows for the rounding in accepted.csv.
SAME_TIME, SAME_POSITION, SAME_ANGLE = 1e-5, 1e-3, 1e-4  # s, m, rad


def path_changes(path, accepted):
    """What differs between the two paths, or an empty string."""
    if len(path) != len(accepted):
        return f"{len(path)} keyframes instead of {len(accepted)}"
    difference = path - accepted
    turns = np.abs((difference[:, 4:] + np.pi) % (2 * np.pi) - np.pi)
    time, position, angle = np.abs(difference[:, 0]).max(), np.linalg.norm(difference[:, 1:4], axis=1).max(), turns.max()
    # Written so that NaN counts as a change.
    if time <= SAME_TIME and position <= SAME_POSITION and angle <= SAME_ANGLE:
        return ""
    return f"up to {position:.4f} m, {angle:.5f} rad and {time:.6f} s away"


def check(folder, bag, accept):
    path = load(folder)
    median = np.median(gps_error(path, gps(bag)))
    good = bool(median < GPS_LIMIT)
    print(f"{'ok  ' if good else 'FAIL'} median GPS error {median:.3f} m (limit {GPS_LIMIT} m)")
    if accept:
        if good:
            np.savetxt(ACCEPTED, path, "%.6f", ",", header=",".join(COLUMNS), comments="")
        print(f"{'stored as' if good else 'not stored as'} {ACCEPTED}")
        return good
    if not ACCEPTED.exists():
        print("FAIL no accepted path yet: run again with --accept")
        return False
    changes = path_changes(path, np.loadtxt(ACCEPTED, delimiter=",", skiprows=1))
    print(f"FAIL path changed: {changes}. If intended, run again with --accept" if changes else "ok   same path as accepted")
    return good and not changes


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--program", type=Path, default=HERE.parents[1] / "build/lio-sam-offline")
    parser.add_argument("--map", type=Path)
    parser.add_argument("--accept", action="store_true")
    args = parser.parse_args()
    if args.map:
        return 0 if check(args.map, args.bag, args.accept) else 1

    work = Path(tempfile.mkdtemp(prefix="lio-sam-campus-"))
    folder = work / "map"
    run = [args.program.resolve(), "process", args.bag, "--config", HERE / "campus.yaml", "--out", folder]
    passed = subprocess.run(run).returncode == 0 and check(folder, args.bag, args.accept)
    if passed:
        shutil.rmtree(work)
    else:
        print(f"output kept in {work}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
