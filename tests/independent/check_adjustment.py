#!/usr/bin/env python3
"""Repeats Adjust map without any code of this program or of GTSAM, and compares the results.

    python3 tests/independent/check_adjustment.py MAP_FOLDER

MAP_FOLDER is a saved map whose last step was Adjust map. Needs only NumPy. Solves the least-squares problem described in
docs/guide/methodology.md from the path before the adjustment (unadjusted.pcd) and the landmarks (landmarks.csv), by
Gauss-Newton with dense normal equations. Prints how far the path and its estimated accuracy differ from what the program
saved, and the global test, to compare with the survey report. Exits with 1 if the paths differ by more than 2 mm or 0.01
degrees. With control in all three directions they agree within 0.02 mm; without heights the tilt of the map is only weakly
determined, and both programs stop up to about 1 mm apart.
"""
import csv
import sys
from pathlib import Path

import numpy as np

# As stated in the paper: standard deviations in metres and radians.
STEP_ROTATION, STEP_POSITION, STEP_LEAST = 0.005, 0.02, 0.05
SIGHTING, SURVEY, NOT_USED = 0.05, 0.01, 10.0
LEVEL, HEADING, PLACE, HELD = 0.02, 10.0, 1e3, 1e-4


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp_rotation(w):
    a = np.linalg.norm(w)
    k = skew(w)
    if a < 1e-9:
        return np.eye(3) + k
    return np.eye(3) + np.sin(a) / a * k + (1 - np.cos(a)) / a**2 * k @ k


def log_rotation(r):
    a = np.arccos(np.clip((np.trace(r) - 1) / 2, -1, 1))
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / 2
    return v if a < 1e-7 else v * a / np.sin(a)


def left_jacobian(w):
    a = np.linalg.norm(w)
    k = skew(w)
    if a < 1e-5:
        return np.eye(3) + k / 2 + k @ k / 6
    return np.eye(3) + (1 - np.cos(a)) / a**2 * k + (a - np.sin(a)) / a**3 * k @ k


def exp_pose(x):  # rotation first
    return exp_rotation(x[:3]), left_jacobian(x[:3]) @ x[3:]


def log_pose(r, t):
    w = log_rotation(r)
    return np.concatenate([w, np.linalg.solve(left_jacobian(w), t)])


def between(a, b):
    return a[0].T @ b[0], a[0].T @ (b[1] - a[1])


def times(a, b):
    return a[0] @ b[0], a[0] @ b[1] + a[1]


def euler(roll, pitch, yaw):
    c, s = np.cos, np.sin
    rx = np.array([[1, 0, 0], [0, c(roll), -s(roll)], [0, s(roll), c(roll)]])
    ry = np.array([[c(pitch), 0, s(pitch)], [0, 1, 0], [-s(pitch), 0, c(pitch)]])
    rz = np.array([[c(yaw), -s(yaw), 0], [s(yaw), c(yaw), 0], [0, 0, 1]])
    return rz @ ry @ rx


def read_path(file):
    raw = Path(file).read_bytes()
    end = raw.index(b"\n", raw.index(b"\nDATA ") + 1) + 1
    head = {l.split()[0]: l.split()[1:] for l in raw[:end].decode().splitlines() if l and l[0] != "#"}
    kinds = {("F", "4"): "f4", ("F", "8"): "f8", ("U", "4"): "u4", ("I", "4"): "i4", ("U", "1"): "u1", ("U", "8"): "u8"}
    counts = [int(c) for c in head.get("COUNT", ["1"] * len(head["FIELDS"]))]
    names = [n if n != "_" else f"_{i}" for i, n in enumerate(head["FIELDS"])]
    kind = np.dtype([(n, kinds[(t, s)], (c,)) for n, t, s, c in zip(names, head["TYPE"], head["SIZE"], counts)])
    count = int(head["POINTS"][0])
    if head["DATA"][0] == "ascii":
        rows = np.loadtxt(raw[end:].decode().splitlines(), ndmin=2)
        table = {n: rows[:, i] for i, n in enumerate(names)}
    else:
        if head["DATA"][0] != "binary":
            sys.exit(f"{file}: compressed PCD is not read")
        rows = np.frombuffer(raw[end:], kind, count)
        table = {n: rows[n][:, 0].astype(float) for n in names}
    return [(euler(table["roll"][i], table["pitch"][i], table["yaw"][i]),
             np.array([table["x"][i], table["y"][i], table["z"][i]])) for i in range(count)]


def main(folder):
    folder = Path(folder)
    before, program = read_path(folder / "unadjusted.pcd"), read_path(folder / "transformations.pcd")
    with open(folder / "origin.csv") as f:
        origin = np.array([float(v) for v in list(csv.reader(f))[1][:3]])

    marks = {}
    with open(folder / "landmarks.csv") as f:
        for row in csv.DictReader(f):
            if row["keyframe"] == "" or row["adjusted"] != "yes":
                continue
            m = marks.setdefault(row["name"], {"use": row["use"], "seen": [], "survey": None, "height": row["survey_z"] != ""})
            m["seen"].append((int(float(row["keyframe"])), np.array([float(row[f"local_{a}"]) for a in "xyz"])))
            if row["survey_x"]:
                m["survey"] = np.array([float(row[f"survey_{a}"] or 0) for a in "xyz"]) - origin
    if not any(m["survey"] is not None for m in marks.values()):
        sys.exit("no surveyed landmark was used by the last adjustment")
    plan = {n: m["survey"] is not None and m["use"] in ("control", "horizontal") for n, m in marks.items()}
    level = {n: m["survey"] is not None and m["height"] and m["use"] in ("control", "vertical") for n, m in marks.items()}
    if sum(plan.values()) < 2:
        sys.exit("only adjustments with at least two horizontal control points are checked")

    poses, count = list(before), len(before)
    middle = lambda m: np.mean([before[k][0] @ p + before[k][1] for k, p in m["seen"]], axis=0)
    names = list(marks)
    goals, points = {}, {}
    for n in names:
        now = middle(marks[n])
        points[n] = now
        if marks[n]["survey"] is not None:
            goals[n] = np.where([plan[n], plan[n], level[n]], marks[n]["survey"], now)
            points[n] = goals[n].copy()
    steps = [between(before[k - 1], before[k]) for k in range(1, count)]
    first = np.array([LEVEL, LEVEL, HEADING, PLACE, PLACE, PLACE if any(level.values()) else HELD])
    size = 6 * count + 3 * len(names)
    where = {n: 6 * count + 3 * i for i, n in enumerate(names)}

    def equations():
        """Every weighted residual with its derivatives."""
        def pose_jacobians(residual, a, b):  # by a small change of either pose, in its own frame
            ja, jb, h = np.zeros((6, 6)), np.zeros((6, 6)), 1e-6
            for i in range(6):
                d = np.zeros(6)
                d[i] = h
                if a is not None:
                    ja[:, i] = (residual(times(a, exp_pose(d)), b) - residual(times(a, exp_pose(-d)), b)) / (2 * h)
                jb[:, i] = (residual(a, times(b, exp_pose(d))) - residual(a, times(b, exp_pose(-d)))) / (2 * h)
            return ja, jb

        start = lambda _, b: log_pose(*between(before[0], b)) / first
        yield start(None, poses[0]), [(0, pose_jacobians(start, None, poses[0])[1])]
        for k in range(1, count):
            z = steps[k - 1]
            s = np.sqrt(np.linalg.norm(z[1]) + np.linalg.norm(log_rotation(z[0])) + STEP_LEAST)
            sigma = np.repeat([STEP_ROTATION * s, STEP_POSITION * s], 3)
            r = lambda a, b: log_pose(*between(z, between(a, b))) / sigma
            ja, jb = pose_jacobians(r, poses[k - 1], poses[k])
            yield r(poses[k - 1], poses[k]), [(6 * (k - 1), ja), (6 * k, jb)]
        for n in names:
            if n in goals:
                sigma = np.array([SURVEY if plan[n] else NOT_USED] * 2 + [SURVEY if level[n] else NOT_USED])
                yield (points[n] - goals[n]) / sigma, [(where[n], np.diag(1 / sigma))]
            for k, local in marks[n]["seen"]:
                rot, at = poses[k]
                p = rot.T @ (points[n] - at)
                yield (p - local) / SIGHTING, [(6 * k, np.hstack([skew(p), -np.eye(3)]) / SIGHTING), (where[n], rot.T / SIGHTING)]

    for turn in range(30):
        normal, right, cost, rows = np.zeros((size, size)), np.zeros(size), 0.0, 0
        for r, parts in equations():
            cost += r @ r
            rows += len(r)
            for i, a in parts:
                right[i:i + a.shape[1]] -= a.T @ r
                for j, b in parts:
                    normal[i:i + a.shape[1], j:j + b.shape[1]] += a.T @ b
        change = np.linalg.solve(normal, right)
        for k in range(count):
            poses[k] = times(poses[k], exp_pose(change[6 * k:6 * k + 6]))
        for n in names:
            points[n] = points[n] + change[where[n]:where[n] + 3]
        if np.abs(change).max() < 1e-9:
            break
    covariance = np.linalg.inv(normal)

    apart = np.array([np.linalg.norm(a[1] - b[1]) for a, b in zip(poses, program)])
    turned = np.array([np.degrees(np.linalg.norm(log_rotation(a[0].T @ b[0]))) for a, b in zip(poses, program)])
    moved = max(np.linalg.norm(a[1] - b[1]) for a, b in zip(poses, before))
    print(f"{count} positions, {len(names)} landmarks, {rows} equations, {size} unknowns; {turn + 1} rounds")
    print(f"largest correction of the path: {moved:.4f} m")
    print(f"difference from the program, position: rms {1000 * np.sqrt(np.mean(apart**2)):.4f} mm, largest {1000 * apart.max():.4f} mm")
    print(f"difference from the program, attitude: largest {turned.max():.6f} degrees")
    mine = np.array([np.sqrt(np.diag(poses[k][0] @ covariance[6 * k + 3:6 * k + 6, 6 * k + 3:6 * k + 6] @ poses[k][0].T))
                     for k in range(count)])
    if (folder / "accuracy.csv").exists():
        saved = np.loadtxt(folder / "accuracy.csv", delimiter=",", skiprows=1)[:, :3]
        if not any(level.values()):
            mine[:, 2] = 0
        print(f"estimated accuracy, horizontal: typical {np.median(np.hypot(mine[:, 0], mine[:, 1])):.3f} m, "
              f"largest {np.hypot(mine[:, 0], mine[:, 1]).max():.3f} m; differs from the program by at most "
              f"{1000 * np.abs(mine - saved).max():.2f} mm")
    # What holds the first pose where nothing measured it says nothing, nor do parts that are left out with 10 m.
    loose = 4 + (0 if any(level.values()) else -1) + sum(3 - 2 * plan[n] - level[n] for n in goals)
    redundancy = rows - size - loose
    print(f"global test: weighted sum of squares {cost:.3f}, redundancy {redundancy}, variance factor {cost / redundancy:.4f}")
    return 0 if apart.max() < 2e-3 and turned.max() < 1e-2 else 1


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    sys.exit(main(sys.argv[1]))
