#!/usr/bin/env python3
"""Compare BA trajectory yaw/err vs pairwise reference (CSV: t,x,y,z,qx,qy,qz,qw)."""
import argparse
import math
import sys
from pathlib import Path

import numpy as np


def load_traj(path):
    data = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.replace(",", " ").split()
            if len(p) < 8:
                continue
            t, x, y, z = map(float, p[:4])
            qx, qy, qz, qw = map(float, p[4:8])
            data.append((t, x, y, z, qx, qy, qz, qw))
    return np.array(data, dtype=float)


def yaw_from_quat(qx, qy, qz, qw):
    # ZYX yaw
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return np.arctan2(siny, cosy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ref")
    ap.add_argument("test")
    ap.add_argument("--t0", type=float, default=None, help="optional absolute start time")
    args = ap.parse_args()
    ref = load_traj(args.ref)
    test = load_traj(args.test)
    if ref.size == 0 or test.size == 0:
        print("empty traj", file=sys.stderr)
        sys.exit(1)
    t0 = args.t0 if args.t0 is not None else float(ref[0, 0])
    # nearest-neighbor sync on time
    errs, dyaws, ts = [], [], []
    j = 0
    for row in test:
        t = row[0]
        while j + 1 < len(ref) and abs(ref[j + 1, 0] - t) <= abs(ref[j, 0] - t):
            j += 1
        if abs(ref[j, 0] - t) > 0.05:
            continue
        r, s = ref[j], row
        e = math.sqrt((r[1] - s[1]) ** 2 + (r[2] - s[2]) ** 2 + (r[3] - s[3]) ** 2)
        yr = yaw_from_quat(*r[4:8])
        ys = yaw_from_quat(*s[4:8])
        dy = math.atan2(math.sin(ys - yr), math.cos(ys - yr)) * 180.0 / math.pi
        errs.append(e)
        dyaws.append(dy)
        ts.append(t - t0)
    errs = np.array(errs)
    dyaws = np.array(dyaws)
    ts = np.array(ts)
    if len(errs) == 0:
        print("no synced samples")
        sys.exit(1)
    e2e = math.sqrt((test[-1, 1] - test[0, 1]) ** 2 + (test[-1, 2] - test[0, 2]) ** 2 + (test[-1, 3] - test[0, 3]) ** 2)
    e2e_ref = math.sqrt((ref[-1, 1] - ref[0, 1]) ** 2 + (ref[-1, 2] - ref[0, 2]) ** 2 + (ref[-1, 3] - ref[0, 3]) ** 2)
    abs_dy = np.abs(dyaws)
    print(f"samples={len(errs)} t=[{ts[0]:.1f},{ts[-1]:.1f}]s")
    print(f"e2e_test={e2e:.3f} e2e_ref={e2e_ref:.3f}")
    print(f"med_err={np.median(errs):.3f} med|dyaw|={np.median(abs_dy):.3f} max|dyaw|={np.max(abs_dy):.3f} dyaw_end={dyaws[-1]:.3f}")
    # around turn
    for lo, hi in [(45, 55), (48, 50)]:
        m = (ts >= lo) & (ts <= hi)
        if m.any():
            print(f"window[{lo},{hi}]: med_err={np.median(errs[m]):.3f} med|dyaw|={np.median(abs_dy[m]):.3f} "
                  f"dyaw@mid={dyaws[m][len(dyaws[m])//2]:.3f}")


if __name__ == "__main__":
    main()
