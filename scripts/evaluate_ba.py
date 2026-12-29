"""Summarize full hku_main_building runs from unmodified trajectory and solver logs."""
import argparse
import csv
import hashlib
import math
from pathlib import Path
import re
import sys


def summarize(root):
    log = (root / "run.log").read_text(errors="replace")
    elapsed = re.search(r"FF-LINS process costs ([\d.]+) seconds", log)
    if not elapsed:
        raise ValueError(f"{root}: missing normal termination")
    if "window start=0s duration=0s msgs=250354" not in log:
        raise ValueError(f"{root}: expected the full hku_main_building IMU and LiDAR stream")
    if (root / "failed.txt").exists():
        raise ValueError(f"{root}: marked as failed")
    trajectory, = root.glob("*/trajectory.csv")
    with trajectory.open() as stream:
        start = list(map(float, next(stream).split()))
        if len(start) != 8 or not all(map(math.isfinite, start)):
            raise ValueError(f"{trajectory}: invalid first sample")
        last = start
        count = 1
        non_increasing = 0
        max_gap = 0.0
        for line in stream:
            previous_time = last[0]
            last = list(map(float, line.split()))
            if len(last) != 8 or not all(map(math.isfinite, last)):
                raise ValueError(f"{trajectory}: invalid sample {count + 1}")
            non_increasing += last[0] <= previous_time
            max_gap = max(max_gap, last[0] - previous_time)
            count += 1
    if last[0] - start[0] < 1159:
        raise ValueError(f"{trajectory}: invalid trajectory span")
    displacement = [b - a for a, b in zip(start[1:4], last[1:4])]
    blocks = [int(x) for x in re.findall(r"Lidar factors: BA=(\d+)", log)]
    removals = [(int(a), int(b)) for a, b in re.findall(r"BA removed (\d+)/(\d+)", log)]
    if not blocks or blocks != [b for a, b in removals] or any(a > b for a, b in removals):
        raise ValueError(f"{root}: inconsistent solver logs")
    if log.count("Optimization costs ") != len(blocks):
        raise ValueError(f"{root}: missing second solve statistics")
    medians = re.findall(r"med_\|\|J\|\|=([^ ]+)", log)
    return {
        "run": root.name,
        "commit": (root / "version").read_text().strip(),
        "patch_sha256": hashlib.sha256((root / "source.patch").read_bytes()).hexdigest(),
        "seconds": elapsed[1],
        "trajectory_span": round(last[0] - start[0], 3),
        "samples": count,
        "non_increasing_timestamps": non_increasing,
        "max_gap_s": round(max_gap, 6),
        "dx": displacement[0],
        "dy": displacement[1],
        "dz": displacement[2],
        "e2e_m": math.hypot(*displacement),
        "solves": len(blocks),
        "ba_solves": sum(x > 0 for x in blocks),
        "ba_blocks": sum(blocks),
        "positive_median_ba_jacobian": sum(float(x) > 0 for x in medians),
        "ba_removed": sum(a for a, b in removals),
        "solves_with_retained_ba": sum(b > a for a, b in removals),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args()
    rows = [summarize(root) for root in args.runs]
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
