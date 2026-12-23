#!/usr/bin/env python3
"""Runs the simulator over several seeds and writes results/simulation.csv.

    python3 tools/evaluate.py [--seeds 5] [--slam build/slam]
"""
import argparse
import csv
import os
import re
import statistics
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WORLDS = ("office", "warehouse", "corridors")
FIELDS = ("world", "seed", "loops_closed", "metres", "explored", "error_wheels_m",
          "error_slam_m", "loops", "outliers")


def run(slam, world, seed, mode):
    text = subprocess.run([slam, "sim", "--world", world, "--seed", str(seed), "--mode", mode],
                          check=True, capture_output=True, text=True).stdout
    metres = float(re.search(r"and (\d+) m", text)[1])
    wheels, slam_error = re.search(r"wheels ([\d.]+) m, SLAM ([\d.]+) m", text).groups()
    loops, outliers = re.search(r"(\d+) loops \((\d+) outliers\)", text).groups()
    return dict(zip(FIELDS, (world, seed, "yes" if mode == "full" else "no", metres,
                             "no" if "NOT fully" in text else "yes", float(wheels),
                             float(slam_error), int(loops), int(outliers))))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--slam", default=str(ROOT / "build/slam"))
    args = parser.parse_args()
    jobs = [(args.slam, w, s, m) for m in ("full", "no-loops") for w in WORLDS
            for s in range(1, args.seeds + 1)]
    with ThreadPoolExecutor(os.cpu_count()) as pool:
        rows = list(pool.map(lambda job: run(*job), jobs))

    output = ROOT / "results/simulation.csv"
    output.parent.mkdir(exist_ok=True)
    with output.open("w", newline="") as file:
        writer = csv.DictWriter(file, FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    print("| Building | Driven | Wheels alone | Laser, no loops | SLAM | Worst SLAM run |")
    print("|---|---|---|---|---|---|")
    for world in WORLDS:
        full = [r for r in rows if r["world"] == world and r["loops_closed"] == "yes"]
        front = [r for r in rows if r["world"] == world and r["loops_closed"] == "no"]
        middle = lambda key, group: statistics.median(r[key] for r in group)
        print(f"| {world} | {middle('metres', full):.0f} m "
              f"| {middle('error_wheels_m', full):.2f} m "
              f"| {100 * middle('error_slam_m', front):.1f} cm "
              f"| {100 * middle('error_slam_m', full):.1f} cm "
              f"| {100 * max(r['error_slam_m'] for r in full):.1f} cm |")
    print(f"Fully explored: {sum(r['explored'] == 'yes' for r in rows)} of {len(rows)} runs")


if __name__ == "__main__":
    main()
