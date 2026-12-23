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
FIELDS = ("world", "seed", "wheel_error", "loops_closed", "metres", "explored", "floor_seen_percent", "error_wheels_m",
          "error_slam_m", "loops", "outliers")


def run(slam, world, seed, mode, wheel_error):
    command = [slam, "sim", "--world", world, "--seed", str(seed), "--mode", mode,
               "--wheel-error", str(wheel_error)]
    text = subprocess.run(command, check=True, capture_output=True, text=True).stdout
    metres = float(re.search(r"and (\d+) m", text)[1])
    floor = float(re.search(r"([\d.]+) % of the floor", text)[1])
    wheels, slam_error = re.search(r"wheels ([\d.]+) m, SLAM ([\d.]+) m", text).groups()
    loops, outliers = re.search(r"(\d+) loops \((\d+) outliers\)", text).groups()
    return dict(zip(FIELDS, (world, seed, wheel_error, "yes" if mode == "full" else "no", metres,
                             "no" if "NOT fully" in text else "yes", floor,
                             float(wheels), float(slam_error), int(loops), int(outliers))))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--slam", default=str(ROOT / "build/slam"))
    args = parser.parse_args()
    jobs = [(args.slam, w, s, m, e) for m, e in (("full", 1), ("no-loops", 1), ("full", 3))
            for w in WORLDS for s in range(1, args.seeds + 1)]
    with ThreadPoolExecutor(os.cpu_count()) as pool:
        rows = list(pool.map(lambda job: run(*job), jobs))

    output = ROOT / "results/simulation.csv"
    output.parent.mkdir(exist_ok=True)
    with output.open("w", newline="") as file:
        writer = csv.DictWriter(file, FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    print("| Building | Driven | Wheels alone | Laser, no loops | SLAM | Worst SLAM run "
          "| SLAM, wheels three times worse | Worst of those |")
    print("|---|---|---|---|---|---|---|---|")
    for world in WORLDS:
        def group(loops_closed, wheel_error):
            return [r for r in rows if (r["world"], r["loops_closed"], r["wheel_error"])
                    == (world, loops_closed, wheel_error)]

        def slam_cm(rows, summary):
            return f"{100 * summary(r['error_slam_m'] for r in rows):.1f} cm"

        full, front, poor = group("yes", 1), group("no", 1), group("yes", 3)
        median = statistics.median
        print(f"| {world} | {median(r['metres'] for r in full):.0f} m "
              f"| {median(r['error_wheels_m'] for r in full):.2f} m "
              f"| {slam_cm(front, median)} | {slam_cm(full, median)} | {slam_cm(full, max)} "
              f"| {slam_cm(poor, median)} | {slam_cm(poor, max)} |")
    print(f"Finished exploring: {sum(r['explored'] == 'yes' for r in rows)} of {len(rows)} runs, "
          f"with at least {min(r['floor_seen_percent'] for r in rows):.1f} % of the floor seen")


if __name__ == "__main__":
    main()
