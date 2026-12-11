"""Recompute the arbitrary-pose comparison from raw CSV."""

import argparse
import csv
import gzip
from collections import defaultdict
from pathlib import Path
from statistics import median


def summarize(path):
    opener = gzip.open if path.suffix == ".gz" else open
    samples = defaultdict(dict)
    expected = {}
    with opener(path, "rt", newline="") as stream:
        for row in csv.DictReader(stream):
            case = tuple(row[key] for key in ("scene", "footprint", "resolution_m", "allow_unknown", "queries"))
            method, repeat = row["method"], int(row["round"])
            blocked = int(row["blocked"])
            if blocked != expected.setdefault((case, repeat), blocked):
                raise ValueError(f"coverage disagrees in {case}, repeat {repeat}")
            if repeat in samples[case, method]:
                raise ValueError(f"duplicate sample in {case}, {method}, repeat {repeat}")
            samples[case, method][repeat] = float(row["total_us"])
    if not samples:
        raise ValueError("no measurements")

    methods = sorted({method for _, method in samples})
    cases = sorted({case for case, _ in samples})
    speedups = defaultdict(list)
    for case in cases:
        stock = samples[case, "nav2_raster"]
        for method in methods:
            timings = samples[case, method]
            if timings.keys() != stock.keys():
                raise ValueError(f"incomplete samples in {case}, {method}")
            speedups[int(case[-1]), method].append(median(stock.values()) / median(timings.values()))

    limits = sorted({queries for queries, _ in speedups})
    print("| Method | " + " | ".join(f"{n:,} {'query' if n == 1 else 'queries'}" for n in limits) + " |")
    print("|---|" + "---:|" * len(limits))
    for method in methods:
        results = []
        for queries in limits:
            ratios = speedups[queries, method]
            regressed = sum(ratio < 1 / 1.05 for ratio in ratios)
            ratio = median(ratios)
            precision = 3 if ratio < 0.1 else 2
            results.append(f"{ratio:.{precision}f}× ({regressed}/{len(ratios)})")
        print("| " + method + " | " + " | ".join(results) + " |")


def phases(path, scene, footprint, resolution, queries, allow_unknown):
    opener = gzip.open if path.suffix == ".gz" else open
    timings = defaultdict(list)
    with opener(path, "rt", newline="") as stream:
        for row in csv.DictReader(stream):
            if (row["scene"], row["footprint"], float(row["resolution_m"]),
                    int(row["queries"]), int(row["allow_unknown"])) == (
                    scene, footprint, resolution, queries, int(allow_unknown)):
                timings[row["method"]].append(
                    tuple(float(row[key]) for key in ("prepare_us", "query_us", "total_us")))
    if "nav2_raster" not in timings:
        raise ValueError("the requested case is absent")
    if any(len(samples) != len(timings["nav2_raster"]) for samples in timings.values()):
        raise ValueError("incomplete case samples")
    medians = {method: tuple(map(median, zip(*samples))) for method, samples in timings.items()}
    best = tuple(map(min, zip(*medians.values())))
    print("| Method | Map preparation, µs | Queries, µs | Total, µs |")
    print("|---|---:|---:|---:|")
    for method in sorted(medians, key=lambda name: (name != "nav2_raster", name)):
        values = medians[method]
        cells = [f"**{v:.2f}**" if v == lowest else f"{v:.2f}" for v, lowest in zip(values, best)]
        print("| " + method + " | " + " | ".join(cells) + " |")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--case", nargs=4, metavar=("SCENE", "FOOTPRINT", "RESOLUTION", "QUERIES"))
    parser.add_argument("--allow-unknown", action="store_true", help="select the unknown-is-free case")
    args = parser.parse_args()
    if args.case:
        scene, footprint, resolution, queries = args.case
        phases(args.csv, scene, footprint, float(resolution), int(queries), args.allow_unknown)
    else:
        summarize(args.csv)
