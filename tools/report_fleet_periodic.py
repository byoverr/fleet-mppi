"""Summarize the 20 Hz fleet benchmark from the saved plan and per-command CSVs."""

import argparse
import csv
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path


def percentile(values, fraction):
    if not values:
        return None
    return sorted(values)[math.ceil(len(values) * fraction) - 1]


def median(values):
    valid = [value for value in values if value is not None]
    return statistics.median(valid) if valid else None


def read_run(directory, plan):
    robots = int(plan["robots"])
    periods = int(plan["periods"])
    walls = int(plan["walls"])
    with (directory / plan["file"]).open(encoding="utf-8") as data:
        rows = list(csv.DictReader(data))
    expected = {(tick, robot) for tick in range(periods) for robot in range(robots)}
    keys = [(int(row["tick"]), int(row["robot"])) for row in rows]
    if len(keys) != len(expected) or set(keys) != expected:
        raise ValueError(f"{plan['file']}: missing or duplicate commands")
    statuses = Counter()
    missed_by_robot = Counter()
    for row in rows:
        status = row["status"]
        if status not in {"on_time", "late", "expired", "no_control", "undelivered"}:
            raise ValueError(f"{plan['file']}: invalid status {status}")
        robot = int(row["robot"])
        at_wall = (robot + 1) * walls // robots != robot * walls // robots
        if row["scene"] != ("wall" if at_wall else "corridor"):
            raise ValueError(f"{plan['file']}: scene mismatch")
        statuses[status] += 1
        if status != "on_time":
            missed_by_robot[robot] += 1
    response_ms = [float(row["response_ms"]) for row in rows if row["response_ms"]]
    return {
        "mppi": percentile([float(row["optimizer_ms"]) for row in rows if row["optimizer_ms"]], 0.99),
        "response_p95": percentile(response_ms, 0.95),
        "response_p99": percentile(response_ms, 0.99),
        "queue": percentile([float(row["queue_ms"]) for row in rows if row["queue_ms"]], 0.99),
        "cpu": float(rows[0]["cpu_ms_per_offer"]),
        "missed": len(rows) - statuses["on_time"],
        "worst_rate": 100 * max(missed_by_robot.values(), default=0) / periods,
        "expired": statuses["expired"],
        "no_control": statuses["no_control"],
        "undelivered": statuses["undelivered"],
        "offers": len(rows),
    }


def number(value):
    return "—" if value is None else f"{value:.3f}"


def main(directory):
    groups = defaultdict(list)
    with (directory / "plan.csv").open(encoding="utf-8") as plan:
        for row in csv.DictReader(plan):
            case = tuple(row[key] for key in ("robots", "workers", "walls", "batch", "mode"))
            groups[case].append(read_run(directory, row))
    if not groups:
        raise ValueError("empty benchmark plan")

    print("# MPPI at 20 Hz")
    print()
    print("Times in milliseconds. Percentiles use measured samples within each repeat; the table uses")
    print("the median of those repeat values. Deadline misses include expired jobs, optimizer failures,")
    print("undelivered messages and commands received after 50 ms. Response starts at scheduled release")
    print("and ends in a subscriber callback in the same process, with ROS intra-process delivery disabled.")
    print()
    print("| Robots | Workers | At wall | Batch | Mode | Repeats | Queue p99 | Optimizer p99 "
          "| Response p95 | Response p99 | CPU / offer | Missed / offered (%) | Worst robot (%) "
          "| Expired | No control | Undelivered |")
    print("|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for case, runs in groups.items():
        offers = sum(run["offers"] for run in runs)
        missed = sum(run["missed"] for run in runs)
        times = [number(median([run[key] for run in runs]))
                 for key in ("queue", "mppi", "response_p95", "response_p99", "cpu")]
        counts = [str(sum(run[key] for run in runs)) for key in ("expired", "no_control", "undelivered")]
        results = [*case, str(len(runs)), *times, f"{missed}/{offers} ({100 * missed / offers:.2f}%)",
                   f"{max(run['worst_rate'] for run in runs):.2f}", *counts]
        print("| " + " | ".join(results) + " |")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    main(parser.parse_args().directory)
