"""Summarize standalone per-score counters from the instrumented Nav2 CostCritic."""

import argparse
import json
from pathlib import Path


def summarize(path):
    data = json.loads(path.read_text())
    modes = {0: "Precheck off", 1: "AABB + full mask", 2: "AABB only"}
    counts = {}
    for trial in data["benchmarks"]:
        if trial.get("run_type") != "iteration":
            continue
        args = dict(param.split(":", 1) for param in trial["run_name"].split("/") if ":" in param)
        key = tuple(int(args[k]) for k in ("scene", "K", "mask"))
        assert args["threads"] == "1" and key not in counts
        counts[key] = tuple(int(trial["actual_" + k]) for k in (
            "perimeter_candidates", "box_clears", "mask_clears", "exact_rasters",
        ))
    print("| Scene | Trajectories | Mode | Candidates | Cleared by AABB | Cleared by mask | Exact raster calls |")
    print("|---|---:|---|---:|---:|---:|---:|")
    assert len(counts) == 18
    for scene, name in enumerate(("Corridor", "Wall")):
        for batch in (32, 125, 2000):
            stock, _, _, stock_rasters = counts[scene, batch, 0]
            assert stock == stock_rasters
            for mode in (0, 2, 1):
                candidates, box, mask, rasters = counts[scene, batch, mode]
                assert candidates == stock and candidates == box + mask + rasters
                assert mode == 1 or mask == 0
                assert mode != 0 or box == 0
                print(f"| {name} | {batch:,} | {modes[mode]} | {candidates:,} | "
                      f"{box:,} | {mask:,} | {rasters:,} |")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("json", type=Path)
    summarize(parser.parse_args().json)
