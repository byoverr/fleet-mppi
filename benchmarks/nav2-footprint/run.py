"""Build the common 2D benchmark with the pinned upstream perimeter checker."""

import argparse
import os
import shlex
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
SHARED = HERE.parents[1] / "studies/footprint-collision"
sys.path.insert(0, str(SHARED))

from run import extract_mask, mask_with_box_baseline, warehouse_crop


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", type=Path, required=True, help="checkout of the commit in nav2-revision.txt")
    parser.add_argument("--rounds", type=int, default=7, help="timed repeats (0 verifies equivalence only)")
    scenarios = parser.add_mutually_exclusive_group()
    scenarios.add_argument("--scene", help="limit the run to a single scene")
    scenarios.add_argument("--geometry", action="store_true", help="measure cold footprint preprocessing")
    scenarios.add_argument("--lattice", choices=("synthetic", "warehouse"),
                           help="run the separate exact-lattice comparison")
    parser.add_argument("--reuse-map", action="store_true", help="reuse one immutable map index across batches")
    args = parser.parse_args()
    if args.rounds < 0:
        parser.error("--rounds must be nonnegative")
    if args.reuse_map and (args.geometry or args.lattice):
        parser.error("--reuse-map applies to the arbitrary-pose benchmark")
    nav2 = args.nav2.resolve()
    expected = (HERE / "nav2-revision.txt").read_text().strip()
    revision = subprocess.check_output(["git", "-C", str(nav2), "rev-parse", "HEAD"], text=True).strip()
    if revision != expected:
        parser.error(f"expected Nav2 {expected}, got {revision}")
    if subprocess.check_output(["git", "-C", str(nav2), "status", "--porcelain", "--untracked-files=no"]):
        parser.error("use an upstream checkout without local modifications")
    checker = nav2 / "nav2_costmap_2d"
    with TemporaryDirectory(prefix="nav2-footprint-suite-") as directory:
        work = Path(directory)
        for header in (
            "geometry_msgs/msg/point.hpp", "geometry_msgs/msg/pose.hpp",
            "geometry_msgs/msg/pose_stamped.hpp", "nav2_costmap_2d/costmap_2d.hpp",
            "nav2_costmap_2d/footprint.hpp", "nav2_costmap_2d/exceptions.hpp",
        ):
            shim = work / header
            shim.parent.mkdir(parents=True, exist_ok=True)
            shim.write_text('#include "map.hpp"\n')
        warehouse = nav2 / "nav2_bringup/maps/warehouse.pgm"
        flags = [str(args.rounds)]
        if args.lattice:
            source = SHARED / "grid_bench.cpp"
            mask = extract_mask()
            if args.lattice == "warehouse":
                fixture = work / "warehouse.raw"
                fixture.write_bytes(warehouse_crop(warehouse))
                flags.append(str(fixture))
        else:
            source = HERE / "benchmark.cpp"
            mask = mask_with_box_baseline()
            if not args.geometry:
                for resolution in (0.10, 0.05):
                    size = round(24 / resolution), round(16 / resolution)
                    (work / f"warehouse-{size[0]}.raw").write_bytes(
                        warehouse_crop(warehouse, *size, resolution)
                    )
            flags = [directory, *flags, "geometry" if args.geometry else args.scene or ""]
            if args.reuse_map:
                flags.append("--reuse-map")
        (work / "footprint_bitmask.hpp").write_text(mask)
        binary = work / "benchmark"
        includes = (work, SHARED, checker / "include", nav2 / "nav2_util/include")
        subprocess.run(
            [os.environ.get("CXX", "c++"), "-std=c++20", "-O3", "-DNDEBUG",
             "-ffp-contract=off", *shlex.split(os.environ.get("CXXFLAGS", "")),
             *(f"-I{path}" for path in includes), str(source),
             str(checker / "src/footprint_collision_checker.cpp"), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary), *flags], check=True)


if __name__ == "__main__":
    main()
