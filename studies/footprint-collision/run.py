"""Build and run the native footprint microbenchmark against a Nav2 checkout."""

import argparse
import math
import os
import shlex
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
NAV2 = "8296272ffb3c7ae9c75b446d1fe9b5cc75da13f1"


def extract_mask():
    patch = (ROOT / "nav2/current/footprint.patch").read_text()
    for section in patch.split("diff --git ")[1:]:
        header = section.splitlines()[0]
        if header.endswith("/tools/footprint_bitmask.hpp"):
            hunk = section.split("\n@@", 1)[1].splitlines()[1:]
            if all(line.startswith("+") for line in hunk):
                return "\n".join(line[1:] for line in hunk) + "\n"
    raise RuntimeError("Could not extract the benchmarked bitmask")


def mask_with_box_baseline():
    source = extract_mask()
    signature = "bool mayCollide(double x, double y, double theta) const"
    rows = "    const uint64_t * base = plane_.data()"
    if source.count(signature) != 1 or source.count(rows) != 1:
        raise RuntimeError("unexpected bitmask source")
    reset = "    nx_ = static_cast<int>(costmap.getSizeInCellsX());"
    invalidate = "    key_ = key;"
    private = "private:\n  void buildTable()"
    if any(source.count(marker) != 1 for marker in (reset, invalidate, private)):
        raise RuntimeError("unexpected bitmask index layout")
    delta = (HERE / "bitmask_delta.inc").read_text()
    return ('#include <span>\n#include <stdexcept>\n' +
            source.replace(signature, signature.replace("theta)", "theta, bool box_only = false)"))
            .replace(rows, "    if (box_only) {return true;}\n" + rows)
            .replace(invalidate, invalidate + "\n    plane_.clear();")
            .replace(reset, "    plane_tracking_unknown_ = tracking_unknown;\n" + reset)
            .replace(private, delta + "  bool plane_tracking_unknown_{};\n"
                     "  std::vector<size_t> affected_words_, parent_words_;\n\n  void buildTable()"))


def warehouse_crop(source, tile_width=240, tile_height=160, resolution=0.125):
    with source.open("rb") as image:
        if image.readline().strip() != b"P5":
            raise ValueError("the warehouse fixture requires a binary PGM")

        def header():
            line = image.readline()
            while line.startswith(b"#"):
                line = image.readline()
            return line.split()

        width, height = map(int, header())
        if header() != [b"255"]:
            raise ValueError("the warehouse fixture requires 8-bit pixels")
        pixels = image.read()
    if len(pixels) != width * height:
        raise ValueError("incorrect PGM raster length")
    # Crop a central region and preserve occupied source pixels overlapping
    # each destination cell. The pinned Nav2 map uses 0.03 m pixels.
    scale = resolution / 0.03
    if tile_width * scale > width or tile_height * scale > height:
        raise ValueError("the requested crop exceeds the warehouse map")
    x0 = (width - tile_width * scale) / 2
    y0 = (height - tile_height * scale) / 2
    occupied_gray = 255 * (1 - 0.65)
    crop = bytearray()
    for y in range(tile_height):
        y_low, y_high = int(y0 + y * scale), math.ceil(y0 + (y + 1) * scale)
        for x in range(tile_width):
            x_low, x_high = int(x0 + x * scale), math.ceil(x0 + (x + 1) * scale)
            occupied = any(pixels[(height - 1 - sy) * width + sx] < occupied_gray
                           for sy in range(y_low, y_high) for sx in range(x_low, x_high))
            crop.append(254 if occupied else 0)
    return crop


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", type=Path, help="reuse a checkout at the benchmark commit")
    parser.add_argument("--verify-only", action="store_true", help="run checks without timing")
    parser.add_argument("--grid", action="store_true", help="compare lattice and map updates")
    parser.add_argument("--warehouse", action="store_true", help="use the Nav2 warehouse map for --grid")
    parser.add_argument("--rounds", type=int, default=6, help="timed repeats in the grid benchmark")
    args = parser.parse_args()
    if args.warehouse and not args.grid:
        parser.error("--warehouse requires --grid")
    with TemporaryDirectory(prefix="nav2-footprint-bench-") as work_dir:
        work = Path(work_dir)
        nav2 = args.nav2 or work / "navigation2"
        if not args.nav2:
            nav2.mkdir()
            subprocess.run(["git", "init", "-q", str(nav2)], check=True)
            subprocess.run(["git", "-C", str(nav2), "fetch", "--depth=1",
                            "https://github.com/ros-navigation/navigation2.git", NAV2], check=True)
            subprocess.run(["git", "-C", str(nav2), "checkout", "-q", "--detach", "FETCH_HEAD"], check=True)
        revision = subprocess.check_output(["git", "-C", str(nav2), "rev-parse", "HEAD"], text=True).strip()
        if revision != NAV2:
            raise ValueError(f"expected Nav2 {NAV2}, got {revision}")
        for path in ("geometry_msgs/msg/point.hpp", "geometry_msgs/msg/pose.hpp",
                     "geometry_msgs/msg/pose_stamped.hpp", "nav2_costmap_2d/costmap_2d.hpp",
                     "nav2_costmap_2d/footprint.hpp", "nav2_costmap_2d/exceptions.hpp"):
            shim = work / path
            shim.parent.mkdir(exist_ok=True, parents=True)
            shim.write_text('#include "map.hpp"\n')
        (work / "footprint_bitmask.hpp").write_text(extract_mask())
        checker = nav2 / "nav2_costmap_2d"
        source = "grid_bench.cpp" if args.grid else "bench.cpp"
        standard = "-std=c++20" if args.grid else "-std=c++17"
        cmd = [os.environ.get("CXX", "c++"), "-O3", "-DNDEBUG", standard,
               *shlex.split(os.environ.get("CXXFLAGS", "")),
               f"-I{work}", f"-I{HERE}", f"-I{checker / 'include'}",
               f"-I{nav2 / 'nav2_util/include'}", str(HERE / source),
               str(checker / "src/footprint_collision_checker.cpp"), "-o", str(work / "bench")]
        subprocess.run(cmd, check=True)
        flags = [str(0 if args.verify_only else args.rounds)] if args.grid else (
            ["--verify-only"] if args.verify_only else [])
        if args.warehouse:
            crop = work / "warehouse.raw"
            crop.write_bytes(warehouse_crop(nav2 / "nav2_bringup/maps/warehouse.pgm"))
            flags.append(str(crop))
        subprocess.run([str(work / "bench"), *flags], check=True)


if __name__ == "__main__":
    main()
