"""Benchmark the native Smac Hybrid-A* search against a pinned Nav2 checkout."""

import argparse
import os
import shlex
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

from run import HERE, NAV2, mask_with_box_baseline


def instrument_checker(source):
    # Preserve the stock center tests and the whole-polygon checker. For a selected
    # edge, use the same rotated vertices, conversion, direction and lineCost.
    start = "    nav2_costmap_2d::Footprint current_footprint;"
    end = "    return footprint_cost >= OCCUPIED_COST;"
    if source.count(start) != 1 or source.count(end) != 1:
        raise RuntimeError("unexpected Nav2 collision checker source")
    first = source.index(start)
    last = source.index(end, first) + len(end)
    original = "\n".join("  " + line if line else "" for line in source[first:last].splitlines())
    hook = """    const auto full_raster = [&]() {
""" + original + """
    };
    auto * filter = footprint_bench::active_filter;
    if (!filter) {
      return full_raster();
    }
    const auto edge_raster = [&](size_t index) {
      const bool closing = index + 1 == oriented_footprint.size();
      const auto & a = oriented_footprint[closing ? 0 : index];
      const auto & b = oriented_footprint[closing ? index : index + 1];
      unsigned int ax, ay, bx, by;
      if (!worldToMap(wx + a.x, wy + a.y, ax, ay) ||
        !worldToMap(wx + b.x, wy + b.y, bx, by))
      {
        return true;
      }
      const auto cost = lineCost(ax, bx, ay, by);
      return cost >= OCCUPIED_COST && !(cost == UNKNOWN_COST && traverse_unknown);
    };
    const auto cached = [&](const auto & fallback) {
      return filter->cache.collides(*costmap_, oriented_footprint.size(), traverse_unknown,
        [&](size_t i) {
          auto p = oriented_footprint[i];
          p.x += wx;
          p.y += wy;
          return p;
        }, fallback, filter->stats ? &filter->stats->cache : nullptr);
    };
    const bool collision = filter->collides(
      {wx, wy, angles_[angle_bin]}, full_raster, edge_raster, cached);
    if (filter->stats && filter->mode != footprint_bench::FilterMode::stock &&
      collision != full_raster())
    {
      throw std::runtime_error("prefilter collision decision differs from the upstream raster");
    }
    return collision;"""
    return '#include "footprint_filter.hpp"\n' + source[:first] + hook + source[last:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", type=Path, required=True)
    parser.add_argument("--ompl-prefix", type=Path, required=True,
                        help="prefix with OMPL, Boost and Eigen headers and libompl")
    parser.add_argument("--rounds", type=int, default=31)
    parser.add_argument("--verify-only", action="store_true")
    args = parser.parse_args()
    nav2 = args.nav2.resolve()
    revision = subprocess.check_output(["git", "-C", str(nav2), "rev-parse", "HEAD"], text=True).strip()
    if revision != NAV2:
        raise ValueError(f"expected Nav2 {NAV2}, got {revision}")
    prefix = args.ompl_prefix.resolve()
    with TemporaryDirectory(prefix="nav2-smac-bench-") as temp:
        work = Path(temp)
        for path in (
                "geometry_msgs/msg/point.hpp", "geometry_msgs/msg/pose.hpp",
                "geometry_msgs/msg/pose_stamped.hpp", "nav2_costmap_2d/costmap_2d.hpp",
                "nav2_costmap_2d/footprint.hpp", "nav2_costmap_2d/exceptions.hpp",
                "nav2_costmap_2d/costmap_2d_ros.hpp", "nav2_costmap_2d/inflation_layer.hpp",
                "nav2_ros_common/lifecycle_node.hpp", "nav2_ros_common/node_utils.hpp",
                "rclcpp_lifecycle/lifecycle_node.hpp"):
            shim = work / path
            shim.parent.mkdir(exist_ok=True, parents=True)
            shim.write_text('#include "smac_shim.hpp"\n')
        # The lattice header includes these ROS visualization and JSON helpers.
        # The instantiated Hybrid-A* search does not use them.
        (work / "nav2_smac_planner").mkdir()
        (work / "nav2_smac_planner/utils.hpp").write_text("#pragma once\n")
        (work / "footprint_bitmask.hpp").write_text(mask_with_box_baseline())
        smac = nav2 / "nav2_smac_planner"
        costmap = nav2 / "nav2_costmap_2d"
        checker = work / "collision_checker.cpp"
        checker.write_text(instrument_checker((smac / "src/collision_checker.cpp").read_text()))
        includes = [work, HERE, costmap / "include", smac / "include", nav2 / "nav2_util/include",
                    nav2 / "nav2_core/include", prefix / "include", prefix / "include/eigen3",
                    *sorted((prefix / "include").glob("ompl-*"))]
        sources = [HERE / "smac_bench.cpp", checker, costmap / "src/footprint_collision_checker.cpp",
                   *(smac / f"src/{component}.cpp" for component in
                     ("node_hybrid", "distance_heuristic", "obstacle_heuristic"))]
        executable = work / "smac-bench"
        # Drop unused explicit NodeLattice instantiations in distance_heuristic.cpp.
        dead_strip = "-Wl,-dead_strip" if sys.platform == "darwin" else "-Wl,--gc-sections"
        cmd = [os.environ.get("CXX", "c++"), "-O3", "-DNDEBUG", "-std=c++20", "-ffunction-sections",
               *shlex.split(os.environ.get("CXXFLAGS", "")), *(f"-I{path}" for path in includes),
               *map(str, sources), f"-L{prefix / 'lib'}", f"-Wl,-rpath,{prefix / 'lib'}",
               dead_strip, "-lompl", "-o", str(executable)]
        subprocess.run(cmd, check=True)
        subprocess.run([str(executable), str(0 if args.verify_only else args.rounds)], check=True)


if __name__ == "__main__":
    main()
