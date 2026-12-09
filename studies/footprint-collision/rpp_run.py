"""Run the pinned Nav2 RPP collision projection natively without ROS publishers."""

import argparse
import os
import shlex
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from run import HERE, NAV2, mask_with_box_baseline, warehouse_crop


def instrument(source):
    start = "  double footprint_cost ="
    end = "  return footprint_cost >= static_cast<double>(LETHAL_OBSTACLE);"
    if source.count(start) != 1 or source.count(end) != 1:
        raise RuntimeError("unexpected Nav2 RPP collision checker source")
    first = source.index(start)
    last = source.index(end, first) + len(end)
    exact = "\n".join("  " + line if line else "" for line in source[first:last].splitlines())
    hook = "  const auto raster = [&]() {\n" + exact + """
  };
  auto * filter = footprint_bench::active_filter;
  if (!filter) {
    return raster();
  }
  const auto cached = [&](const auto & fallback) {
    const auto & footprint = costmap_ros_->getRobotFootprint();
    const auto c = std::cos(theta), s = std::sin(theta);
    return filter->cache.collides(*costmap_, footprint.size(),
      costmap_ros_->getLayeredCostmap()->isTrackingUnknown(),
      [&](size_t i) {
        const auto & p = footprint[i];
        return geometry_msgs::msg::Point{
          x + (p.x * c - p.y * s), y + (p.x * s + p.y * c), 0.0};
      }, fallback, filter->stats ? &filter->stats->cache : nullptr);
  };
  const bool collision = filter->collides({x, y, theta}, raster, [](size_t) -> bool {
    throw std::logic_error("RPP benchmark only uses whole-polygon fallbacks");
  }, cached);
  if (filter->stats && filter->mode != footprint_bench::FilterMode::stock &&
    collision != raster())
  {
    throw std::runtime_error("RPP collision decision differs from the upstream raster");
  }
  return collision;"""
    return '#include "footprint_filter.hpp"\n' + source[:first] + hook + source[last:]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", type=Path, required=True)
    parser.add_argument("--nav2-revision", default=NAV2, help="expected full checkout commit")
    parser.add_argument("--rounds", type=int, default=100)
    scenarios = parser.add_mutually_exclusive_group()
    scenarios.add_argument("--updates", action="store_true", help="replay costmap updates between commands")
    scenarios.add_argument("--rolling", action="store_true", help="roll a local window over the Nav2 warehouse")
    parser.add_argument("--rolling-commands", type=int, choices=(1, 5),
                        help="commands per warehouse snapshot (default: 5)")
    args = parser.parse_args()
    if args.rolling_commands is not None and not args.rolling:
        parser.error("--rolling-commands requires --rolling")
    nav2 = args.nav2.resolve()
    revision = subprocess.check_output(["git", "-C", str(nav2), "rev-parse", "HEAD"], text=True).strip()
    if revision != args.nav2_revision:
        raise ValueError(f"expected Nav2 {args.nav2_revision}, got {revision}")
    with TemporaryDirectory(prefix="nav2-rpp-bench-") as temp:
        work = Path(temp)
        for path in (
                "geometry_msgs/msg/point.hpp", "geometry_msgs/msg/pose.hpp",
                "geometry_msgs/msg/pose_stamped.hpp", "nav2_costmap_2d/costmap_2d.hpp",
                "nav2_costmap_2d/footprint.hpp", "nav2_costmap_2d/exceptions.hpp",
                "nav2_costmap_2d/costmap_2d_ros.hpp", "nav2_ros_common/lifecycle_node.hpp",
                "nav2_ros_common/node_utils.hpp", "nav2_util/odometry_utils.hpp",
                "nav2_util/geometry_utils.hpp",
                "nav2_regulated_pure_pursuit_controller/parameter_handler.hpp"):
            shim = work / path
            shim.parent.mkdir(exist_ok=True, parents=True)
            shim.write_text('#include "rpp_shim.hpp"\n')
        (work / "footprint_bitmask.hpp").write_text(mask_with_box_baseline())
        rpp = nav2 / "nav2_regulated_pure_pursuit_controller"
        costmap = nav2 / "nav2_costmap_2d"
        checker = work / "rpp_collision_checker.cpp"
        checker.write_text(instrument((rpp / "src/collision_checker.cpp").read_text()))
        includes = [work, HERE, costmap / "include", rpp / "include", nav2 / "nav2_util/include",
                    nav2 / "nav2_core/include"]
        harness = "rolling_bench.cpp" if args.rolling else "rpp_bench.cpp"
        sources = [HERE / harness, checker, costmap / "src/footprint_collision_checker.cpp"]
        executable = work / "rpp-bench"
        cmd = [os.environ.get("CXX", "c++"), "-O3", "-DNDEBUG", "-std=c++20",
               *shlex.split(os.environ.get("CXXFLAGS", "")), *(f"-I{path}" for path in includes),
               *map(str, sources), "-o", str(executable)]
        subprocess.run(cmd, check=True)
        flags = ["updates"] if args.updates else []
        if args.rolling:
            crop = work / "warehouse.raw"
            crop.write_bytes(warehouse_crop(nav2 / "nav2_bringup/maps/warehouse.pgm", 300, 500, 0.1))
            flags.extend((str(crop), str(args.rolling_commands or 5)))
        subprocess.run([str(executable), str(args.rounds), *flags], check=True)


if __name__ == "__main__":
    main()
