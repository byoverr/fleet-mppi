"""Install the extra full-MPPI benchmark variants after applying footprint.patch."""

import argparse
from pathlib import Path

HERE = Path(__file__).resolve().parent
RASTER_CACHE = HERE.parents[1] / "studies/footprint-collision/raster_cache.hpp"


def edit(path, replacements):
    source = path.read_text()
    for old, new in replacements:
        if source.count(old) != 1:
            raise RuntimeError(f"expected exactly one {old!r} in {path}")
        source = source.replace(old, new)
    path.write_text(source)


def main(nav2, fleet_source, stock):
    package = nav2 / "nav2_mppi_controller"
    headers = package / "include/nav2_mppi_controller"
    tools = headers / "tools"
    benchmark = package / "fleet_benchmark"
    periodic = benchmark / "fleet_periodic.cpp"
    periodic.write_text(fleet_source.read_text())
    if (nav2 / "nav2_ros_common/include/nav2_ros_common/tf_manager.hpp").is_file():
        edit(periodic, (
            ("nav2_ros_common/tf2_factories.hpp", "nav2_ros_common/tf_manager.hpp"),
            ("nav2::create_transform_buffer(std::declval<nav2::LifecycleNode::SharedPtr>())",
             "nav2::create_transform_manager(std::declval<nav2::LifecycleNode::SharedPtr>())"),
            ("nav2::create_transform_buffer(robot.node)", "nav2::create_transform_manager(robot.node)"),
        ))
    if stock:
        return
    (tools / "fleet_raster_cache.hpp").write_text(RASTER_CACHE.read_text())
    edit(tools / "footprint_bitmask.hpp", (
        ("bool mayCollide(double x, double y, double theta) const",
         "bool mayCollide(double x, double y, double theta, bool box_only = false) const"),
        ("    const uint64_t * base = plane_.data()",
         "    if (box_only) {return true;}\n    const uint64_t * base = plane_.data()"),
    ))
    edit(headers / "critics/cost_critic.hpp", (
        ('#include "nav2_mppi_controller/tools/footprint_bitmask.hpp"',
         '#include "nav2_mppi_controller/tools/footprint_bitmask.hpp"\n'
         '#include "nav2_mppi_controller/tools/fleet_raster_cache.hpp"'),
        ("!footprint_bitmask_.mayCollide(x, y, theta)",
         "!footprint_bitmask_.mayCollide(x, y, theta, benchmark_precheck_ >= 2 &&\n"
         "        benchmark_precheck_ <= 4)"),
        ("      score_cost = static_cast<float>(collision_checker_.footprintCostAtPose(",
         """      if (use_footprint_bitmask_ && benchmark_precheck_ >= 3) {
        const double c = std::cos(static_cast<double>(theta));
        const double s = std::sin(static_cast<double>(theta));
        const auto vertex = [&](size_t i) {
            geometry_msgs::msg::Point point;
            point.x = x + (footprint[i].x * c - footprint[i].y * s);
            point.y = y + (footprint[i].x * s + footprint[i].y * c);
            return point;
          };
        if (benchmark_precheck_ == 3) {
          thread_local nav2_costmap_2d::Footprint oriented;
          oriented.resize(footprint.size());
          for (size_t i = 0; i < oriented.size(); ++i) {oriented[i] = vertex(i);}
          score_cost = static_cast<float>(collision_checker_.footprintCost(oriented));
          return score_cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
                 (!is_tracking_unknown_ && score_cost == nav2_costmap_2d::NO_INFORMATION);
        }
        // OpenMP threads own independent geometry caches. The current map is read on every query.
        thread_local footprint_bench::RasterCache raster_cache;
        return raster_cache.collides(
          *collision_checker_.getCostmap(), footprint.size(), is_tracking_unknown_, vertex, [&] {
            const auto checked = collision_checker_.footprintCostAtPose(x, y, theta, footprint);
            return checked == nav2_costmap_2d::LETHAL_OBSTACLE ||
                   (!is_tracking_unknown_ && checked == nav2_costmap_2d::NO_INFORMATION);
          });
      }
      score_cost = static_cast<float>(collision_checker_.footprintCostAtPose("""),
        ("  bool use_footprint_bitmask_{false};",
         "  bool use_footprint_bitmask_{false};\n  int benchmark_precheck_{1};"),
    ))
    edit(package / "src/critics/cost_critic.cpp", (
        ('  getParam(use_footprint_bitmask_, "use_footprint_bitmask", false);',
         '  getParam(use_footprint_bitmask_, "use_footprint_bitmask", false);\n'
         '  getParam(benchmark_precheck_, "benchmark_precheck", 1);'),
    ))
    edit(periodic, (
        ("int batch, bool mask)", "int batch, int mask)"),
        ('params.emplace_back(name + ".CostCritic.use_footprint_bitmask", mask);',
         'params.emplace_back(name + ".CostCritic.use_footprint_bitmask", mask != 0);\n'
         '  params.emplace_back(name + ".CostCritic.benchmark_precheck", mask);'),
        ("mask > 1", "mask > 5"),
    ))
    edit(benchmark / "fleet_cost_equivalence.cpp", (
        ("ros, bool bitmask, int id,", "ros, int bitmask, int id,"),
        ('    {"CostCritic.use_footprint_bitmask", bitmask},',
         '    {"CostCritic.use_footprint_bitmask", bitmask != 0},\n'
         '    {"CostCritic.benchmark_precheck", bitmask},'),
        ("  const Case cases[] = {",
         "  const int variant = argc == 2 ? std::stoi(argv[1]) : 1;\n"
         "  if (variant < 1 || variant > 5) {return 2;}\n"
         "  const Case cases[] = {"),
        ("auto masked = makeCritic(ros, true,", "auto masked = makeCritic(ros, variant,"),
    ))
    edit(benchmark / "fleet_cost_critic.cpp", (
        ("  const bool mask = state.range(2) != 0;",
         "  const int variant = static_cast<int>(state.range(2));"),
        ('    {"CostCritic.use_footprint_bitmask", mask},',
         '    {"CostCritic.use_footprint_bitmask", variant != 0},\n'
         '    {"CostCritic.benchmark_precheck", variant},'),
        ("{0, 1}, {32, 125, 2000}})", "{0, 1, 2, 3, 4, 5}, {32, 125, 2000}})"),
    ))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nav2", type=Path)
    parser.add_argument("fleet_source", type=Path)
    parser.add_argument("--stock", action="store_true", help="prepare only the upstream runner")
    args = parser.parse_args()
    main(args.nav2, args.fleet_source, args.stock)
