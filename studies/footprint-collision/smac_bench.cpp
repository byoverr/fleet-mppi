#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_smac_planner/a_star.hpp"
#include "footprint_filter.hpp"

namespace
{
using namespace footprint_bench;
using namespace nav2_smac_planner;
using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::Costmap2DROS;
using Clock = std::chrono::steady_clock;
using Path = NodeHybrid::CoordinateVector;

constexpr int width = 240, height = 160, angle_bins = 72;
constexpr double resolution = 0.10, inflation_radius = 2.8, inflation_scale = 0.65;
const nav2_costmap_2d::Footprint robot{
  {2.33, 0.75}, {-1.5312, 0.75}, {-1.5312, -0.75}, {2.33, -0.75}};
constexpr std::array modes{
  FilterMode::stock, FilterMode::box, FilterMode::bitmask, FilterMode::circle_tree,
  FilterMode::circle_tree_all_disks, FilterMode::circle_edges, FilterMode::circle_edges_all_disks,
  FilterMode::edt_tree, FilterMode::cached_raster, FilterMode::bitmask_cached, FilterMode::lazy_words};
constexpr std::array mode_names{
  "stock", "box", "bitmask", "circle_tree", "circle_tree_all_disks",
  "circle_edges", "circle_edges_all_disks", "edt_tree", "cached_raster", "bitmask_cached", "lazy_words"};

struct Scene
{
  const char * name;
  std::array<float, 3> start, goal;
  std::vector<std::array<int, 4>> obstacles;
};

const std::array<Scene, 5> scenes{{
  {"open", {33.5f, 55.5f, 0}, {205.5f, 103.5f, 0}, {}},
  {"wide", {35.5f, 74.5f, 0}, {204.5f, 78.5f, 0},
    {{63, 53, 175, 53}, {63, 96, 175, 96}}},
  {"narrow", {35.5f, 74.5f, 0}, {204.5f, 78.5f, 0},
    {{63, 63, 175, 63}, {63, 86, 175, 86}}},
  {"tight", {35.5f, 74.5f, 0}, {204.5f, 78.5f, 0},
    {{63, 66, 175, 66}, {63, 84, 175, 84}}},
  {"offset_gates", {35.5f, 62.5f, 0}, {202.5f, 103.5f, 0},
    {{77, 0, 80, 44}, {77, 77, 80, 159}, {155, 0, 158, 86}, {155, 119, 158, 159}}}
}};

unsigned char inflatedCost(double distance)
{
  if (distance == 0.0) {return 254;}
  if (distance <= 0.75) {return 253;}
  return static_cast<unsigned char>(252 * std::exp(-inflation_scale * (distance - 0.75)));
}

Costmap2D makeMap(const Scene & scene)
{
  Costmap2D map(width, height, resolution, 0.0, 0.0);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      double distance = inflation_radius + resolution;
      for (auto box : scene.obstacles) {
        const int dx = std::max({box[0] - x, 0, x - box[2]});
        const int dy = std::max({box[1] - y, 0, y - box[3]});
        distance = std::min(distance, resolution * std::hypot(dx, dy));
      }
      if (distance <= inflation_radius) {map.setCost(x, y, inflatedCost(distance));}
    }
  }
  return map;
}

double us(Clock::duration time)
{
  return std::chrono::duration<double, std::micro>(time).count();
}

struct Result
{
  Path path;
  int iterations{};
  double prepare_us{}, search_us{}, total_us{};
};

class Experiment
{
public:
  explicit Experiment(const Scene & scene)
  : scene_(scene), map_(makeMap(scene)), filter_(robot, resolution),
    checker_(std::make_shared<Costmap2DROS>(Costmap2DROS{&map_}), angle_bins, nullptr),
    search_(MotionModel::DUBIN, SearchInfo{})
  {
    const double outer_radius = std::hypot(robot.front().x, robot.front().y);
    checker_.setFootprint(robot, false, inflatedCost(std::ceil(outer_radius / resolution) * resolution));
    int max_iterations = 500000;
    search_.initialize(false, max_iterations, 1000, 5000, 30.0, 101, angle_bins);
    active_filter = &filter_;
  }

  ~Experiment() {active_filter = nullptr;}

  void resetCache() {filter_.cache = RasterCache{};}

  Result run(FilterMode mode, CheckStats * stats = nullptr, bool rebuild = true)
  {
    filter_.mode = mode;
    filter_.stats = stats;
    Result result;
    const auto begin = Clock::now();
    if (rebuild) {filter_.prepare(map_, false);}
    const auto start_search = Clock::now();
    search_.setCollisionChecker(&checker_);
    search_.setStart(scene_.start[0], scene_.start[1], scene_.start[2]);
    search_.setGoal(scene_.goal[0], scene_.goal[1], scene_.goal[2]);
    if (!search_.createPath(result.path, result.iterations, 0.0f, [] {return false;})) {
      throw std::runtime_error(std::string(scene_.name) + " has no path");
    }
    const auto end = Clock::now();
    result.prepare_us = us(start_search - begin);
    result.search_us = us(end - start_search);
    result.total_us = us(end - begin);
    return result;
  }

private:
  const Scene & scene_;
  Costmap2D map_;
  FootprintFilter filter_;
  GridCollisionChecker checker_;
  AStarAlgorithm<NodeHybrid> search_;
};

void sameResult(const Result & expected, const Result & actual)
{
  if (expected.iterations != actual.iterations || expected.path.size() != actual.path.size()) {
    throw std::runtime_error("search iterations or path length changed");
  }
  for (size_t i = 0; i < expected.path.size(); ++i) {
    const auto & a = expected.path[i];
    const auto & b = actual.path[i];
    if (a.x != b.x || a.y != b.y || a.theta != b.theta) {
      throw std::runtime_error("path coordinates changed");
    }
  }
}

void benchmark(const Scene & scene, int rounds)
{
  Experiment experiment(scene);
  std::array<CheckStats, modes.size()> stats{};
  const auto expected = experiment.run(modes[0], &stats[0]);
  for (size_t mode = 1; mode < modes.size(); ++mode) {
    experiment.resetCache();
    // Verify every proposed early-out against the exact upstream check.
    sameResult(expected, experiment.run(modes[mode], &stats[mode]));
    if (stats[mode].polygon_checks != stats[0].polygon_checks) {
      throw std::runtime_error("polygon workload changed during verification");
    }
    // Verify the actual fast path as well, with its fallback enabled.
    sameResult(expected, experiment.run(modes[mode]));
  }

  for (int round = 0; round < rounds + 3; ++round) {
    for (size_t offset = 0; offset < modes.size(); ++offset) {
      const size_t mode = (round + offset) % modes.size();
      if (modes[mode] == FilterMode::cached_raster || modes[mode] == FilterMode::bitmask_cached) {
        experiment.resetCache();
      }
      const auto fresh = experiment.run(modes[mode]);
      const auto reused = experiment.run(modes[mode], nullptr, false);
      sameResult(expected, fresh);
      sameResult(expected, reused);
      if (round < 3) {continue;}
      std::cout << scene.name << ',' << round - 3 << ',' << mode_names[mode] << ','
                << fresh.prepare_us << ',' << fresh.search_us << ',' << fresh.total_us << ','
                << reused.search_us << ',' << fresh.iterations << ',' << fresh.path.size() << ','
                << stats[mode].polygon_checks << ',' << stats[mode].full_rasters << ','
                << stats[mode].edge_rasters << ',' << stats[mode].cache.hits << ','
                << stats[mode].cache.misses << '\n';
    }
  }
  std::cerr << scene.name << ": verified " << expected.path.size() << " path poses, "
            << expected.iterations << " iterations, " << stats[0].polygon_checks
            << " polygon checks per run\n";
}
}  // namespace

int main(int argc, char ** argv)
{
  const int rounds = argc == 2 ? std::stoi(argv[1]) : 31;
  if (rounds < 0) {throw std::invalid_argument("rounds must be nonnegative");}
  std::cout << std::fixed << std::setprecision(3)
            << "scene,round,mode,prepare_us,search_us,total_us,reused_search_us,iterations,"
            << "path_poses,polygon_checks,full_rasters,edge_rasters,cache_hits,cache_misses\n";
  for (const auto & scene : scenes) {benchmark(scene, rounds);}
}
