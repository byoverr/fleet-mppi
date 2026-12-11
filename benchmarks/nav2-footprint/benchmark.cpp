#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "footprint_filter.hpp"

namespace
{
using namespace nav2_costmap_2d;
using namespace footprint_bench;
using Clock = std::chrono::steady_clock;

struct Robot
{
  std::string_view name;
  Footprint contour;
};

const std::array robots{
  Robot{"octagon", {{.32, .13}, {.13, .32}, {-.13, .32}, {-.32, .13},
    {-.32, -.13}, {-.13, -.32}, {.13, -.32}, {.32, -.13}}},
  Robot{"small_rect", {{.40, .30}, {-.40, .30}, {-.40, -.30}, {.40, -.30}}},
  Robot{"long_offset", {{2.33, .75}, {-1.5312, .75}, {-1.5312, -.75}, {2.33, -.75}}},
  Robot{"wide_asymmetric", {{.78, .65}, {-.63, .51}, {-.76, -.39}, {.38, -.66}, {.82, -.28}}},
  Robot{"concave", {{.72, .52}, {-.66, .52}, {-.66, .05}, {-.20, .05},
    {-.20, -.54}, {.72, -.54}}},
};

struct Method
{
  std::string_view name;
  FilterMode mode;
  bool reuse_buffer = false;
  bool summed_area_box = false;
};

constexpr std::array methods{
  Method{"nav2_raster", FilterMode::stock},
  Method{"reused_vertex_buffer", FilterMode::stock, true},
  Method{"bitmask_aabb", FilterMode::box},
  Method{"bitmask_aabb_buffer", FilterMode::box, true},
  Method{"bitmask_aabb_cache", FilterMode::box_cached},
  Method{"summed_area_aabb", FilterMode::circle_tree, false, true},
  Method{"bitmask_full", FilterMode::bitmask},
  Method{"bitmask_full_buffer", FilterMode::bitmask, true},
  Method{"bitmask_lazy", FilterMode::lazy_words},
  Method{"raster_cache", FilterMode::cached_raster},
  Method{"bitmask_full_cache", FilterMode::bitmask_cached},
  Method{"bitmask_lazy_cache", FilterMode::lazy_words_cached},
  Method{"bounding_disk", FilterMode::disk_bound},
  Method{"circle_tree_full_raster", FilterMode::circle_tree},
  Method{"circle_tree_edges", FilterMode::circle_edges},
  Method{"circle_tree_all_disks", FilterMode::circle_tree_all_disks},
  Method{"circle_tree_all_disks_edges", FilterMode::circle_edges_all_disks},
  Method{"edt_circle_tree", FilterMode::edt_tree},
};

constexpr std::array<std::string_view, 7> scenes{
  "open", "wall", "aisle", "doorway", "clutter", "warehouse", "mixed_costs"};
constexpr std::array<size_t, 4> batch_sizes{1, 32, 2048, 32768};
constexpr double map_x = 24, map_y = 16, origin_x = -4.25, origin_y = 2.30;

void rectangle(
  Costmap2D & map, double x0, double y0, double x1, double y1, unsigned char cost)
{
  const auto step = map.getResolution();
  const auto col = [step](double x) {return static_cast<unsigned int>(std::floor(x / step));};
  for (auto y = col(y0); y <= col(y1); ++y) {
    for (auto x = col(x0); x <= col(x1); ++x) {map.setCost(x, y, cost);}
  }
}

Costmap2D make_map(std::string_view scene, double resolution, const std::string & fixtures)
{
  const auto width = static_cast<unsigned int>(std::lround(map_x / resolution));
  const auto height = static_cast<unsigned int>(std::lround(map_y / resolution));
  Costmap2D map(width, height, resolution, origin_x, origin_y);
  if (scene == "warehouse") {
    std::ifstream input(fixtures + "/warehouse-" + std::to_string(width) + ".raw", std::ios::binary);
    for (unsigned int y = 0; y < height; ++y) {
      for (unsigned int x = 0; x < width; ++x) {
        const auto cost = input.get();
        if (cost < 0) {throw std::runtime_error("incomplete warehouse fixture");}
        map.setCost(x, y, static_cast<unsigned char>(cost));
      }
    }
  } else if (scene == "wall" || scene == "aisle") {
    rectangle(map, 1, 9.0, 23, 9.0, LETHAL_OBSTACLE);
    if (scene == "aisle") {rectangle(map, 1, 6.8, 23, 6.8, LETHAL_OBSTACLE);}
  } else if (scene == "doorway") {
    rectangle(map, 9.5, 0, 9.7, 6.7, LETHAL_OBSTACLE);
    rectangle(map, 9.5, 8.6, 9.7, 15.9, LETHAL_OBSTACLE);
    rectangle(map, 14.5, 0, 14.7, 8.0, LETHAL_OBSTACLE);
    rectangle(map, 14.5, 10.1, 14.7, 15.9, LETHAL_OBSTACLE);
  } else if (scene == "clutter") {
    for (int i = 0; i < 32; ++i) {
      const auto x = 1.0 + ((i * 13) % 40) * .52;
      const auto y = 2.0 + ((i * 29) % 32) * .36;
      rectangle(map, x, y, x + .24, y + .42, LETHAL_OBSTACLE);
    }
  } else if (scene == "mixed_costs") {
    rectangle(map, 6, 6.5, 18, 8.5, NO_INFORMATION);
    rectangle(map, 8, 7.8, 16, 7.8, LETHAL_OBSTACLE);
    rectangle(map, 2, 8.9, 20, 9.2, INSCRIBED_INFLATED_OBSTACLE);
    rectangle(map, 2, 5.2, 20, 5.5, 200);
  }
  return map;
}

std::vector<Pose> make_poses(double resolution)
{
  std::mt19937 rng(6910);
  const auto unit = [&] {return static_cast<double>(rng()) / (1.0 + std::mt19937::max());};
  std::vector<Pose> poses;
  poses.reserve(batch_sizes.back());
  for (size_t i = 0; i < batch_sizes.back(); ++i) {
    Pose pose{12 + 19 * (unit() - .5), 8 + 3.8 * (unit() - .5), 1.25 * (unit() - .5)};
    if (i % 4 == 3) {
      pose = {map_x * unit(), map_y * unit(), std::numbers::pi * (2 * unit() - 1)};
    }
    if (i % 127 == 126) {
      // Include both sides of world-to-cell boundaries and rotated footprints at map edges.
      pose.x = (i % 254 == 253 ? map_x : 0) + resolution * (unit() - .5);
    }
    pose.x += origin_x;
    pose.y += origin_y;
    poses.push_back(pose);
  }
  return poses;
}

bool collision(double cost, bool allow_unknown)
{
  return cost == LETHAL_OBSTACLE || (!allow_unknown && cost == NO_INFORMATION);
}

class Comparison
{
public:
  Comparison(Costmap2D & map, const Footprint & shape, bool allow_unknown)
  : filter(shape, map.getResolution()), map_(map), shape_(shape), allow_unknown_(allow_unknown),
    checker_(&map, allow_unknown), oriented_(shape.size()) {}

  bool stock(Pose pose)
  {
    return collision(checker_.footprintCostAtPose(pose.x, pose.y, pose.yaw, shape_), allow_unknown_);
  }

  bool check(const Method & method, Pose pose)
  {
    const auto c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const auto vertex = [&](size_t i) {
        const auto & p = shape_[i];
        return geometry_msgs::msg::Point{
          pose.x + (p.x * c - p.y * s), pose.y + (p.x * s + p.y * c), 0.0};
      };
    const auto full = [&] {
        if (!method.reuse_buffer) {return stock(pose);}
        for (size_t i = 0; i < oriented_.size(); ++i) {oriented_[i] = vertex(i);}
        return collision(checker_.footprintCost(oriented_), allow_unknown_);
      };
    if (method.summed_area_box) {
      auto left = map_.getSizeInCellsX(), bottom = map_.getSizeInCellsY();
      unsigned int right = 0, top = 0;
      for (size_t i = 0; i < shape_.size(); ++i) {
        const auto p = vertex(i);
        unsigned int x, y;
        if (!map_.worldToMap(p.x, p.y, x, y)) {return full();}
        left = std::min(left, x);
        bottom = std::min(bottom, y);
        right = std::max(right, x);
        top = std::max(top, y);
      }
      return filter.tree.rectangleOccupied(left, bottom, right, top) && full();
    }
    const auto edge = [&](size_t i) {
        // Match the endpoints and traversal direction of Nav2's closing edge.
        const bool closing = i + 1 == shape_.size();
        const auto a = vertex(closing ? 0 : i), b = vertex(closing ? i : i + 1);
        unsigned int ax, ay, bx, by;
        if (!map_.worldToMap(a.x, a.y, ax, ay) || !map_.worldToMap(b.x, b.y, bx, by)) {
          return true;
        }
        return collision(checker_.lineCost(ax, bx, ay, by), allow_unknown_);
      };
    const auto cached = [&](const auto & fallback) {
        return filter.cache.collides(map_, shape_.size(), allow_unknown_, vertex, fallback);
      };
    return filter.collides(pose, full, edge, cached);
  }

  void prepare(const Method & method)
  {
    filter.mode = method.mode;
    filter.prepare(map_, allow_unknown_);
  }

private:
  FootprintFilter filter;
  Costmap2D & map_;
  const Footprint & shape_;
  bool allow_unknown_;
  FootprintCollisionChecker<Costmap2D *> checker_;
  Footprint oriented_;
};

double microseconds(Clock::duration duration)
{
  return std::chrono::duration<double, std::micro>(duration).count();
}

void geometry_timings(int rounds)
{
  std::cout << "footprint,resolution_m,round,mask_us,tree_us\n";
  for (const auto resolution : {0.10, 0.05}) {
    for (const auto & robot : robots) {
      for (int round = -1; round < rounds; ++round) {
        mppi::FootprintBitmask mask;
        const auto start = Clock::now();
        mask.configure(robot.contour, resolution, 128, 2);
        const auto mask_end = Clock::now();
        const CircleTree tree(robot.contour, resolution);
        const auto tree_end = Clock::now();
        if (!mask.ready() || tree.nodeCount() == 0) {
          throw std::runtime_error("invalid footprint geometry");
        }
        if (round < 0) {continue;}
        std::cout << robot.name << ',' << resolution << ',' << round << ','
                  << microseconds(mask_end - start) << ',' << microseconds(tree_end - mask_end)
                  << '\n';
      }
    }
  }
}

void run(
  Costmap2D & map, std::string_view scene, const Robot & robot, bool allow_unknown,
  const std::vector<Pose> & poses, int rounds, bool reuse_map)
{
  Comparison checker(map, robot.contour, allow_unknown);
  std::vector<unsigned char> expected;
  expected.reserve(poses.size());
  for (const auto p : poses) {expected.push_back(checker.stock(p));}

  for (const auto & method : methods) {
    Comparison clean(map, robot.contour, allow_unknown);
    clean.prepare(method);
    for (size_t i = 0; i < poses.size(); ++i) {
      if (clean.check(method, poses[i]) != expected[i]) {
        throw std::runtime_error(
          std::string(method.name) + " mismatch at " + std::to_string(i) + " in " +
          std::string(scene) + "/" + std::string(robot.name) +
          (allow_unknown ? " (unknown allowed)" : " (unknown blocked)"));
      }
    }
  }

  if (rounds == 0) {return;}
  for (const auto size : batch_sizes) {
    // Samples of a one-query workload use different individual poses in each repeat.
    const auto expected_count = [&](size_t offset) {
        return std::count(expected.begin() + offset, expected.begin() + offset + size, 1);
      };
    // Index allocations are warmed once. Caches see only the workload for this batch size.
    std::vector<Comparison> candidates;
    candidates.reserve(methods.size());
    for (const auto & method : methods) {
      candidates.emplace_back(map, robot.contour, allow_unknown);
      candidates.back().prepare(method);
    }
    const int repeats = size == 1 ? std::max(rounds, 31) : rounds;
    for (int round = -1; round < repeats; ++round) {
      const auto offset = (static_cast<size_t>(round + 1) * 4093) % (poses.size() - size + 1);
      const auto count = expected_count(offset);
      for (size_t i = 0; i < methods.size(); ++i) {
        const auto m = (i + static_cast<size_t>(round + 1)) % methods.size();
        auto & candidate = candidates[m];
        const auto & method = methods[m];
        const auto start = Clock::now();
        if (!reuse_map) {candidate.prepare(method);}
        const auto query_start = Clock::now();
        std::ptrdiff_t blocked = 0;
        for (size_t j = offset; j < offset + size; ++j) {
          blocked += candidate.check(method, poses[j]);
        }
        const auto end = Clock::now();
        if (blocked != count) {throw std::runtime_error("timed pass disagrees with Nav2");}
        if (round < 0) {continue;}
        std::cout << scene << ',' << robot.name << ',' << map.getResolution() << ','
                  << allow_unknown << ',' << size << ',' << round << ',' << method.name << ','
                  << microseconds(query_start - start) << ',' << microseconds(end - query_start)
                  << ',' << microseconds(end - start) << ',' << blocked << '\n';
      }
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 4 || argc > 5 || (argc == 5 && std::string_view(argv[4]) != "--reuse-map")) {
    throw std::invalid_argument("expected fixtures, rounds, scene filter and optional --reuse-map");
  }
  const bool reuse_map = argc == 5;
  const int rounds = std::stoi(argv[2]);
  const std::string_view selected = argv[3];
  std::cout << std::fixed << std::setprecision(3);
  if (selected == "geometry" && rounds >= 0) {
    geometry_timings(rounds);
    return 0;
  }
  if (rounds < 0 || (!selected.empty() &&
    std::find(scenes.begin(), scenes.end(), selected) == scenes.end()))
  {
    throw std::invalid_argument("invalid rounds or scene filter");
  }
  std::cout << "scene,footprint,resolution_m,allow_unknown,queries,round,method,"
            << "prepare_us,query_us,total_us,blocked\n";
  for (const auto scene : scenes) {
    if (!selected.empty() && selected != scene) {continue;}
    for (const auto resolution : {0.10, 0.05}) {
      auto map = make_map(scene, resolution, argv[1]);
      const auto poses = make_poses(resolution);
      for (const auto & robot : robots) {
        run(map, scene, robot, false, poses, rounds, reuse_map);
        if (scene == "mixed_costs") {run(map, scene, robot, true, poses, rounds, reuse_map);}
      }
    }
  }
}
