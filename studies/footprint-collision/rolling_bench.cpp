#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_regulated_pure_pursuit_controller/collision_checker.hpp"
#include "footprint_filter.hpp"

namespace
{
using namespace footprint_bench;
using namespace nav2_costmap_2d;
using namespace nav2_regulated_pure_pursuit_controller;
using Clock = std::chrono::steady_clock;

constexpr double resolution = 0.1;
constexpr int width = 300, height = 500;
constexpr size_t command_count = 5;
const Footprint footprint{{2.33, 0.75}, {-1.5312, 0.75}, {-1.5312, -0.75}, {2.33, -0.75}};
constexpr std::array modes{FilterMode::stock, FilterMode::bitmask, FilterMode::bitmask_delta,
  FilterMode::cached_raster, FilterMode::lazy_words, FilterMode::bitmask_cached,
  FilterMode::lazy_words_cached};
constexpr std::array names{"stock", "full_rebuild", "delta_with_origin_guard", "cached_raster",
  "lazy_words", "full_rebuild_then_cached", "lazy_words_then_cached"};

struct Cell
{
  int x, y;
  bool operator==(const Cell &) const = default;
};

struct Route
{
  std::vector<Cell> centers;
  double yaw;
};

double world(int cell) {return (cell + 0.5) * resolution;}

Costmap2D warehouse(const char * path)
{
  Costmap2D map(width, height, resolution, 0, 0);
  std::ifstream input(path, std::ios::binary);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const auto cost = input.get();
      if (cost < 0) {throw std::runtime_error("incomplete warehouse fixture");}
      map.setCost(x, y, static_cast<unsigned char>(cost));
    }
  }
  return map;
}

Route find_route(Costmap2D & map, bool vertical)
{
  const auto yaw = vertical ? std::numbers::pi / 2 : 0.0;
  Route best{{}, yaw};
  FootprintCollisionChecker<Costmap2D *> checker(&map);
  const int inner = vertical ? height : width, outer = vertical ? width : height;
  const auto clear = [&](Cell p) {
      return map.getCost(p.x, p.y) != LETHAL_OBSTACLE &&
             checker.footprintCostAtPose(world(p.x), world(p.y), yaw, footprint) != LETHAL_OBSTACLE;
    };
  for (int fixed = 40; fixed < outer - 40; ++fixed) {
    std::vector<Cell> run;
    for (int variable = 40; variable < inner - 40; ++variable) {
      const Cell p = vertical ? Cell{fixed, variable} : Cell{variable, fixed};
      if (!clear(p)) {
        run.clear();
        continue;
      }
      run.push_back(p);
      if (run.size() > best.centers.size()) {best.centers = run;}
    }
  }
  if (best.centers.size() < 24) {throw std::runtime_error("no usable straight warehouse aisle");}
  if (best.centers.size() > 96) {
    const auto first = (best.centers.size() - 96) / 2;
    best.centers = {best.centers.begin() + first, best.centers.begin() + first + 96};
  }
  return best;
}

struct Frame
{
  Costmap2D map;
  std::array<geometry_msgs::msg::PoseStamped, command_count> poses;
  std::vector<unsigned int> changed;
  bool shifted;
};

std::vector<Frame> make_frames(const Costmap2D & source, const Route & route, int side, size_t cadence)
{
  std::vector<Frame> frames;
  frames.reserve(route.centers.size());
  Cell origin{};
  for (size_t i = 0; i < route.centers.size(); ++i) {
    const auto p = route.centers[i];
    const bool update_origin = i % cadence == 0;
    const auto old_origin = origin;
    if (update_origin) {
      origin = {std::clamp(p.x - side / 2, 0, width - side),
        std::clamp(p.y - side / 2, 0, height - side)};
    }
    const bool shifted = i == 0 || origin != old_origin;
    Frame f{Costmap2D(side, side, resolution, origin.x * resolution, origin.y * resolution),
      {}, {}, shifted};
    for (int y = 0; y < side; ++y) {
      for (int x = 0; x < side; ++x) {
        f.map.setCost(x, y, source.getCost(origin.x + x, origin.y + y));
      }
    }
    // A repeatable synthetic return enters and leaves the forward arc.
    if (i % 12 >= 4 && i % 12 < 8) {
      const bool vertical = route.yaw > 1;
      const Cell hit = vertical ? Cell{p.x + 4, p.y + 26} : Cell{p.x + 26, p.y + 4};
      const int mx = hit.x - origin.x, my = hit.y - origin.y;
      if (mx >= 0 && mx < side && my >= 0 && my < side) {
        f.map.setCost(mx, my, LETHAL_OBSTACLE);
      }
    }
    if (!shifted) {
      const auto * previous = frames.back().map.getCharMap();
      const auto * current = f.map.getCharMap();
      for (unsigned int j = 0; j < static_cast<unsigned int>(side * side); ++j) {
        if (previous[j] != current[j]) {f.changed.push_back(j);}
      }
    }
    for (size_t j = 0; j < f.poses.size(); ++j) {
      auto & pose = f.poses[j].pose;
      pose.position = {world(p.x), world(p.y), 0.0};
      pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
        route.yaw + (static_cast<int>(j) - 2) * 0.035);
    }
    frames.push_back(std::move(f));
  }
  return frames;
}

double elapsed(Clock::duration time)
{
  return std::chrono::duration<double, std::micro>(time).count();
}

void run(
  const Costmap2D & source, const Route & route, int side, size_t cadence, int rounds,
  size_t commands)
{
  const auto frames = make_frames(source, route, side, cadence);
  auto map = frames.front().map;
  const auto ros_map = std::make_shared<Costmap2DROS>(
    Costmap2DROS{&map, footprint, std::hypot(2.33, 0.75), false});
  Parameters params;
  CollisionChecker checker(std::make_shared<nav2::LifecycleNode>(), ros_map, &params);
  FootprintFilter filter(footprint, resolution);
  active_filter = &filter;
  using Decisions = std::array<bool, command_count>;
  auto check = [&](const Frame & frame, size_t first) {
      Decisions decisions{};
      for (size_t i = 0; i < commands; ++i) {
        const auto candidate = first + i;
        const double angular = (static_cast<int>(candidate) - 2) * 0.14;
        decisions[i] = checker.isCollisionImminent(
          frame.poses[candidate], 0.65, angular, 1.5, 6.0);
      }
      return decisions;
    };
  std::vector<Decisions> reference;
  // Sample all five steering candidates across the route in the one-command run.
  const auto first_candidate = [commands](size_t frame) {
      return commands == 1 ? frame % command_count : size_t{0};
    };
  for (size_t i = 0; i < frames.size(); ++i) {
    map = frames[i].map;
    reference.push_back(check(frames[i], first_candidate(i)));
  }

  for (int round = -1; round < rounds; ++round) {
    for (size_t offset = 0; offset < modes.size(); ++offset) {
      const auto mode = (round + 1 + offset) % modes.size();
      filter.mode = modes[mode];
      if (filter.mode == FilterMode::cached_raster || filter.mode == FilterMode::bitmask_cached ||
        filter.mode == FilterMode::lazy_words_cached)
      {
        filter.cache = RasterCache{};
      }
      CheckStats stats{};
      filter.stats = round < 0 ? &stats : nullptr;
      for (size_t i = 0; i < frames.size(); ++i) {
        const auto & frame = frames[i];
        const auto first = first_candidate(i);
        map = frame.map;
        const auto start = Clock::now();
        if (filter.mode == FilterMode::bitmask_delta) {
          if (i == 0) {filter.prepare(map, false);}
          else {filter.mask.updatePlane(map, false, frame.changed);}
        } else {
          filter.prepare(map, false);
        }
        const auto query_start = Clock::now();
        const auto decisions = check(frame, first);
        const auto end = Clock::now();
        if (decisions != reference[i]) {
          throw std::runtime_error(std::string(names[mode]) + " rolling replay disagrees with RPP");
        }
        if (round < 0) {continue;}
        std::cout << (route.yaw > 1 ? "vertical" : "horizontal") << ',' << side << ',' << cadence
                  << ',' << round << ',' << i << ',' << frame.shifted << ',' << frame.changed.size()
                  << ',' << names[mode] << ',' << commands << ','
                  << elapsed(query_start - start) << ',' << elapsed(end - query_start) << ','
                  << elapsed(end - start) << ',' << std::count(decisions.begin(), decisions.end(), true)
                  << '\n';
      }
      filter.stats = nullptr;
    }
  }
  active_filter = nullptr;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 4) {
    throw std::invalid_argument("expected rounds, the warehouse raster and the command count");
  }
  const int rounds = std::stoi(argv[1]);
  if (rounds < 0) {throw std::invalid_argument("rounds must be nonnegative");}
  const auto commands = static_cast<size_t>(std::stoi(argv[3]));
  if (commands != 1 && commands != command_count) {
    throw std::invalid_argument("command count must be one or five");
  }
  auto map = warehouse(argv[2]);
  std::cout << std::fixed << std::setprecision(3)
            << "route,map_side,origin_cadence,round,frame,shifted,changed_cells,mode,commands,"
            << "refresh_us,query_us,total_us,blocked_commands\n";
  for (bool vertical : {false, true}) {
    const auto route = find_route(map, vertical);
    for (const int side : {80, 160}) {
      for (const size_t cadence : {1, 8}) {run(map, route, side, cadence, rounds, commands);}
    }
  }
}
