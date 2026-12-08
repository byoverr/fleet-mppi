#include <array>
#include <random>
#include <unordered_set>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include "nav2_regulated_pure_pursuit_controller/collision_checker.hpp"
#include "footprint_filter.hpp"

namespace
{
using namespace footprint_bench;
using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::Costmap2DROS;
using namespace nav2_regulated_pure_pursuit_controller;
using Clock = std::chrono::steady_clock;

constexpr double resolution = 0.1;
constexpr std::array modes{FilterMode::stock, FilterMode::box, FilterMode::bitmask, FilterMode::edt_tree};
constexpr std::array names{"stock", "box", "bitmask", "edt_tree"};
const nav2_costmap_2d::Footprint shape{
  {2.33, 0.75}, {-1.5312, 0.75}, {-1.5312, -0.75}, {2.33, -0.75}};

struct Request
{
  geometry_msgs::msg::PoseStamped pose;
  double linear, angular;
};

double micros(Clock::duration elapsed)
{
  return std::chrono::duration<double, std::micro>(elapsed).count();
}

Costmap2D make_map(unsigned int side)
{
  Costmap2D map(side, side, resolution, 0, 0);
  for (unsigned int x = 25; x < side - 20; ++x) {
    map.setCost(x, 90, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  for (unsigned int y = 52; y < 65; ++y) {
    map.setCost(95, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  return map;
}

std::array<Request, 48> make_commands()
{
  std::array<Request, 48> commands;
  for (size_t i = 0; i < commands.size(); ++i) {
    const double yaw = (static_cast<int>(i % 7) - 3) * 0.04;
    commands[i] = {{{}, {{4.2 + 0.18 * i, 5.5 + 0.62 * (i % 6), 0.0},
      nav2_util::geometry_utils::orientationAroundZAxis(yaw)}},
      (i % 5 == 0 ? 0.0 : 0.65), (i % 5 == 0 ? 0.85 : yaw)};
  }
  return commands;
}

void run(int rounds, unsigned int side)
{
  auto map = make_map(side);
  const auto ros_map = std::make_shared<Costmap2DROS>(
    Costmap2DROS{&map, shape, std::hypot(2.33, 0.75), false});
  Parameters params;
  CollisionChecker checker(std::make_shared<nav2::LifecycleNode>(), ros_map, &params);
  FootprintFilter filter(shape, resolution);
  active_filter = &filter;
  const auto commands = make_commands();
  auto check = [&](const Request & command) {
      return checker.isCollisionImminent(command.pose, command.linear, command.angular, 1.2, 4.0);
    };
  std::array<bool, commands.size()> stock{};
  for (size_t i = 0; i < stock.size(); ++i) {stock[i] = check(commands[i]);}
  std::array<CheckStats, modes.size()> stats{};
  for (size_t mode = 0; mode < modes.size(); ++mode) {
    filter.mode = modes[mode];
    filter.stats = &stats[mode];
    filter.prepare(map, false);
    for (size_t i = 0; i < stock.size(); ++i) {
      if (stock[i] != check(commands[i])) {throw std::runtime_error("RPP decision changed");}
    }
  }
  filter.stats = nullptr;
  for (int round = 0; round < rounds + 3; ++round) {
    for (size_t offset = 0; offset < modes.size(); ++offset) {
      const auto mode = (round + offset) % modes.size();
      filter.mode = modes[mode];
      std::array<bool, commands.size()> fresh{}, reused{};
      const auto begin = Clock::now();
      for (size_t i = 0; i < commands.size(); ++i) {
        filter.prepare(map, false);
        fresh[i] = check(commands[i]);
      }
      const auto fresh_time = micros(Clock::now() - begin);
      const auto hot_begin = Clock::now();
      for (size_t i = 0; i < commands.size(); ++i) {reused[i] = check(commands[i]);}
      const auto hot_time = micros(Clock::now() - hot_begin);
      if (stock != fresh || stock != reused) {throw std::runtime_error("RPP decision changed");}
      if (round < 3) {continue;}
      std::cout << side << ',' << round - 3 << ',' << names[mode] << ',' << commands.size()
                << ',' << fresh_time / commands.size() << ',' << hot_time / commands.size()
                << ',' << stats[mode].polygon_checks << ',' << stats[mode].full_rasters
                << ',' << std::count(stock.begin(), stock.end(), true) << '\n';
    }
  }
  active_filter = nullptr;
}

struct Update
{
  std::vector<unsigned int> cells;
  unsigned int x0{}, y0{}, x1{}, y1{};

  void write(Costmap2D & map, size_t frame) const
  {
    const auto stride = map.getSizeInCellsX();
    for (size_t i = 0; i < cells.size(); ++i) {
      const auto x = cells[i] % stride, y = cells[i] / stride;
      const auto current = map.getCost(x, y);
      const auto value = current >= nav2_costmap_2d::LETHAL_OBSTACLE ?
        nav2_costmap_2d::FREE_SPACE :
        ((i + frame) % 4 == 0 ? nav2_costmap_2d::NO_INFORMATION : nav2_costmap_2d::LETHAL_OBSTACLE);
      map.setCost(x, y, value);
    }
  }

  void read_window(unsigned int stride, std::vector<unsigned int> & indices) const
  {
    indices.clear();
    if (cells.empty()) {return;}
    for (auto y = y0; y <= y1; ++y) {
      for (auto x = x0; x <= x1; ++x) {indices.push_back(y * stride + x);}
    }
  }
};

constexpr size_t frames = 8;
using Updates = std::array<Update, frames>;

Updates make_updates(unsigned int side, size_t count, bool scattered)
{
  Updates result;
  std::mt19937 rng(1735);
  std::uniform_int_distribution<unsigned int> near_x(35, 155), near_y(44, 99), global(0, side - 1);
  for (auto & update : result) {
    update.x0 = update.y0 = side - 1;
    std::unordered_set<unsigned int> unique;
    while (update.cells.size() < count) {
      const bool anywhere = scattered && !unique.empty();
      const auto x = anywhere ? global(rng) : near_x(rng);
      const auto y = anywhere ? global(rng) : near_y(rng);
      const auto i = y * side + x;
      if (!unique.insert(i).second) {continue;}
      update.cells.push_back(i);
      update.x0 = std::min(update.x0, x);
      update.y0 = std::min(update.y0, y);
      update.x1 = std::max(update.x1, x);
      update.y1 = std::max(update.y1, y);
    }
  }
  return result;
}

struct ReplayMode
{
  FilterMode mode;
  const char * name;
  enum class Source {cells, window_cells, window_words};
  Source source{Source::cells};
};

constexpr std::array replay_modes{
  ReplayMode{FilterMode::stock, "stock"}, ReplayMode{FilterMode::bitmask, "full_rebuild"},
  ReplayMode{FilterMode::bitmask_delta, "delta_cells"},
  ReplayMode{FilterMode::bitmask_delta, "delta_window", ReplayMode::Source::window_cells},
  ReplayMode{FilterMode::bitmask_delta, "delta_packed_window", ReplayMode::Source::window_words},
  ReplayMode{FilterMode::cached_raster, "cached_raster"},
  ReplayMode{FilterMode::lazy_words, "lazy_words"},
  ReplayMode{FilterMode::bitmask_cached, "delta_then_cached"}};

void replay(int rounds, unsigned int side, size_t changes, size_t commands_per_frame,
  bool scattered, bool track_unknown)
{
  auto map = make_map(side);
  const auto initial_map = map;
  const auto ros_map = std::make_shared<Costmap2DROS>(
    Costmap2DROS{&map, shape, std::hypot(2.33, 0.75), track_unknown});
  Parameters params;
  CollisionChecker checker(std::make_shared<nav2::LifecycleNode>(), ros_map, &params);
  FootprintFilter filter(shape, resolution);
  active_filter = &filter;
  const auto updates = make_updates(side, changes, scattered);
  const auto commands = make_commands();
  auto check = [&](size_t i) {
      const auto & command = commands[i % commands.size()];
      return checker.isCollisionImminent(command.pose, command.linear, command.angular, 1.2, 4.0);
    };
  std::array<std::vector<unsigned char>, frames> expected;
  for (size_t f = 0; f < frames; ++f) {
    updates[f].write(map, f);
    for (size_t i = 0; i < commands_per_frame; ++i) {
      expected[f].push_back(check(f + i));
    }
  }

  std::vector<unsigned int> scanned;
  std::vector<unsigned char> decisions(commands_per_frame);
  for (int round = -1; round < rounds; ++round) {
    for (size_t offset = 0; offset < replay_modes.size(); ++offset) {
      const auto & method = replay_modes[(round + 1 + offset) % replay_modes.size()];
      filter.mode = method.mode;
      if (filter.mode == FilterMode::cached_raster || filter.mode == FilterMode::bitmask_cached) {
        filter.cache = RasterCache{};
      }
      map = initial_map;
      const auto init_begin = Clock::now();
      filter.prepare(map, track_unknown);
      const auto init_us = micros(Clock::now() - init_begin);
      for (size_t f = 0; f < frames; ++f) {
        updates[f].write(map, f);
        CheckStats stats{};
        filter.stats = round < 0 ? &stats : nullptr;
        const auto begin = Clock::now();
        if (filter.mode == FilterMode::bitmask || filter.mode == FilterMode::lazy_words) {
          filter.prepare(map, track_unknown);
        } else if (filter.mode == FilterMode::bitmask_delta || filter.mode == FilterMode::bitmask_cached) {
          if (method.source == ReplayMode::Source::window_cells) {
            updates[f].read_window(side, scanned);
            filter.mask.updatePlane(map, track_unknown, scanned);
          } else if (method.source == ReplayMode::Source::window_words) {
            const auto & u = updates[f];
            if (!u.cells.empty()) {
              filter.mask.updateWindow(map, track_unknown, u.x0, u.y0, u.x1, u.y1);
            }
          } else {
            filter.mask.updatePlane(map, track_unknown, updates[f].cells);
          }
        }
        const auto query_start = Clock::now();
        for (size_t i = 0; i < commands_per_frame; ++i) {decisions[i] = check(f + i);}
        const auto end = Clock::now();
        if (decisions != expected[f]) {throw std::runtime_error(std::string(method.name) + " replay changed a command");}
        if (round < 0) {continue;}
        std::cout << side << ',' << (scattered ? "scattered" : "local") << ',' << changes << ','
                  << commands_per_frame << ',' << round << ',' << f << ',' << method.name
                  << ',' << init_us << ',' << micros(query_start - begin) << ',' << micros(end - query_start)
                  << ',' << micros(end - begin) << ','
                  << std::count(decisions.begin(), decisions.end(), 1) << '\n';
      }
      filter.stats = nullptr;
    }
  }
  active_filter = nullptr;
}

void verify_indices()
{
  constexpr std::array<unsigned char, 4> costs{0, 253, 254, 255};
  std::mt19937 rng(2497);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  size_t snapshots = 0, poses = 0;
  for (const auto width : {63u, 64u, 65u, 129u, 240u, 1000u}) {
    for (const bool track_unknown : {false, true}) {
      Costmap2D map(width, 89, resolution, -4.7, 3.5);
      mppi::FootprintBitmask full, delta, window, lazy;
      RasterCache cache;
      nav2_costmap_2d::FootprintCollisionChecker<Costmap2D *> checker(&map);
      for (auto * index : {&full, &delta, &window, &lazy}) {
        index->configure(shape, resolution, 128, 2);
        index->buildPlane(map, track_unknown);
      }
      for (size_t step = 0; step < 48; ++step) {
        const auto count = step % 7 == 0 ? 0u : (step % 2 == 0 ? 1u : 37u);
        Update u;
        u.x0 = width - 1;
        u.y0 = map.getSizeInCellsY() - 1;
        for (size_t i = 0; i < count; ++i) {
          const auto x = static_cast<unsigned int>(rng() % width);
          const auto y = static_cast<unsigned int>(rng() % map.getSizeInCellsY());
          map.setCost(x, y, costs[rng() % costs.size()]);
          u.cells.push_back(y * width + x);
          u.x0 = std::min(u.x0, x);
          u.y0 = std::min(u.y0, y);
          u.x1 = std::max(u.x1, x);
          u.y1 = std::max(u.y1, y);
        }
        full.buildPlane(map, track_unknown);
        delta.updatePlane(map, track_unknown, u.cells);
        if (!u.cells.empty()) {window.updateWindow(map, track_unknown, u.x0, u.y0, u.x1, u.y1);}
        if (!full.sameIndex(delta) || !full.sameIndex(window)) {
          throw std::runtime_error("incremental bitmask index differs from full rebuild");
        }
        lazy.beginLazy(map, track_unknown);
        for (size_t sample = 0; sample < 48; ++sample) {
          const double x = map.getOriginX() + (unit(rng) * (width + 4) - 2) * resolution;
          const double y = map.getOriginY() + (unit(rng) * 93 - 2) * resolution;
          const double theta = 8.0 * (unit(rng) - 0.5);
          const auto stock = [&]() {
              const auto cost = checker.footprintCostAtPose(x, y, theta, shape);
              return cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
                     (cost == nav2_costmap_2d::NO_INFORMATION && !track_unknown);
            };
          const bool expected = stock();
          const double c = std::cos(theta), s = std::sin(theta);
          const auto cached = cache.collides(map, shape.size(), track_unknown, [&](size_t i) {
              return geometry_msgs::msg::Point{
                x + (shape[i].x * c - shape[i].y * s), y + (shape[i].x * s + shape[i].y * c), 0.0};
            }, stock);
          if (cached != expected || (expected && !lazy.mayCollideLazy(x, y, theta))) {
            throw std::runtime_error("cached raster or lazy mask differs from the Nav2 predicate");
          }
          ++poses;
        }
        ++snapshots;
      }
      Costmap2D shifted(width, 89, resolution, -3.0, 2.3);
      shifted.setCost(width - 1, 0, 255);
      full.buildPlane(shifted, !track_unknown);
      delta.updatePlane(shifted, !track_unknown, {});
      window.updateWindow(shifted, !track_unknown, 0, 0, 0, 0);
      if (!full.sameIndex(delta) || !full.sameIndex(window)) {
        throw std::runtime_error("index was reused on an incompatible snapshot");
      }
      ++snapshots;
    }
  }
  std::cerr << "Bit-for-bit packed index verification: " << snapshots << " snapshots; "
            << "lazy mask and exact cache: " << poses << " poses.\n";
}

}  // namespace

int main(int argc, char ** argv)
{
  const int rounds = argc >= 2 ? std::stoi(argv[1]) : 100;
  if (rounds < 0) {throw std::invalid_argument("rounds must be nonnegative");}
  std::cout << std::fixed << std::setprecision(3);
  if (argc == 3 && std::string(argv[2]) == "updates") {
    std::cout << "map_side,change_pattern,writes,commands,round,frame,mode,init_us,"
              << "refresh_us,query_us,total_us,blocked_commands\n";
    for (const auto side : {240u, 1000u}) {
      for (const bool scattered : {false, true}) {
        for (const size_t changes : {0, 1, 8, 64, 256}) {
          for (const size_t commands : {1, 48}) {
            replay(rounds, side, changes, commands, scattered, false);
          }
        }
      }
    }
    replay(0, 240, 8, 48, false, true);
    verify_indices();
    return 0;
  }
  std::cout
            << "map_side,round,mode,commands,fresh_us_per_command,reused_us_per_command,"
            << "polygon_checks,full_rasters,blocked_commands\n";
  for (const auto side : {240u, 600u, 1000u}) {run(rounds, side);}
}
