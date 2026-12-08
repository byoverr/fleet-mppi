#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "distance_grid.hpp"
#include "footprint_bitmask.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/line_iterator.hpp"

namespace
{
using namespace nav2_costmap_2d;
using footprint_bench::DistanceGrid;
using Clock = std::chrono::steady_clock;
#ifndef FOOTPRINT_GRID_HEADINGS
#define FOOTPRINT_GRID_HEADINGS 16
#endif
constexpr int width = 240, height = 160, headings = FOOTPRINT_GRID_HEADINGS;
constexpr int map_cells = width * height;
static_assert(headings > 0);
constexpr double resolution = 0.125;
const Footprint shape{{2.31, 0.73}, {-1.57, 0.73}, {-1.57, -0.73}, {2.31, -0.73}};

struct Cell
{
  int x, y;
  bool operator==(const Cell &) const = default;
};

struct Probe {Cell center; int radius_squared;};
struct Pose {int x, y, angle;};
struct Kernel
{
  std::vector<Cell> cells;
  std::vector<Probe> probes;
  Cell low, high;
};

bool inside(int x, int y) {return x >= 0 && x < width && y >= 0 && y < height;}
int index(int x, int y) {return y * width + x;}
double yaw(int angle) {return angle * (2 * std::numbers::pi / headings);}

std::array<Kernel, headings> geometry()
{
  std::array<Kernel, headings> kernels;
  for (int angle = 0; angle < headings; ++angle) {
    auto & kernel = kernels[angle];
    const auto c = std::cos(yaw(angle)), s = std::sin(yaw(angle));
    std::vector<Cell> vertices;
    for (const auto & p : shape) {
      vertices.push_back({
        static_cast<int>(std::floor(0.5 + (p.x * c - p.y * s) / resolution)),
        static_cast<int>(std::floor(0.5 + (p.x * s + p.y * c) / resolution))});
    }
    kernel.low = kernel.high = vertices.front();
    for (size_t edge = 0; edge < vertices.size(); ++edge) {
      const auto a = vertices[edge + 1 == vertices.size() ? 0 : edge];
      const auto b = vertices[edge + 1 == vertices.size() ? edge : edge + 1];
      std::vector<Cell> line;
      for (nav2_util::LineIterator it(a.x, a.y, b.x, b.y); it.isValid(); it.advance()) {
        const Cell point{it.getX(), it.getY()};
        line.push_back(point);
        if (std::find(kernel.cells.begin(), kernel.cells.end(), point) == kernel.cells.end()) {
          kernel.cells.push_back(point);
        }
        kernel.low = {std::min(kernel.low.x, point.x), std::min(kernel.low.y, point.y)};
        kernel.high = {std::max(kernel.high.x, point.x), std::max(kernel.high.y, point.y)};
      }
      // Cover each short run by a disk centered at a raster cell. Probe radii
      // refer to exactly this lattice footprint, including Bresenham tie cases.
      constexpr size_t stride = 9;
      for (size_t i = 0; i < line.size(); i += stride) {
        const size_t end = std::min(i + stride, line.size());
        const auto center = line[(i + end - 1) / 2];
        int radius = 0;
        for (size_t j = i; j < end; ++j) {
          const int dx = line[j].x - center.x, dy = line[j].y - center.y;
          radius = std::max(radius, dx * dx + dy * dy);
        }
        kernel.probes.push_back({center, radius});
      }
    }
  }
  return kernels;
}

class ConfigurationMap
{
public:
  explicit ConfigurationMap(const std::array<Kernel, headings> & kernels) : kernels_(kernels) {}

  void rebuild(const Costmap2D & map)
  {
    counts_.assign(headings * map_cells, 0);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        if (map.getCost(x, y) == LETHAL_OBSTACLE) {update({x, y}, 1);}
      }
    }
  }

  void update(Cell obstacle, int direction)
  {
    for (int angle = 0; angle < headings; ++angle) {
      auto * layer = counts_.data() + angle * map_cells;
      for (const auto offset : kernels_[angle].cells) {
        const int x = obstacle.x - offset.x, y = obstacle.y - offset.y;
        if (inside(x, y)) {layer[index(x, y)] += direction;}
      }
    }
  }

  bool collides(Pose pose) const
  {
    return counts_[pose.angle * map_cells + index(pose.x, pose.y)] != 0;
  }

private:
  const std::array<Kernel, headings> & kernels_;
  std::vector<uint16_t> counts_;
};

class LocalDistanceUpdates
{
public:
  void initialize(const std::array<Kernel, headings> & kernels, const DistanceGrid & initial)
  {
    int max_needed = 0;
    for (const auto & kernel : kernels) {
      for (const auto probe : kernel.probes) {max_needed = std::max(max_needed, probe.radius_squared);}
    }
    limit_ = max_needed + 1;
    const int extent = static_cast<int>(std::ceil(std::sqrt(max_needed)));
    neighbors_.clear();
    for (int dy = -extent; dy <= extent; ++dy) {
      for (int dx = -extent; dx <= extent; ++dx) {
        const int squared = dx * dx + dy * dy;
        if (squared <= max_needed) {neighbors_.push_back({{dx, dy}, squared});}
      }
    }
    std::sort(neighbors_.begin(), neighbors_.end(), [](const Probe & a, const Probe & b) {
        return a.radius_squared < b.radius_squared;
      });
    marked_.assign(map_cells, false);
    distances_.resize(map_cells);
    for (int i = 0; i < map_cells; ++i) {distances_[i] = std::min(initial[i], limit_);}
  }

  void update(const Costmap2D & map, const std::vector<Cell> & changed)
  {
    dirty_.clear();
    for (const auto cell : changed) {
      for (const auto neighbor : neighbors_) {
        const int x = cell.x + neighbor.center.x, y = cell.y + neighbor.center.y;
        if (inside(x, y) && !marked_[index(x, y)]) {
          marked_[index(x, y)] = true;
          dirty_.push_back({x, y});
        }
      }
    }
    // Cells beyond the largest probe radius keep the same capped value. For
    // affected cells, search the new map in order of increasing squared distance.
    for (const auto cell : dirty_) {
      int value = limit_;
      for (const auto neighbor : neighbors_) {
        const int x = cell.x + neighbor.center.x, y = cell.y + neighbor.center.y;
        if (inside(x, y) && map.getCost(x, y) == LETHAL_OBSTACLE) {
          value = neighbor.radius_squared;
          break;
        }
      }
      distances_[index(cell.x, cell.y)] = value;
      marked_[index(cell.x, cell.y)] = false;
    }
  }

  int operator[](int cell) const {return distances_[cell];}

private:
  int limit_{};
  std::vector<Probe> neighbors_;
  std::vector<Cell> dirty_;
  std::vector<unsigned char> marked_;
  std::vector<int> distances_;
};

enum class Mode {stock, bitmask, offsets, edt, cspace_full, cspace_delta, edt_delta};
constexpr std::array modes{
  Mode::stock, Mode::bitmask, Mode::offsets, Mode::edt, Mode::cspace_full, Mode::cspace_delta,
  Mode::edt_delta};
constexpr std::array names{
  "nav2_raster", "bitmask", "exact_offsets", "edt_then_offsets", "cspace_full", "cspace_delta",
  "edt_delta_then_offsets"};

class Experiment
{
public:
  explicit Experiment(Costmap2D initial, const std::array<Kernel, headings> & kernels)
  : map_(std::move(initial)), kernels_(kernels), checker_(&map_), configurations_(kernels)
  {
    mask_.configure(shape, resolution, 128, 2);
    if (!mask_.ready()) {throw std::runtime_error("could not configure footprint mask");}
  }

  void refresh(Mode mode, const std::vector<Cell> & toggles, bool initial)
  {
    for (const auto p : toggles) {
      const bool add = map_.getCost(p.x, p.y) != LETHAL_OBSTACLE;
      map_.setCost(p.x, p.y, add ? LETHAL_OBSTACLE : FREE_SPACE);
      if (mode == Mode::cspace_delta && !initial) {configurations_.update(p, add ? 1 : -1);}
    }
    if (!initial && toggles.empty()) {return;}
    if (mode == Mode::cspace_full || (mode == Mode::cspace_delta && initial)) {
      configurations_.rebuild(map_);
    } else if (mode == Mode::bitmask) {
      mask_.buildPlane(map_, true);
    } else if (mode == Mode::edt || (mode == Mode::edt_delta && initial)) {
      const auto * plane = map_.getCharMap();
      distance_.build(width, height, 1, [plane](int i) {return plane[i] == LETHAL_OBSTACLE;});
      if (mode == Mode::edt_delta) {local_distance_.initialize(kernels_, distance_);}
    } else if (mode == Mode::edt_delta) {
      local_distance_.update(map_, toggles);
    }
  }

  bool collides(Mode mode, Pose p)
  {
    const double x = (p.x + 0.5) * resolution, y = (p.y + 0.5) * resolution;
    if (mode == Mode::stock || mode == Mode::bitmask) {
      return (mode == Mode::stock || mask_.mayCollide(x, y, yaw(p.angle))) &&
             checker_.footprintCostAtPose(x, y, yaw(p.angle), shape) == LETHAL_OBSTACLE;
    }
    const auto & kernel = kernels_[p.angle];
    if (!inside(p.x + kernel.low.x, p.y + kernel.low.y) ||
      !inside(p.x + kernel.high.x, p.y + kernel.high.y))
    {
      return true;
    }
    if (mode == Mode::cspace_full || mode == Mode::cspace_delta) {return configurations_.collides(p);}
    if (mode == Mode::edt || mode == Mode::edt_delta) {
      bool possible = false;
      for (const auto probe : kernel.probes) {
        const auto cell = index(p.x + probe.center.x, p.y + probe.center.y);
        const int squared = mode == Mode::edt ? distance_[cell] : local_distance_[cell];
        if (squared <= probe.radius_squared) {
          possible = true;
          break;
        }
      }
      if (!possible) {return false;}
    }
    for (const auto cell : kernel.cells) {
      if (map_.getCost(p.x + cell.x, p.y + cell.y) == LETHAL_OBSTACLE) {return true;}
    }
    return false;
  }

private:
  Costmap2D map_;
  const std::array<Kernel, headings> & kernels_;
  FootprintCollisionChecker<Costmap2D *> checker_;
  mppi::FootprintBitmask mask_;
  ConfigurationMap configurations_;
  DistanceGrid distance_;
  LocalDistanceUpdates local_distance_;
};

Costmap2D fixture(bool clutter)
{
  Costmap2D map(width, height, resolution, 0, 0);
  for (int x = 25; x < 210; ++x) {
    map.setCost(x, 66, LETHAL_OBSTACLE);
    map.setCost(x, 90, LETHAL_OBSTACLE);
  }
  if (clutter) {
    for (int y = 3; y < height; y += 7) {
      for (int x = 3; x < width; x += 8) {map.setCost(x, y, LETHAL_OBSTACLE);}
    }
  }
  return map;
}

constexpr int frames = 6;
struct Workload
{
  std::array<std::vector<Cell>, frames> changes;
  std::array<std::vector<Pose>, frames> poses;
};

Workload requests(int changed, size_t count)
{
  Workload work;
  std::mt19937 poses_rng(26), updates_rng(3026);
  std::uniform_int_distribution<int> x(0, width - 1), y(0, height - 1), near_y(55, 102),
    near_x(25, 209), angle(0, headings - 1);
  for (int f = 0; f < frames; ++f) {
    if (f > 0) {
      while (static_cast<int>(work.changes[f].size()) < changed) {
        const Cell p{x(updates_rng), y(updates_rng)};
        if (std::find(work.changes[f].begin(), work.changes[f].end(), p) == work.changes[f].end()) {
          work.changes[f].push_back(p);
        }
      }
    }
    for (size_t i = 0; i < count; ++i) {
      const bool near = i % 2 == 0;
      work.poses[f].push_back({near ? near_x(poses_rng) : x(poses_rng),
        near ? near_y(poses_rng) : y(poses_rng), angle(poses_rng)});
    }
  }
  return work;
}

double elapsed(Clock::duration time)
{
  return std::chrono::duration<double, std::micro>(time).count();
}

void benchmark(const std::array<Kernel, headings> & kernels, std::string_view scene,
  const Costmap2D & initial_map, int changed,
  size_t count, int rounds)
{
  const auto work = requests(changed, count);
  Experiment stock(initial_map, kernels);
  std::array<std::vector<unsigned char>, frames> expected;
  for (int f = 0; f < frames; ++f) {
    stock.refresh(Mode::stock, work.changes[f], f == 0);
    for (auto p : work.poses[f]) {expected[f].push_back(stock.collides(Mode::stock, p));}
  }
  for (int round = 0; round < rounds + 1; ++round) {
    for (size_t offset = 0; offset < modes.size(); ++offset) {
      const auto i = (round + offset) % modes.size();
      Experiment experiment(initial_map, kernels);
      std::vector<unsigned char> decisions(count);
      for (int f = 0; f < frames; ++f) {
        const auto begin = Clock::now();
        experiment.refresh(modes[i], work.changes[f], f == 0);
        const auto query_start = Clock::now();
        for (size_t p = 0; p < count; ++p) {
          decisions[p] = experiment.collides(modes[i], work.poses[f][p]);
        }
        const auto end = Clock::now();
        if (decisions != expected[f]) {
          throw std::runtime_error(std::string(names[i]) + " decisions differ from Nav2");
        }
        if (round == 0) {continue;}
        std::cout << scene << ',' << headings << ',' << changed << ',' << count
                  << ',' << round - 1 << ',' << f << ',' << names[i]
                  << ',' << elapsed(query_start - begin) << ',' << elapsed(end - query_start)
                  << ',' << elapsed(end - begin) << '\n';
      }
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  const int rounds = argc >= 2 ? std::stoi(argv[1]) : 6;
  if (rounds < 0) {throw std::invalid_argument("rounds must be nonnegative");}
  const auto kernels = geometry();
  std::cout << std::fixed << std::setprecision(3)
            << "scene,headings,changed_cells,queries,round,frame,mode,prepare_us,query_us,total_us\n";
  const auto run = [&](std::string_view scene, const Costmap2D & map) {
    for (int changed : {0, 4, 64}) {
      for (size_t count : {32, 2048, 32768}) {benchmark(kernels, scene, map, changed, count, rounds);}
    }
  };
  if (argc == 3) {
    std::ifstream input(argv[2], std::ios::binary);
    Costmap2D map(width, height, resolution, 0, 0);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        const auto cost = input.get();
        if (cost < 0) {throw std::runtime_error("incomplete warehouse fixture");}
        map.setCost(x, y, static_cast<unsigned char>(cost));
      }
    }
    run("warehouse", map);
  } else {
    run("corridor", fixture(false));
    run("clutter", fixture(true));
  }
}
