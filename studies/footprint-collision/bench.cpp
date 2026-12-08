#include <array>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "circle_tree.hpp"
#include "footprint_bitmask.hpp"

namespace
{
using footprint_bench::CircleTree;
using footprint_bench::Pose;
using namespace nav2_costmap_2d;
using Clock = std::chrono::steady_clock;
volatile uint64_t observed = 0;

const Footprint long_robot{{2.33, 0.75}, {-1.5312, 0.75}, {-1.5312, -0.75}, {2.33, -0.75}};
const Footprint small_robot{{0.40, 0.30}, {-0.40, 0.30}, {-0.40, -0.30}, {0.40, -0.30}};
const Footprint irregular{{0.8, 0.48}, {-0.56, 0.4}, {-0.31, 0.04}, {-0.58, -0.31}, {0.41, -0.39}};
constexpr std::array<const char *, 5> names{
  "stock", "bitmask", "circle_tree", "circle_edges", "circle_edges_all_disks"};

struct RasterWork
{
  size_t full{}, edges{};
};

bool collides(double cost, bool allow_unknown)
{
  return cost == LETHAL_OBSTACLE || (!allow_unknown && cost == NO_INFORMATION);
}

void insertRectangle(Costmap2D & map, double x, double y, double width, double height)
{
  unsigned int start_x, start_y, end_x, end_y;
  if (!map.worldToMap(x, y, start_x, start_y) ||
    !map.worldToMap(x + width, y + height, end_x, end_y))
  {
    throw std::invalid_argument("obstacle outside map");
  }
  for (auto row = start_y; row <= end_y; ++row) {
    for (auto col = start_x; col <= end_x; ++col) {
      map.setCost(col, row, LETHAL_OBSTACLE);
    }
  }
}

Costmap2D scene(const std::string & name)
{
  const unsigned int width = name == "wall_600" ? 600 : name == "wall_1000" ? 1000 : 300;
  Costmap2D map(width, width, 0.1, 0.0, 0.0);
  const bool corridor = name == "corridor";
  insertRectangle(map, 8.0, 15.0 + (corridor ? 3.0 : 1.7), 20.0, 0.0);
  if (corridor) {
    insertRectangle(map, 8.0, 12.0, 20.0, 0.0);
    insertRectangle(map, 19.0, 15.9, 0.6, 2.1);
  }
  if (name == "clutter") {
    for (int i = 0; i < 8; ++i) {
      insertRectangle(map, 10.0 + 1.8 * i, 13.4 + (i % 3) * 0.7, 0.25, 0.4);
    }
  }
  return map;
}

std::vector<Pose> poses(std::mt19937 & rng, size_t size, const Costmap2D & map, bool random)
{
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  std::vector<Pose> out;
  out.reserve(size);
  for (size_t i = 0; i < size; ++i) {
    if (random) {
      out.push_back({
        map.getOriginX() - 2 + (map.getSizeInCellsX() * map.getResolution() + 4) * unit(rng),
        map.getOriginY() - 2 + (map.getSizeInCellsY() * map.getResolution() + 4) * unit(rng),
        2 * M_PI * (unit(rng) - 0.5)});
    } else {
      out.push_back({11 + 12 * unit(rng), 15 + 3.5 * (unit(rng) - 0.5), 1.2 * (unit(rng) - 0.5)});
    }
  }
  return out;
}

template<class Method>
double elapsed(Method method)
{
  const auto started = Clock::now();
  method();
  return std::chrono::duration<double, std::micro>(Clock::now() - started).count();
}

class Comparison
{
public:
  Comparison(Costmap2D & map, const Footprint & shape, bool unknown)
  : map_(map), shape_(shape), allow_unknown_(unknown), checker_(&map),
    tree_(shape, map.getResolution())
  {
    mask_.configure(shape, map.getResolution(), 128, 2);
    if (!mask_.ready()) {throw std::runtime_error("bitmask did not initialize");}
  }

  void prepare(int mode)
  {
    if (mode == 1) {mask_.buildPlane(map_, allow_unknown_);}
    if (mode >= 2) {tree_.prepare(map_, allow_unknown_);}
  }

  bool maybe(int mode, Pose p) const
  {
    if (mode == 1) {return mask_.mayCollide(p.x, p.y, p.yaw);}
    if (mode == 2) {return tree_.mayCollide(p);}
    return true;
  }

  bool stock(Pose p)
  {
    return collides(checker_.footprintCostAtPose(p.x, p.y, p.yaw, shape_), allow_unknown_);
  }

  bool evaluate(int mode, Pose p, RasterWork * work = nullptr)
  {
    auto exact_pose = [&]() {
        if (work) {++work->full;}
        return stock(p);
      };
    if (mode < 3) {return maybe(mode, p) && exact_pose();}
    auto exact_edge = [&](size_t edge, double c, double s) {
        if (work) {++work->edges;}
        // Nav2 traverses the closing edge from the first vertex to the last.
        const bool closing = edge + 1 == shape_.size();
        const auto & a = shape_[closing ? 0 : edge];
        const auto & b = shape_[closing ? edge : edge + 1];
        unsigned int ax, ay, bx, by;
        if (!map_.worldToMap(p.x + (a.x * c - a.y * s), p.y + (a.x * s + a.y * c), ax, ay) ||
          !map_.worldToMap(p.x + (b.x * c - b.y * s), p.y + (b.x * s + b.y * c), bx, by))
        {
          return true;
        }
        return collides(checker_.lineCost(ax, bx, ay, by), allow_unknown_);
      };
    return mode == 3 ? tree_.checkEdges(p, exact_pose, exact_edge) :
           tree_.checkEdges<true>(p, exact_pose, exact_edge);
  }

  std::array<RasterWork, names.size()> verify(const std::vector<Pose> & inputs)
  {
    prepare(1);
    prepare(2);
    std::array<RasterWork, names.size()> work{};
    for (const auto p : inputs) {
      const bool expected = stock(p);
      ++work[0].full;
      for (size_t mode = 1; mode < names.size(); ++mode) {
        if (evaluate(mode, p, &work[mode]) != expected) {
          throw std::runtime_error("decision mismatch in " + std::string(names[mode]) + " at " +
            std::to_string(p.x) + "," + std::to_string(p.y) + "," + std::to_string(p.yaw));
        }
      }
    }
    return work;
  }

private:
  Costmap2D & map_;
  const Footprint & shape_;
  bool allow_unknown_;
  FootprintCollisionChecker<Costmap2D *> checker_;
  mppi::FootprintBitmask mask_;
  CircleTree tree_;
};

void validate(std::mt19937 & rng)
{
  // A Boolean collision filter cannot stand in for a numeric footprint score.
  Costmap2D scored_map(40, 40, 0.1, -2.0, -2.0);
  unsigned int scored_x, scored_y;
  if (!scored_map.worldToMap(0.0, 0.30, scored_x, scored_y)) {
    throw std::runtime_error("numeric footprint score fixture is outside the map");
  }
  scored_map.setCost(scored_x, scored_y, 200);
  FootprintCollisionChecker<Costmap2D *> scored_checker(&scored_map);
  const Pose scored_pose{0., 0., 0.};
  if (scored_checker.footprintCostAtPose(0., 0., 0., small_robot) != 200) {
    throw std::runtime_error("numeric footprint score fixture does not exercise the perimeter");
  }
  Comparison scoring(scored_map, small_robot, false);
  const auto scored_work = scoring.verify({scored_pose});
  if (scored_work[1].full != 0 || scored_work[2].full != 0 ||
    scored_work[3].edges != 0 || scored_work[4].edges != 0)
  {
    throw std::runtime_error("expected both filters to certify the pose free despite score 200");
  }
  // An obstacle inside the footprint need not lie on the perimeter.
  scored_map.setCost(20, 20, LETHAL_OBSTACLE);
  if (scoring.stock(scored_pose)) {
    throw std::runtime_error("interior fixture must be free under Nav2 perimeter semantics");
  }
  scoring.verify({scored_pose});

  size_t checked = 0;
  for (const auto * shape : {&long_robot, &small_robot, &irregular}) {
    for (const bool unknown : {false, true}) {
      Costmap2D map(167, 133, shape == &long_robot ? 0.1 : 0.05, -3.17, 2.33);
      Comparison run(map, *shape, unknown);
      for (int update = 0; update < 2; ++update) {
        std::uniform_int_distribution<unsigned int> x(0, map.getSizeInCellsX() - 1);
        std::uniform_int_distribution<unsigned int> y(0, map.getSizeInCellsY() - 1);
        for (int i = 0; i < 400; ++i) {
          map.setCost(x(rng), y(rng), i % 2 ? LETHAL_OBSTACLE : NO_INFORMATION);
        }
        const auto input = poses(rng, 24000, map, true);
        run.verify(input);
        checked += input.size();
      }
    }
  }
  std::cerr << "Correctness: " << checked << " poses; zero decision mismatches in all variants\n";
}

void benchmark(Comparison & run, const std::string & scene_name, const std::vector<Pose> & input)
{
  const auto work = run.verify(input);
  const size_t cycles = std::clamp<size_t>(250000 / input.size(), 6, 100);
  for (int repeat = 0; repeat < 7; ++repeat) {
    for (size_t order = 0; order < names.size(); ++order) {
      const int mode = (order + repeat) % names.size();
      double prep_us = 0, query_us = 0;
      uint64_t score = 0;
      for (size_t cycle = 0; cycle < cycles; ++cycle) {
        if (mode != 0) {prep_us += elapsed([&]() {run.prepare(mode);});}
        query_us += elapsed([&]() {
          for (const auto pose : input) {
            score += run.evaluate(mode, pose);
          }
        });
      }
      observed = score;
      std::cout << scene_name << ',' << input.size() << ',' << repeat + 1 << ',' << names[mode]
                << ',' << prep_us / cycles << ',' << query_us / cycles
                << ',' << (prep_us + query_us) / cycles << ',' << work[mode].full
                << ',' << work[mode].edges << '\n';
    }
  }
}

void benchmarkGeometry()
{
  std::cerr << "geometry,shape,resolution,repeat,bitmask_us,tree_us\n";
  for (const double resolution : {0.1, 0.05}) {
    for (const auto * shape : {&long_robot, &small_robot}) {
      for (int repeat = 0; repeat < 7; ++repeat) {
        mppi::FootprintBitmask mask;
        std::optional<CircleTree> tree;
        const double mask_us = elapsed([&]() {mask.configure(*shape, resolution, 128, 2);});
        const double tree_us = elapsed([&]() {tree.emplace(*shape, resolution);});
        observed = tree->nodeCount();
        if (!mask.ready()) {throw std::runtime_error("geometry benchmark failed to build mask");}
        std::cerr << "geometry," << (shape == &long_robot ? "long" : "small") << ','
                  << resolution << ',' << repeat + 1 << ',' << mask_us << ',' << tree_us << '\n';
      }
    }
  }
}
}

int main(int argc, char ** argv)
{
  if (argc > 2 || (argc == 2 && std::string(argv[1]) != "--verify-only")) {return 2;}
  try {
    std::mt19937 rng(42);
    validate(rng);
    if (argc == 2) {return 0;}
    std::cout << std::fixed << std::setprecision(4)
              << "scene,poses,repeat,mode,prepare_us,query_us,total_us,full_checks,edge_checks\n";
    for (const std::string scene_name : {"corridor", "wall", "wall_600", "wall_1000", "clutter", "path"}) {
      auto map = scene(scene_name);
      Comparison run(map, scene_name == "clutter" ? small_robot : long_robot, false);
      if (scene_name == "path") {
        std::vector<Pose> path;
        for (int i = 0; i < 64; ++i) {
          const double t = 0.12 * i;
          path.push_back({11.0 + t, 15.0 + 0.6 * std::sin(t), std::atan(0.6 * std::cos(t))});
        }
        benchmark(run, scene_name, path);
      } else {
        auto scene_rng = scene_name == "corridor" || scene_name == "clutter" ?
          std::mt19937(rng()) : std::mt19937(731);
        const auto input = poses(scene_rng, 32768, map, false);
        const auto batches = scene_name.rfind("wall", 0) == 0 ?
          std::vector<size_t>{64, 128, 256, 512, 1024, 2048, 32768} :
          std::vector<size_t>{64, 2048, 32768};
        for (const size_t count : batches) {
          benchmark(run, scene_name, std::vector<Pose>(input.begin(), input.begin() + count));
        }
      }
    }
    benchmarkGeometry();
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
