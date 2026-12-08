#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcl/fcl.h>

#include "distance_grid.hpp"

namespace
{
using Vec = fcl::Vector3d;
using Transform = fcl::Transform3d;
using Box = fcl::AABBd;
using Object = fcl::CollisionObjectd;
using Geometry = fcl::CollisionGeometryd;
using World = std::vector<std::unique_ptr<Object>>;
using JointState = std::array<double, 7>;
using Clock = std::chrono::steady_clock;

struct Check
{
  size_t narrow_queries{};

  bool pair(Object * a, Object * b)
  {
    ++narrow_queries;
    fcl::CollisionResultd result;
    return fcl::collide(a, b, fcl::CollisionRequestd{}, result) > 0;
  }

};

struct CellBox
{
  std::array<int, 3> low, high;
};

class Occupancy
{
public:
  bool build(const World & world, bool with_distance = false)
  {
    rows.fill(0);
    for (const auto & obstacle : world) {
      CellBox box;
      if (!locate(obstacle->getAABB(), box)) {return false;}
      const auto mask = bits(box);
      for (int z = box.low[2]; z <= box.high[2]; ++z) {
        for (int y = box.low[1]; y <= box.high[1]; ++y) {
          rows[z * side + y] |= mask;
        }
      }
    }
    if (with_distance) {
      field_.build(side, side, side, [&](int i) {
          return ((rows[i / side] >> (i % side)) & 1u) != 0;
        });
    }
    return true;
  }

  bool clear_capsule(const Vec & a, const Vec & b, double radius, double length) const
  {
    // The sample balls cover the capsule. The extra sqrt(3) cells bound
    // snapping both the probe and a potentially colliding point to voxel centers.
    constexpr int samples = 3;
    const double limit = (radius + length / (2 * samples)) * inverse_resolution +
      std::sqrt(3.0) + 1e-8;
    for (int i = 0; i < samples; ++i) {
      const Vec point = a + ((i + 0.5) / samples) * (b - a);
      CellBox snapped;
      if (!locate(Box(point), snapped)) {return false;}
      const auto & c = snapped.low;
      if (field_[c[0] + side * (c[1] + side * c[2])] <= limit * limit) {return false;}
    }
    return true;
  }

  bool clear(const Box & bounds) const
  {
    CellBox box;
    if (!locate(bounds, box)) {return false;}
    const auto mask = bits(box);
    for (int z = box.low[2]; z <= box.high[2]; ++z) {
      for (int y = box.low[1]; y <= box.high[1]; ++y) {
        if (rows[z * side + y] & mask) {return false;}
      }
    }
    return true;
  }

private:
  static constexpr int side = 64;
  static constexpr double origin = -3.2, inverse_resolution = 10.0, guard = 1e-8;

  static bool locate(const Box & box, CellBox & cells)
  {
    for (int i = 0; i < 3; ++i) {
      const auto lo = std::floor((box.min_[i] - origin) * inverse_resolution - guard);
      const auto hi = std::floor((box.max_[i] - origin) * inverse_resolution + guard);
      if (lo < 0 || hi >= side) {return false;}
      cells.low[i] = static_cast<int>(lo);
      cells.high[i] = static_cast<int>(hi);
    }
    return true;
  }

  static uint64_t bits(const CellBox & box)
  {
    constexpr uint64_t all = ~uint64_t{0};
    return (all << box.low[0]) & (all >> (side - 1 - box.high[0]));
  }

  std::array<uint64_t, side * side> rows{};
  footprint_bench::DistanceGrid field_;
};

enum class Mode {pairwise, tree, voxels, voxels_tree, sweep, simple_sweep, spatial_hash, distance};
constexpr std::array modes{Mode::pairwise, Mode::tree, Mode::voxels, Mode::voxels_tree,
  Mode::sweep, Mode::simple_sweep, Mode::spatial_hash, Mode::distance};
constexpr std::array mode_names{"pairwise_fcl", "fcl_tree", "voxel_then_pairwise", "voxel_then_tree",
  "fcl_sap", "fcl_ssap", "fcl_spatial_hash", "edt_then_tree"};

struct Decision
{
  bool world{}, self{};
  bool operator==(const Decision &) const = default;
};

class Experiment
{
public:
  explicit Experiment(const World & world) : world_(world)
  {
    for (size_t i = 0; i < lengths.size(); ++i) {
      links_.push_back(std::make_unique<Object>(
          std::make_shared<fcl::Capsuled>(radii[i], lengths[i])));
    }
    for (const auto & obstacle : world_) {obstacles_.push_back(obstacle.get());}
  }

  void prepare(Mode mode)
  {
    manager_ = manager_for(mode);
    if (manager_) {
      manager_->clear();
      manager_->registerObjects(obstacles_);
      manager_->setup();
    }
    rebuild_voxels(mode);
  }

  void update(Mode mode, const std::vector<Object *> & moved)
  {
    if (manager_) {manager_->update(moved);}
    rebuild_voxels(mode);
  }

  Decision evaluate(Mode mode, const JointState & joints, Check & world_check, Check & self_check)
  {
    forward(joints);
    return {hits_world(mode, world_check), hits_self(self_check)};
  }

private:
  static constexpr std::array lengths{0.25, 0.30, 0.30, 0.23, 0.20, 0.15, 0.13};
  static constexpr std::array radii{0.07, 0.06, 0.06, 0.055, 0.045, 0.04, 0.035};
  static constexpr std::array axes{2, 1, 0, 1, 0, 1, 2};

  void rebuild_voxels(Mode mode)
  {
    voxel_ready_ = (mode == Mode::voxels || mode == Mode::voxels_tree || mode == Mode::distance) &&
      voxels_.build(world_, mode == Mode::distance);
  }

  fcl::BroadPhaseCollisionManagerd * manager_for(Mode mode)
  {
    switch (mode) {
      case Mode::tree:
      case Mode::voxels_tree:
      case Mode::distance: return &tree_;
      case Mode::sweep: return &sweep_;
      case Mode::simple_sweep: return &simple_sweep_;
      case Mode::spatial_hash: return &hash_;
      default: return nullptr;
    }
  }

  void forward(const JointState & joints)
  {
    Transform joint = Transform::Identity();
    joint.translation() = Vec(0.0, 0.0, 0.35);
    for (size_t i = 0; i < links_.size(); ++i) {
      joint.rotate(Eigen::AngleAxisd(joints[i], Vec::Unit(axes[i])));
      const Vec start = joint.translation();
      joint.translate(Vec(0.0, 0.0, lengths[i]));
      const Vec end = joint.translation();
      endpoints_[i] = {start, end};
      auto middle = joint;
      middle.translation() = (start + end) / 2.0;
      links_[i]->setTransform(middle);
      links_[i]->computeAABB();
      const Vec radius = Vec::Constant(radii[i]);
      bounds_[i] = Box(start.cwiseMin(end) - radius, start.cwiseMax(end) + radius);
    }
  }

  bool hits_world(Mode mode, Check & checker)
  {
    for (size_t i = 0; i < links_.size(); ++i) {
      auto * link = links_[i].get();
      if (voxel_ready_) {
        const auto & [a, b] = endpoints_[i];
        const bool clear = mode == Mode::distance ?
          voxels_.clear_capsule(a, b, radii[i], lengths[i]) : voxels_.clear(bounds_[i]);
        if (clear) {continue;}
      }
      if (manager_) {
        Query query{checker};
        manager_->collide(link, &query, Query::callback);
        if (query.collision) {return true;}
      } else {
        for (auto * obstacle : obstacles_) {
          if (checker.pair(link, obstacle)) {return true;}
        }
      }
    }
    return false;
  }

  bool hits_self(Check & checker)
  {
    // Adjacent links share a joint and are allowed to touch in this fixture.
    for (size_t i = 0; i < links_.size(); ++i) {
      for (size_t j = i + 2; j < links_.size(); ++j) {
        if (bounds_[i].overlap(bounds_[j]) && checker.pair(links_[i].get(), links_[j].get())) {
          return true;
        }
      }
    }
    return false;
  }

  struct Query
  {
    Check & checker;
    bool collision{};

    static bool callback(Object * a, Object * b, void * context)
    {
      auto & self = *static_cast<Query *>(context);
      self.collision = self.checker.pair(a, b);
      return self.collision;
    }
  };

  const World & world_;
  std::vector<Object *> obstacles_;
  World links_;
  std::array<Box, lengths.size()> bounds_;
  std::array<std::pair<Vec, Vec>, lengths.size()> endpoints_;
  fcl::DynamicAABBTreeCollisionManagerd tree_;
  fcl::SaPCollisionManagerd sweep_;
  fcl::SSaPCollisionManagerd simple_sweep_;
  fcl::SpatialHashingCollisionManager<double> hash_{0.25, Vec::Constant(-3.2), Vec::Constant(3.2)};
  fcl::BroadPhaseCollisionManagerd * manager_{};
  Occupancy voxels_;
  bool voxel_ready_{};
};

void add(World & world, std::shared_ptr<Geometry> geometry, Vec center)
{
  Transform pose = Transform::Identity();
  pose.translation() = center;
  world.push_back(std::make_unique<Object>(std::move(geometry), pose));
}

World fixture(size_t clutter)
{
  World world;
  add(world, std::make_shared<fcl::Boxd>(1.2, 0.8, 0.09), Vec(0.7, 0.0, 0.64));
  add(world, std::make_shared<fcl::Boxd>(1.2, 0.09, 0.60), Vec(0.7, 0.4, 0.95));
  add(world, std::make_shared<fcl::Boxd>(0.09, 0.8, 0.60), Vec(1.3, 0.0, 0.95));
  add(world, std::make_shared<fcl::Sphered>(0.12), Vec(-0.25, 0.3, 0.8));
  std::mt19937 rng(43);
  std::uniform_real_distribution<double> xy(-1.9, 1.9), z(0.05, 2.25), radius(0.025, 0.08);
  for (size_t i = 0; i < clutter; ++i) {
    const auto r = radius(rng);
    const auto x = xy(rng), y = xy(rng), height = z(rng);
    add(world, std::make_shared<fcl::Sphered>(r), Vec(x, y, height));
  }
  return world;
}

std::vector<JointState> make_states()
{
  std::mt19937 rng(2026);
  std::uniform_real_distribution<double> angle(-2.7, 2.7);
  std::vector<JointState> states(1024);
  for (auto & state : states) {
    for (auto & joint : state) {joint = angle(rng);}
  }
  return states;
}

double us(Clock::duration elapsed)
{
  return std::chrono::duration<double, std::micro>(elapsed).count();
}

struct Batch
{
  std::vector<Decision> decisions;
  Check world{}, self{};
  double elapsed{};
};

Batch run(Experiment & experiment, Mode mode, const std::vector<JointState> & states, size_t count)
{
  Batch batch;
  batch.decisions.resize(count);
  const auto begin = Clock::now();
  for (size_t i = 0; i < count; ++i) {
    batch.decisions[i] = experiment.evaluate(mode, states[i], batch.world, batch.self);
  }
  batch.elapsed = us(Clock::now() - begin);
  return batch;
}

void benchmark(const std::vector<JointState> & states, size_t clutter, size_t count, int rounds)
{
  const auto world = fixture(clutter);
  Experiment experiment(world);
  experiment.prepare(Mode::pairwise);
  const auto reference = run(experiment, Mode::pairwise, states, count);
  const auto world_hits = std::count_if(reference.decisions.begin(), reference.decisions.end(),
    [](Decision state) {return state.world;});
  const auto self_hits = std::count_if(reference.decisions.begin(), reference.decisions.end(),
    [](Decision state) {return state.self;});

  for (int round = 0; round < rounds + 2; ++round) {
    for (size_t offset = 0; offset < modes.size(); ++offset) {
      const size_t index = (round + offset) % modes.size();
      const auto mode = modes[index];
      const auto begin = Clock::now();
      experiment.prepare(mode);
      const double setup = us(Clock::now() - begin);
      const auto batch = run(experiment, mode, states, count);
      if (batch.decisions != reference.decisions) {throw std::runtime_error("collision decision changed");}
      if (round < 2) {continue;}
      std::cout << world.size() << ',' << count << ',' << round - 2 << ',' << mode_names[index]
                << ',' << setup << ',' << batch.elapsed << ',' << setup + batch.elapsed
                << ',' << batch.world.narrow_queries << ',' << batch.self.narrow_queries
                << ',' << world_hits << ',' << self_hits << '\n';
    }
  }
  std::cerr << "Verified " << count << " states in " << world.size() << "-obstacle scene.\n";
}

void move_objects(const std::vector<Object *> & objects, int frame)
{
  const double direction = frame % 2 == 0 ? 1.0 : -1.0;
  for (size_t i = 0; i < objects.size(); ++i) {
    auto * object = objects[i];
    object->setTranslation(object->getTranslation() +
      Vec(direction * 0.18, direction * 0.04 * (static_cast<int>(i % 5) - 2), 0.0));
    object->computeAABB();
  }
}

void replay(const std::vector<JointState> & states, size_t clutter, size_t changed,
  size_t count, int rounds)
{
  constexpr int frames = 6;
  std::array<std::vector<Decision>, frames> expected;
  for (int round = -1; round < rounds; ++round) {
    for (size_t offset = 0; offset < modes.size(); ++offset) {
      const auto i = (round + 1 + offset) % modes.size();
      const auto mode = modes[i];
      auto world = fixture(clutter);
      std::vector<Object *> changed_objects;
      for (size_t j = 0; j < changed; ++j) {
        changed_objects.push_back(world[4 + (j * clutter / changed)].get());
      }
      Experiment experiment(world);
      for (int frame = 0; frame < frames; ++frame) {
        const auto start = Clock::now();
        if (frame == 0) {
          experiment.prepare(mode);
        } else {
          move_objects(changed_objects, frame);
          experiment.update(mode, changed_objects);
        }
        const double update_time = us(Clock::now() - start);
        const auto batch = run(experiment, mode, states, count);
        if (round == -1 && mode == Mode::pairwise) {
          expected[frame] = batch.decisions;
        } else if (batch.decisions != expected[frame]) {
          throw std::runtime_error(std::string(mode_names[i]) +
            " returned a different collision decision after scene update");
        }
        if (round < 0) {continue;}
        std::cout << world.size() << ',' << changed << ',' << count << ',' << round << ',' << frame
                  << ',' << mode_names[i] << ',' << update_time << ',' << batch.elapsed
                  << ',' << update_time + batch.elapsed << ',' << batch.world.narrow_queries << '\n';
      }
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  const int rounds = argc >= 2 ? std::stoi(argv[1]) : 21;
  if (rounds < 0) {throw std::invalid_argument("rounds must be nonnegative");}
  const auto states = make_states();
  std::cout << std::fixed << std::setprecision(3);
  if (argc == 3 && std::string(argv[2]) == "dynamic") {
    std::cout << "obstacles,moved,states,round,frame,mode,prepare_us,query_us,total_us,"
              << "world_narrow_queries\n";
    for (const size_t obstacle_count : {60, 508}) {
      for (const size_t moved : {4, 32}) {
        for (const size_t count : {32, 256}) {replay(states, obstacle_count, moved, count, rounds);}
      }
    }
    return 0;
  }
  std::cout << "obstacles,states,round,mode,prepare_us,query_us,total_us,"
            << "world_narrow_queries,self_narrow_queries,world_hits,self_hits\n";
  for (const size_t obstacle_count : {0, 60, 508}) {
    for (const size_t count : {32, 1024}) {benchmark(states, obstacle_count, count, rounds);}
  }
}
