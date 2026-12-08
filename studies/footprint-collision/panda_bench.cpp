#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <vamp/robots/panda.hh>

namespace
{
using Panda = vamp::robots::Panda;
using vamp::collision::Environment;
using vamp::collision::Point;
using Clock = std::chrono::steady_clock;
constexpr size_t lanes = vamp::FloatVectorWidth;
constexpr float point_radius = 0.015F;
// This VAMP revision's Panda fkcc uses an enclosing sphere of radius
// 0.1762164 m. Panda::max_radius refers to the small collision spheres.
constexpr float covering_radius = 0.18F;
using State = Panda::ConfigurationArray;
using Batch = std::array<State, lanes>;

template<size_t width, bool packed = true>
auto make_block(const Batch & states, size_t first)
{
  Panda::ConfigurationBlock<width> block;
  for (size_t joint = 0; joint < Panda::dimension; ++joint) {
    std::array<float, width> q;
    for (size_t lane = 0; lane < width; ++lane) {
      q[lane] = states[first + (packed ? lane : 0)][joint];
    }
    block[joint] = vamp::FloatVector<width>(q);
  }
  Panda::scale_configuration_block(block);
  return block;
}

bool oracle(const Batch & group, const std::vector<Point> & points)
{
  const Environment<vamp::FloatVector<lanes>> empty;
  for (size_t i = 0; i < group.size(); ++i) {
    const auto block = make_block<1>(group, i);
    if (!Panda::fkcc(empty, make_block<lanes, false>(group, i))) {return false;}
    Panda::Spheres<1> spheres;
    Panda::sphere_fk(block, spheres);
    for (size_t j = 0; j < Panda::n_spheres; ++j) {
      const Point center{spheres.x[j].to_array()[0], spheres.y[j].to_array()[0],
        spheres.z[j].to_array()[0]};
      const float r = spheres.r[j].to_array()[0] + point_radius;
      for (const auto & p : points) {
        const float dx = center[0] - p[0], dy = center[1] - p[1], dz = center[2] - p[2];
        if (dx * dx + dy * dy + dz * dz <= r * r) {return false;}
      }
    }
  }
  return true;
}

template<bool packed>
bool validate(const Environment<vamp::FloatVector<lanes>> & env, const Batch & group)
{
  for (size_t i = 0; i < group.size(); i += packed ? lanes : 1) {
    if (!Panda::fkcc(env, make_block<lanes, packed>(group, i))) {return false;}
  }
  return true;
}

double elapsed(Clock::duration time)
{
  return std::chrono::duration<double, std::micro>(time).count();
}

template<class Query>
void measure(const char * scene, size_t points, const std::vector<Batch> & groups,
  const std::vector<unsigned char> & expected, int round, const char * mode,
  double build_time, bool require_match, Query query)
{
  std::vector<unsigned char> actual(groups.size());
  const auto begin = Clock::now();
  for (size_t i = 0; i < groups.size(); ++i) {actual[i] = query(groups[i]);}
  const double query_time = elapsed(Clock::now() - begin);
  size_t missed = 0, spurious = 0;
  for (size_t i = 0; i < actual.size(); ++i) {
    missed += actual[i] && !expected[i];
    spurious += !actual[i] && expected[i];
  }
  if (require_match && (missed || spurious)) {
    throw std::runtime_error(std::string(mode) + " Panda decisions differ");
  }
  if (round < 0) {return;}
  std::cout << scene << ',' << points << ',' << groups.size() << ',' << lanes << ',' << round << ',' << mode
            << ',' << build_time << ',' << query_time << ',' << build_time + query_time
            << ',' << std::count(expected.begin(), expected.end(), 1)
            << ',' << missed << ',' << spurious << '\n';
}

void benchmark(bool tabletop, size_t size, size_t count, int rounds)
{
  std::mt19937 rng(205);
  std::uniform_real_distribution<float> xy(-0.75F, 0.75F), z(0.10F, 1.05F), norm(0.05F, 0.95F);
  std::uniform_real_distribution<float> local(-0.08F, 0.08F), surface_x(0.35F, 0.9F),
    surface_y(-0.52F, 0.52F), surface_z(0.45F, 0.46F);
  std::vector<Point> points(size);
  for (auto & p : points) {
    p = tabletop ? Point{surface_x(rng), surface_y(rng), surface_z(rng)} : Point{xy(rng), xy(rng), z(rng)};
  }
  const char * scene = tabletop ? "tabletop" : "volume";
  std::vector<Batch> groups(count);
  for (auto & group : groups) {
    State center;
    for (auto & q : center) {q = norm(rng);}
    for (auto & state : group) {
      for (size_t i = 0; i < state.size(); ++i) {state[i] = std::clamp(center[i] + local(rng), 0.F, 1.F);}
    }
  }
  std::vector<unsigned char> expected(count);
  for (size_t i = 0; i < count; ++i) {expected[i] = oracle(groups[i], points);}
  for (int round = -1; round < rounds; ++round) {
    for (int offset = 0; offset < 5; ++offset) {
      const auto mode = (round + 1 + offset) % 5;
      if (mode == 0) {
        measure(scene, size, groups, expected, round, "fk_brute_points", 0.0, true,
          [&](const Batch & group) {return oracle(group, points);});
      } else {
        const auto begin = Clock::now();
        Environment<vamp::FloatVector<lanes>> env;
        const bool widened = mode >= 3;
        const bool packed = mode % 2 == 0;
        const auto limit = widened ? covering_radius : Panda::max_radius;
        env.pointclouds.emplace_back(points, Panda::min_radius, limit, point_radius);
        const std::array names{"vamp_broadcast_nominal", "vamp_packed_nominal",
          "vamp_broadcast_widened", "vamp_packed_widened"};
        measure(scene, size, groups, expected, round, names[mode - 1],
          elapsed(Clock::now() - begin), widened, [&](const Batch & group) {
            return packed ? validate<true>(env, group) : validate<false>(env, group);
          });
      }
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  const int rounds = argc == 2 ? std::stoi(argv[1]) : 12;
  if (rounds < 0) {throw std::invalid_argument("rounds must be nonnegative");}
  std::cout << std::fixed << std::setprecision(3)
            << "scene,points,batches,states_per_batch,round,mode,prepare_us,query_us,total_us,valid_batches,"
            << "missed_collision_batches,spurious_collision_batches\n";
  for (const bool tabletop : {false, true}) {
    for (const size_t size : {128, 2048}) {
      for (const size_t count : {32, 1024}) {benchmark(tabletop, size, count, rounds);}
    }
  }
}
