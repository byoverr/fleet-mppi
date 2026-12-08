#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <vamp/collision/capt.hh>

namespace
{
using vamp::collision::CAPT;
using vamp::collision::Point;
using Vector = CAPT::FVectorT;
using Clock = std::chrono::steady_clock;

struct Sphere {Point center; float radius;};
constexpr size_t lanes = Vector::num_scalars;
using Group = std::array<Sphere, lanes>;
constexpr float min_radius = 0.02F, max_radius = 0.08F, point_radius = 0.01F;

float squared(float x) {return x * x;}

bool overlaps(const Point & p, const Sphere & sphere)
{
  return squared(p[0] - sphere.center[0]) + squared(p[1] - sphere.center[1]) +
         squared(p[2] - sphere.center[2]) <= squared(sphere.radius + point_radius);
}

class KdTree
{
public:
  explicit KdTree(const std::vector<Point> & points) : points_(points)
  {
    split(points_.begin(), points_.end(), 0);
  }

  bool collides(const Sphere & sphere) const
  {
    return collides(points_.begin(), points_.end(), 0, sphere);
  }

private:
  using It = std::vector<Point>::iterator;
  using ConstIt = std::vector<Point>::const_iterator;

  static void split(It first, It last, unsigned int axis)
  {
    if (last - first <= 8) {return;}
    const auto middle = first + (last - first) / 2;
    std::nth_element(first, middle, last, [axis](const Point & a, const Point & b) {
        return a[axis] < b[axis];
      });
    const auto next = (axis + 1) % 3;
    split(first, middle, next);
    split(middle + 1, last, next);
  }

  static bool collides(ConstIt first, ConstIt last, unsigned int axis, const Sphere & sphere)
  {
    if (last - first <= 8) {
      return std::any_of(first, last, [&](const Point & p) {return overlaps(p, sphere);});
    }
    const auto middle = first + (last - first) / 2;
    if (overlaps(*middle, sphere)) {return true;}
    const float delta = sphere.center[axis] - (*middle)[axis];
    const auto next = (axis + 1) % 3;
    const bool left = delta < 0;
    if (left ? collides(first, middle, next, sphere) :
      collides(middle + 1, last, next, sphere))
    {
      return true;
    }
    if (std::abs(delta) > sphere.radius + point_radius) {return false;}
    return left ? collides(middle + 1, last, next, sphere) :
           collides(first, middle, next, sphere);
  }

  std::vector<Point> points_;
};

bool packed(const CAPT & tree, const Group & group)
{
  std::array<std::array<float, lanes>, 3> centers;
  std::array<float, lanes> radii;
  for (size_t i = 0; i < lanes; ++i) {
    for (size_t k = 0; k < 3; ++k) {centers[k][i] = group[i].center[k];}
    radii[i] = group[i].radius;
  }
  return tree.collides_simd({Vector(centers[0]), Vector(centers[1]), Vector(centers[2])}, Vector(radii));
}

enum class Mode {linear, kd, capt, capt_packed};
constexpr std::array modes{Mode::linear, Mode::kd, Mode::capt, Mode::capt_packed};
constexpr std::array names{"linear", "kd_tree", "capt", "capt_multiquery_simd"};

bool evaluate(Mode mode, const Group & group, const std::vector<Point> & points,
  const KdTree * kd, const CAPT * capt)
{
  if (mode == Mode::capt_packed) {return packed(*capt, group);}
  for (const auto & sphere : group) {
    switch (mode) {
      case Mode::linear:
        if (std::any_of(points.begin(), points.end(),
            [&](const Point & p) {return overlaps(p, sphere);}))
        {
          return true;
        }
        break;
      case Mode::kd: if (kd->collides(sphere)) {return true;} break;
      case Mode::capt: if (capt->collides(sphere.center, sphere.radius)) {return true;} break;
      default: throw std::logic_error("unexpected mode");
    }
  }
  return false;
}

double elapsed(Clock::duration time)
{
  return std::chrono::duration<double, std::micro>(time).count();
}

void benchmark(size_t size, size_t count, int rounds)
{
  std::mt19937 rng(31);
  std::uniform_real_distribution<float> coordinate(-0.9F, 0.9F), shift(-0.09F, 0.09F),
    radius(min_radius + 1e-4F, max_radius - 1e-4F);
  std::vector<Point> points(size);
  for (auto & p : points) {p = {coordinate(rng), coordinate(rng), coordinate(rng)};}
  std::vector<Group> groups(count);
  for (auto & group : groups) {
    const Point center{coordinate(rng), coordinate(rng), coordinate(rng)};
    for (auto & sphere : group) {
      sphere = {{center[0] + shift(rng), center[1] + shift(rng), center[2] + shift(rng)}, radius(rng)};
    }
  }
  std::vector<unsigned char> expected(count), decisions(count);
  for (size_t i = 0; i < count; ++i) {
    expected[i] = evaluate(Mode::linear, groups[i], points, nullptr, nullptr);
  }
  const auto blocked = std::count(expected.begin(), expected.end(), 1);
  for (int repeat = -1; repeat < rounds; ++repeat) {
    for (size_t offset = 0; offset < modes.size(); ++offset) {
      const auto i = (repeat + 1 + offset) % modes.size();
      const auto mode = modes[i];
      std::unique_ptr<KdTree> kd;
      std::unique_ptr<CAPT> capt;
      const auto begin = Clock::now();
      if (mode == Mode::kd) {kd = std::make_unique<KdTree>(points);}
      if (mode == Mode::capt || mode == Mode::capt_packed) {
        capt = std::make_unique<CAPT>(points, min_radius, max_radius, point_radius);
      }
      const auto query_start = Clock::now();
      for (size_t j = 0; j < count; ++j) {
        decisions[j] = evaluate(mode, groups[j], points, kd.get(), capt.get());
      }
      const auto end = Clock::now();
      if (decisions != expected) {throw std::runtime_error(std::string(names[i]) + " differs from oracle");}
      if (repeat < 0) {continue;}
      std::cout << size << ',' << count << ',' << lanes << ',' << blocked << ',' << repeat << ','
                << names[i] << ',' << elapsed(query_start - begin) << ',' << elapsed(end - query_start)
                << ',' << elapsed(end - begin) << '\n';
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  const int rounds = argc == 2 ? std::stoi(argv[1]) : 12;
  if (rounds < 0) {throw std::invalid_argument("rounds must be nonnegative");}
  std::cout << std::fixed << std::setprecision(3)
            << "points,groups,lanes,blocked,round,mode,prepare_us,query_us,total_us\n";
  for (const size_t size : {64, 1024, 8192}) {
    for (const size_t count : {32, 1024, 32768}) {benchmark(size, count, rounds);}
  }
}
