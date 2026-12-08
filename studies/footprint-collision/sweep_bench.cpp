#include <algorithm>
#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcl/fcl.h>

namespace
{
using Vec = fcl::Vector3d;
using Clock = std::chrono::steady_clock;
constexpr double radius = 0.045;

struct Motion
{
  Vec offset;
  Vec delta;
};

std::vector<Motion> make_motions()
{
  std::mt19937 rng(173);
  std::uniform_real_distribution<double> lateral(0.0, 0.20), phase(0.08, 0.92),
    speed(0.6, 3.2), angle(0.0, 6.28);
  std::vector<Motion> motions;
  for (int i = 0; i < 8192; ++i) {
    const double velocity = speed(rng), crossing = phase(rng);
    const double phi = angle(rng), distance = lateral(rng);
    motions.push_back({Vec(-velocity * crossing, distance * std::cos(phi), distance * std::sin(phi)),
      Vec(velocity, 0.0, 0.0)});
  }
  return motions;
}

bool analytic(const Motion & motion)
{
  const double t = std::clamp(-motion.offset.dot(motion.delta) / motion.delta.squaredNorm(), 0.0, 1.0);
  return (motion.offset + t * motion.delta).squaredNorm() <= 4 * radius * radius;
}

bool sampled(const Motion & motion, int subdivisions)
{
  for (int i = 0; i <= subdivisions; ++i) {
    if ((motion.offset + (static_cast<double>(i) / subdivisions) * motion.delta).squaredNorm() <=
      4 * radius * radius)
    {
      return true;
    }
  }
  return false;
}

bool fcl_motion(const Motion & motion)
{
  static const fcl::Sphered sphere(radius);
  const auto stationary = fcl::Transform3d::Identity();
  auto start = stationary;
  auto finish = stationary;
  start.translation() = motion.offset;
  finish.translation() = motion.offset + motion.delta;
  const fcl::ContinuousCollisionRequestd request{
    128, 1e-8, fcl::CCDM_TRANS, fcl::GST_LIBCCD, fcl::CCDC_CONSERVATIVE_ADVANCEMENT};
  fcl::ContinuousCollisionResultd result;
  const double code = fcl::continuousCollide(&sphere, start, finish, &sphere, stationary,
    stationary, request, result);
  if (code < 0) {throw std::runtime_error("FCL did not support the requested sweep");}
  return result.is_collide;
}

template<class Query>
void measure(const std::vector<Motion> & motions, const std::vector<unsigned char> & expected,
  const char * mode, int round, Query query)
{
  std::vector<unsigned char> decisions(motions.size());
  const auto started = Clock::now();
  for (size_t i = 0; i < motions.size(); ++i) {decisions[i] = query(motions[i]);}
  const double elapsed =
    std::chrono::duration<double, std::micro>(Clock::now() - started).count();
  int missed = 0, spurious = 0;
  for (size_t i = 0; i < motions.size(); ++i) {
    missed += expected[i] && !decisions[i];
    spurious += !expected[i] && decisions[i];
  }
  std::cout << mode << ',' << round << ',' << motions.size() << ','
            << std::count(expected.begin(), expected.end(), 1) << ',' << missed << ',' << spurious
            << ',' << elapsed << '\n';
}
}  // namespace

int main(int argc, char ** argv)
{
  const int rounds = argc == 2 ? std::stoi(argv[1]) : 12;
  if (rounds <= 0) {throw std::invalid_argument("rounds must be positive");}
  const auto motions = make_motions();
  std::vector<unsigned char> expected;
  for (const auto & motion : motions) {expected.push_back(analytic(motion));}
  std::cout << std::fixed << std::setprecision(3)
            << "mode,round,motions,collisions,missed,spurious,elapsed_us\n";
  for (int round = 0; round < rounds; ++round) {
    for (int i = 0; i < 6; ++i) {
      switch ((i + round) % 6) {
        case 0: measure(motions, expected, "analytic_sphere", round, analytic); break;
        case 1: measure(motions, expected, "fcl_conservative_advancement", round, fcl_motion); break;
        case 2: measure(motions, expected, "endpoints", round,
          [](Motion m) {return sampled(m, 1);}); break;
        case 3: measure(motions, expected, "samples_9", round,
          [](Motion m) {return sampled(m, 8);}); break;
        case 4: measure(motions, expected, "samples_33", round,
          [](Motion m) {return sampled(m, 32);}); break;
        case 5: measure(motions, expected, "samples_129", round,
          [](Motion m) {return sampled(m, 128);}); break;
      }
    }
  }
}
