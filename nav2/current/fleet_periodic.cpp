// Copyright (c) 2026 Sergey Shchetinkin
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Run complete Nav2 MPPI optimizer calls in a periodic, in-process fleet.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <sys/resource.h>

#include <nav2_core/goal_checker.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_costmap_2d/inflation_layer_interface.hpp>
#include "nav2_ros_common/tf2_factories.hpp"

#include "nav2_mppi_controller/optimizer.hpp"
#include "nav2_mppi_controller/tools/parameters_handler.hpp"

#include "utils.hpp"

namespace
{

constexpr double kRobotX = 12.0, kRobotY = 15.0;
constexpr double kRes = 0.1, kInflation = 5.0, kWall = 1.7, kCorridor = 3.0;
constexpr const char * kFootprint = "[ [2.230, 0.65], [-1.4312, 0.65], [-1.4312, -0.65], [2.230, -0.65] ]";

struct Warehouse
{
  struct Route {double x{}, y{}; int axis{};};
  std::array<Route, 2> routes;
  std::vector<unsigned char> raster;
};

const Warehouse & warehouse()
{
  static const Warehouse fixture = [] {
      Warehouse result;
      const auto * directory = std::getenv("FLEET_WAREHOUSE_DIR");
      if (!directory) {return result;}
      const std::string base(directory);
      std::ifstream raster(base + "/warehouse.raw", std::ios::binary);
      result.raster.resize(300 * 500);
      if (!raster.read(reinterpret_cast<char *>(result.raster.data()), result.raster.size()) ||
        raster.peek() != std::char_traits<char>::eof())
      {
        throw std::runtime_error("invalid warehouse raster");
      }
      std::ifstream routes(base + "/warehouse-routes.txt");
      for (auto & route : result.routes) {
        int clearance;
        if (!(routes >> route.x >> route.y >> route.axis >> clearance) ||
          (route.axis != 0 && route.axis != 1))
        {
          throw std::runtime_error("invalid warehouse route");
        }
      }
      return result;
    }();
  return fixture;
}

std::shared_ptr<nav2_costmap_2d::Costmap2DROS> makeCostmapRos(int index, bool use_warehouse)
{
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__node:=costmap_" + std::to_string(index)});
  options.parameter_overrides({
    {"width", 30}, {"height", use_warehouse ? 50 : 30}, {"resolution", kRes},
    {"footprint", kFootprint},
    {"footprint_padding", 0.1},
    {"plugins", std::vector<std::string>{"inflation_layer"}},
    {"inflation_layer.plugin", "nav2_costmap_2d::InflationLayer"},
    {"inflation_layer.inflation_radius", kInflation},
    {"inflation_layer.cost_scaling_factor", 0.7},
  });
  auto ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(options);
  if (ros->on_configure(rclcpp_lifecycle::State{}) != nav2::CallbackReturn::SUCCESS) {
    throw std::runtime_error("costmap configuration failed");
  }
  auto * cm = ros->getCostmap();
  ros->getLayeredCostmap()->resizeMap(
    cm->getSizeInCellsX(), cm->getSizeInCellsY(), kRes, 0.0, 0.0);
  return ros;
}

void fillScene(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> ros, int scene)
{
  auto * cm = ros->getCostmap();
  auto infl = nav2_costmap_2d::InflationLayerInterface::getInflationLayer(ros, "inflation_layer");
  std::vector<std::pair<int, int>> obs;
  auto rect = [&](double x0, double y0, double x1, double y1) {
      for (double x = x0; x <= x1; x += kRes) {
        for (double y = y0; y <= y1; y += kRes) {
          unsigned int mx, my;
          if (cm->worldToMap(x, y, mx, my)) {obs.emplace_back(mx, my);}
        }
      }
    };
  if (scene == 0) {
    rect(8.0, kRobotY + kCorridor, 28.0, kRobotY + kCorridor);
    rect(8.0, kRobotY - kCorridor, 28.0, kRobotY - kCorridor);
    rect(19.0, kRobotY + 0.3 * kCorridor, 19.6, kRobotY + kCorridor);
  } else {
    rect(8.0, kRobotY + kWall, 28.0, kRobotY + kWall);
  }
  const int rc = static_cast<int>(infl->getInflationRadius() / kRes);
  const int sx = cm->getSizeInCellsX(), sy = cm->getSizeInCellsY();
  for (auto [ox, oy] : obs) {
    for (int x = std::max(0, ox - rc); x < std::min(sx, ox + rc + 1); ++x) {
      for (int y = std::max(0, oy - rc); y < std::min(sy, oy + rc + 1); ++y) {
        const double d = std::hypot(x - ox, y - oy);
        if (d > rc) {continue;}
        const unsigned char c = infl->computeCost(d);
        if (c > cm->getCost(x, y)) {cm->setCost(x, y, c);}
      }
    }
  }
}

using Clock = std::chrono::steady_clock;
using Command = geometry_msgs::msg::TwistStamped;
constexpr auto kPeriod = std::chrono::milliseconds(50);

struct Robot
{
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap;
  nav2::LifecycleNode::SharedPtr node;
  std::unique_ptr<mppi::ParametersHandler> parameters;
  decltype(nav2::create_transform_buffer(std::declval<nav2::LifecycleNode::SharedPtr>())) tf;
  std::shared_ptr<mppi::Optimizer> optimizer;
  geometry_msgs::msg::PoseStamped pose;
  nav_msgs::msg::Path path;
  bool at_wall{false};
  bool use_warehouse{false};
};

Robot makeRobot(int index, bool at_wall, int batch, bool mask)
{
  Robot robot;
  robot.at_wall = at_wall;
  const auto & fixture = warehouse();
  robot.use_warehouse = !fixture.raster.empty();
  robot.costmap = makeCostmapRos(index, robot.use_warehouse);
  if (robot.use_warehouse) {
    auto * map = robot.costmap->getCostmap();
    const auto width = map->getSizeInCellsX(), height = map->getSizeInCellsY();
    if (fixture.raster.size() != static_cast<size_t>(width) * height) {
      throw std::runtime_error("warehouse raster and costmap sizes differ");
    }
    std::copy(fixture.raster.begin(), fixture.raster.end(), map->getCharMap());
    auto inflation = nav2_costmap_2d::InflationLayerInterface::getInflationLayer(
      robot.costmap, "inflation_layer");
    inflation->updateCosts(*map, 0, 0, width, height);
  } else {
    fillScene(robot.costmap, at_wall ? 1 : 0);
  }
  const std::vector<std::string> critics{
    "ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic", "PathAlignCritic",
    "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic"};
  TestOptimizerSettings settings{batch, 56, 1, 3.0, "diff_drive", true};
  std::vector<rclcpp::Parameter> params;
  const std::string name = "robot_" + std::to_string(index);
  setUpOptimizerParams(settings, critics, params, name);
  *std::find_if(params.begin(), params.end(), [](const rclcpp::Parameter & param) {
    return param.get_name() == "controller_frequency";
  }) = rclcpp::Parameter("controller_frequency", 20.0);
  params.emplace_back(name + ".model_dt", 0.05);
  params.emplace_back(name + ".vx_max", 1.67);
  params.emplace_back(name + ".CostCritic.consider_footprint", true);
  params.emplace_back(name + ".CostCritic.inflation_layer_name", "inflation_layer");
  params.emplace_back(name + ".CostCritic.near_goal_distance", 1.0);
  params.emplace_back(name + ".CostCritic.num_threads", 1);
  params.emplace_back(name + ".CostCritic.use_footprint_bitmask", mask);
  rclcpp::NodeOptions options;
  options.parameter_overrides(params);
  robot.node = getDummyNode(options, name);
  std::string handler_name = "test";
  robot.parameters = std::make_unique<mppi::ParametersHandler>(robot.node, handler_name);
  robot.tf = nav2::create_transform_buffer(robot.node);
  robot.optimizer = getDummyOptimizer(robot.node, robot.costmap, robot.tf, robot.parameters.get());
  const auto route = robot.use_warehouse ?
    fixture.routes[at_wall ? 1 : 0] : Warehouse::Route{kRobotX, kRobotY, 0};
  TestPose start{route.x, route.y};
  robot.pose = getDummyPointStamped(robot.node, start);
  robot.path = getIncrementalDummyPath(robot.node,
    TestPathSettings{start, robot.use_warehouse ? 80u : 120u,
      route.axis == 0 ? 0.1 : 0.0, route.axis == 1 ? 0.1 : 0.0});
  if (route.axis == 1) {
    robot.pose.pose.orientation.z = std::sqrt(0.5);
    robot.pose.pose.orientation.w = std::sqrt(0.5);
    for (auto & pose : robot.path.poses) {pose.pose.orientation = robot.pose.pose.orientation;}
  }
  return robot;
}

Command compute(Robot & robot, int tick)
{
  // Exercise an updated local map by toggling one distant obstacle before each call.
  auto * map = robot.costmap->getCostmap();
  if (!robot.use_warehouse) {
    map->setCost(1, 1, tick % 2 ? nav2_costmap_2d::LETHAL_OBSTACLE : nav2_costmap_2d::FREE_SPACE);
  }
  geometry_msgs::msg::Twist velocity;
  velocity.linear.x = 1.0;
  auto [command, trajectory] = robot.optimizer->evalControl(
    robot.pose, velocity, robot.path, robot.path.poses.back().pose, nullptr);
  return command;
}

struct Sample
{
  Clock::time_point started;
  Clock::time_point computed;
  bool valid{false};
};

double milliseconds(Clock::duration duration)
{
  return std::chrono::duration<double, std::milli>(duration).count();
}

double cpuSeconds()
{
  rusage usage{};
  if (getrusage(RUSAGE_SELF, &usage) != 0) {
    throw std::runtime_error("getrusage failed");
  }
  return usage.ru_utime.tv_sec + usage.ru_stime.tv_sec +
         (usage.ru_utime.tv_usec + usage.ru_stime.tv_usec) * 1.0e-6;
}

void run(
  std::vector<Robot> & robots, int workers, int periods,
  std::ostream & output)
{
  const auto count = robots.size();
  std::vector<Sample> samples(count * periods);
  // One recorder thread owns this array until it joins.
  std::vector<Clock::time_point> received(samples.size());
  auto transport = std::make_shared<rclcpp::Node>(
    "fleet_benchmark_transport", rclcpp::NodeOptions().use_intra_process_comms(false));
  const auto qos = rclcpp::QoS(samples.size()).reliable();
  auto publisher = transport->create_publisher<Command>("measured_commands", qos);
  auto subscriber = transport->create_subscription<Command>(
    "measured_commands", qos, [&received](const Command & command) {
      const auto now = Clock::now();
      const auto index = std::stoul(command.header.frame_id);
      if (index < received.size() && received[index] == Clock::time_point{}) {
        received[index] = now;
      }
    });
  const auto discovery_timeout = Clock::now() + std::chrono::seconds(5);
  while (publisher->get_subscription_count() == 0) {
    if (Clock::now() >= discovery_timeout) {
      throw std::runtime_error("ROS 2 command subscriber was not discovered");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(transport);
  std::thread recorder([&executor]() {executor.spin();});
  const auto epoch = Clock::now() + std::chrono::milliseconds(100);
  const double cpu_start = cpuSeconds();
  std::vector<std::thread> pool;
  for (int worker = 0; worker < workers; ++worker) {
    pool.emplace_back([&, worker]() {
      const auto first_robot = count * worker / workers;
      const auto assigned = count * (worker + 1) / workers - first_robot;
      for (int tick = 0; tick < periods; ++tick) {
        const auto release = epoch + kPeriod * tick;
        std::this_thread::sleep_until(release);
        for (size_t slot = 0; slot < assigned; ++slot) {
          const auto robot_id = first_robot + (slot + tick) % assigned;
          const auto index = tick * count + robot_id;
          auto & sample = samples[index];
          const auto start = Clock::now();
          if (start >= release + kPeriod) {
            break;  // Remaining jobs for this release are already past their deadline.
          }
          sample.started = start;
          try {
            auto command = compute(robots[robot_id], tick);
            sample.computed = Clock::now();
            sample.valid = true;
            command.header.frame_id = std::to_string(index);  // Correlation ID for this benchmark.
            publisher->publish(command);
          } catch (const nav2_core::NoValidControl &) {
            sample.computed = Clock::now();
          }
        }
      }
    });
  }
  for (auto & worker : pool) {
    worker.join();
  }
  std::this_thread::sleep_until(epoch + kPeriod * periods);
  const double cpu_ms = (cpuSeconds() - cpu_start) * 1000.0;
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  executor.cancel();
  recorder.join();

  output << "tick,robot,scene,status,queue_ms,optimizer_ms,response_ms,cpu_ms_per_offer\n";
  output << std::fixed << std::setprecision(6);
  for (int tick = 0; tick < periods; ++tick) {
    const auto release = epoch + kPeriod * tick;
    for (size_t robot_id = 0; robot_id < count; ++robot_id) {
      const auto index = tick * count + robot_id;
      const auto & sample = samples[index];
      const bool started = sample.started != Clock::time_point{};
      const bool delivered = received[index] != Clock::time_point{};
      const char * status = !started ? "expired" : !sample.valid ? "no_control" :
        !delivered ? "undelivered" : received[index] > release + kPeriod ? "late" : "on_time";
      output << tick << ',' << robot_id << ',' << (robots[robot_id].at_wall ? "wall" : "corridor")
             << ',' << status << ',';
      if (started) {output << milliseconds(sample.started - release);}
      output << ',';
      if (started) {output << milliseconds(sample.computed - sample.started);}
      output << ',';
      if (delivered) {output << milliseconds(received[index] - release);}
      output << ',' << cpu_ms / samples.size() << '\n';
    }
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 8) {
    std::fprintf(stderr, "usage: fleet_periodic ROBOTS WORKERS WALL_ROBOTS BATCH MASK PERIODS CSV\n");
    return 2;
  }
  try {
    const int count = std::stoi(argv[1]);
    const int workers = std::stoi(argv[2]);
    const int walls = std::stoi(argv[3]);
    const int batch = std::stoi(argv[4]);
    const int mask = std::stoi(argv[5]);
    const int periods = std::stoi(argv[6]);
    if (count < 1 || workers < 1 || workers > count || walls < 0 || walls > count ||
      batch < 1 || mask < 0 || mask > 1 || periods < 1 || count * 1LL * periods > 1000000)
    {
      throw std::invalid_argument("invalid benchmark parameters");
    }
    std::ofstream output(argv[7]);
    output.exceptions(std::ios::failbit | std::ios::badbit);
    rclcpp::init(0, nullptr);
    {
      std::vector<Robot> robots;
      robots.reserve(count);
      for (int index = 0; index < count; ++index) {
        // Distribute wall robots across workers, including mixed-load scenes.
        const bool at_wall = (index + 1) * walls / count != index * walls / count;
        robots.push_back(makeRobot(index, at_wall, batch, mask));
        for (int tick = 0; tick < 3; ++tick) {
          try {
            compute(robots.back(), tick);
          } catch (const nav2_core::NoValidControl &) {
            // Warm-up failures are possible. Measured failures count against the deadline.
          }
        }
      }
      run(robots, workers, periods, output);
    }
    rclcpp::shutdown();
    output.close();
  } catch (const std::exception & error) {
    std::fprintf(stderr, "fleet_periodic: %s\n", error.what());
    return 1;
  }
}
