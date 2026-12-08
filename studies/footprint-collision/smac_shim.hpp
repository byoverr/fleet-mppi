#pragma once

#include <memory>
#include <string>

#include "map.hpp"

namespace rclcpp
{
struct Logger {};
inline Logger get_logger(const char *) {return {};}
struct Clock {using SharedPtr = std::shared_ptr<Clock>;};
}

namespace nav2
{
template<class Message>
struct Publisher
{
  using SharedPtr = std::shared_ptr<Publisher>;
  void on_activate() const {}
  void publish(std::unique_ptr<Message>) const {}
};

struct LifecycleNode
{
  using SharedPtr = std::shared_ptr<LifecycleNode>;
  using WeakPtr = std::weak_ptr<LifecycleNode>;

  rclcpp::Logger get_logger() const {return {};}
  rclcpp::Clock::SharedPtr get_clock() const {return {};}

  template<class T>
  T declare_or_get_parameter(const std::string &, T initial) const {return initial;}

  template<class Message>
  auto create_publisher(const std::string &) const {return std::make_shared<Publisher<Message>>();}
};
}

namespace nav2_costmap_2d
{
struct Costmap2DPublisher {};
struct Costmap2DROS
{
  Costmap2D * map;
  std::vector<geometry_msgs::msg::Point> footprint;
  double circumscribed_radius{};
  bool track_unknown{};
  Costmap2D * getCostmap() const {return map;}
  const auto & getRobotFootprint() const {return footprint;}
  const Costmap2DROS * getLayeredCostmap() const {return this;}
  double getCircumscribedRadius() const {return circumscribed_radius;}
  bool isTrackingUnknown() const {return track_unknown;}
  std::string getGlobalFrameID() const {return "map";}
};
}

#define RCLCPP_ERROR_THROTTLE(...) ((void)0)
#define RCLCPP_WARN(...) ((void)0)
