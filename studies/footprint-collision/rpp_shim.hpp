#pragma once

#include <utility>
#include "smac_shim.hpp"

namespace geometry_msgs::msg
{
struct Header {std::string frame_id; int stamp{};};
struct Quaternion {double z{}, w{1.0};};
struct Pose {Point position; Quaternion orientation;};
struct PoseStamped {Header header; Pose pose;};
}

namespace nav_msgs::msg
{
struct Path
{
  geometry_msgs::msg::Header header;
  std::vector<geometry_msgs::msg::PoseStamped> poses;
};
}

namespace tf2
{
inline double getYaw(geometry_msgs::msg::Quaternion q)
{
  return std::atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z);
}
}

namespace nav2_util::geometry_utils
{
inline geometry_msgs::msg::Quaternion orientationAroundZAxis(double angle)
{
  return {std::sin(angle / 2), std::cos(angle / 2)};
}
}

namespace nav2_regulated_pure_pursuit_controller
{
struct Parameters
{
  double max_allowed_time_to_collision_up_to_carrot{1.0};
  double min_distance_to_obstacle{};
  double min_approach_linear_velocity{0.05};
  bool use_velocity_scaled_lookahead_dist{};
  bool allow_obstacle_checking_beyond_goal{};
  double max_lookahead_dist{1.5};
};
}

#define RCLCPP_WARN_THROTTLE(...) ((void)0)
#define RCLCPP_FATAL(...) ((void)0)
