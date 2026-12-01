#include <algorithm>
#include <cmath>

#include "dwb_core/exceptions.hpp"
#include "dwb_core/trajectory_critic.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rosobot_t5_navigation
{
namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr double lookahead_m = 0.55;
}

class ReverseHeadingCritic : public dwb_core::TrajectoryCritic
{
public:
  void onInit() override
  {
    if (const auto node = node_.lock()) {
      node->get_parameter(dwb_plugin_name_ + ".xy_goal_tolerance", goal_tolerance_);
      const auto positive_yaw_parameter = dwb_plugin_name_ + "." + name_ + ".max_positive_yaw_rate";
      if (!node->has_parameter(positive_yaw_parameter)) {
        node->declare_parameter(positive_yaw_parameter, max_positive_yaw_rate_);
      }
      node->get_parameter(positive_yaw_parameter, max_positive_yaw_rate_);
    }
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D &,
    const geometry_msgs::msg::Pose2D & goal, const nav_2d_msgs::msg::Path2D & plan) override
  {
    // Let RotateToGoal enforce the requested orientation when the position is reached.
    const double goal_distance = std::hypot(goal.x - pose.x, goal.y - pose.y);
    stopped_allowed_ = goal_distance <= goal_tolerance_ + 0.12;
    enabled_ = false;
    if (plan.poses.empty() || goal_distance <= goal_tolerance_) {
      return true;
    }

    const auto * target = &plan.poses.back();
    for (const auto & point : plan.poses) {
      if (std::hypot(point.x - pose.x, point.y - pose.y) >= lookahead_m) {
        target = &point;
        break;
      }
    }

    const double dx = target->x - pose.x;
    const double dy = target->y - pose.y;
    enabled_ = std::hypot(dx, dy) > 0.10;
    desired_yaw_ = std::atan2(dy, dx) + pi;
    lateral_error_ = -std::sin(pose.theta) * dx + std::cos(pose.theta) * dy;
    const double heading_error = std::abs(std::remainder(pose.theta - desired_yaw_, 2.0 * pi));
    prefer_lateral_ = std::abs(lateral_error_) > 0.10 && heading_error < 0.60;
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    constexpr double command_epsilon = 1e-6;
    constexpr double min_turn_rate = 0.06;
    const auto & command = trajectory.velocity;
    if (command.x == 0.0 && command.y == 0.0 && command.theta == 0.0 && !stopped_allowed_) {
      throw dwb_core::IllegalTrajectoryException(name_, "Stop candidate is reserved for the goal area");
    }
    if (command.theta > max_positive_yaw_rate_ + command_epsilon) {
      throw dwb_core::IllegalTrajectoryException(name_, "Positive turn rate exceeds the tested limit");
    }
    const double turn_rate = std::abs(command.theta);
    if (turn_rate > command_epsilon && turn_rate < min_turn_rate - command_epsilon) {
      throw dwb_core::IllegalTrajectoryException(name_, "Turn rate is below the usable range");
    }
    if (turn_rate > command_epsilon && std::abs(command.x) > command_epsilon) {
      throw dwb_core::IllegalTrajectoryException(name_, "Stop backing before turning");
    }
    if (std::abs(command.y) > command_epsilon &&
      (std::abs(command.x) > command_epsilon || turn_rate > command_epsilon))
    {
      throw dwb_core::IllegalTrajectoryException(name_, "Use lateral motion separately");
    }
    const double sideways_cost = std::abs(command.y) > command_epsilon ? 0.45 : 0.0;
    if (!enabled_ || trajectory.poses.empty()) {
      return sideways_cost;
    }
    const double delta = trajectory.poses.back().theta - desired_yaw_;
    const double heading_error = std::abs(std::remainder(delta, 2.0 * pi));
    const double heading_cost = std::max(0.0, heading_error - 0.10);
    if (prefer_lateral_ && lateral_error_ * command.y > 0.0) {
      // When the plan is already alongside the rear of the robot, follow it
      // sideways without first trying to align the trunk with a diagonal.
      return 0.35 * heading_cost;
    }
    return sideways_cost + heading_cost;
  }

private:
  double goal_tolerance_{0.35};
  double max_positive_yaw_rate_{0.18};
  double desired_yaw_{0.0};
  double lateral_error_{0.0};
  bool enabled_{false};
  bool prefer_lateral_{false};
  bool stopped_allowed_{false};
};
}

PLUGINLIB_EXPORT_CLASS(rosobot_t5_navigation::ReverseHeadingCritic, dwb_core::TrajectoryCritic)
