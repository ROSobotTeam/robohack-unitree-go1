#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "dwb_critics/obstacle_footprint.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "turn_footprint.hpp"

namespace rosobot_t5_navigation
{

class RearClearanceCritic : public dwb_critics::ObstacleFootprintCritic
{
public:
  void onInit() override
  {
    ObstacleFootprintCritic::onInit();
    if (const auto node = node_.lock()) {
      node->get_parameter(dwb_plugin_name_ + ".xy_goal_tolerance", goal_tolerance_);
    }
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D & velocity,
    const geometry_msgs::msg::Pose2D & goal, const nav_2d_msgs::msg::Path2D & plan) override
  {
    if (!ObstacleFootprintCritic::prepare(pose, velocity, goal, plan)) {
      return false;
    }

    constexpr double rear_margin = 0.085;  // observed lateral slip plus a map cell
    const double rear_x = std::min_element(
      footprint_spec_.begin(), footprint_spec_.end(),
      [](const auto & a, const auto & b) {return a.x < b.x;})->x;
    goal_rotation_ = std::hypot(goal.x - pose.x, goal.y - pose.y) <= goal_tolerance_;
    if (goal_rotation_) {
      goal_footprint_ = compactTurnFootprint(footprint_spec_);
    }
    const auto steps = static_cast<int>(std::ceil(rear_margin / costmap_->getResolution()));
    extended_footprints_.clear();
    for (int step = 1; step <= steps; ++step) {
      auto footprint = footprint_spec_;
      for (auto & point : footprint) {
        if (point.x == rear_x) {
          point.x -= rear_margin * step / steps;
        }
      }
      extended_footprints_.push_back(std::move(footprint));
    }
    return true;
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    constexpr double epsilon = 1e-6;
    const auto & velocity = trajectory.velocity;
    if (goal_rotation_ && std::abs(velocity.x) < epsilon && std::abs(velocity.y) < epsilon &&
      std::abs(velocity.theta) > epsilon)
    {
      double score = 0.0;
      for (const auto & pose : trajectory.poses) {
        const double pose_score =
          scorePose(pose, dwb_critics::getOrientedFootprint(pose, goal_footprint_));
        score = (sum_scores_ ? score : 0.0) + pose_score;
      }
      return score;
    }
    const double score = ObstacleFootprintCritic::scoreTrajectory(trajectory);
    if (velocity.x < -epsilon) {
      // Begin the sideways escape before the leg reaches the obstacle. Leave the
      // ordinary footprint in place for lateral moves and turns so escape stays possible.
      for (const auto & pose : trajectory.poses) {
        for (const auto & footprint : extended_footprints_) {
          scorePose(pose, dwb_critics::getOrientedFootprint(pose, footprint));
        }
      }
    }
    return score;
  }

private:
  std::vector<dwb_critics::Footprint> extended_footprints_;
  dwb_critics::Footprint goal_footprint_;
  double goal_tolerance_{0.40};
  bool goal_rotation_{false};
};

}  // namespace rosobot_t5_navigation

PLUGINLIB_EXPORT_CLASS(rosobot_t5_navigation::RearClearanceCritic, dwb_core::TrajectoryCritic)
