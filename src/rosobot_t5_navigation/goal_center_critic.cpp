#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "dwb_critics/rotate_to_goal.hpp"
#include "dwb_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "turn_footprint.hpp"

namespace rosobot_t5_navigation
{

class GoalCenterCritic : public dwb_critics::RotateToGoalCritic
{
public:
  void onInit() override
  {
    RotateToGoalCritic::onInit();
    if (const auto node = node_.lock()) {
      node->get_parameter(dwb_plugin_name_ + ".xy_goal_tolerance", xy_tolerance_);
      node->get_parameter("general_goal_checker.yaw_goal_tolerance", yaw_tolerance_);
    }
  }

  void reset() override
  {
    // DWB calls this on every plan refresh, including during the same turn.
    if (!rotation_target_) {
      RotateToGoalCritic::reset();
    }
    pivot_.reset();
  }

  bool prepare(
    const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D & velocity,
    const geometry_msgs::msg::Pose2D & goal, const nav_2d_msgs::msg::Path2D & plan) override
  {
    pivot_.reset();
    blocked_turn_ = false;
    settling_ = false;
    const double distance = std::hypot(pose.x - goal.x, pose.y - goal.y);
    target_yaw_ = goal.theta;
    if (rotation_target_ &&
      (distance > xy_tolerance_ + 0.12 ||
      std::hypot(goal.x - rotation_target_->x, goal.y - rotation_target_->y) > 0.18 ||
      std::abs(std::remainder(goal.theta - rotation_target_->theta, tau)) > 0.22))
    {
      rotation_target_.reset();
      turn_direction_ = 0.0;
      RotateToGoalCritic::reset();
    }
    const double yaw_error = std::abs(std::remainder(goal.theta - pose.theta, tau));
    if (rotation_target_ && yaw_error <= std::min(0.28, 0.7 * yaw_tolerance_)) {
      settling_ = true;
    }
    if (!rotation_target_ && distance <= xy_tolerance_ && yaw_error > yaw_tolerance_) {
      constexpr double search_radius = 0.25;
      constexpr double turn_radius = 0.45;  // padded compact footprint and rotation margin
      const auto * costmap = costmap_ros_->getCostmap();
      const double cell = costmap->getResolution();
      const double clearance = turn_radius + 0.5 * std::sqrt(2.0) * cell;
      const double query_radius = search_radius + clearance;
      int min_x, min_y, max_x, max_y;
      costmap->worldToMapEnforceBounds(pose.x - query_radius, pose.y - query_radius, min_x, min_y);
      costmap->worldToMapEnforceBounds(pose.x + query_radius, pose.y + query_radius, max_x, max_y);
      std::vector<std::pair<double, double>> obstacles;
      for (int mx = min_x; mx <= max_x; ++mx) {
        for (int my = min_y; my <= max_y; ++my) {
          if (costmap->getCost(mx, my) >= nav2_costmap_2d::LETHAL_OBSTACLE) {
            double x, y;
            costmap->mapToWorld(mx, my, x, y);
            obstacles.emplace_back(x, y);
          }
        }
      }
      const auto clear_for_turn = [&](double x, double y) {
          for (const auto & obstacle : obstacles) {
            const double dx = x - obstacle.first;
            const double dy = y - obstacle.second;
            if (dx * dx + dy * dy < clearance * clearance) {
              return false;
            }
          }
          return true;
        };
      const auto footprint = compactTurnFootprint(costmap_ros_->getRobotFootprint());
      const double preferred = std::copysign(1.0, std::remainder(goal.theta - pose.theta, tau));
      const double cell_margin = 0.5 * std::sqrt(2.0) * cell;
      const double goal_c = std::cos(goal.theta);
      const double goal_s = std::sin(goal.theta);
      const auto has_position_margin = [&](double x, double y) {
          constexpr double longitudinal_limit = 0.18;
          return std::abs(goal_c * (goal.x - x) + goal_s * (goal.y - y)) <= longitudinal_limit;
        };
      if (has_position_margin(pose.x, pose.y)) {
        if (sweepIsClear(pose, goal.theta, preferred, footprint, obstacles, cell_margin)) {
          turn_direction_ = preferred;
        } else if (sweepIsClear(pose, goal.theta, -preferred, footprint, obstacles, cell_margin)) {
          turn_direction_ = -preferred;
        }
      }
      if (turn_direction_ != 0.0) {
        rotation_target_ = goal;
      } else {
        const int steps = static_cast<int>(search_radius / cell);
        const double c = std::cos(pose.theta);
        const double s = std::sin(pose.theta);
        double best = std::numeric_limits<double>::infinity();
        for (int i = -steps; i <= steps; ++i) {
          for (int j = -steps; j <= steps; ++j) {
            const double dx = i * cell, dy = j * cell;
            const double x = pose.x + dx, y = pose.y + dy;
            const double travel = dx * dx + dy * dy;
            // Prefer a sideways shift and keep the selected pivot within the position goal.
            const double along = c * dx + s * dy;
            const double score = travel + 2.0 * along * along;
            if (travel <= search_radius * search_radius && score < best &&
              std::hypot(x - goal.x, y - goal.y) < xy_tolerance_ - 0.25 * cell &&
              has_position_margin(x, y) &&
              clear_for_turn(x, y))
            {
              pivot_ = std::pair{x, y};
              best = score;
            }
          }
        }
        if (pivot_) {
          RotateToGoalCritic::reset();
          return true;
        }
        blocked_turn_ = true;
      }
    }
    return RotateToGoalCritic::prepare(pose, velocity, goal, plan);
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    if (settling_) {
      const auto & command = trajectory.velocity;
      if (command.x != 0.0 || command.y != 0.0 || command.theta != 0.0) {
        throw dwb_core::IllegalTrajectoryException(name_, "Brake and settle at the goal yaw");
      }
      return 0.0;
    }
    if (blocked_turn_) {
      throw dwb_core::IllegalTrajectoryException(name_, "No clear turn or nearby turning position");
    }
    if (!pivot_) {
      if (rotation_target_ && turn_direction_ * trajectory.velocity.theta < -1e-6) {
        throw dwb_core::IllegalTrajectoryException(name_, "Keep the selected turn direction");
      }
      return RotateToGoalCritic::scoreTrajectory(trajectory);
    }
    if (trajectory.poses.empty()) {
      throw dwb_core::IllegalTrajectoryException(name_, "Empty approach to turning position");
    }
    double closest = std::numeric_limits<double>::infinity();
    for (const auto & pose : trajectory.poses) {
      closest = std::min(closest, std::hypot(pose.x - pivot_->first, pose.y - pivot_->second));
    }
    const auto & end = trajectory.poses.back();
    const double terminal = std::hypot(end.x - pivot_->first, end.y - pivot_->second);
    return 6.0 * closest + terminal + 4.0 * std::abs(trajectory.velocity.theta);
  }

  double scoreRotation(const dwb_msgs::msg::Trajectory2D & trajectory) override
  {
    if (turn_direction_ == 0.0 || trajectory.poses.empty()) {
      return RotateToGoalCritic::scoreRotation(trajectory);
    }
    const double delta = std::remainder(target_yaw_ - trajectory.poses.back().theta, tau);
    if (std::abs(delta) <= yaw_tolerance_) {
      return std::abs(delta);
    }
    const double directed = turn_direction_ * delta;
    return directed >= 0.0 ? directed : directed + tau;
  }

private:
  static bool sweepIsClear(
    const geometry_msgs::msg::Pose2D & start, double target_yaw, double direction,
    const std::vector<geometry_msgs::msg::Point> & footprint,
    const std::vector<std::pair<double, double>> & obstacles, double margin)
  {
    if (footprint.size() < 3) {
      return false;
    }
    double span = direction * std::remainder(target_yaw - start.theta, tau);
    if (span < 0.0) {
      span += tau;
    }
    constexpr double step_size = 0.04;
    const int steps = std::max(1, static_cast<int>(std::ceil(span / step_size)));
    for (int step = 0; step <= steps; ++step) {
      const double heading = start.theta + direction * span * step / steps;
      const double c = std::cos(heading);
      const double s = std::sin(heading);
      for (const auto & obstacle : obstacles) {
        const double dx = obstacle.first - start.x;
        const double dy = obstacle.second - start.y;
        if (dx * dx + dy * dy > 0.25) {
          continue;
        }
        const double x = c * dx + s * dy, y = -s * dx + c * dy;
        bool inside = true;
        for (std::size_t i = 0; i < footprint.size(); ++i) {
          const auto & a = footprint[i];
          const auto & b = footprint[(i + 1) % footprint.size()];
          const double ex = b.x - a.x, ey = b.y - a.y;
          if (ex * (y - a.y) - ey * (x - a.x) < -margin * std::hypot(ex, ey)) {
            inside = false;
            break;
          }
        }
        if (inside) {
          return false;
        }
      }
    }
    return true;
  }

  static constexpr double tau = 6.283185307179586;
  double xy_tolerance_{0.40};
  double yaw_tolerance_{0.45};
  double turn_direction_{0.0};
  double target_yaw_{0.0};
  bool blocked_turn_{false};
  bool settling_{false};
  std::optional<geometry_msgs::msg::Pose2D> rotation_target_;
  std::optional<std::pair<double, double>> pivot_;
};

}  // namespace rosobot_t5_navigation

PLUGINLIB_EXPORT_CLASS(rosobot_t5_navigation::GoalCenterCritic, dwb_core::TrajectoryCritic)
