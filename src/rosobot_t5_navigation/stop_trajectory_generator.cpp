#include <algorithm>
#include <cmath>
#include <vector>

#include "dwb_plugins/standard_traj_generator.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rosobot_t5_navigation
{

class StopTrajectoryGenerator : public dwb_plugins::StandardTrajectoryGenerator
{
public:
  void startNewIteration(const nav_2d_msgs::msg::Twist2D & velocity) override
  {
    StandardTrajectoryGenerator::startNewIteration(velocity);
    stop_pending_ = true;
  }

  bool hasMoreTwists() override
  {
    return stop_pending_ || StandardTrajectoryGenerator::hasMoreTwists();
  }

  nav_2d_msgs::msg::Twist2D nextTwist() override
  {
    if (StandardTrajectoryGenerator::hasMoreTwists()) {
      return StandardTrajectoryGenerator::nextTwist();
    }
    stop_pending_ = false;
    return nav_2d_msgs::msg::Twist2D{};
  }

protected:
  std::vector<double> getTimeSteps(const nav_2d_msgs::msg::Twist2D & command) override
  {
    if (command.x != 0.0 || command.y != 0.0 || command.theta != 0.0) {
      return StandardTrajectoryGenerator::getTimeSteps(command);
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(sim_time_ / 0.05)));
    return std::vector<double>(steps, sim_time_ / steps);
  }

private:
  bool stop_pending_{false};
};

}  // namespace rosobot_t5_navigation

PLUGINLIB_EXPORT_CLASS(rosobot_t5_navigation::StopTrajectoryGenerator, dwb_core::TrajectoryGenerator)
