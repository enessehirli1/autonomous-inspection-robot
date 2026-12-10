// Copyright 2026 LanderPi Thesis Project
// Implementation of StagedGoalChecker — see header for design rationale.

#include "landerpi_goal_checkers/staged_goal_checker.hpp"

#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <limits>

#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"
#include "pluginlib/class_list_macros.hpp"

namespace landerpi_goal_checkers
{

StagedGoalChecker::StagedGoalChecker()
: xy_reached_(false),
  stateful_(true),
  seen_goal_(false),
  xy_goal_tolerance_(0.25),
  yaw_goal_tolerance_(0.25),
  xy_goal_tolerance_sq_(0.0625),
  require_stopped_(false),
  trans_stopped_velocity_(0.05),
  rot_stopped_velocity_(0.1)
{
}

void StagedGoalChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> /*costmap_ros*/)
{
  plugin_name_ = plugin_name;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node in StagedGoalChecker::initialize"};
  }
  logger_ = node->get_logger();

  // Declare parameters with sensible defaults
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".xy_goal_tolerance", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".yaw_goal_tolerance", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".stateful", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".require_stopped", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".trans_stopped_velocity", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".rot_stopped_velocity", rclcpp::ParameterValue(0.1));

  // Read parameters
  node->get_parameter(plugin_name + ".xy_goal_tolerance", xy_goal_tolerance_);
  node->get_parameter(plugin_name + ".yaw_goal_tolerance", yaw_goal_tolerance_);
  node->get_parameter(plugin_name + ".stateful", stateful_);
  node->get_parameter(plugin_name + ".require_stopped", require_stopped_);
  node->get_parameter(plugin_name + ".trans_stopped_velocity", trans_stopped_velocity_);
  node->get_parameter(plugin_name + ".rot_stopped_velocity", rot_stopped_velocity_);

  xy_goal_tolerance_sq_ = xy_goal_tolerance_ * xy_goal_tolerance_;

  // Register dynamic parameter callback
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &StagedGoalChecker::dynamicParametersCallback,
      this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "StagedGoalChecker [%s] initialized: xy_tol=%.3f m, yaw_tol=%.3f rad, "
    "stateful=%s, require_stopped=%s",
    plugin_name_.c_str(),
    xy_goal_tolerance_, yaw_goal_tolerance_,
    stateful_ ? "true" : "false",
    require_stopped_ ? "true" : "false");
}

void StagedGoalChecker::reset()
{
  // NOTE: Nav2 controller_server calls reset() on every global plan update,
  // not only on new goals. Blindly clearing xy_reached_ here breaks the
  // staged latch. Instead, isGoalReached() detects new goals by comparing
  // goal_pose to last_goal_ and resets state there.
  RCLCPP_DEBUG(logger_, "[StagedGoalChecker] reset() called — IGNORED (state protected)");
}

bool StagedGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose,
  const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & velocity)
{
  // ---------------- New-goal detection ----------------
  // Nav2 controller_server calls reset() periodically (on each global plan
  // update, ~1 Hz). To preserve our staged latch across these calls, we
  // detect a *new* goal here by comparing goal_pose to the last seen goal.
  const double goal_dx = goal_pose.position.x - last_goal_.position.x;
  const double goal_dy = goal_pose.position.y - last_goal_.position.y;
  const bool new_goal = !seen_goal_ || std::hypot(goal_dx, goal_dy) > 0.10;
  if (new_goal) {
    if (xy_reached_) {
      RCLCPP_INFO(logger_, "[StagedGoalChecker] New goal detected (dx=%.3f dy=%.3f, dxy=%.3f m); clearing xy_reached_", goal_dx, goal_dy, std::hypot(goal_dx, goal_dy));
    }
    xy_reached_ = false;
    last_goal_ = goal_pose;
    seen_goal_ = true;
  }


  // Compute XY distance (squared, to avoid sqrt)
  double dx = query_pose.position.x - goal_pose.position.x;
  double dy = query_pose.position.y - goal_pose.position.y;
  double dist_sq = dx * dx + dy * dy;

  // ---------------- Phase 1: XY ----------------
  // If not stateful, recheck XY every cycle. If stateful, only check until latched.
  if (!stateful_ || !xy_reached_) {
    if (dist_sq > xy_goal_tolerance_sq_) {
      // Still driving toward the goal — DWB will continue to follow path
      if (xy_reached_) {
        // Robot drifted out of XY tolerance (only possible if stateful=false)
        xy_reached_ = false;
      }
      return false;
    }
    // XY phase satisfied — latch (if stateful) and transition to YAW phase
    if (!xy_reached_) {
      xy_reached_ = true;
      RCLCPP_INFO(
        logger_,
        "[StagedGoalChecker] XY reached (dist=%.3f m). Transitioning to YAW phase.",
        std::sqrt(dist_sq));
    }
    // Fall through to YAW check
  }

  // ---------------- Phase 2: YAW ----------------
  // Compute yaw error (shortest signed angular distance, [-pi, pi])
  double query_yaw = tf2::getYaw(query_pose.orientation);
  double goal_yaw = tf2::getYaw(goal_pose.orientation);
  double yaw_error = std::atan2(
    std::sin(goal_yaw - query_yaw),
    std::cos(goal_yaw - query_yaw));

  if (std::fabs(yaw_error) > yaw_goal_tolerance_) {
    // Robot still rotating; DWB will keep issuing rotate-in-place commands
    return false;
  }

  // Optional: require the robot to be effectively stopped before declaring success
  if (require_stopped_) {
    double linear_speed = std::hypot(velocity.linear.x, velocity.linear.y);
    if (linear_speed > trans_stopped_velocity_ ||
        std::fabs(velocity.angular.z) > rot_stopped_velocity_)
    {
      return false;
    }
  }

  RCLCPP_INFO(
    logger_,
    "[StagedGoalChecker] Goal reached. yaw_error=%.3f rad",
    yaw_error);
  return true;
}

bool StagedGoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance,
  geometry_msgs::msg::Twist & vel_tolerance)
{
  pose_tolerance.position.x = xy_goal_tolerance_;
  pose_tolerance.position.y = xy_goal_tolerance_;

  // Encode yaw tolerance into orientation.z (Nav2 convention)
  pose_tolerance.orientation.z = yaw_goal_tolerance_;

  if (require_stopped_) {
    vel_tolerance.linear.x = trans_stopped_velocity_;
    vel_tolerance.linear.y = trans_stopped_velocity_;
    vel_tolerance.angular.z = rot_stopped_velocity_;
  } else {
    double lowest = std::numeric_limits<double>::lowest();
    vel_tolerance.linear.x = lowest;
    vel_tolerance.linear.y = lowest;
    vel_tolerance.angular.z = lowest;
  }
  return true;
}

rcl_interfaces::msg::SetParametersResult
StagedGoalChecker::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (auto & p : parameters) {
    const std::string & name = p.get_name();
    if (name == plugin_name_ + ".xy_goal_tolerance") {
      xy_goal_tolerance_ = p.as_double();
      xy_goal_tolerance_sq_ = xy_goal_tolerance_ * xy_goal_tolerance_;
    } else if (name == plugin_name_ + ".yaw_goal_tolerance") {
      yaw_goal_tolerance_ = p.as_double();
    } else if (name == plugin_name_ + ".stateful") {
      stateful_ = p.as_bool();
    } else if (name == plugin_name_ + ".require_stopped") {
      require_stopped_ = p.as_bool();
    } else if (name == plugin_name_ + ".trans_stopped_velocity") {
      trans_stopped_velocity_ = p.as_double();
    } else if (name == plugin_name_ + ".rot_stopped_velocity") {
      rot_stopped_velocity_ = p.as_double();
    }
  }
  return result;
}

}  // namespace landerpi_goal_checkers

// Export the plugin to pluginlib
PLUGINLIB_EXPORT_CLASS(
  landerpi_goal_checkers::StagedGoalChecker,
  nav2_core::GoalChecker)
