// Copyright 2026 LanderPi Thesis Project
//
// StagedGoalChecker — A two-phase goal checker for omnidirectional patrol robots.
//
// Phase 1 (XY): Robot drives toward the goal position; orientation is ignored.
//               Once the robot is within xy_goal_tolerance of the goal, transition
//               to Phase 2.
// Phase 2 (YAW): Robot rotates in place to align with the goal yaw. Goal is
//                considered reached when |yaw_error| < yaw_goal_tolerance.
//
// This avoids the 180-degree gimbal-lock oscillation that occurs when DWB tries
// to satisfy XY and YAW criteria simultaneously while the goal yaw differs from
// the path orientation.
//
// stateful (default true): If true, once XY is satisfied, the checker stays in
//   YAW phase even if the robot drifts slightly outside xy_goal_tolerance during
//   rotation. If false, the checker rechecks XY every cycle (legacy mode).
//
// Designed for thesis: "Industrial Safety Inspection Robot Simulation"
//   Phase 2A — Local planner integration
//   Custom Nav2 plugin (B3 strategy)

#ifndef LANDERPI_GOAL_CHECKERS__STAGED_GOAL_CHECKER_HPP_
#define LANDERPI_GOAL_CHECKERS__STAGED_GOAL_CHECKER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_core/goal_checker.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace landerpi_goal_checkers
{

class StagedGoalChecker : public nav2_core::GoalChecker
{
public:
  StagedGoalChecker();

  // nav2_core::GoalChecker interface
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void reset() override;

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose,
    const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance) override;

protected:
  // Phase tracking — true once XY phase has been satisfied
  bool xy_reached_;

  // If true, the XY-reached flag is latched until reset() is called by the
  // controller framework (typically when a new goal is received).
  bool stateful_;

  // Goal hash for tracking new goals (workaround: Nav2 controller_server
  // calls reset() periodically on every global plan update, not just on
  // new goals. We detect new goals by comparing goal_pose to last_goal_.)
  geometry_msgs::msg::Pose last_goal_;
  bool seen_goal_;

  // Tolerances
  double xy_goal_tolerance_;
  double yaw_goal_tolerance_;
  double xy_goal_tolerance_sq_;  // cached squared value for efficiency

  // Optional: require zero velocity in YAW phase before declaring success
  bool require_stopped_;
  double trans_stopped_velocity_;
  double rot_stopped_velocity_;

  // Logger and plugin name
  std::string plugin_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("StagedGoalChecker")};

  // Dynamic parameter callback handle
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;

  rcl_interfaces::msg::SetParametersResult
  dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters);
};

}  // namespace landerpi_goal_checkers

#endif  // LANDERPI_GOAL_CHECKERS__STAGED_GOAL_CHECKER_HPP_
