// Copyright 2026 LanderPi Thesis Project
// Implementation of IsGoalYawAligned — see header for design rationale.

#include "landerpi_bt_nodes/is_goal_yaw_aligned.hpp"

#include <cmath>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace landerpi_bt_nodes
{

IsGoalYawAligned::IsGoalYawAligned(
  const std::string & condition_name,
  const BT::NodeConfiguration & conf)
: BT::ConditionNode(condition_name, conf)
{
  // BT navigator passes the rclcpp::Node and tf buffer via blackboard.
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  tf_buffer_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
  logger_ = node_->get_logger();

  RCLCPP_INFO(logger_, "[IsGoalYawAligned] BT condition node initialized");
}

BT::NodeStatus IsGoalYawAligned::tick()
{
  // Read input ports
  geometry_msgs::msg::PoseStamped goal;
  if (!getInput("goal", goal)) {
    RCLCPP_ERROR(logger_, "[IsGoalYawAligned] Missing required input 'goal'");
    return BT::NodeStatus::FAILURE;
  }

  double tolerance = 0.1;
  getInput("tolerance", tolerance);

  std::string global_frame = "map";
  std::string robot_base_frame = "base_footprint";
  getInput("global_frame", global_frame);
  getInput("robot_base_frame", robot_base_frame);

  // Get robot's current pose in global frame via TF
  geometry_msgs::msg::TransformStamped tf_robot;
  try {
    tf_robot = tf_buffer_->lookupTransform(
      global_frame, robot_base_frame,
      tf2::TimePointZero, tf2::durationFromSec(0.1));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(
      logger_,
      "[IsGoalYawAligned] TF lookup failed (%s -> %s): %s",
      global_frame.c_str(), robot_base_frame.c_str(), ex.what());
    return BT::NodeStatus::FAILURE;
  }

  // Compute current robot yaw from transform rotation
  double robot_yaw = tf2::getYaw(tf_robot.transform.rotation);

  // Compute goal yaw from goal orientation
  double goal_yaw = tf2::getYaw(goal.pose.orientation);

  // Shortest signed angular distance, in [-pi, pi]
  double yaw_error = std::atan2(
    std::sin(goal_yaw - robot_yaw),
    std::cos(goal_yaw - robot_yaw));

  bool aligned = std::fabs(yaw_error) < tolerance;

  RCLCPP_DEBUG(
    logger_,
    "[IsGoalYawAligned] robot_yaw=%.3f goal_yaw=%.3f yaw_error=%.3f tol=%.3f -> %s",
    robot_yaw, goal_yaw, yaw_error, tolerance,
    aligned ? "ALIGNED" : "not aligned");

  return aligned ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

}  // namespace landerpi_bt_nodes

// Register as BT plugin so nav2_bt_navigator can load it dynamically
#include "behaviortree_cpp_v3/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<landerpi_bt_nodes::IsGoalYawAligned>("IsGoalYawAligned");
}
