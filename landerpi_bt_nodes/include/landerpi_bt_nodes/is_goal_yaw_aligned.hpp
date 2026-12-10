// Copyright 2026 LanderPi Thesis Project
//
// IsGoalYawAligned — A Behavior Tree CONDITION node that returns SUCCESS
// when the robot's current yaw (in `map` frame) is aligned with the
// goal yaw within a tolerance, and FAILURE otherwise.
//
// Used to terminate a Spin action: wrap Spin in a ReactiveFallback with
// this condition first; the Spin will be cancelled as soon as alignment
// is reached.
//
// This is a workaround for DWB's 180-degree gimbal lock when combined
// with mecanum strafing coupling. The Spin action uses a dedicated
// rotation controller (not DWB), so it is immune to gimbal lock.
//
// Input ports:
//   - goal (geometry_msgs::msg::PoseStamped): The goal pose; yaw extracted from orientation.
//   - tolerance (double, default 0.1): Yaw tolerance in radians.
//   - global_frame (string, default "map"): TF frame for goal/robot poses.
//   - robot_base_frame (string, default "base_footprint"): Robot's base frame.
//
// Returns:
//   - SUCCESS if |yaw_error| < tolerance
//   - FAILURE otherwise

#ifndef LANDERPI_BT_NODES__IS_GOAL_YAW_ALIGNED_HPP_
#define LANDERPI_BT_NODES__IS_GOAL_YAW_ALIGNED_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace landerpi_bt_nodes
{

class IsGoalYawAligned : public BT::ConditionNode
{
public:
  IsGoalYawAligned(
    const std::string & condition_name,
    const BT::NodeConfiguration & conf);

  IsGoalYawAligned() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Goal pose (PoseStamped)"),
      BT::InputPort<double>("tolerance", 0.1, "Yaw tolerance in radians"),
      BT::InputPort<std::string>("global_frame", std::string("map"), "Global TF frame"),
      BT::InputPort<std::string>("robot_base_frame", std::string("base_footprint"), "Robot base TF frame"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Logger logger_{rclcpp::get_logger("IsGoalYawAligned")};
};

}  // namespace landerpi_bt_nodes

#endif  // LANDERPI_BT_NODES__IS_GOAL_YAW_ALIGNED_HPP_
