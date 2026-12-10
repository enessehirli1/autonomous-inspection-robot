// Copyright 2026 LanderPi Team
// Licensed under Apache-2.0
//
// Path-Aware Follow-the-Gap Method (PA-FGM) controller plugin for Nav2.
// Phase 2B Step 7: full pipeline — path-aware FGM with mecanum velocity.
// computeVelocityCommands now produces real (vx, vy, ω) for mecanum drive.

#ifndef LANDERPI_FGM_PLANNER__PATH_AWARE_FGM_CONTROLLER_HPP_
#define LANDERPI_FGM_PLANNER__PATH_AWARE_FGM_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"

#include "tf2_ros/buffer.h"
#include "tf2/utils.h"

namespace landerpi_fgm_planner
{

// One detected passable gap (Stage ②)
struct Gap
{
  size_t start_idx;
  size_t end_idx;
  double start_angle;
  double end_angle;
  double center_angle;
  double width;
  double min_range;
};

// Heading bundle produced by Stages ③ and ④
struct Heading
{
  double gap;     // best gap center angle (in robot base frame), rad
  double path;   // global plan tangent direction (in robot base frame), rad
  double goal;   // robot→goal direction (in robot base frame), rad
  double final;  // adaptive blend, rad
  double error;  // final - 0 (robot's "forward" is 0), rad — for Step 7
  bool   valid;  // false if no gap available or plan empty
};

// Velocity command produced by Stage ⑤
struct VelocityCommand
{
  double vx;       // m/s — forward
  double vy;       // m/s — lateral (mecanum strafe)
  double omega;    // rad/s — yaw
  bool   strafing; // true if STRAFE mode, false if ROTATE mode
  double envelope; // 0..1 — speed scaling applied (1.0 = full speed)
};

class PathAwareFGMController : public nav2_core::Controller
{
public:
  PathAwareFGMController() = default;
  ~PathAwareFGMController() override = default;

  // nav2_core::Controller interface
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

protected:
  // ===========================================================
  // Lifecycle / context
  // ===========================================================
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("PathAwareFGMController")};
  rclcpp::Clock::SharedPtr clock_;

  // ===========================================================
  // Plan
  // ===========================================================
  nav_msgs::msg::Path global_plan_;

  // ===========================================================
  // Parameters — Stage ① INFLATION
  // ===========================================================
  double robot_radius_;
  double safety_margin_;

  // ===========================================================
  // Parameters — Stage ② GAP DETECTION
  // ===========================================================
  std::string lidar_topic_;
  double gap_min_width_;
  double gap_clearance_;
  double scan_angle_min_;
  double scan_angle_max_;

  // ===========================================================
  // Parameters — Stage ③ PATH-AWARE SCORING (NEW in Step 6)
  // ===========================================================
  double score_weight_width_;
  double score_weight_path_;
  double score_weight_goal_;
  double gap_pref_width_;

  // ===========================================================
  // Parameters — Stage ④ HEADING BLENDING (NEW in Step 6)
  // ===========================================================
  double heading_blend_safety_dist_;
  double heading_blend_goal_approach_;

  // ===========================================================
  // Frames + TF (NEW in Step 6)
  // ===========================================================
  std::string global_frame_;
  std::string robot_base_frame_;
  double transform_tolerance_;

  // ===========================================================
  // Parameters — Stage ⑤ MECANUM VELOCITY (NEW in Step 7)
  // ===========================================================
  double max_vel_x_;
  double max_vel_y_;
  double max_vel_theta_;
  double strafe_threshold_;
  double k_omega_;
  double k_strafe_;
  double emergency_dist_;
  double safety_distance_;
  double approach_dist_;
  double rotate_mode_vx_;

  // Speed limit from Nav2's setSpeedLimit (1.0 = full, <1 = scaled)
  double speed_limit_scale_{1.0};

  // ===========================================================
  // Internal helpers — Stage ⑤ (NEW in Step 7)
  // ===========================================================

  // Convert heading.error + obstacle distance to mecanum velocity.
  // Decides STRAFE vs ROTATE based on |heading_err| vs strafe_threshold.
  VelocityCommand computeMecanumVelocity(
    const Heading & heading,
    double best_gap_min_range_m) const;

  // Multiplicative speed envelope based on closest obstacle distance.
  // Returns scale ∈ [0, 1].
  double computeSpeedEnvelope(double min_range_m) const;

  // ===========================================================
  // Visualization
  // ===========================================================
  bool publish_visualization_;

  // ===========================================================
  // LiDAR
  // ===========================================================
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  std::mutex scan_mutex_;

  // ===========================================================
  // Marker publisher
  // ===========================================================
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>>
    marker_pub_;

  // ===========================================================
  // Internal helpers — Stage ① / ② (already in Step 5B)
  // ===========================================================
  void scanCallback(sensor_msgs::msg::LaserScan::SharedPtr msg);

  std::vector<float> inflateObstacles(
    const sensor_msgs::msg::LaserScan & scan) const;

  std::vector<Gap> detectGaps(
    const sensor_msgs::msg::LaserScan & scan,
    const std::vector<float> & inflated_ranges) const;

  // ===========================================================
  // Internal helpers — Stage ③ / ④ (NEW in Step 6)
  // ===========================================================

  // Robot pose in global frame (map). Returns false if TF unavailable.
  bool getRobotPoseInGlobalFrame(geometry_msgs::msg::PoseStamped & out_pose) const;

  // Tangent direction along the global plan, expressed in robot base frame.
  // lookahead_dist: distance ahead on the plan to read tangent from.
  // Returns false if plan empty or pose lookup failed.
  bool getPathHeadingInBaseFrame(
    const geometry_msgs::msg::PoseStamped & robot_pose_global,
    double lookahead_dist,
    double & out_heading_rad) const;

  // Robot → goal direction (last pose of plan), in robot base frame.
  // Also returns the planar distance to goal.
  bool getGoalHeadingInBaseFrame(
    const geometry_msgs::msg::PoseStamped & robot_pose_global,
    double & out_heading_rad,
    double & out_distance_m) const;

  // Score one gap (returns 0..1).
  double scoreGap(
    const Gap & gap,
    double path_heading_in_base,
    double goal_heading_in_base) const;

  // Pick the highest-scoring gap. Returns nullptr-equivalent via .valid flag.
  // out_best_gap is meaningful only if return value is true.
  bool selectBestGap(
    const std::vector<Gap> & gaps,
    double path_heading_in_base,
    double goal_heading_in_base,
    Gap & out_best_gap,
    double & out_best_score) const;

  // Adaptive blend: returns final heading + heading_error.
  // dist_to_goal_m is used to detect "approach mode";
  // best_gap_min_range is used to detect "danger mode".
  Heading blendHeading(
    double gap_heading_in_base,
    double path_heading_in_base,
    double goal_heading_in_base,
    double dist_to_goal_m,
    double best_gap_min_range_m) const;

  // ===========================================================
  // Visualization
  // ===========================================================
  void publishGapMarkers(
    const std::vector<Gap> & gaps,
    const Gap * best_gap,         // nullable; if non-null, drawn red
    const Heading & heading,      // path=blue, final=purple
    const std::string & lidar_frame_id,
    const std::string & base_frame_id,
    const rclcpp::Time & stamp) const;
};

}  // namespace landerpi_fgm_planner

#endif  // LANDERPI_FGM_PLANNER__PATH_AWARE_FGM_CONTROLLER_HPP_
