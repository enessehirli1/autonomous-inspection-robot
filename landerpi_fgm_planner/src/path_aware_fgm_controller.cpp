// Copyright 2026 LanderPi Team
// Licensed under Apache-2.0
//
// Phase 2B Step 6: path-aware gap scoring + adaptive heading blending.
//
// Pipeline (each control cycle):
//   ① Polar inflation       (from Step 5B)
//   ② Gap detection         (from Step 5B)
//   ③ Gap scoring           (NEW — path/goal/width weighted)
//   ④ Adaptive blending     (NEW — gap+path+goal heading mix)
//   ⑤ Velocity              (Step 7 — currently zero twist)

#include "landerpi_fgm_planner/path_aware_fgm_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace landerpi_fgm_planner
{

// =============================================================
//  Small helpers (file-local)
// =============================================================
namespace
{

// Wrap an angle to (-π, π].
inline double normalizeAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a <= -M_PI) a += 2.0 * M_PI;
  return a;
}

// Yaw extraction from quaternion via tf2.
inline double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tq(q.x, q.y, q.z, q.w);
  double r, p, y;
  tf2::Matrix3x3(tq).getRPY(r, p, y);
  return y;
}

// Circular weighted mean of three angles using their sin/cos sums.
inline double circularBlend(
  double a1, double w1,
  double a2, double w2,
  double a3, double w3)
{
  const double s = w1 * std::sin(a1) + w2 * std::sin(a2) + w3 * std::sin(a3);
  const double c = w1 * std::cos(a1) + w2 * std::cos(a2) + w3 * std::cos(a3);
  return std::atan2(s, c);
}

}  // anonymous namespace

// =============================================================
//  Lifecycle: configure
// =============================================================
void PathAwareFGMController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock parent node in PathAwareFGMController::configure"};
  }

  costmap_ros_ = costmap_ros;
  tf_ = tf;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  // ---------- Stage ① ----------
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".robot_radius", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".safety_margin", rclcpp::ParameterValue(0.05));

  // ---------- Stage ② ----------
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".lidar_topic", rclcpp::ParameterValue(std::string("/scan_raw")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".gap_min_width", rclcpp::ParameterValue(0.30));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".gap_clearance", rclcpp::ParameterValue(0.40));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".scan_angle_min", rclcpp::ParameterValue(-1.57));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".scan_angle_max", rclcpp::ParameterValue(1.57));

  // ---------- Stage ③ (NEW) ----------
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".score_weight_width", rclcpp::ParameterValue(0.30));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".score_weight_path", rclcpp::ParameterValue(0.40));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".score_weight_goal", rclcpp::ParameterValue(0.30));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".gap_pref_width", rclcpp::ParameterValue(1.0));

  // ---------- Stage ④ (NEW) ----------
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".heading_blend_safety_dist", rclcpp::ParameterValue(0.50));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".heading_blend_goal_approach", rclcpp::ParameterValue(1.00));

  // ---------- Frames (NEW) ----------
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".global_frame", rclcpp::ParameterValue(std::string("map")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".robot_base_frame", rclcpp::ParameterValue(std::string("base_link")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(0.2));

  // ---------- Stage ⑤ (NEW in Step 7) ----------
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_vel_x", rclcpp::ParameterValue(0.30));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_vel_y", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_vel_theta", rclcpp::ParameterValue(0.80));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".strafe_threshold", rclcpp::ParameterValue(0.524));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".k_omega", rclcpp::ParameterValue(1.2));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".k_strafe", rclcpp::ParameterValue(0.8));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".emergency_dist", rclcpp::ParameterValue(0.15));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".safety_distance", rclcpp::ParameterValue(0.40));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".approach_dist", rclcpp::ParameterValue(1.00));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotate_mode_vx", rclcpp::ParameterValue(0.05));

  // ---------- Visualization ----------
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name_ + ".publish_visualization", rclcpp::ParameterValue(true));

  // ---------- Read all parameters ----------
  node->get_parameter(plugin_name_ + ".robot_radius", robot_radius_);
  node->get_parameter(plugin_name_ + ".safety_margin", safety_margin_);
  node->get_parameter(plugin_name_ + ".lidar_topic", lidar_topic_);
  node->get_parameter(plugin_name_ + ".gap_min_width", gap_min_width_);
  node->get_parameter(plugin_name_ + ".gap_clearance", gap_clearance_);
  node->get_parameter(plugin_name_ + ".scan_angle_min", scan_angle_min_);
  node->get_parameter(plugin_name_ + ".scan_angle_max", scan_angle_max_);
  node->get_parameter(plugin_name_ + ".score_weight_width", score_weight_width_);
  node->get_parameter(plugin_name_ + ".score_weight_path", score_weight_path_);
  node->get_parameter(plugin_name_ + ".score_weight_goal", score_weight_goal_);
  node->get_parameter(plugin_name_ + ".gap_pref_width", gap_pref_width_);
  node->get_parameter(plugin_name_ + ".heading_blend_safety_dist", heading_blend_safety_dist_);
  node->get_parameter(plugin_name_ + ".heading_blend_goal_approach", heading_blend_goal_approach_);
  node->get_parameter(plugin_name_ + ".global_frame", global_frame_);
  node->get_parameter(plugin_name_ + ".robot_base_frame", robot_base_frame_);
  node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance_);
  node->get_parameter(plugin_name_ + ".max_vel_x", max_vel_x_);
  node->get_parameter(plugin_name_ + ".max_vel_y", max_vel_y_);
  node->get_parameter(plugin_name_ + ".max_vel_theta", max_vel_theta_);
  node->get_parameter(plugin_name_ + ".strafe_threshold", strafe_threshold_);
  node->get_parameter(plugin_name_ + ".k_omega", k_omega_);
  node->get_parameter(plugin_name_ + ".k_strafe", k_strafe_);
  node->get_parameter(plugin_name_ + ".emergency_dist", emergency_dist_);
  node->get_parameter(plugin_name_ + ".safety_distance", safety_distance_);
  node->get_parameter(plugin_name_ + ".approach_dist", approach_dist_);
  node->get_parameter(plugin_name_ + ".rotate_mode_vx", rotate_mode_vx_);
  node->get_parameter(plugin_name_ + ".publish_visualization", publish_visualization_);

  // ---------- LiDAR subscription ----------
  scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    lidar_topic_, rclcpp::SensorDataQoS(),
    std::bind(&PathAwareFGMController::scanCallback, this, std::placeholders::_1));

  // ---------- Marker publisher (RViz-compatible QoS) ----------
  rclcpp::QoS marker_qos(10);
  marker_qos.reliable();
  marker_qos.durability_volatile();
  marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    plugin_name_ + "/gap_markers", marker_qos);

  RCLCPP_INFO(
    logger_,
    "[PathAwareFGMController] [%s] configured (Step 7): "
    "robot_radius=%.3f, lidar=%s, gap_clearance=%.2f m, "
    "weights[W=%.2f, P=%.2f, G=%.2f], "
    "blend[safety=%.2f m, approach=%.2f m], "
    "vel_max[x=%.2f, y=%.2f, ω=%.2f], "
    "strafe_thr=%.3f rad, k_omega=%.2f, k_strafe=%.2f, "
    "envelope[emergency=%.2f, safety=%.2f, approach=%.2f] m, "
    "frames[%s -> %s]",
    plugin_name_.c_str(),
    robot_radius_, lidar_topic_.c_str(), gap_clearance_,
    score_weight_width_, score_weight_path_, score_weight_goal_,
    heading_blend_safety_dist_, heading_blend_goal_approach_,
    max_vel_x_, max_vel_y_, max_vel_theta_,
    strafe_threshold_, k_omega_, k_strafe_,
    emergency_dist_, safety_distance_, approach_dist_,
    global_frame_.c_str(), robot_base_frame_.c_str());
}

// =============================================================
//  Lifecycle: cleanup / activate / deactivate
// =============================================================
void PathAwareFGMController::cleanup()
{
  RCLCPP_INFO(logger_, "[PathAwareFGMController] [%s] cleanup", plugin_name_.c_str());
  scan_sub_.reset();
  marker_pub_.reset();
}

void PathAwareFGMController::activate()
{
  RCLCPP_INFO(logger_, "[PathAwareFGMController] [%s] activate", plugin_name_.c_str());
  marker_pub_->on_activate();
}

void PathAwareFGMController::deactivate()
{
  RCLCPP_INFO(logger_, "[PathAwareFGMController] [%s] deactivate", plugin_name_.c_str());
  marker_pub_->on_deactivate();
}

// =============================================================
//  Plan + speed limit
// =============================================================
void PathAwareFGMController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
}

void PathAwareFGMController::setSpeedLimit(
  const double & speed_limit, const bool & percentage)
{
  // Nav2 contract:
  //   percentage=true  → speed_limit ∈ [0, 100], multiplicative scale
  //   percentage=false → speed_limit in m/s (absolute upper bound)
  // We map both into a [0, 1] multiplicative scale.
  if (speed_limit < 0.0) {
    // Negative = "no limit" in Nav2 — restore full speed
    speed_limit_scale_ = 1.0;
    return;
  }
  if (percentage) {
    speed_limit_scale_ = std::clamp(speed_limit / 100.0, 0.0, 1.0);
  } else {
    // Absolute speed → scale by max_vel_x_
    if (max_vel_x_ > 1e-6) {
      speed_limit_scale_ = std::clamp(speed_limit / max_vel_x_, 0.0, 1.0);
    }
  }
  RCLCPP_DEBUG(
    logger_, "[PathAwareFGMController] setSpeedLimit: scale=%.3f", speed_limit_scale_);
}

// =============================================================
//  LiDAR callback
// =============================================================
void PathAwareFGMController::scanCallback(sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  latest_scan_ = msg;

  static bool first_msg = true;
  if (first_msg) {
    RCLCPP_INFO(
      logger_,
      "[PathAwareFGMController] First scan received: frame=%s, ranges=%zu, "
      "angle=[%.2f, %.2f] rad, range=[%.2f, %.2f] m",
      msg->header.frame_id.c_str(), msg->ranges.size(),
      msg->angle_min, msg->angle_max, msg->range_min, msg->range_max);
    first_msg = false;
  }
}

// =============================================================
//  Stage ①: polar obstacle inflation (Sezer 2012)
// =============================================================
std::vector<float> PathAwareFGMController::inflateObstacles(
  const sensor_msgs::msg::LaserScan & scan) const
{
  const size_t n = scan.ranges.size();
  std::vector<float> inflated(scan.ranges);

  const double R = robot_radius_ + safety_margin_;
  const double angle_inc = static_cast<double>(scan.angle_increment);
  if (angle_inc <= 0.0) return inflated;

  for (size_t i = 0; i < n; ++i) {
    const float r_raw = scan.ranges[i];
    if (!std::isfinite(r_raw)) continue;
    if (r_raw < scan.range_min) continue;
    if (r_raw > scan.range_max) continue;

    const double r = static_cast<double>(r_raw);
    const double alpha = (r <= R) ? M_PI_2 : std::asin(R / r);
    const int n_neighbors = static_cast<int>(std::ceil(alpha / angle_inc));

    const int i_int = static_cast<int>(i);
    const int j_min = std::max(0, i_int - n_neighbors);
    const int j_max = std::min(static_cast<int>(n) - 1, i_int + n_neighbors);

    for (int j = j_min; j <= j_max; ++j) {
      if (r_raw < inflated[j] || !std::isfinite(inflated[j])) {
        inflated[j] = r_raw;
      }
    }
  }
  return inflated;
}

// =============================================================
//  Stage ②: gap detection (1D connected components)
// =============================================================
std::vector<Gap> PathAwareFGMController::detectGaps(
  const sensor_msgs::msg::LaserScan & scan,
  const std::vector<float> & inflated_ranges) const
{
  std::vector<Gap> gaps;
  const size_t n = inflated_ranges.size();
  if (n == 0) return gaps;

  auto angle_to_idx = [&](double a) -> int {
    int idx = static_cast<int>(std::round((a - scan.angle_min) / scan.angle_increment));
    return std::clamp(idx, 0, static_cast<int>(n) - 1);
  };

  const int i_start = angle_to_idx(scan_angle_min_);
  const int i_end = angle_to_idx(scan_angle_max_);

  bool in_gap = false;
  size_t run_start = 0;
  float run_min_range = std::numeric_limits<float>::infinity();

  auto try_close_gap = [&](size_t run_end) {
    const double width = (run_end - run_start) * scan.angle_increment;
    if (width >= gap_min_width_) {
      Gap g;
      g.start_idx = run_start;
      g.end_idx = run_end;
      g.start_angle = scan.angle_min + run_start * scan.angle_increment;
      g.end_angle = scan.angle_min + run_end * scan.angle_increment;
      g.center_angle = 0.5 * (g.start_angle + g.end_angle);
      g.width = width;
      g.min_range = run_min_range;
      gaps.push_back(g);
    }
  };

  for (int i = i_start; i <= i_end; ++i) {
    const float r = inflated_ranges[i];
    const bool passable = std::isfinite(r) && (r >= static_cast<float>(gap_clearance_));

    if (passable && !in_gap) {
      in_gap = true;
      run_start = static_cast<size_t>(i);
      run_min_range = r;
    } else if (passable && in_gap) {
      run_min_range = std::min(run_min_range, r);
    } else if (!passable && in_gap) {
      try_close_gap(static_cast<size_t>(i - 1));
      in_gap = false;
      run_min_range = std::numeric_limits<float>::infinity();
    }
  }
  if (in_gap) try_close_gap(static_cast<size_t>(i_end));

  return gaps;
}

// =============================================================
// — UPPER HALF END — KAYDETME, devamı bir sonraki mesajda —
// =============================================================

// =============================================================
//  TF / pose helpers (Step 6)
// =============================================================
bool PathAwareFGMController::getRobotPoseInGlobalFrame(
  geometry_msgs::msg::PoseStamped & out_pose) const
{
  geometry_msgs::msg::PoseStamped identity_in_base;
  identity_in_base.header.frame_id = robot_base_frame_;
  identity_in_base.header.stamp = rclcpp::Time(0);  // latest available
  identity_in_base.pose.orientation.w = 1.0;

  try {
    tf_->transform(
      identity_in_base, out_pose, global_frame_,
      tf2::durationFromSec(transform_tolerance_));
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "[PathAwareFGMController] Robot pose TF lookup failed: %s", ex.what());
    return false;
  }
}

// Find the closest plan pose to the robot, then look ahead by lookahead_dist
// along the plan, and return that segment's tangent angle expressed in the
// robot's base frame.
bool PathAwareFGMController::getPathHeadingInBaseFrame(
  const geometry_msgs::msg::PoseStamped & robot_pose_global,
  double lookahead_dist,
  double & out_heading_rad) const
{
  if (global_plan_.poses.size() < 2) return false;

  const double rx = robot_pose_global.pose.position.x;
  const double ry = robot_pose_global.pose.position.y;
  const double robot_yaw = yawFromQuat(robot_pose_global.pose.orientation);

  // 1) closest pose index
  size_t closest = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < global_plan_.poses.size(); ++i) {
    const auto & p = global_plan_.poses[i].pose.position;
    const double dx = p.x - rx;
    const double dy = p.y - ry;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      closest = i;
    }
  }

  // 2) walk ahead until cumulative distance >= lookahead_dist
  size_t look_idx = closest;
  double cum = 0.0;
  for (size_t i = closest + 1; i < global_plan_.poses.size(); ++i) {
    const auto & p0 = global_plan_.poses[i - 1].pose.position;
    const auto & p1 = global_plan_.poses[i].pose.position;
    const double dx = p1.x - p0.x;
    const double dy = p1.y - p0.y;
    cum += std::hypot(dx, dy);
    if (cum >= lookahead_dist) {
      look_idx = i;
      break;
    }
    look_idx = i;  // if we don't reach lookahead, use last reachable
  }

  // 3) tangent: from look_idx-1 → look_idx (or from closest if at the end)
  size_t a = (look_idx > 0) ? look_idx - 1 : look_idx;
  size_t b = look_idx;
  if (a == b && a + 1 < global_plan_.poses.size()) b = a + 1;

  const auto & pa = global_plan_.poses[a].pose.position;
  const auto & pb = global_plan_.poses[b].pose.position;
  const double seg_yaw_global = std::atan2(pb.y - pa.y, pb.x - pa.x);

  // 4) express in base frame
  out_heading_rad = normalizeAngle(seg_yaw_global - robot_yaw);
  return true;
}

bool PathAwareFGMController::getGoalHeadingInBaseFrame(
  const geometry_msgs::msg::PoseStamped & robot_pose_global,
  double & out_heading_rad,
  double & out_distance_m) const
{
  if (global_plan_.poses.empty()) return false;

  const auto & goal = global_plan_.poses.back().pose.position;
  const double rx = robot_pose_global.pose.position.x;
  const double ry = robot_pose_global.pose.position.y;
  const double robot_yaw = yawFromQuat(robot_pose_global.pose.orientation);

  const double dx = goal.x - rx;
  const double dy = goal.y - ry;
  out_distance_m = std::hypot(dx, dy);

  if (out_distance_m < 1e-6) {
    out_heading_rad = 0.0;
    return true;
  }
  const double goal_yaw_global = std::atan2(dy, dx);
  out_heading_rad = normalizeAngle(goal_yaw_global - robot_yaw);
  return true;
}

// =============================================================
//  Stage ③: path-aware gap scoring (özgün katkı)
// =============================================================
double PathAwareFGMController::scoreGap(
  const Gap & gap,
  double path_heading_in_base,
  double goal_heading_in_base) const
{
  // width term: clamp(width / pref_width, 0, 1)
  const double width_norm =
    std::clamp(gap.width / gap_pref_width_, 0.0, 1.0);

  // alignment terms: (cos(Δ) + 1) / 2  in [0, 1]
  // gap.center_angle is in lidar_frame ≈ base_link (no rotation between them).
  // If a real offset exists, Step 7+ tuning will reveal it.
  const double d_path = normalizeAngle(gap.center_angle - path_heading_in_base);
  const double d_goal = normalizeAngle(gap.center_angle - goal_heading_in_base);
  const double path_alignment = 0.5 * (std::cos(d_path) + 1.0);
  const double goal_alignment = 0.5 * (std::cos(d_goal) + 1.0);

  return score_weight_width_ * width_norm
       + score_weight_path_  * path_alignment
       + score_weight_goal_  * goal_alignment;
}

bool PathAwareFGMController::selectBestGap(
  const std::vector<Gap> & gaps,
  double path_heading_in_base,
  double goal_heading_in_base,
  Gap & out_best_gap,
  double & out_best_score) const
{
  if (gaps.empty()) return false;

  double best_score = -std::numeric_limits<double>::infinity();
  size_t best_idx = 0;
  for (size_t i = 0; i < gaps.size(); ++i) {
    const double s = scoreGap(gaps[i], path_heading_in_base, goal_heading_in_base);
    if (s > best_score) {
      best_score = s;
      best_idx = i;
    }
  }
  out_best_gap = gaps[best_idx];
  out_best_score = best_score;
  return true;
}

// =============================================================
//  Stage ④: adaptive heading blending
// =============================================================
Heading PathAwareFGMController::blendHeading(
  double gap_heading_in_base,
  double path_heading_in_base,
  double goal_heading_in_base,
  double dist_to_goal_m,
  double best_gap_min_range_m) const
{
  Heading h{};
  h.gap = gap_heading_in_base;
  h.path = path_heading_in_base;
  h.goal = goal_heading_in_base;
  h.valid = true;

  // Default (normal mode) weights
  double w_gap = 0.30, w_path = 0.50, w_goal = 0.20;

  // Mode selection — danger first, then approach, else normal
  const bool danger = (best_gap_min_range_m < heading_blend_safety_dist_);
  const bool approach = (dist_to_goal_m < heading_blend_goal_approach_);

  if (danger) {
    w_gap = 0.70; w_path = 0.20; w_goal = 0.10;
  } else if (approach) {
    w_gap = 0.10; w_path = 0.20; w_goal = 0.70;
  }

  h.final = circularBlend(
    h.gap, w_gap,
    h.path, w_path,
    h.goal, w_goal);
  h.error = normalizeAngle(h.final);  // robot's "forward" in base frame is 0

  return h;
}

// =============================================================
//  RViz visualization
// =============================================================
void PathAwareFGMController::publishGapMarkers(
  const std::vector<Gap> & gaps,
  const Gap * best_gap,
  const Heading & heading,
  const std::string & lidar_frame_id,
  const std::string & base_frame_id,
  const rclcpp::Time & stamp) const
{
  if (!publish_visualization_) return;

  visualization_msgs::msg::MarkerArray array;

  // ---- DELETEALL (clear previous frame) ----
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.header.frame_id = lidar_frame_id;
  clear_marker.header.stamp = stamp;
  clear_marker.ns = "pa_fgm_gaps";
  clear_marker.id = 0;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear_marker);

  // ---- All detected gaps (yellow→green by width), in lidar frame ----
  int marker_id = 1;
  for (const auto & g : gaps) {
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = lidar_frame_id;
    arrow.header.stamp = stamp;
    arrow.ns = "pa_fgm_gaps";
    arrow.id = marker_id++;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;

    const double L = std::min(static_cast<double>(g.min_range) * 0.8, 2.5);
    geometry_msgs::msg::Point ps, pe;
    ps.x = 0.0; ps.y = 0.0; ps.z = 0.10;
    pe.x = L * std::cos(g.center_angle);
    pe.y = L * std::sin(g.center_angle);
    pe.z = 0.10;
    arrow.points.push_back(ps);
    arrow.points.push_back(pe);

    arrow.scale.x = 0.04; arrow.scale.y = 0.10; arrow.scale.z = 0.15;

    // Highlight best gap in red
    const bool is_best = (best_gap != nullptr) &&
                         (g.start_idx == best_gap->start_idx) &&
                         (g.end_idx == best_gap->end_idx);
    if (is_best) {
      arrow.color.r = 1.0f; arrow.color.g = 0.1f; arrow.color.b = 0.1f;
    } else {
      const double t = std::clamp(g.width / 1.57, 0.0, 1.0);
      arrow.color.r = static_cast<float>(1.0 - t);
      arrow.color.g = 1.0f;
      arrow.color.b = 0.0f;
    }
    arrow.color.a = 0.85f;

    array.markers.push_back(arrow);
  }

  // ---- Heading vectors (in base frame) ----
  if (heading.valid) {
    auto make_arrow = [&](double angle_in_base, float r, float g, float b,
                          int id, double length)
    {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = base_frame_id;
      m.header.stamp = stamp;
      m.ns = "pa_fgm_headings";
      m.id = id;
      m.type = visualization_msgs::msg::Marker::ARROW;
      m.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point ps, pe;
      ps.x = 0.0; ps.y = 0.0; ps.z = 0.20;
      pe.x = length * std::cos(angle_in_base);
      pe.y = length * std::sin(angle_in_base);
      pe.z = 0.20;
      m.points.push_back(ps);
      m.points.push_back(pe);
      m.scale.x = 0.05; m.scale.y = 0.12; m.scale.z = 0.18;
      m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 0.9f;
      return m;
    };

    // path = blue, goal = cyan, final = purple
    array.markers.push_back(make_arrow(heading.path,  0.1f, 0.4f, 1.0f, 9001, 1.2));
    array.markers.push_back(make_arrow(heading.goal,  0.1f, 0.9f, 0.9f, 9002, 1.0));
    array.markers.push_back(make_arrow(heading.final, 0.6f, 0.2f, 0.9f, 9003, 1.5));
  }

  marker_pub_->publish(array);
}

// =============================================================
//  Main control loop
// =============================================================
geometry_msgs::msg::TwistStamped PathAwareFGMController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = pose.header.frame_id;

  // ---- Get latest scan ----
  sensor_msgs::msg::LaserScan::SharedPtr scan;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan = latest_scan_;
  }
  if (!scan) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "[PathAwareFGMController] No LiDAR scan — zero twist");
    return cmd;
  }

  // ---- Stage ① + ② (perception) ----
  const auto inflated = inflateObstacles(*scan);
  const auto gaps = detectGaps(*scan, inflated);

  // ---- Robot pose (global frame) ----
  geometry_msgs::msg::PoseStamped robot_pose_global;
  if (!getRobotPoseInGlobalFrame(robot_pose_global)) {
    // No TF yet → publish gaps without best/heading and bail out
    Heading empty{};
    empty.valid = false;
    publishGapMarkers(gaps, nullptr, empty, scan->header.frame_id,
                      robot_base_frame_, rclcpp::Time(0));
    return cmd;
  }

  // ---- Path + goal headings (base frame) ----
  const double LOOKAHEAD = 0.5;  // m — Step 7'de yaml'a taşınabilir
  double path_heading = 0.0;
  bool have_path = getPathHeadingInBaseFrame(robot_pose_global, LOOKAHEAD, path_heading);

  double goal_heading = 0.0;
  double dist_to_goal = std::numeric_limits<double>::infinity();
  bool have_goal = getGoalHeadingInBaseFrame(robot_pose_global, goal_heading, dist_to_goal);

  // ---- Stage ③: best gap selection ----
  Gap best_gap{};
  double best_score = 0.0;
  bool have_best = false;
  if (have_path && have_goal) {
    have_best = selectBestGap(gaps, path_heading, goal_heading, best_gap, best_score);
  }

  // ---- Stage ④: adaptive blending ----
  Heading heading{};
  heading.valid = false;
  if (have_best) {
    heading = blendHeading(
      best_gap.center_angle,
      path_heading,
      goal_heading,
      dist_to_goal,
      best_gap.min_range);
  }

  // ---- Visualize ----
  publishGapMarkers(
    gaps,
    have_best ? &best_gap : nullptr,
    heading,
    scan->header.frame_id,
    robot_base_frame_,
    rclcpp::Time(0));

  // ---- Stage ⑤: mecanum velocity (NEW in Step 7) ----
  VelocityCommand vel{};
  vel.vx = 0.0; vel.vy = 0.0; vel.omega = 0.0;
  vel.strafing = false; vel.envelope = 0.0;

  if (have_best) {
    vel = computeMecanumVelocity(heading, best_gap.min_range);
    cmd.twist.linear.x  = vel.vx;
    cmd.twist.linear.y  = vel.vy;
    cmd.twist.angular.z = vel.omega;
  }
  // else: zero twist (no valid gap or plan), already initialized

  // ---- Throttled summary log ----
  if (have_best) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "[PathAwareFGMController] Pipeline: gaps=%zu, score=%.3f, "
      "best_c=%.2f, path_h=%.2f, goal_h=%.2f, dist_goal=%.2f m, "
      "err=%.2f rad | %s | env=%.2f → vx=%.3f, vy=%.3f, ω=%.3f",
      gaps.size(), best_score, best_gap.center_angle,
      path_heading, goal_heading, dist_to_goal,
      heading.error,
      vel.strafing ? "STRAFE" : "ROTATE",
      vel.envelope, vel.vx, vel.vy, vel.omega);
  } else {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "[PathAwareFGMController] Pipeline: gaps=%zu, no best gap "
      "(have_path=%d, have_goal=%d) — zero twist",
      gaps.size(), static_cast<int>(have_path), static_cast<int>(have_goal));
  }

  return cmd;
}

 // =============================================================
//  Stage ⑤: speed envelope (file-local helper)
// =============================================================
double PathAwareFGMController::computeSpeedEnvelope(double min_range_m) const
{
  if (!std::isfinite(min_range_m)) return 1.0;
  if (min_range_m < emergency_dist_) return 0.0;
  if (min_range_m < safety_distance_) return 0.3;
  if (min_range_m < approach_dist_) return 0.7;
  return 1.0;
}

// =============================================================
//  Stage ⑤: mecanum velocity generation (özgün katkı 2)
// =============================================================
VelocityCommand PathAwareFGMController::computeMecanumVelocity(
  const Heading & heading,
  double best_gap_min_range_m) const
{
  VelocityCommand v{};
  v.vx = 0.0; v.vy = 0.0; v.omega = 0.0;
  v.strafing = false;

  // 1) Speed envelope from obstacle distance
  v.envelope = computeSpeedEnvelope(best_gap_min_range_m);

  // 2) Apply Nav2's external speed limit on top
  const double scale = v.envelope * speed_limit_scale_;

  // 3) Full stop case
  if (scale <= 0.0) {
    return v;
  }

  // 4) STRAFE vs ROTATE decision
  const double err = heading.error;
  const bool strafing = (std::abs(err) < strafe_threshold_);
  v.strafing = strafing;

  if (strafing) {
    // STRAFE MODE: forward + lateral, ω=0 (Phase 2A invariant)
    v.vx = max_vel_x_ * scale;
    v.vy = std::clamp(k_strafe_ * std::sin(err), -1.0, 1.0) * max_vel_y_ * scale;
    v.omega = 0.0;
  } else {
    // ROTATE MODE: small forward + yaw correction
    v.vx = rotate_mode_vx_ * scale;
    v.vy = 0.0;
    const double w_raw = k_omega_ * err;
    v.omega = std::clamp(w_raw, -max_vel_theta_, max_vel_theta_);
  }

  // 5) Final clamps (defense in depth)
  v.vx = std::clamp(v.vx, -max_vel_x_, max_vel_x_);
  v.vy = std::clamp(v.vy, -max_vel_y_, max_vel_y_);
  v.omega = std::clamp(v.omega, -max_vel_theta_, max_vel_theta_);

  return v;
}



}  // namespace landerpi_fgm_planner

PLUGINLIB_EXPORT_CLASS(
  landerpi_fgm_planner::PathAwareFGMController,
  nav2_core::Controller)
