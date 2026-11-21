// Copyright 2026 car_ws contributors
// SPDX-License-Identifier: Apache-2.0

#include "controller/dwa_tracker.hpp"
#include "controller/scan_obstacles.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

namespace controller
{

class DwaTrackerNode : public rclcpp::Node
{
public:
  DwaTrackerNode()
  : Node("dwa_controller")
  {
    frame_ =
      declare_parameter<std::string>(
      "planning_frame", "map");

    base_ =
      declare_parameter<std::string>(
      "base_frame", "base_footprint");

    const double control_period =
      declare_parameter<double>(
      "control_period", 0.05);

    tf_timeout_sec_ =
      declare_parameter<double>(
      "tf_timeout_sec", 0.02);

    goal_tolerance_ =
      declare_parameter<double>(
      "goal_tolerance", 0.15);

    max_path_points_ =
      static_cast<std::size_t>(
      declare_parameter<int>(
        "max_path_points", 100000));

    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    odom_timeout_ = declare_parameter<double>("odom_timeout_sec", 0.20);
    pose_timeout_ = declare_parameter<double>("pose_timeout_sec", 0.25);
    future_tolerance_ = declare_parameter<double>("future_tolerance_sec", 0.02);
    clock_timeout_ = declare_parameter<double>("clock_timeout_sec", 0.30);
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    scan_timeout_ = declare_parameter<double>("scan_timeout_sec", 0.30);
    rcl_interfaces::msg::ParameterDescriptor scan_filter_descriptor;
    scan_filter_descriptor.read_only = true;
    const double scan_ignore_radius = declare_parameter<double>(
      "scan_ignore_radius", 0.0, scan_filter_descriptor);
    scans_ = std::make_unique<ScanObstacles>(frame_, scan_ignore_radius);
    if (!std::isfinite(control_period) || control_period <= 0.0 ||
      !std::isfinite(tf_timeout_sec_) || tf_timeout_sec_ < 0.0 ||
      tf_timeout_sec_ >= control_period || !std::isfinite(goal_tolerance_) ||
      goal_tolerance_ <= 0.0 || frame_.empty() || base_.empty() ||
      odom_topic_.empty() || odom_frame_.empty() || scan_topic_.empty() ||
      !std::isfinite(future_tolerance_) || future_tolerance_ < 0.0)
    {
      throw std::invalid_argument("Invalid DWA node timing, frame or topic parameters");
    }
    for (double value : {odom_timeout_, pose_timeout_, clock_timeout_, scan_timeout_}) {
      if (!std::isfinite(value) || value <= control_period || future_tolerance_ >= value) {
        throw std::invalid_argument("Invalid DWA input/clock timeout");
      }
    }

    /*
     * DWA参数
     * 这里全部对应你原来的代码。
     */
    DwaConfig config;

    config.max_linear_accel = declare_parameter<double>("max_linear_accel", 0.20);
    config.max_angular_accel = declare_parameter<double>("max_angular_accel", 0.60);
    config.max_control_dt = declare_parameter<double>("max_control_dt", 0.15);
    config.velocity_response_time = declare_parameter<double>("velocity_response_time", 0.15);
    config.smooth_weight = declare_parameter<double>("smooth_weight", 0.8);
    config.rotate_enter_angle = declare_parameter<double>("rotate_enter_angle", 0.60);
    config.rotate_exit_angle = declare_parameter<double>("rotate_exit_angle", 0.35);
    max_control_dt_ = config.max_control_dt;
    if (!std::isfinite(max_control_dt_) || control_period > max_control_dt_) {
      throw std::invalid_argument("control_period exceeds max_control_dt");
    }

    config.max_linear =
      declare_parameter<double>(
      "max_linear", config.max_linear);

    config.min_linear =
      declare_parameter<double>(
      "min_linear", 0.0);

    config.max_angular =
      declare_parameter<double>(
      "max_angular", config.max_angular);

    config.sim_time =
      declare_parameter<double>(
      "sim_time", config.sim_time);

    config.sim_dt =
      declare_parameter<double>(
      "sim_dt", 0.05);

    config.heading_weight =
      declare_parameter<double>(
      "heading_weight", config.heading_weight);

    config.dist_weight =
      declare_parameter<double>(
      "dist_weight", config.dist_weight);

    config.vel_weight =
      declare_parameter<double>(
      "vel_weight", config.vel_weight);

    config.path_weight =
      declare_parameter<double>(
      "path_weight", config.path_weight);

    config.obs_weight =
      declare_parameter<double>(
      "obs_weight", config.obs_weight);

    config.collision_penalty =
      declare_parameter<double>(
      "collision_penalty", 50.0);

    config.min_lookahead =
      declare_parameter<double>(
      "min_lookahead", config.min_lookahead);

    config.max_lookahead =
      declare_parameter<double>(
      "max_lookahead", config.max_lookahead);

    config.lookahead_ratio =
      declare_parameter<double>(
      "lookahead_ratio", 0.50);

    config.v_samples =
      declare_parameter<int>(
      "v_samples", 10);

    config.w_samples =
      declare_parameter<int>(
      "w_samples", 20);

    config.path_backward_points =
      declare_parameter<int>(
      "path_backward_points", 10);

    config.path_forward_points =
      declare_parameter<int>(
      "path_forward_points", 50);
    config.progress_search_distance = declare_parameter<double>(
      "progress_search_distance", config.progress_search_distance);

    config.robot_radius = declare_parameter<double>("robot_radius", config.robot_radius);
    config.safety_margin = declare_parameter<double>("safety_margin", config.safety_margin);
    config.preferred_clearance = declare_parameter<double>(
      "preferred_clearance", config.preferred_clearance);
    config.steering_samples = declare_parameter<int>("steering_samples", config.steering_samples);

    config.occupied_threshold =
      declare_parameter<int>(
      "occupied_threshold", 50);

    config.max_path_points =
      max_path_points_;

    tracker_ =
      std::make_unique<DwaTracker>(config);

    /*
     * 输出：
     *
     * DWA -> /cmd_vel_raw
     * Safety Gate -> /cmd_vel
     */
    cmd_pub_ =
      create_publisher<geometry_msgs::msg::Twist>(
      "/cmd_vel_raw",
      rclcpp::QoS(1).reliable());
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/controller/dwa/status", rclcpp::QoS(1).reliable().transient_local());

    /*
     * Phase 4输出的最终路径。
     */
    path_sub_ =
      create_subscription<nav_msgs::msg::Path>(
      "/plan",
      rclcpp::QoS(1).reliable(),
      [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
        if (!msg->poses.empty() && msg->poses.size() <= max_path_points_) {
          candidate_path_ = msg;
        }
        on_path(*msg);
      });

    /*
     * Phase 2输出的膨胀栅格。
     *
     * 注意：
     * 这里不是重新做A*，
     * 也不是重新膨胀地图。
     *
     * DWA直接利用项目现成的 inflated_grid。
     */
    grid_sub_ =
      create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/plan/inflated_grid",
      rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        on_grid(*msg);
      });

    /*
     * 保留你原来的 /goal_pose。
     *
     * DWA需要用它计算当前到终点距离，
     * 从而决定lookahead。
     */
    goal_sub_ =
      create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose",
      rclcpp::QoS(10),
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        on_goal(*msg);
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS().keep_last(1),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        odom_valid_ = false;
        if (msg->header.frame_id != odom_frame_ || msg->child_frame_id != base_ ||
        msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000U ||
        !std::isfinite(msg->twist.twist.linear.x) ||
        !std::isfinite(msg->twist.twist.angular.z))
        {
          odom_error_ = "ODOM_INVALID";
          return;
        }
        odom_stamp_ = rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type());
        if (!fresh(odom_stamp_, odom_timeout_)) {
          odom_error_ = "ODOM_STAMP_INVALID";
          return;
        }
        measured_ = {msg->twist.twist.linear.x, msg->twist.twist.angular.z};
        odom_received_ = Steady::now();
        odom_valid_ = true;
        odom_error_ = "ODOM_TIMEOUT";
      });

    last_tick_ = last_clock_progress_ = Steady::now();
    buffer_ =
      std::make_unique<tf2_ros::Buffer>(
      get_clock());

    listener_ =
      std::make_unique<tf2_ros::TransformListener>(
      *buffer_,
      this,
      true);

    obstacle_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      "/controller/dwa/obstacles", rclcpp::QoS(1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        scans_->receive(std::move(msg));
      });

    if (frame_.empty()) {
      RCLCPP_WARN(
        get_logger(),
        "planning_frame is empty. "
        "Please launch with planning_frame:=<actual map frame>");
    }

    timer_ =
      create_wall_timer(
      std::chrono::duration<double>(control_period),
      [this]() {
        on_timer();
      });

    RCLCPP_INFO(
      get_logger(),
      "DWA controller started: "
      "path=/plan grid=/plan/inflated_grid raw_cmd=/cmd_vel_raw "
      "scan_ignore_radius=%.3f m from LiDAR", scan_ignore_radius);
  }

private:
  using Steady = std::chrono::steady_clock;

  bool fresh(const rclcpp::Time & stamp, double timeout)
  {
    const auto time = now();
    const double elapsed = (time - stamp).seconds();
    return time.nanoseconds() > 0 && stamp.nanoseconds() > 0 &&
           elapsed >= -future_tolerance_ && elapsed <= timeout;
  }

  void publish_stop(const char * reason = "STOP")
  {
    geometry_msgs::msg::Twist cmd;

    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;

    previous_ = {0.0, 0.0};
    cmd_pub_->publish(cmd);
    publish_status(reason);
    if (last_stop_reason_ != reason) {
      RCLCPP_WARN(get_logger(), "DWA stopped: %s", reason);
      last_stop_reason_ = reason;
    }
  }

  void publish_status(const char * code)
  {
    std_msgs::msg::String status;
    status.data = code;
    status_pub_->publish(status);
  }

  bool path_matches_goal(const nav_msgs::msg::Path & path) const
  {
    if (!has_goal_ || path.header.stamp.sec < 0 ||
      path.header.stamp.nanosec >= 1000000000U)
    {
      return false;
    }
    const auto stamp = rclcpp::Time(path.header.stamp, get_clock()->get_clock_type()).nanoseconds();
    // A* already preserves a nonzero Goal stamp in its Path. For an unstamped
    // request, only accept a newly generated, stamped path after this callback.
    return goal_request_stamp_ > 0 ? stamp == goal_request_stamp_ :
           stamp >= goal_received_ros_.nanoseconds();
  }
  bool transform_pose_to_planning_frame(
    geometry_msgs::msg::PoseStamped input,
    const std::string & fallback_frame,
    geometry_msgs::msg::PoseStamped & output,
    const char * label)
  {
    if (frame_.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "planning_frame is empty; cannot transform %s",
        label);
      return false;
    }

    // 单个 PoseStamped 没有 frame_id 时，使用上层消息的 frame_id
    if (input.header.frame_id.empty()) {
      input.header.frame_id = fallback_frame;
    }

    if (input.header.frame_id.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "%s has an empty frame_id",
        label);
      return false;
    }

    // 已经处于规划坐标系，不需要转换
    if (input.header.frame_id == frame_) {
      output = input;
      return true;
    }

    // 转换到 DWA 使用的规划坐标系
    try {
      output = buffer_->transform(
        input,
        frame_,
        tf2::durationFromSec(tf_timeout_sec_));

      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_ERROR(
        get_logger(),
        "Failed to transform %s from '%s' to '%s': %s",
        label,
        input.header.frame_id.c_str(),
        frame_.c_str(),
        ex.what());

      return false;
    }
  }

  bool get_robot_pose(
    double & x,
    double & y,
    double & yaw)
  {
    if (frame_.empty()) {
      return false;
    }

    try {
      const auto transform =
        buffer_->lookupTransform(
        frame_,
        base_,
        tf2::TimePointZero,
        tf2::durationFromSec(tf_timeout_sec_));

      if (!fresh(
          rclcpp::Time(transform.header.stamp, get_clock()->get_clock_type()),
          pose_timeout_))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "DWA TF stamp stale/future");
        return false;
      }

      x = transform.transform.translation.x;
      y = transform.transform.translation.y;

      const auto & q = transform.transform.rotation;
      const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
      if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {
        return false;
      }

      yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
      );

      return std::isfinite(x) &&
             std::isfinite(y) &&
             std::isfinite(yaw);

    } catch (const tf2::TransformException & ex) {

      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "TF lookup failed: %s",
        ex.what());

      return false;
    }
  }


  void on_path(const nav_msgs::msg::Path & msg)
  {
    if (msg.poses.empty()) {
      tracker_->clear_path();
      publish_stop("EMPTY_PATH");

      RCLCPP_WARN(
        get_logger(),
        "Received empty /plan");

      return;
    }

    if (!path_matches_goal(msg) || goal_reached_) {
      return;
    }

    if (msg.poses.size() > max_path_points_) {
      tracker_->clear_path();

      RCLCPP_ERROR(
        get_logger(),
        "Path has too many points: %zu",
        msg.poses.size());

      return;
    }

    if (msg.header.frame_id.empty()) {
      tracker_->clear_path();

      RCLCPP_ERROR(
        get_logger(),
        "Received /plan with empty header.frame_id");

      return;
    }

    std::vector<DwaPoint> path;
    path.reserve(msg.poses.size());

    for (const auto & pose : msg.poses) {
      geometry_msgs::msg::PoseStamped source_pose = pose;

      // 如果单个路径点没有 frame_id，使用 Path 的 frame_id
      if (source_pose.header.frame_id.empty()) {
        source_pose.header.frame_id = msg.header.frame_id;
      }

      geometry_msgs::msg::PoseStamped transformed_pose;

      if (!transform_pose_to_planning_frame(
          source_pose,
          msg.header.frame_id,
          transformed_pose,
          "/plan point"))
      {
        tracker_->clear_path();
        return;
      }

      const double x =
        transformed_pose.pose.position.x;

      const double y =
        transformed_pose.pose.position.y;

      if (!std::isfinite(x) || !std::isfinite(y)) {
        tracker_->clear_path();

        RCLCPP_ERROR(
          get_logger(),
          "Received non-finite point in /plan");

        return;
      }

      path.push_back({x, y});
    }

    if (std::hypot(path.back().x - goal_x_, path.back().y - goal_y_) > goal_tolerance_) {
      tracker_->clear_path();
      publish_stop("PATH_GOAL_MISMATCH");
      return;
    }

    try {
      tracker_->set_path(path);
    } catch (const std::exception & ex) {
      tracker_->clear_path();

      RCLCPP_ERROR(
        get_logger(),
        "Failed to set DWA path: %s",
        ex.what());

      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "DWA received /plan: %zu points; source_frame='%s', "
      "planning_frame='%s'",
      path.size(),
      msg.header.frame_id.c_str(),
      frame_.c_str());
  }


  void on_grid(
    const nav_msgs::msg::OccupancyGrid & msg)
  {
    DwaGrid grid;
    if (msg.header.frame_id.empty()) {
      tracker_->clear_grid();

      RCLCPP_ERROR(
        get_logger(),
        "Received inflated grid with empty frame_id");

      return;
    }

    geometry_msgs::msg::PoseStamped grid_origin;

    grid_origin.header = msg.header;
    grid_origin.pose = msg.info.origin;

    geometry_msgs::msg::PoseStamped origin_in_planning_frame;

    if (!transform_pose_to_planning_frame(
        grid_origin,
        msg.header.frame_id,
        origin_in_planning_frame,
        "/plan/inflated_grid origin"))
    {
      tracker_->clear_grid();
      return;
    }
    grid.width = msg.info.width;
    grid.height = msg.info.height;
    grid.resolution = msg.info.resolution;

    grid.origin_x =
      origin_in_planning_frame.pose.position.x;

    grid.origin_y =
      origin_in_planning_frame.pose.position.y;

    const auto & q =
      origin_in_planning_frame.pose.orientation;

    grid.origin_yaw =
      std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z)
      );

    grid.data = msg.data;

    try {
      tracker_->set_grid(grid);
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(
        get_logger(),
        "Invalid inflated grid: %s",
        ex.what());

      tracker_->clear_grid();
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      3000,
      "DWA received inflated grid: %ux%u res=%.3f",
      msg.info.width,
      msg.info.height,
      msg.info.resolution);
  }


  void on_goal(const geometry_msgs::msg::PoseStamped & msg)
  {
    // Stop immediately while waiting for this request's own path. DDS may deliver
    // Path before Goal, so keep one candidate and correlate by the A* request stamp.
    tracker_->clear_path();
    tracker_->clear_goal();
    has_goal_ = false;
    goal_reached_ = false;
    publish_stop("NEW_GOAL");
    if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U) {
      return;
    }
    goal_request_stamp_ =
      rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type()).nanoseconds();
    goal_received_ros_ = now();
    geometry_msgs::msg::PoseStamped goal_in_planning_frame;

    if (!transform_pose_to_planning_frame(
        msg,
        "",
        goal_in_planning_frame,
        "/goal_pose"))
    {
      has_goal_ = false;
      tracker_->clear_goal();
      return;
    }

    goal_x_ =
      goal_in_planning_frame.pose.position.x;

    goal_y_ =
      goal_in_planning_frame.pose.position.y;

    if (!std::isfinite(goal_x_) || !std::isfinite(goal_y_)) {
      has_goal_ = false;
      tracker_->clear_goal();

      RCLCPP_ERROR(
        get_logger(),
        "Received non-finite /goal_pose");

      return;
    }

    has_goal_ = true;

    tracker_->set_goal({goal_x_, goal_y_});
    if (candidate_path_ && path_matches_goal(*candidate_path_)) {
      on_path(*candidate_path_);
    }

    RCLCPP_INFO(
      get_logger(),
      "DWA received goal in '%s': %.3f %.3f",
      frame_.c_str(),
      goal_x_,
      goal_y_);
  }


  void on_timer()
  {
    const auto steady_time = Steady::now();
    const double dt = std::chrono::duration<double>(steady_time - last_tick_).count();
    last_tick_ = steady_time;
    const auto ros_time = now();
    if (have_ros_time_ && (ros_time < last_ros_time_ ||
      (ros_time - last_ros_time_).seconds() > clock_timeout_))
    {
      odom_valid_ = false;
      scans_->clear();
      last_ros_time_ = ros_time;
      last_clock_progress_ = steady_time;
      publish_stop("CLOCK_RESET");
      return;
    }
    if (!have_ros_time_ || ros_time > last_ros_time_) {
      last_clock_progress_ = steady_time;
    }
    have_ros_time_ = true;
    last_ros_time_ = ros_time;
    if (ros_time.nanoseconds() <= 0 ||
      std::chrono::duration<double>(steady_time - last_clock_progress_).count() > clock_timeout_)
    {
      odom_valid_ = false;
      scans_->clear();
      publish_stop("CLOCK_UNAVAILABLE");
      return;
    }
    if (dt <= 0.0 || dt > max_control_dt_) {
      publish_stop("CONTROL_PERIOD_INVALID");
      return;
    }
    if (scans_->refresh(*buffer_, ros_time, scan_timeout_, future_tolerance_)) {
      geometry_msgs::msg::PoseArray debug;
      debug.header.frame_id = frame_;
      debug.header.stamp = scans_->stamp();
      for (const auto & point : scans_->points()) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = point.x;
        pose.position.y = point.y;
        pose.orientation.w = 1.0;
        debug.poses.push_back(pose);
      }
      obstacle_pub_->publish(debug);
      tracker_->set_obstacles(scans_->points());
    }

    
    if (!odom_valid_ || !fresh(odom_stamp_, odom_timeout_) ||
      std::chrono::duration<double>(steady_time - odom_received_).count() > odom_timeout_)
    {
      publish_stop(odom_error_);
      return;
    }

    /*
     * 没有路径：
     * 停车。
     */
    if (!tracker_->has_path()) {
      publish_stop("WAIT_PATH");
      return;
    }

    /*
     * 没有地图：
     * DWA无法进行障碍检查。
     */
    if (!tracker_->has_grid()) {
      publish_stop("WAIT_GRID");

      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        2000,
        "DWA waiting for /plan/inflated_grid");

      return;
    }

    double rx;
    double ry;
    double ryaw;

    if (!get_robot_pose(rx, ry, ryaw)) {
      publish_stop("TF_UNAVAILABLE_OR_STALE");
      return;
    }

    /*
     * 如果收到goal_pose，
     * 使用真正的目标计算dist_to_goal。
     *
     * 如果没有goal，
     * 使用/plan最后一个点。
     */
    double target_x;
    double target_y;

    if (!has_goal_) {
      publish_stop("WAIT_GOAL");

      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        3000,
        "DWA waiting for /goal_pose");

      return;
    }

    target_x = goal_x_;
    target_y = goal_y_;

    const double dist_to_goal =
      std::hypot(
      target_x - rx,
      target_y - ry);

    /*
     * 到目标点以后停车。
     */
    if (goal_reached_ || dist_to_goal <= goal_tolerance_) {
      goal_reached_ = true;
      publish_stop("GOAL_REACHED");

      RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "DWA reached goal: %.3f m",
        dist_to_goal);

      return;
    }

    const DwaPose pose{
      rx,
      ry,
      ryaw
    };

    const DwaCommand command =
      tracker_->compute(
      pose,
      dist_to_goal, measured_, previous_, dt,
      std::max(0.0, (ros_time - odom_stamp_).seconds()));

    if (std::string(tracker_->status()) != "READY") {
      publish_stop(tracker_->status());
      return;
    }
    if (!last_stop_reason_.empty()) {
      RCLCPP_INFO(get_logger(), "DWA resumed after: %s", last_stop_reason_.c_str());
      last_stop_reason_.clear();
    }
    previous_ = command;
    geometry_msgs::msg::Twist msg;

    msg.linear.x = command.v;
    msg.angular.z = command.w;

    cmd_pub_->publish(msg);
    publish_status("READY");

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      1000,
      "DWA: pose=(%.2f, %.2f, %.2f) "
      "goal_dist=%.2f path=%zu "
      "v=%.3f w=%.3f",
      rx,
      ry,
      ryaw,
      dist_to_goal,
      tracker_->path_size(),
      command.v,
      command.w);
  }

private:
  std::string frame_;
  std::string base_;

  std::string odom_topic_, odom_frame_;
  std::string scan_topic_;
  double scan_timeout_;
  std::unique_ptr<ScanObstacles> scans_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr obstacle_pub_;
  double odom_timeout_, pose_timeout_, future_tolerance_, clock_timeout_;
  double max_control_dt_;
  bool odom_valid_ = false, have_ros_time_ = false;
  const char * odom_error_ = "WAIT_ODOM";
  std::string last_stop_reason_;
  DwaCommand measured_{0.0, 0.0}, previous_{0.0, 0.0};
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME}, last_ros_time_{0, 0, RCL_ROS_TIME};
  Steady::time_point odom_received_, last_tick_, last_clock_progress_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  double tf_timeout_sec_;
  double goal_tolerance_;

  std::size_t max_path_points_;

  double goal_x_ = 0.0;
  double goal_y_ = 0.0;

  bool has_goal_ = false;
  bool goal_reached_ = false;
  int64_t goal_request_stamp_ = 0;
  rclcpp::Time goal_received_ros_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Path::ConstSharedPtr candidate_path_;

  std::unique_ptr<DwaTracker> tracker_;

  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;

  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace controller


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    rclcpp::spin(
      std::make_shared<controller::DwaTrackerNode>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(
      rclcpp::get_logger("dwa_controller"),
      "%s",
      ex.what());

    rclcpp::shutdown();

    return 1;
  }

  rclcpp::shutdown();

  return 0;
}
