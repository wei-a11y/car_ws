// Copyright 2026 car_ws contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTROLLER__SCAN_OBSTACLES_HPP_
#define CONTROLLER__SCAN_OBSTACLES_HPP_

#include <chrono>
#include <string>
#include <utility>
#include <vector>

#include "controller/dwa_tracker.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace controller
{
// One pending message plus one valid snapshot. Failed TF never refreshes its age.
class ScanObstacles
{
public:
  using Steady = std::chrono::steady_clock;
  explicit ScanObstacles(std::string frame, double ignore_radius = 0.0);
  void receive(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);
  bool refresh(
    tf2_ros::Buffer & buffer, const rclcpp::Time & now,
    double timeout, double future_tolerance);
  bool fresh(const rclcpp::Time & now, double timeout, double future_tolerance) const;
  void clear();
  const std::vector<DwaPoint> & points() const {return points_;}
  const builtin_interfaces::msg::Time & stamp() const {return stamp_;}

private:
  std::string frame_;
  double ignore_radius_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr pending_;
  Steady::time_point pending_received_, received_;
  builtin_interfaces::msg::Time stamp_;
  bool valid_ = false;
  std::vector<DwaPoint> points_;
};
}  // namespace controller
#endif  // CONTROLLER__SCAN_OBSTACLES_HPP_
