// Copyright 2026 car_ws contributors
// SPDX-License-Identifier: Apache-2.0
#include "controller/scan_obstacles.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace controller
{
namespace
{
int64_t nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}
}  // namespace

ScanObstacles::ScanObstacles(std::string frame, double ignore_radius)
: frame_(std::move(frame)), ignore_radius_(ignore_radius)
{
  if (!std::isfinite(ignore_radius_) || ignore_radius_ < 0.0) {
    throw std::invalid_argument("Scan ignore radius must be finite and nonnegative");
  }
}

void ScanObstacles::receive(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
{
  // Duplicate/out-of-order packets cannot roll back the cache or renew a watchdog.
  if (nanoseconds(scan->header.stamp) <= nanoseconds(stamp_) ||
    (pending_ && nanoseconds(scan->header.stamp) <= nanoseconds(pending_->header.stamp)))
  {
    return;
  }
  pending_ = std::move(scan);
  pending_received_ = Steady::now();
}

void ScanObstacles::clear()
{
  pending_.reset();
  valid_ = false;
  stamp_ = builtin_interfaces::msg::Time{};
  points_.clear();
}

bool ScanObstacles::fresh(
  const rclcpp::Time & now, double timeout, double future_tolerance) const
{
  const double age = (now.nanoseconds() - nanoseconds(stamp_)) * 1e-9;
  return valid_ && now.nanoseconds() > 0 && age >= -future_tolerance && age <= timeout &&
         std::chrono::duration<double>(Steady::now() - received_).count() <= timeout;
}

bool ScanObstacles::refresh(
  tf2_ros::Buffer & buffer, const rclcpp::Time & now,
  double timeout, double future_tolerance)
{
  if (!pending_) {
    return false;
  }
  const auto & scan = *pending_;
  const double age = (now.nanoseconds() - nanoseconds(scan.header.stamp)) * 1e-9;
  if (scan.header.frame_id.empty() || scan.header.stamp.sec < 0 ||
    scan.header.stamp.nanosec >= 1000000000U || nanoseconds(scan.header.stamp) <= 0 ||
    age < -future_tolerance || age > timeout ||
    std::chrono::duration<double>(Steady::now() - pending_received_).count() > timeout ||
    scan.ranges.empty() || !std::isfinite(scan.angle_min) ||
    !std::isfinite(scan.angle_max) || !std::isfinite(scan.angle_increment) ||
    scan.angle_increment <= 0.0 || !std::isfinite(scan.range_min) ||
    !std::isfinite(scan.range_max) || scan.range_min < 0.0 || scan.range_max <= scan.range_min ||
    ignore_radius_ >= scan.range_max ||
    std::abs(
      scan.angle_min + (scan.ranges.size() - 1) * scan.angle_increment -
      scan.angle_max) > 1e-4)
  {
    pending_.reset();
    return false;
  }
  tf2::Transform transform;
  try {
    // Never TimePointZero: use the acquisition stamp, retry without blocking the timer.
    const auto msg = buffer.lookupTransform(
      frame_, scan.header.frame_id,
      rclcpp::Time(scan.header.stamp, now.get_clock_type()),
      rclcpp::Duration::from_seconds(0.0));
    const auto & q = msg.transform.rotation;
    const auto & t = msg.transform.translation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3 ||
      !std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z))
    {
      pending_.reset();
      return false;
    }
    tf2::fromMsg(msg.transform, transform);
  } catch (const tf2::TransformException &) {
    return false;
  }
  std::vector<DwaPoint> points;
  points.reserve(scan.ranges.size());
  bool usable = false;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (std::isinf(range) && range > 0.0) {
      usable = true;  // +Inf is a no-return, never an obstacle at infinity.
      continue;
    }
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
      continue;
    }
    usable = true;
    // Apply the operator-selected radius at the LiDAR origin, before TF.
    // Compare in LaserScan's float precision so the cutoff itself is included.
    if (ignore_radius_ > 0.0 && range <= static_cast<float>(ignore_radius_)) {
      continue;
    }
    const double angle = scan.angle_min + i * scan.angle_increment;
    const auto point = transform * tf2::Vector3(
      range * std::cos(angle),
      range * std::sin(angle), 0.0);
    points.push_back({point.x(), point.y()});
  }
  if (usable) {
    points_ = std::move(points);
    stamp_ = scan.header.stamp;
    received_ = pending_received_;
    valid_ = true;
  }
  pending_.reset();
  return usable;
}
}  // namespace controller
