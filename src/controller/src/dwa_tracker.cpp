// Copyright 2026 car_ws contributors
// SPDX-License-Identifier: Apache-2.0

#include "controller/dwa_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace controller
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

bool finite_point(const DwaPoint & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y);
}

double point_distance(const DwaPoint & a, const DwaPoint & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

double point_to_segment_distance(
  const DwaPoint & p,
  const DwaPoint & a,
  const DwaPoint & b)
{
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;

  const double apx = p.x - a.x;
  const double apy = p.y - a.y;

  const double ab_squared =
    abx * abx + aby * aby;

  // 线段退化为一个点
  if (ab_squared < 1e-12) {
    return std::hypot(
      p.x - a.x,
      p.y - a.y);
  }

  // 计算 p 在线段 ab 上的投影比例
  const double t = std::clamp(
    (apx * abx + apy * aby) / ab_squared,
    0.0,
    1.0);

  const double nearest_x = a.x + t * abx;
  const double nearest_y = a.y + t * aby;

  return std::hypot(
    p.x - nearest_x,
    p.y - nearest_y);
}

double normalize_angle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }

  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }

  return angle;
}


void validate_config(const DwaConfig & config)
{
  for (double value : {
      config.max_linear, config.min_linear, config.max_angular,
      config.max_linear_accel, config.max_angular_accel, config.max_control_dt,
      config.velocity_response_time,
      config.sim_time, config.sim_dt, config.heading_weight, config.dist_weight,
      config.vel_weight, config.path_weight, config.obs_weight, config.collision_penalty,
      config.smooth_weight, config.min_lookahead, config.max_lookahead,
      config.lookahead_ratio, config.rotate_enter_angle, config.rotate_exit_angle})
  {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("DWA numeric parameters must be finite");
    }
  }
  if (config.max_linear_accel <= 0.0 || config.max_angular_accel <= 0.0 ||
    config.max_control_dt <= 0.0 || config.velocity_response_time < 0.0 ||
    config.rotate_exit_angle <= 0.0 ||
    config.rotate_enter_angle <= config.rotate_exit_angle || config.rotate_enter_angle > kPi)
  {
    throw std::invalid_argument("Invalid DWA acceleration, period or alignment limits");
  }

  if (config.max_linear <= 0.0 ||
    config.min_linear < 0.0 ||
    config.max_linear < config.min_linear ||
    config.max_angular <= 0.0)
  {
    throw std::invalid_argument("Invalid DWA velocity limits");
  }

  if (config.sim_time <= 0.0 || config.sim_dt <= 0.0) {
    throw std::invalid_argument("Invalid DWA simulation parameters");
  }

  if (config.heading_weight < 0.0 ||
    config.dist_weight < 0.0 ||
    config.vel_weight < 0.0 ||
    config.path_weight < 0.0 ||
    config.obs_weight < 0.0 ||
    config.collision_penalty < 0.0 || config.smooth_weight < 0.0)
  {
    throw std::invalid_argument("DWA weights must be nonnegative");
  }

  if (config.min_lookahead <= 0.0 ||
    config.max_lookahead < config.min_lookahead ||
    config.lookahead_ratio <= 0.0)
  {
    throw std::invalid_argument("Invalid lookahead parameters");
  }

  if (config.v_samples <= 0 || config.w_samples <= 0) {
    throw std::invalid_argument("DWA sample counts must be positive");
  }

  if (config.path_backward_points < 0 ||
    config.path_forward_points < 0)
  {
    throw std::invalid_argument("Invalid path search window");
  }

  if (config.obstacle_check_radius_cells < 0) {
    throw std::invalid_argument("Invalid obstacle check radius");
  }

  if (config.occupied_threshold < 0 ||
    config.occupied_threshold > 100)
  {
    throw std::invalid_argument("Invalid occupancy threshold");
  }

  if (config.max_path_points == 0) {
    throw std::invalid_argument("max_path_points must be positive");
  }
}


std::tuple<double, double, double> predict_pose(
  double x,
  double y,
  double yaw,
  double v,
  double w,
  double dt)
{
  x += v * std::cos(yaw) * dt;
  y += v * std::sin(yaw) * dt;
  yaw += w * dt;

  return {x, y, yaw};
}


DwaTracker::DwaTracker(DwaConfig config)
: config_(config)
{
  validate_config(config_);
}


void DwaTracker::clear_path()
{
  path_.clear();
  last_closest_idx_ = 0;
  rotating_ = false;
}


void DwaTracker::set_path(const std::vector<DwaPoint> & path)
{
  if (path.size() > config_.max_path_points) {
    throw std::invalid_argument("Path exceeds max_path_points");
  }

  path_.clear();
  path_.reserve(path.size());

  for (const auto & point : path) {
    if (!finite_point(point)) {
      throw std::invalid_argument("Path contains non-finite point");
    }

    if (!path_.empty()) {
      if (point.x == path_.back().x &&
        point.y == path_.back().y)
      {
        continue;
      }
    }

    path_.push_back(point);
  }

  last_closest_idx_ = 0;
  rotating_ = false;
}


bool DwaTracker::has_path() const
{
  return !path_.empty();
}


void DwaTracker::set_grid(const DwaGrid & grid)
{
  if (grid.width == 0 ||
    grid.height == 0 ||
    grid.data.size() != grid.width * grid.height ||
    !std::isfinite(grid.resolution) ||
    grid.resolution <= 0.0 ||
    !std::isfinite(grid.origin_x) ||
    !std::isfinite(grid.origin_y) ||
    !std::isfinite(grid.origin_yaw))
  {
    throw std::invalid_argument("Invalid DWA occupancy grid");
  }

  grid_ = grid;
  has_grid_ = true;
}


void DwaTracker::clear_grid()
{
  grid_ = DwaGrid{};
  has_grid_ = false;
}


bool DwaTracker::has_grid() const
{
  return has_grid_;
}


void DwaTracker::set_goal(DwaPoint goal)
{
  if (!finite_point(goal)) {
    throw std::invalid_argument("Invalid DWA goal");
  }

  goal_ = goal;
  has_goal_ = true;
}


void DwaTracker::clear_goal()
{
  has_goal_ = false;
}


bool DwaTracker::has_goal() const
{
  return has_goal_;
}


std::size_t DwaTracker::path_size() const
{
  return path_.size();
}


int DwaTracker::last_closest_index() const
{
  return last_closest_idx_;
}


int DwaTracker::find_closest_path_index(
  double rx,
  double ry)
{
  if (path_.empty()) {
    return 0;
  }

  const int start =
    std::max(0, last_closest_idx_ - 5);

  int closest_idx = start;

  double min_dist =
    std::numeric_limits<double>::max();

  for (std::size_t i = static_cast<std::size_t>(start);
    i < path_.size(); ++i)
  {
    const double dx = path_[i].x - rx;
    const double dy = path_[i].y - ry;

    const double d = std::hypot(dx, dy);

    if (d < min_dist) {
      min_dist = d;
      closest_idx = static_cast<int>(i);
    }
  }

  return closest_idx;
}


DwaPoint DwaTracker::get_lookahead_point(
  double rx,
  double ry,
  int closest_idx,
  double dist_to_goal)
{
  if (path_.size() == 1) {
    return path_.front();
  }
  double remaining = std::clamp(
    dist_to_goal * config_.lookahead_ratio, config_.min_lookahead, config_.max_lookahead);

  // Project onto a neighboring segment, then advance along arc length. Testing
  // Euclidean distance to the nearest vertex can select a point behind the robot.
  const int first = std::max(0, closest_idx - 1);
  const int last = std::min(static_cast<int>(path_.size()) - 2, closest_idx);
  double best_distance = std::numeric_limits<double>::infinity();
  int segment = first;
  DwaPoint projected = path_[first];
  for (int i = first; i <= last; ++i) {
    const auto & a = path_[i];
    const auto & b = path_[i + 1];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length_squared = dx * dx + dy * dy;
    const double t = length_squared > 0.0 ? std::clamp(
      ((rx - a.x) * dx + (ry - a.y) * dy) / length_squared, 0.0, 1.0) : 0.0;
    const DwaPoint candidate{a.x + t * dx, a.y + t * dy};
    const double distance = std::hypot(rx - candidate.x, ry - candidate.y);
    if (distance <= best_distance) {
      best_distance = distance;
      projected = candidate;
      segment = i;
    }
  }
  for (std::size_t i = segment + 1; i < path_.size(); ++i) {
    const double length = point_distance(projected, path_[i]);
    if (length >= remaining && length > 0.0) {
      const double ratio = remaining / length;
      return {projected.x + ratio * (path_[i].x - projected.x),
        projected.y + ratio * (path_[i].y - projected.y)};
    }
    remaining -= length;
    projected = path_[i];
  }
  return path_.back();
}


bool DwaTracker::world_to_grid(
  double wx,
  double wy,
  int & gx,
  int & gy) const
{
  if (!has_grid_) {
    return false;
  }

  const double dx = wx - grid_.origin_x;
  const double dy = wy - grid_.origin_y;

  const double c = std::cos(grid_.origin_yaw);
  const double s = std::sin(grid_.origin_yaw);

  const double local_x =
    c * dx + s * dy;

  const double local_y =
    -s * dx + c * dy;

  gx = static_cast<int>(
    std::floor(local_x / grid_.resolution));

  gy = static_cast<int>(
    std::floor(local_y / grid_.resolution));

  return gx >= 0 &&
         gy >= 0 &&
         gx < static_cast<int>(grid_.width) &&
         gy < static_cast<int>(grid_.height);
}


bool DwaTracker::grid_cell_blocked(
  int gx,
  int gy) const
{
  if (!has_grid_) {
    return true;
  }

  if (gx < 0 ||
    gy < 0 ||
    gx >= static_cast<int>(grid_.width) ||
    gy >= static_cast<int>(grid_.height))
  {
    return true;
  }

  const auto value =
    grid_.data[
    static_cast<std::size_t>(gy) * grid_.width +
    static_cast<std::size_t>(gx)];

  // 你的原算法：
  //
  // if (val < 0 || val > 50)
  //
  // 都认为碰撞。
  return value < 0 ||
         value > config_.occupied_threshold;
}


bool DwaTracker::trajectory_collision(
  double x,
  double y,
  bool & collision,
  double & obs_cost) const
{
  int gx;
  int gy;

  if (!world_to_grid(x, y, gx, gy)) {
    collision = true;
    obs_cost += 1.0;
    return true;
  }

  for (int ddy = -config_.obstacle_check_radius_cells;
    ddy <= config_.obstacle_check_radius_cells; ++ddy)
  {
    for (int ddx = -config_.obstacle_check_radius_cells;
      ddx <= config_.obstacle_check_radius_cells; ++ddx)
    {
      const int nx = gx + ddx;
      const int ny = gy + ddy;

      if (nx < 0 ||
        ny < 0 ||
        nx >= static_cast<int>(grid_.width) ||
        ny >= static_cast<int>(grid_.height))
      {
        collision = true;
        obs_cost += 1.0;
        continue;
      }

      const auto value =
        grid_.data[
        static_cast<std::size_t>(ny) * grid_.width +
        static_cast<std::size_t>(nx)];

      if (value < 0 ||
        value > config_.occupied_threshold)
      {
        collision = true;
        obs_cost += 1.0;
      }
    }
  }

  return collision;
}


DwaCommand DwaTracker::compute(
  const DwaPose & pose, double dist_to_goal,
  const DwaCommand & measured, const DwaCommand & previous, double dt, double feedback_age)
{
  DwaCommand best_cmd{0.0, 0.0};
  status_ = "INVALID_INPUT";
  for (double value : {pose.x, pose.y, pose.yaw, dist_to_goal,
      measured.v, measured.w, previous.v, previous.w, dt, feedback_age})
  {
    if (!std::isfinite(value)) {
      return best_cmd;
    }
  }
  if (dt <= 0.0 || dt > config_.max_control_dt || dist_to_goal < 0.0 ||
    feedback_age < 0.0)
  {
    return best_cmd;
  }
  if (path_.empty()) {
    status_ = "WAIT_PATH";
    return best_cmd;
  }
  if (!has_grid_) {
    status_ = "WAIT_GRID";
    return best_cmd;
  }

  const int closest_idx = find_closest_path_index(pose.x, pose.y);
  last_closest_idx_ = closest_idx;
  const auto target = get_lookahead_point(pose.x, pose.y, closest_idx, dist_to_goal);
  // Fix the heading reference during this rollout: looking back from an endpoint
  // beyond the carrot makes the original heading score flip by pi.
  const double target_heading = std::atan2(target.y - pose.y, target.x - pose.x);
  const double heading_error = std::abs(normalize_angle(target_heading - pose.yaw));
  if (heading_error > config_.rotate_enter_angle) {
    rotating_ = true;
  } else if (heading_error < config_.rotate_exit_angle) {
    rotating_ = false;
  }

  // Command slew uses the control period. Measured velocity describes an older
  // sample, so its reachable target window also includes feedback and actuator
  // response time. Treating both windows as simultaneous caused emergency zeros.
  const double response_dt = dt + feedback_age + config_.velocity_response_time;
  const auto window = [dt, response_dt](double actual, double last, double acceleration,
      double minimum, double maximum) {
      const double command_lo = std::max(minimum, last - acceleration * dt);
      const double command_hi = std::min(maximum, last + acceleration * dt);
      const double actual_lo = std::max(minimum, actual - acceleration * response_dt);
      const double actual_hi = std::min(maximum, actual + acceleration * response_dt);
      double lo = std::max(command_lo, actual_lo);
      double hi = std::min(command_hi, actual_hi);
      if (lo > hi) {
        // Tracking mismatch: move toward the measured velocity with bounded slew.
        // An empty intersection is not an obstacle or an input watchdog failure.
        const double recovery = std::clamp(
          std::clamp(actual, minimum, maximum), command_lo, command_hi);
        lo = hi = recovery;
      }
      return std::pair<double, double>{lo, hi};
    };
  if (previous.v < 0.0 || previous.v > config_.max_linear ||
    std::abs(previous.w) > config_.max_angular)
  {
    return best_cmd;
  }
  const auto linear_window = window(
    measured.v, previous.v, config_.max_linear_accel, 0.0, config_.max_linear);
  const auto angular_window = window(
    measured.w, previous.w, config_.max_angular_accel, -config_.max_angular, config_.max_angular);
  const double v_lo = linear_window.first;
  double v_hi = linear_window.second;
  const double w_lo = angular_window.first;
  const double w_hi = angular_window.second;
  if (rotating_) {
    v_hi = v_lo;  // Reachable deceleration before rotating, never an abrupt v=0.
  }

  const auto samples = [](double lo, double hi, int intervals, double actual, double last) {
      std::vector<double> result;
      for (int i = 0; i <= intervals; ++i) {
        result.push_back(lo + (hi - lo) * i / intervals);
      }
      for (double value : {0.0, actual, last}) {
        if (value >= lo && value <= hi) {
          result.push_back(value);
        }
      }
      std::sort(result.begin(), result.end());
      result.erase(std::unique(result.begin(), result.end()), result.end());
      // Stable commands win exact score ties, rather than always turning left.
      std::stable_sort(
        result.begin(), result.end(), [last](double a, double b) {
          return std::abs(a - last) < std::abs(b - last);
        });
      return result;
    };
  const auto velocities = samples(v_lo, v_hi, config_.v_samples, measured.v, previous.v);
  const auto rotations = samples(w_lo, w_hi, config_.w_samples, measured.w, previous.w);
  const auto approach = [](double current, double target_value, double step) {
      return current + std::clamp(target_value - current, -step, step);
    };
  const int lo = std::max(0, closest_idx - config_.path_backward_points);
  const int hi = std::min(
    static_cast<int>(path_.size()) - 1,
    closest_idx + config_.path_forward_points);
  double best_score = -std::numeric_limits<double>::infinity();
  status_ = "NO_VALID_TRAJECTORY";

  for (double v : velocities) {
    for (double w : rotations) {
      double x = pose.x, y = pose.y, yaw = pose.yaw;
      double sim_v = measured.v, sim_w = measured.w;
      double path_cost = 0.0, obs_cost = 0.0;
      bool collision = false;
      int steps = 0;
      trajectory_collision(x, y, collision, obs_cost);
      for (double t = 0.0; t < config_.sim_time && !collision; ) {
        const double h = std::min(config_.sim_dt, config_.sim_time - t);
        sim_v = approach(sim_v, v, config_.max_linear_accel * h);
        sim_w = approach(sim_w, w, config_.max_angular_accel * h);
        std::tie(x, y, yaw) = predict_pose(x, y, yaw, sim_v, sim_w, h);
        double min_distance = std::numeric_limits<double>::infinity();
        if (lo == hi) {
          min_distance = point_distance({x, y}, path_[lo]);
        } else {
          for (int i = lo; i < hi; ++i) {
            min_distance = std::min(
              min_distance,
              point_to_segment_distance({x, y}, path_[i], path_[i + 1]));
          }
        }
        path_cost += min_distance;
        ++steps;
        trajectory_collision(x, y, collision, obs_cost);
        t += h;
      }
      if (collision) {
        continue;
      }
      path_cost /= steps;
      const double distance = std::hypot(target.x - x, target.y - y);
      const double heading = std::abs(normalize_angle(target_heading - yaw));

      // Reject candidates whose subsequent acceleration-limited stop collides.
      // This remains a discretized check against the existing inflated grid.
      const double stop_time = std::max(
        std::abs(sim_v) / config_.max_linear_accel,
        std::abs(sim_w) / config_.max_angular_accel);
      for (double t = 0.0; t < stop_time && !collision; ) {
        const double h = std::min(config_.sim_dt, stop_time - t);
        const double next_v = approach(sim_v, 0.0, config_.max_linear_accel * h);
        const double next_w = approach(sim_w, 0.0, config_.max_angular_accel * h);
        std::tie(x, y, yaw) = predict_pose(
          x, y, yaw, (sim_v + next_v) / 2.0, (sim_w + next_w) / 2.0, h);
        sim_v = next_v;
        sim_w = next_w;
        trajectory_collision(x, y, collision, obs_cost);
        t += h;
      }
      if (collision) {
        continue;
      }
      const double delta_v = (v - previous.v) / config_.max_linear;
      const double delta_w = (w - previous.w) / config_.max_angular;
      const double score = -config_.heading_weight * heading -
        config_.dist_weight * distance - config_.path_weight * path_cost -
        config_.obs_weight * obs_cost + config_.vel_weight * v -
        config_.smooth_weight * (delta_v * delta_v + delta_w * delta_w);
      if (score > best_score) {
        best_score = score;
        best_cmd = {v, w};
        status_ = "READY";
      }
    }
  }
  return best_cmd;
}

}  // namespace controller
