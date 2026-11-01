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
      config.lookahead_ratio, config.rotate_enter_angle, config.rotate_exit_angle,
      config.robot_radius, config.safety_margin, config.preferred_clearance,
      config.progress_search_distance})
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
    config.path_forward_points <= 0 || config.progress_search_distance <= 0.0)
  {
    throw std::invalid_argument("Invalid path search window");
  }

  if (config.robot_radius <= 0.0 || config.safety_margin < 0.0 ||
    config.preferred_clearance < 0.0 || config.steering_samples < 4)
  {
    throw std::invalid_argument("Invalid robot envelope");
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
  if (std::abs(w) > 1e-9) {
    x += v / w * (std::sin(yaw + w * dt) - std::sin(yaw));
    y += v / w * (std::cos(yaw) - std::cos(yaw + w * dt));
  } else {
    x += v * std::cos(yaw) * dt;
    y += v * std::sin(yaw) * dt;
  }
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
  path_lengths_.clear();
  progress_ = 0.0;
  last_closest_idx_ = 0;
  rotating_ = false;
  avoidance_side_ = 0;
}


void DwaTracker::set_path(const std::vector<DwaPoint> & path)
{
  if (path.size() > config_.max_path_points) {
    throw std::invalid_argument("Path exceeds max_path_points");
  }

  if (path.size() == path_.size() && std::equal(
      path.begin(), path.end(), path_.begin(),
      [](DwaPoint a, DwaPoint b) {return a.x == b.x && a.y == b.y;}))
  {
    return;  // Repeated publication must not reset progress or the avoidance side.
  }

  clear_path();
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

  path_lengths_.assign(path_.size(), 0.0);
  for (std::size_t i = 1; i < path_.size(); ++i) {
    path_lengths_[i] = path_lengths_[i - 1] + point_distance(path_[i - 1], path_[i]);
  }

  last_closest_idx_ = 0;
  rotating_ = false;
  avoidance_side_ = 0;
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

void DwaTracker::set_obstacles(const std::vector<DwaPoint> & points)
{
  if (!std::all_of(points.begin(), points.end(), finite_point)) {
    throw std::invalid_argument("Non-finite obstacle point");
  }
  obstacles_ = points;
  obstacle_tree_.clear();
  if (!points.empty()) {
    obstacle_tree_.reserve(points.size());
    build_obstacle_tree(0, points.size());
  }
}

int DwaTracker::build_obstacle_tree(std::size_t begin, std::size_t end)
{
  DwaPoint lo = obstacles_[begin], hi = lo;
  for (std::size_t i = begin + 1; i < end; ++i) {
    lo.x = std::min(lo.x, obstacles_[i].x);
    lo.y = std::min(lo.y, obstacles_[i].y);
    hi.x = std::max(hi.x, obstacles_[i].x);
    hi.y = std::max(hi.y, obstacles_[i].y);
  }
  const int index = static_cast<int>(obstacle_tree_.size());
  obstacle_tree_.push_back({lo, hi, begin, end});
  if (end - begin > 8) {
    const auto middle = begin + (end - begin) / 2;
    const bool split_x = hi.x - lo.x > hi.y - lo.y;
    std::nth_element(
      obstacles_.begin() + begin, obstacles_.begin() + middle,
      obstacles_.begin() + end, [split_x](DwaPoint a, DwaPoint b) {
        return split_x ? a.x < b.x : a.y < b.y;
      });
    const int left = build_obstacle_tree(begin, middle);
    const int right = build_obstacle_tree(middle, end);
    obstacle_tree_[index].left = left;
    obstacle_tree_[index].right = right;
  }
  return index;
}

void DwaTracker::obstacle_distance(
  int index, DwaPoint from, DwaPoint to, double & distance) const
{
  const auto & node = obstacle_tree_[index];
  const DwaPoint middle{(from.x + to.x) / 2, (from.y + to.y) / 2};
  const double bound = std::hypot(
    middle.x - std::clamp(middle.x, node.lo.x, node.hi.x),
    middle.y - std::clamp(middle.y, node.lo.y, node.hi.y)) - point_distance(from, to) / 2;
  if (bound > distance) {
    return;
  }
  if (node.left < 0) {
    for (std::size_t i = node.begin; i < node.end; ++i) {
      distance = std::min(distance, point_to_segment_distance(obstacles_[i], from, to));
    }
    return;
  }
  const auto & left = obstacle_tree_[node.left];
  const auto & right = obstacle_tree_[node.right];
  const auto box_distance = [middle](const ObstacleNode & box) {
      return std::hypot(
        middle.x - std::clamp(middle.x, box.lo.x, box.hi.x),
        middle.y - std::clamp(middle.y, box.lo.y, box.hi.y));
    };
  if (box_distance(left) < box_distance(right)) {
    obstacle_distance(node.left, from, to, distance);
    obstacle_distance(node.right, from, to, distance);
  } else {
    obstacle_distance(node.right, from, to, distance);
    obstacle_distance(node.left, from, to, distance);
  }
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


int DwaTracker::find_closest_path_index(double rx, double ry)
{
  if (path_.size() < 2) {
    return 0;
  }
  double best_distance = std::numeric_limits<double>::infinity();
  double best_progress = progress_;
  const double limit = std::min(path_lengths_.back(), progress_ + config_.progress_search_distance);
  const int end = std::min(
    static_cast<int>(path_.size()) - 2,
    last_closest_idx_ + config_.path_forward_points);
  for (int i = last_closest_idx_; i <= end && path_lengths_[i] <= limit; ++i) {
    const auto a = path_[i], b = path_[i + 1];
    const double length = path_lengths_[i + 1] - path_lengths_[i];
    const double min_t = std::clamp((progress_ - path_lengths_[i]) / length, 0.0, 1.0);
    const double max_t = std::clamp((limit - path_lengths_[i]) / length, min_t, 1.0);
    const double t = std::clamp(
      ((rx - a.x) * (b.x - a.x) +
      (ry - a.y) * (b.y - a.y)) / (length * length), min_t, max_t);
    const double distance = std::hypot(
      rx - a.x - t * (b.x - a.x),
      ry - a.y - t * (b.y - a.y));
    if (distance < best_distance - 1e-9) {
      best_distance = distance;
      best_progress = path_lengths_[i] + t * length;
    }
  }
  progress_ = std::max(progress_, best_progress);
  return std::min(
    static_cast<int>(path_.size()) - 1,
    static_cast<int>(std::upper_bound(path_lengths_.begin(), path_lengths_.end(), progress_) -
    path_lengths_.begin()) - 1);
}

DwaPoint DwaTracker::get_lookahead_point(
  double, double, int, double dist_to_goal)
{
  const double target_progress = std::min(
    path_lengths_.back(), progress_ + std::clamp(
      dist_to_goal * config_.lookahead_ratio, config_.min_lookahead, config_.max_lookahead));
  auto it = std::upper_bound(path_lengths_.begin(), path_lengths_.end(), target_progress);
  if (it == path_lengths_.end()) {
    return path_.back();
  }
  const std::size_t next = std::distance(path_lengths_.begin(), it);
  const double t = (target_progress - path_lengths_[next - 1]) /
    (path_lengths_[next] - path_lengths_[next - 1]);
  return {path_[next - 1].x + t * (path_[next].x - path_[next - 1].x),
    path_[next - 1].y + t * (path_[next].y - path_[next - 1].y)};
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
  DwaPoint from, DwaPoint to, double curve_padding, double & clearance) const
{
  // Test the swept circular envelope against scan points, including between ticks.
  const double radius = config_.robot_radius + config_.safety_margin + curve_padding;
  if (!obstacle_tree_.empty()) {
    double distance = std::numeric_limits<double>::infinity();
    obstacle_distance(0, from, to, distance);
    const double gap = distance - radius;
    clearance = std::min(clearance, gap);
    if (gap <= 0.0) {
      return true;
    }
  }
  // The static grid ALREADY includes the robot envelope. No second hard inflation.
  // Transform the chord into grid coordinates and test every intersected cell.
  const double c = std::cos(grid_.origin_yaw), s = std::sin(grid_.origin_yaw);
  const auto local = [&](DwaPoint p) {
      const double x = p.x - grid_.origin_x, y = p.y - grid_.origin_y;
      return DwaPoint{(c * x + s * y) / grid_.resolution,
      (-s * x + c * y) / grid_.resolution};
    };
  from = local(from);
  to = local(to);
  const double pad = curve_padding / grid_.resolution;
  const int x0 = static_cast<int>(std::floor(std::min(from.x, to.x) - pad));
  const int x1 = static_cast<int>(std::floor(std::max(from.x, to.x) + pad));
  const int y0 = static_cast<int>(std::floor(std::min(from.y, to.y) - pad));
  const int y1 = static_cast<int>(std::floor(std::max(from.y, to.y) + pad));
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      if (!grid_cell_blocked(x, y)) {
        continue;
      }
      double enter = 0.0, leave = 1.0;
      const auto slab = [&](double start, double delta, double lo, double hi) {
          if (std::abs(delta) < 1e-12) {
            return start >= lo && start <= hi;
          }
          double a = (lo - start) / delta, b = (hi - start) / delta;
          if (a > b) {std::swap(a, b);}
          enter = std::max(enter, a);
          leave = std::min(leave, b);
          return enter <= leave;
        };
      if (slab(from.x, to.x - from.x, x - pad, x + 1 + pad) &&
        slab(from.y, to.y - from.y, y - pad, y + 1 + pad))
      {
        return true;
      }
    }
  }
  return false;
}


DwaPoint DwaTracker::local_target(DwaPoint robot, DwaPoint path_target, bool & detouring)
{
  double clearance = std::numeric_limits<double>::infinity();
  detouring = trajectory_collision(robot, path_target, 0.0, clearance) ||
    clearance < config_.preferred_clearance;
  if (!detouring) {
    return path_target;
  }
  // A blocked carrot can make a short-horizon DWA stop forever. Select a visible
  // local reference beside it; the global path and final goal remain unchanged.
  // This is a bounded steering search, with one side preference to resolve ties.
  const double heading = std::atan2(path_target.y - robot.y, path_target.x - robot.x);
  const double length = std::max(config_.min_lookahead, point_distance(robot, path_target));
  double initial_gap = std::numeric_limits<double>::infinity();
  trajectory_collision(robot, robot, 0.0, initial_gap);
  const double preferred_gap = std::max(
    0.0,
    std::min(config_.preferred_clearance, initial_gap - 1e-6));
  double best_cost = std::numeric_limits<double>::infinity();
  DwaPoint best = path_target;
  int selected_side = 0;
  for (int i = -config_.steering_samples; i <= config_.steering_samples; ++i) {
    const double angle = (kPi / 2.0) * i / config_.steering_samples;
    DwaPoint candidate{robot.x + length * std::cos(heading + angle),
      robot.y + length * std::sin(heading + angle)};
    double gap = std::numeric_limits<double>::infinity();
    if (trajectory_collision(robot, candidate, 0.0, gap) ||
      gap < preferred_gap)
    {
      continue;
    }
    const int side = i < 0 ? -1 : 1;
    const double switch_cost = avoidance_side_ != 0 && side != avoidance_side_ ? length : 0.0;
    const double cost = point_distance(candidate, path_target) + switch_cost;
    if (cost < best_cost) {
      best_cost = cost;
      best = candidate;
      selected_side = side;
    }
  }
  if (selected_side != 0) {
    avoidance_side_ = selected_side;
  }
  return best;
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
  bool detouring = false;
  const auto target = local_target(
    {pose.x, pose.y},
    get_lookahead_point(pose.x, pose.y, closest_idx, dist_to_goal), detouring);
  // Fix the heading reference during this rollout: looking back from an endpoint
  // beyond the carrot makes the original heading score flip by pi.
  const double target_heading = std::atan2(target.y - pose.y, target.x - pose.x);
  const double heading_error = std::abs(normalize_angle(target_heading - pose.yaw));
  if (!detouring && heading_error > config_.rotate_enter_angle) {
    rotating_ = true;
  } else if (detouring || heading_error < config_.rotate_exit_angle) {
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
  const int lo = closest_idx;
  const int hi = std::min(
    static_cast<int>(path_.size()) - 1,
    closest_idx + config_.path_forward_points);
  double best_score = -std::numeric_limits<double>::infinity();
  status_ = "NO_VALID_TRAJECTORY";

  for (double v : velocities) {
    for (double w : rotations) {
      double x = pose.x, y = pose.y, yaw = pose.yaw;
      double sim_v = measured.v, sim_w = measured.w;
      double path_cost = 0.0;
      double clearance = std::numeric_limits<double>::infinity();
      bool collision = false;
      int steps = 0;
      collision = trajectory_collision({x, y}, {x, y}, 0.0, clearance);
      for (double t = 0.0; t < config_.sim_time && !collision; ) {
        const double h = std::min(config_.sim_dt, config_.sim_time - t);
        const double old_v = sim_v, old_w = sim_w;
        sim_v = approach(sim_v, v, config_.max_linear_accel * h);
        sim_w = approach(sim_w, w, config_.max_angular_accel * h);
        const DwaPoint from{x, y};
        std::tie(x, y, yaw) = predict_pose(
          x, y, yaw, (old_v + sim_v) / 2.0, (old_w + sim_w) / 2.0, h);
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
        collision = trajectory_collision(
          from, {x, y},
          std::max(std::abs(old_v), std::abs(sim_v)) *
          std::max(std::abs(old_w), std::abs(sim_w)) * h * h / 8.0, clearance);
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
        const double curve_padding = std::abs(sim_v * sim_w) * h * h / 8.0;
        const DwaPoint from{x, y};
        std::tie(x, y, yaw) = predict_pose(
          x, y, yaw, (sim_v + next_v) / 2.0, (sim_w + next_w) / 2.0, h);
        sim_v = next_v;
        sim_w = next_w;
        collision = trajectory_collision(
          from, {x, y},
          curve_padding, clearance);
        t += h;
      }
      if (collision) {
        continue;
      }
      const double obs_cost = std::isfinite(clearance) ? 1.0 / (0.1 + clearance) : 0.0;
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
