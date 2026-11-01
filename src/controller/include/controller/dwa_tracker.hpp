// Copyright 2026 car_ws contributors
// SPDX-License-Identifier: Apache-2.0

#ifndef CONTROLLER__DWA_TRACKER_HPP_
#define CONTROLLER__DWA_TRACKER_HPP_

#include <cstddef>
#include <cstdint>
#include <limits>
#include <tuple>
#include <vector>

namespace controller
{

struct DwaPoint
{
  double x;
  double y;
};

struct DwaPose
{
  double x;
  double y;
  double yaw;
};

struct DwaCommand
{
  double v;
  double w;
};

struct DwaGrid
{
  std::size_t width = 0;
  std::size_t height = 0;

  double resolution = 0.0;

  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_yaw = 0.0;

  std::vector<std::int8_t> data;
};

struct DwaConfig
{
  // Velocity and acceleration limits.
  double max_linear = 0.10;
  double min_linear = 0.0;  // Legacy preference; reachable windows always allow zero.
  double max_angular = 0.35;
  double max_linear_accel = 0.20;
  double max_angular_accel = 0.60;
  double max_control_dt = 0.15;
  double velocity_response_time = 0.15;  // Actuator response allowance, seconds.
  double rotate_enter_angle = 0.60;
  double rotate_exit_angle = 0.35;

  double sim_time = 3.0;
  double sim_dt = 0.05;

  double heading_weight = 0.3;
  double dist_weight = 2.0;
  double vel_weight = 0.1;
  double path_weight = 0.7;
  double obs_weight = 0.15;
  double collision_penalty = 50.0;  // Legacy parameter; collisions are hard-rejected.
  double smooth_weight = 0.8;

  // 路径前视
  double min_lookahead = 0.50;
  double max_lookahead = 1.0;
  double lookahead_ratio = 0.50;

  // DWA采样
  int v_samples = 10;
  int w_samples = 20;

  // 路径搜索窗口
  int path_backward_points = 10;
  int path_forward_points = 50;
  double progress_search_distance = 1.0;

  // 障碍检查
  double robot_radius = 0.355;
  double safety_margin = 0.02;
  double preferred_clearance = 0.08;  // Steering preference, never replaces hard collision checks.
  int steering_samples = 36;

  // OccupancyGrid阈值
  int occupied_threshold = 50;

  // 最大路径点
  std::size_t max_path_points = 100000;
};

void validate_config(const DwaConfig & config);

double normalize_angle(double angle);

std::tuple<double, double, double> predict_pose(
  double x,
  double y,
  double yaw,
  double v,
  double w,
  double dt);

class DwaTracker
{
public:
  explicit DwaTracker(DwaConfig config);

  void clear_path();

  void set_path(const std::vector<DwaPoint> & path);

  bool has_path() const;

  void set_grid(const DwaGrid & grid);

  void clear_grid();

  bool has_grid() const;

  void set_obstacles(const std::vector<DwaPoint> & points);

  void set_goal(DwaPoint goal);

  void clear_goal();

  bool has_goal() const;

  DwaCommand compute(
    const DwaPose & pose, double dist_to_goal,
    const DwaCommand & measured, const DwaCommand & previous, double dt,
    double feedback_age = 0.0);

  const char * status() const {return status_;}

  std::size_t path_size() const;

  int last_closest_index() const;
  double progress() const {return progress_;}

private:
  int find_closest_path_index(double rx, double ry);

  DwaPoint get_lookahead_point(
    double rx,
    double ry,
    int closest_idx,
    double dist_to_goal);

  DwaPoint local_target(DwaPoint robot, DwaPoint path_target, bool & detouring);

  int build_obstacle_tree(std::size_t begin, std::size_t end);
  void obstacle_distance(int node, DwaPoint from, DwaPoint to, double & distance) const;

  bool world_to_grid(
    double wx,
    double wy,
    int & gx,
    int & gy) const;

  bool grid_cell_blocked(int gx, int gy) const;

  bool trajectory_collision(
    DwaPoint from, DwaPoint to, double curve_padding, double & clearance) const;

private:
  DwaConfig config_;

  std::vector<DwaPoint> path_;
  std::vector<double> path_lengths_;
  double progress_ = 0.0;

  DwaGrid grid_;
  bool has_grid_ = false;
  std::vector<DwaPoint> obstacles_;
  struct ObstacleNode
  {
    DwaPoint lo, hi;
    std::size_t begin, end;
    int left = -1, right = -1;
  };
  std::vector<ObstacleNode> obstacle_tree_;

  DwaPoint goal_{0.0, 0.0};
  bool has_goal_ = false;

  int last_closest_idx_ = 0;
  bool rotating_ = false;
  int avoidance_side_ = 0;  // Tie-breaking memory only, reset with a new path.
  const char * status_ = "WAIT_PATH";
};

}  // namespace controller

#endif  // CONTROLLER__DWA_TRACKER_HPP_
