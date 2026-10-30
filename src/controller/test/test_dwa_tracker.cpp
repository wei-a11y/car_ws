// Copyright 2026 car_ws contributors
// SPDX-License-Identifier: Apache-2.0
#include "controller/dwa_tracker.hpp"

#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>

#include "gtest/gtest.h"

namespace
{
using controller::DwaCommand;
using controller::DwaConfig;
using controller::DwaGrid;
using controller::DwaTracker;

DwaGrid free_grid()
{
  DwaGrid grid;
  grid.width = grid.height = 200;
  grid.resolution = 0.05;
  grid.origin_x = grid.origin_y = -2.0;
  grid.data.assign(grid.width * grid.height, 0);
  return grid;
}

void prepare(DwaTracker & tracker)
{
  tracker.set_grid(free_grid());
  tracker.set_path({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
}

TEST(DwaTracker, StartsFromRestWithinAccelerationLimits)
{
  DwaTracker tracker{DwaConfig{}};
  prepare(tracker);
  const auto cmd = tracker.compute({0.0, 0.0, 0.0}, 2.0, {0.0, 0.0}, {0.0, 0.0}, 0.05);
  EXPECT_STREQ(tracker.status(), "READY");
  EXPECT_GT(cmd.v, 0.0);
  EXPECT_LE(cmd.v, 0.010001);
  EXPECT_DOUBLE_EQ(cmd.w, 0.0);
}

TEST(DwaTracker, TurnReversalCannotJumpAcrossWindow)
{
  DwaConfig cfg;
  DwaTracker tracker{cfg};
  prepare(tracker);
  const auto cmd = tracker.compute({0.0, 0.0, 0.5}, 2.0, {0.04, 0.3}, {0.04, 0.3}, 0.05);
  EXPECT_STREQ(tracker.status(), "READY");
  EXPECT_GE(cmd.w, 0.27 - 1e-9);
  EXPECT_LE(cmd.w, 0.33 + 1e-9);
  EXPECT_LE(std::abs(cmd.v - 0.04), 0.010001);
}

TEST(DwaTracker, AcceleratesAcrossSuccessiveFeedbackUpdates)
{
  DwaConfig cfg;
  DwaTracker tracker{cfg};
  prepare(tracker);
  DwaCommand previous{0.0, 0.0};
  for (int i = 0; i < 15; ++i) {
    const auto cmd = tracker.compute({0.0, 0.0, 0.0}, 2.0, previous, previous, 0.05);
    ASSERT_STREQ(tracker.status(), "READY");
    EXPECT_LE(std::abs(cmd.v - previous.v), cfg.max_linear_accel * 0.05 + 1e-9);
    EXPECT_LE(std::abs(cmd.w - previous.w), cfg.max_angular_accel * 0.05 + 1e-9);
    previous = cmd;
  }
  EXPECT_GT(previous.v, 0.05);
}

TEST(DwaTracker, AlignmentDeceleratesInsteadOfInstantlyStopping)
{
  DwaTracker tracker{DwaConfig{}};
  prepare(tracker);
  const auto cmd = tracker.compute({0.0, 0.0, 1.0}, 2.0, {0.08, 0.0}, {0.08, 0.0}, 0.05);
  EXPECT_STREQ(tracker.status(), "READY");
  EXPECT_NEAR(cmd.v, 0.07, 1e-9);
}

TEST(DwaTracker, FeedbackMismatchRecoversWithBoundedDecelerationAndRejectsBadInputs)
{
  DwaTracker tracker{DwaConfig{}};
  prepare(tracker);
  auto cmd = tracker.compute({0.0, 0.0, 0.0}, 2.0, {0.0, 0.0}, {0.1, 0.0}, 0.05);
  EXPECT_STREQ(tracker.status(), "READY");
  EXPECT_NEAR(cmd.v, 0.09, 1e-9);
  for (double dt : {0.0, -0.1, 0.5, std::numeric_limits<double>::quiet_NaN()}) {
    cmd = tracker.compute({0.0, 0.0, 0.0}, 2.0, {0.0, 0.0}, {0.0, 0.0}, dt);
    EXPECT_STREQ(tracker.status(), "INVALID_INPUT");
    EXPECT_DOUBLE_EQ(cmd.v, 0.0);
    EXPECT_DOUBLE_EQ(cmd.w, 0.0);
  }
}

TEST(DwaTracker, AllCollidingCandidatesProduceZeroEvenWithZeroPenalty)
{
  DwaConfig cfg;
  cfg.collision_penalty = 0.0;
  DwaTracker tracker{cfg};
  prepare(tracker);
  auto grid = free_grid();
  grid.data.assign(grid.data.size(), 100);
  tracker.set_grid(grid);
  const auto cmd = tracker.compute({0.0, 0.0, 0.0}, 2.0, {0.0, 0.0}, {0.0, 0.0}, 0.05);
  EXPECT_STREQ(tracker.status(), "NO_VALID_TRAJECTORY");
  EXPECT_DOUBLE_EQ(cmd.v, 0.0);
  EXPECT_DOUBLE_EQ(cmd.w, 0.0);
}

TEST(DwaTracker, BrakingBeyondPredictionHorizonIsCollisionChecked)
{
  DwaConfig cfg;
  cfg.sim_time = 0.05;
  cfg.sim_dt = 0.005;
  cfg.obstacle_check_radius_cells = 0;
  DwaTracker tracker{cfg};
  prepare(tracker);
  DwaGrid grid;
  grid.width = 100;
  grid.height = 200;
  grid.resolution = 0.001;
  grid.origin_y = -0.1;
  grid.data.assign(grid.width * grid.height, 0);
  for (std::size_t y = 0; y < grid.height; ++y) {
    grid.data[y * grid.width + 10] = 100;  // Wall at x=0.010 m.
  }
  tracker.set_grid(grid);
  const auto cmd = tracker.compute({0.0, 0.0, 0.0}, 2.0, {0.1, 0.0}, {0.1, 0.0}, 0.05);
  EXPECT_STREQ(tracker.status(), "NO_VALID_TRAJECTORY");
  EXPECT_DOUBLE_EQ(cmd.v, 0.0);
}

TEST(DwaTracker, RejectsNonFiniteWeightsAndInvalidAcceleration)
{
  DwaConfig cfg;
  cfg.heading_weight = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(controller::validate_config(cfg), std::invalid_argument);
  cfg = DwaConfig{};
  cfg.max_angular_accel = 0.0;
  EXPECT_THROW(controller::validate_config(cfg), std::invalid_argument);
}

TEST(DwaTracker, StraightPathConvergesWithDelayedVelocityFeedback)
{
  DwaConfig cfg;
  cfg.max_linear = 0.10;
  cfg.sim_time = 1.2;
  cfg.heading_weight = 0.6;
  cfg.path_weight = 4.0;
  cfg.vel_weight = 0.1;
  cfg.min_lookahead = 0.20;
  cfg.max_lookahead = 0.35;
  DwaTracker tracker{cfg};
  prepare(tracker);
  controller::DwaPose pose{0.0, 0.08, 0.0};
  DwaCommand previous{0.0, 0.0}, measured{0.0, 0.0}, delayed{0.0, 0.0};
  int faults = 0;
  for (int i = 0; i < 900 && std::hypot(2.0 - pose.x, pose.y) > 0.15; ++i) {
    const auto cmd = tracker.compute(
      pose, std::hypot(2.0 - pose.x, pose.y), measured, previous, 0.05);
    if (std::string(tracker.status()) != "READY") {
      ++faults;
    }
    std::tie(pose.x, pose.y, pose.yaw) = controller::predict_pose(
      pose.x, pose.y, pose.yaw, cmd.v, cmd.w, 0.05);
    measured = delayed;
    delayed = cmd;
    previous = cmd;
  }
  EXPECT_EQ(faults, 0);
  EXPECT_LE(std::hypot(2.0 - pose.x, pose.y), 0.15);
  EXPECT_LT(std::abs(pose.y), 0.04);
}
TEST(DwaTracker, DelayedFeedbackDoesNotTurnNormalTrackingIntoAnEmergencyZero)
{
  DwaConfig cfg;
  cfg.max_linear = 0.20;
  cfg.max_angular = 0.50;
  DwaTracker tracker{cfg};
  prepare(tracker);
  const DwaCommand previous{0.12, 0.18};
  const DwaCommand measured{0.08, 0.10};
  const auto cmd = tracker.compute({0.2, 0.0, 0.0}, 1.8, measured, previous, 0.05);
  EXPECT_STREQ(tracker.status(), "READY");
  EXPECT_GT(cmd.v, 0.0);
  EXPECT_LE(std::abs(cmd.v - previous.v), cfg.max_linear_accel * 0.05 + 1e-9);
  EXPECT_LE(std::abs(cmd.w - previous.w), cfg.max_angular_accel * 0.05 + 1e-9);
}

TEST(DwaTracker, TenHzDelayedFeedbackAndMotorLagCruiseWithoutStopStart)
{
  DwaConfig cfg;
  cfg.max_linear = 0.20;
  cfg.max_angular = 0.50;
  DwaTracker tracker{cfg};
  prepare(tracker);
  controller::DwaPose pose{0.0, 0.0, 0.0};
  DwaCommand previous{0.0, 0.0}, measured{0.0, 0.0}, actual{0.0, 0.0};
  struct Sample {double time; DwaCommand velocity;};
  std::deque<Sample> history;
  double elapsed = 0.0, measured_at = 0.0, cruise_sum = 0.0;
  int cruise_count = 0;
  const double periods[] = {0.045, 0.055, 0.049, 0.051};
  for (int i = 0; i < 180 && pose.x < 1.4; ++i) {
    const double dt = periods[i % 4];
    history.push_back({elapsed, actual});
    if (i % 2 == 0 && history.size() >= 3) {
      const auto & delivered = history[history.size() - 3];
      measured = delivered.velocity;
      measured.v += 0.002 * std::sin(i * 0.7);
      measured.w += 0.01 * std::sin(i * 0.3);
      measured_at = delivered.time;
    }
    const auto cmd = tracker.compute(
      pose, 2.0 - pose.x, measured, previous, dt, elapsed - measured_at);
    ASSERT_STREQ(tracker.status(), "READY");
    EXPECT_GT(cmd.v, 0.0);
    EXPECT_LE(std::abs(cmd.v - previous.v), cfg.max_linear_accel * dt + 1e-9);
    EXPECT_LE(std::abs(cmd.w - previous.w), cfg.max_angular_accel * dt + 1e-9);
    // First-order motor response plus ~100 ms delayed/held 10 Hz feedback.
    actual.v += (cmd.v - actual.v) * dt / 0.18;
    actual.w += (cmd.w - actual.w) * dt / 0.18;
    std::tie(pose.x, pose.y, pose.yaw) = controller::predict_pose(
      pose.x, pose.y, pose.yaw, actual.v, actual.w, dt);
    if (i > 80) {
      cruise_sum += cmd.v;
      ++cruise_count;
    }
    previous = cmd;
    elapsed += dt;
  }
  ASSERT_GT(cruise_count, 10);
  EXPECT_GT(cruise_sum / cruise_count, 0.17);
  EXPECT_GT(pose.x, 1.0);
}

}  // namespace
