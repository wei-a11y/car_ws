// Copyright 2026 car_ws contributors
// SPDX-License-Identifier: Apache-2.0
#include "controller/scan_obstacles.hpp"

#include <cmath>
#include <limits>
#include <memory>
#include "gtest/gtest.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

namespace
{
auto scan(int sec)
{
  auto s = std::make_shared<sensor_msgs::msg::LaserScan>();
  s->header.frame_id = "laser";
  s->header.stamp.sec = sec;
  s->angle_min = s->angle_max = 0.0;
  s->angle_increment = 0.1;
  s->range_min = 0.1;
  s->range_max = 10.0;
  s->ranges = {1.0};
  return s;
}

struct ScanTest : testing::Test
{
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  tf2_ros::Buffer buffer{clock};
  controller::ScanObstacles cache{"map"};
  ScanTest() {buffer.setUsingDedicatedThread(true);}
  void tf(int sec, double x, double yaw = 0.0)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "laser";
    t.header.stamp.sec = sec;
    t.transform.translation.x = x;
    t.transform.rotation.z = std::sin(yaw / 2);
    t.transform.rotation.w = std::cos(yaw / 2);
    ASSERT_TRUE(buffer.setTransform(t, "test"));
  }
  bool refresh(int sec)
  {
    return cache.refresh(buffer, rclcpp::Time(sec, 0, RCL_ROS_TIME), 0.3, 0.02);
  }
};

TEST_F(ScanTest, AcquisitionTimeAndRotationRatherThanLatestTf)
{
  tf(10, 2.0, 1.5707963267948966);
  tf(11, 7.0);
  cache.receive(scan(10));
  ASSERT_TRUE(refresh(10));
  ASSERT_EQ(cache.points().size(), 1u);
  EXPECT_NEAR(cache.points()[0].x, 2.0, 1e-6);
  EXPECT_NEAR(cache.points()[0].y, 1.0, 1e-6);
}

TEST_F(ScanTest, MissingExactTfRetriesAndOnlyNewestPendingSurvives)
{
  tf(10, 0.0);
  cache.receive(scan(11));
  EXPECT_FALSE(refresh(11));
  cache.receive(scan(12));
  tf(12, 5.0);
  ASSERT_TRUE(refresh(12));
  EXPECT_DOUBLE_EQ(cache.points()[0].x, 6.0);
  EXPECT_EQ(cache.stamp().sec, 12);
  cache.receive(scan(11));
  EXPECT_FALSE(refresh(12));
  EXPECT_EQ(cache.stamp().sec, 12);
}

TEST_F(ScanTest, FiltersInvalidRangesAndAcceptsNoReturn)
{
  tf(10, 0.0);
  auto s = scan(10);
  s->ranges = {NAN, INFINITY, -INFINITY, 0.01f, 11.0f, 0.1f, 10.0f};
  s->angle_max = (s->ranges.size() - 1) * s->angle_increment;
  cache.receive(s);
  ASSERT_TRUE(refresh(10));
  EXPECT_EQ(cache.points().size(), 2u);
  tf(11, 0.0);
  s = scan(11);
  s->ranges = {INFINITY};
  cache.receive(s);
  ASSERT_TRUE(refresh(11));
  EXPECT_TRUE(cache.points().empty());
}

TEST_F(ScanTest, BadFrameDoesNotClearOrRenewValidSnapshot)
{
  tf(10, 0.0);
  cache.receive(scan(10));
  ASSERT_TRUE(refresh(10));
  auto s = scan(11);
  s->header.frame_id = "missing";
  cache.receive(s);
  EXPECT_FALSE(refresh(11));
  EXPECT_EQ(cache.points().size(), 1u);
  EXPECT_FALSE(cache.fresh(rclcpp::Time(11, 0, RCL_ROS_TIME), 0.3, 0.02));
  EXPECT_EQ(cache.stamp().sec, 10);
}

TEST_F(ScanTest, AllNanOrInvalidMetadataDoesNotBecomeClearSpace)
{
  tf(10, 0.0);
  auto s = scan(10);
  s->ranges = {NAN};
  cache.receive(s);
  EXPECT_FALSE(refresh(10));
  EXPECT_FALSE(cache.fresh(rclcpp::Time(10, 0, RCL_ROS_TIME), 0.3, 0.02));
  s = scan(11);
  s->range_max = NAN;
  cache.receive(s);
  EXPECT_FALSE(refresh(11));
}
}  // namespace
