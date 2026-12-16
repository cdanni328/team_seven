// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "localization.hpp"

namespace
{
using karto::OccupancyGrid;
using karto::PointVectorDouble;
using karto::Pose2;

PointVectorDouble corner(OccupancyGrid & grid, int x_offset)
{
  PointVectorDouble points;
  for (int i = 0; i < 30; ++i) {
    grid.GetDataPointer()[70 * grid.GetWidthStep() + x_offset + i] = karto::GridStates_Occupied;
    grid.GetDataPointer()[(70 + i) * grid.GetWidthStep() + x_offset] = karto::GridStates_Occupied;
    points.emplace_back(1.0 + i * 0.05, 0.5);
    points.emplace_back(1.0, 0.5 + i * 0.05);
  }
  return points;
}

TEST(Localization, TracksParallelToAWallUsingTheOdomPrediction)
{
  OccupancyGrid grid(160, 130, {0.0, 0.0}, 0.05);
  PointVectorDouble points;
  for (int x = 20; x < 140; ++x) {
    grid.GetDataPointer()[70 * grid.GetWidthStep() + x] = karto::GridStates_Occupied;
  }
  for (int i = 0; i < 60; ++i) {
    points.emplace_back(-1.5 + i * 0.05, 0.5);
  }
  const track_slam::FrozenMapMatcher matcher(grid);
  const auto result = matcher.track({4.0, 3.10, 0.0}, points, 0.26, 0.22, {});
  EXPECT_NEAR(result.pose.GetX(), 4.0, 0.02);
  EXPECT_NEAR(result.pose.GetY(), 3.0, 0.04);
  EXPECT_GT(result.response, 0.85);
}

TEST(Localization, RecoversACornerBeyondTheLocalSearch)
{
  OccupancyGrid grid(160, 130, {0.0, 0.0}, 0.05);
  const auto points = corner(grid, 80);
  const track_slam::FrozenMapMatcher matcher(grid);
  const Pose2 drifted(4.60, 2.40, 0.24);
  EXPECT_LT(matcher.track(drifted, points, 0.26, 0.22, {}).response, 0.60);
  const auto recovered = matcher.recover(drifted, points, 2.5, 0.42, 0.72);
  ASSERT_TRUE(recovered);
  EXPECT_NEAR(recovered->pose.GetX(), 3.0, 0.05);
  EXPECT_NEAR(recovered->pose.GetY(), 3.0, 0.05);
  EXPECT_NEAR(recovered->pose.GetHeading(), 0.0, 0.035);
}

TEST(Localization, RejectsTwoCompetingCorners)
{
  OccupancyGrid grid(220, 130, {0.0, 0.0}, 0.05);
  const auto points = corner(grid, 70);
  corner(grid, 140);
  const track_slam::FrozenMapMatcher matcher(grid);
  EXPECT_FALSE(matcher.recover({4.25, 2.95, 0.10}, points, 2.5, 0.42, 0.72));
}
TEST(Localization, MatchesEachSensorOnlyAgainstItsOwnLayer)
{
  PointVectorDouble lidar, lanes;
  for (int i = 0; i < 36; ++i) {
    lidar.emplace_back(0.05 * i, 1.0);
    lanes.emplace_back(0.05 * i, -1.0);
  }
  const track_slam::FrozenMapMatcher matcher(lidar, lanes, 0.05);
  EXPECT_GT(matcher.track({}, lidar, 0.26, 0.22, {}, lanes).response, 0.95);
  EXPECT_LT(matcher.track({}, lanes, 0.26, 0.22, {}, lidar).response, 0.05);
  EXPECT_GT(matcher.track({}, {}, 0.26, 0.22, {}, lanes).response, 0.95);
  EXPECT_GT(matcher.track({}, lidar, 0.26, 0.22, {}).response, 0.95);
  EXPECT_FALSE(matcher.recover({}, lanes, 0.5, 0.42, 0.72, lidar));
}

TEST(Localization, RecoversUsingLaneLayerWhenLidarIsAmbiguous)
{
  PointVectorDouble lidar, lanes, lidar_map, lane_map;
  for (int i = 0; i < 30; ++i) {
    lidar.emplace_back(i * 0.05, 0.5);
    lidar.emplace_back(0.0, 0.5 + i * 0.05);
    lanes.emplace_back(i * 0.05, -0.8);
  }
  // 두 곳의 LiDAR 모서리는 같지만 차선은 두 번째 위치에만 있다.
  for (const auto & p : lidar) {
    lidar_map.push_back(p);
    lidar_map.emplace_back(p.GetX() + 3.5, p.GetY());
  }
  for (const auto & p : lanes) {
    lane_map.emplace_back(p.GetX() + 3.5, p.GetY());
  }
  const track_slam::FrozenMapMatcher matcher(lidar_map, lane_map, 0.05);
  const Pose2 prediction(1.7, -0.2, 0.10);
  EXPECT_FALSE(matcher.recover(prediction, lidar, 2.5, 0.42, 0.72));
  const auto recovered = matcher.recover(prediction, lidar, 2.5, 0.42, 0.72, lanes);
  ASSERT_TRUE(recovered);
  EXPECT_NEAR(recovered->pose.GetX(), 3.5, 0.05);
  EXPECT_NEAR(recovered->pose.GetY(), 0.0, 0.05);
}
}  // namespace

TEST(LocalizationSweep, TransformsEachReturnAtItsAcquisitionFraction)
{
  // Start heading north. Forward translation of 1 m and +90 degrees yaw.
  karto::PointVectorDouble points{{1., 0.}, {1., 0.}, {1., 0.}};
  track_slam::compensate_sweep(points, {0., 0.5, 1.},
    {3., 4., karto::KT_PI / 2}, {3., 5., karto::KT_PI});
  EXPECT_NEAR(points[0].GetX(), 1., 1e-12);
  EXPECT_NEAR(points[0].GetY(), 0., 1e-12);
  EXPECT_NEAR(points[1].GetX(), 0.5 + std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(points[1].GetY(), std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(points[2].GetX(), 1., 1e-12);
  EXPECT_NEAR(points[2].GetY(), 1., 1e-12);
}
