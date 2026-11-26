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
}  // namespace
