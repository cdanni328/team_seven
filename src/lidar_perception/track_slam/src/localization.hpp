// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <optional>
#include <vector>

#include <karto_sdk/Karto.h>

namespace track_slam
{
struct OdomPrior
{
  double forward_stddev = 0.03;
  double lateral_stddev = 0.08;
  double yaw_stddev = 0.035;
};

struct Match
{
  karto::Pose2 pose;
  double response;
};

class FrozenMapMatcher
{
public:
  explicit FrozenMapMatcher(const karto::OccupancyGrid & grid);

  Match track(
    const karto::Pose2 & predicted, const karto::PointVectorDouble & points,
    double translation, double heading, const OdomPrior & prior) const;
  std::optional<Match> recover(
    const karto::Pose2 & predicted, const karto::PointVectorDouble & points,
    double translation, double heading, double min_response) const;

private:
  double response(const karto::Pose2 & pose, const karto::PointVectorDouble & points) const;

  int width_;
  int height_;
  double scale_;
  karto::Vector2<kt_double> offset_;
  std::vector<float> likelihood_;
};
}  // namespace track_slam
