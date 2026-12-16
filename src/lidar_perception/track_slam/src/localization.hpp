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

// Express each sampled return in the base frame at the first beam.
void compensate_sweep(karto::PointVectorDouble & points, const std::vector<double> & fractions,
  const karto::Pose2 & start, const karto::Pose2 & end);

class LikelihoodField
{
public:
  explicit LikelihoodField(const karto::OccupancyGrid & grid);
  double response(const karto::Pose2 & pose, const karto::PointVectorDouble & points) const;

private:
  int width_;
  int height_;
  double scale_;
  karto::Vector2<kt_double> offset_;
  std::vector<float> likelihood_;
};

class FrozenMapMatcher
{
public:
  explicit FrozenMapMatcher(const karto::OccupancyGrid & grid);
  FrozenMapMatcher(const karto::PointVectorDouble & lidar_hits,
    const karto::PointVectorDouble & lane_hits, double resolution);

  Match track(
    const karto::Pose2 & predicted, const karto::PointVectorDouble & points,
    double translation, double heading, const OdomPrior & prior,
    const karto::PointVectorDouble & lanes = {}) const;
  std::optional<Match> recover(
    const karto::Pose2 & predicted, const karto::PointVectorDouble & points,
    double translation, double heading, double min_response,
    const karto::PointVectorDouble & lanes = {}) const;

private:
  double response(const karto::Pose2 & pose, const karto::PointVectorDouble & points,
    const karto::PointVectorDouble & lanes) const;

  LikelihoodField lidar_;
  std::optional<LikelihoodField> lanes_;
};
}  // namespace track_slam
