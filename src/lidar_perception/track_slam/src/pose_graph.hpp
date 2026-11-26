// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <optional>
#include <vector>

#include <karto_sdk/Mapper.h>

namespace track_slam
{
std::optional<std::vector<karto::Pose2>> optimize_loop(
  const karto::LocalizedRangeScanVector & scans, karto::MapperGraph & graph,
  const karto::LocalizedRangeScan & anchor, const karto::Pose2 & matched_pose,
  const karto::Matrix3 & covariance, double max_position_change, double max_heading_change);

double distance(const karto::Pose2 & a, const karto::Pose2 & b);
double heading_difference(const karto::Pose2 & a, const karto::Pose2 & b);
}  // namespace track_slam
