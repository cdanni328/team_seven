// SPDX-License-Identifier: Apache-2.0
#include "localization.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace track_slam
{
namespace
{
using karto::Pose2;

bool within(const Pose2 & a, const Pose2 & b, double translation, double heading)
{
  return a.GetPosition().SquaredDistance(b.GetPosition()) <= translation * translation &&
         std::abs(karto::math::NormalizeAngle(a.GetHeading() - b.GetHeading())) <= heading;
}

template<typename Evaluate>
void visit_grid(
  const Pose2 center, double translation, double heading,
  double step, double angle_step, const Evaluate & evaluate)
{
  const int xy_steps = static_cast<int>(std::ceil(translation / step));
  const int yaw_steps = static_cast<int>(std::ceil(heading / angle_step));
  const double xy_step = translation / xy_steps;
  const double yaw_step = heading / yaw_steps;
  for (int yaw = -yaw_steps; yaw <= yaw_steps; ++yaw) {
    const double angle = karto::math::NormalizeAngle(center.GetHeading() + yaw * yaw_step);
    for (int y = -xy_steps; y <= xy_steps; ++y) {
      for (int x = -xy_steps; x <= xy_steps; ++x) {
        evaluate(Pose2(center.GetX() + x * xy_step, center.GetY() + y * xy_step, angle));
      }
    }
  }
}
LikelihoodField field_from_hits(const karto::PointVectorDouble & hits, double resolution)
{
  karto::BoundingBox2 bounds;
  bounds.Add(hits.empty() ? karto::Vector2<double>() : hits.front());
  for (const auto & point : hits) {
    bounds.Add(point);
  }
  const karto::Vector2<double> margin(0.35, 0.35);
  const auto origin = bounds.GetMinimum() - margin;
  const auto size = bounds.GetMaximum() + margin - origin;
  karto::OccupancyGrid grid(1 + std::ceil(size.GetX() / resolution),
    1 + std::ceil(size.GetY() / resolution), origin, resolution);
  for (const auto & point : hits) {
    *grid.GetDataPointer(grid.WorldToGrid(point)) = karto::GridStates_Occupied;
  }
  return LikelihoodField(grid);
}
}  // namespace

void compensate_sweep(karto::PointVectorDouble & points, const std::vector<double> & fractions,
  const Pose2 & start, const Pose2 & end)
{
  const double c = std::cos(start.GetHeading()), s = std::sin(start.GetHeading());
  const double dx = end.GetX() - start.GetX(), dy = end.GetY() - start.GetY();
  const double yaw = karto::math::NormalizeAngle(end.GetHeading() - start.GetHeading());
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double fraction = fractions[i];
    const double a = fraction * yaw, ca = std::cos(a), sa = std::sin(a);
    const double x = points[i].GetX(), y = points[i].GetY();
    points[i] = {fraction * (c * dx + s * dy) + ca * x - sa * y,
      fraction * (-s * dx + c * dy) + sa * x + ca * y};
  }
}

LikelihoodField::LikelihoodField(const karto::OccupancyGrid & grid)
: width_(grid.GetWidth()), height_(grid.GetHeight()),
  scale_(grid.GetCoordinateConverter()->GetScale()),
  offset_(grid.GetCoordinateConverter()->GetOffset()),
  likelihood_(static_cast<std::size_t>(width_) * height_, 0.0F)
{
  constexpr double spread = 0.085;
  const auto radius = static_cast<int>(std::ceil(3.0 * spread * scale_));
  const int diameter = 2 * radius + 1;
  std::vector<float> kernel(diameter * diameter);
  const double inv_variance = 1.0 / (spread * spread * scale_ * scale_);
  for (int y = -radius; y <= radius; ++y) {
    for (int x = -radius; x <= radius; ++x) {
      kernel[(y + radius) * diameter + x + radius] =
        static_cast<float>(std::exp(-0.5 * (x * x + y * y) * inv_variance));
    }
  }
  for (int y = 0; y < height_; ++y) {
    const auto * row = grid.GetDataPointer() + y * grid.GetWidthStep();
    for (int x = 0; x < width_; ++x) {
      if (row[x] != karto::GridStates_Occupied) {
        continue;
      }
      for (int yy = std::max(0, y - radius); yy <= std::min(height_ - 1, y + radius); ++yy) {
        for (int xx = std::max(0, x - radius); xx <= std::min(width_ - 1, x + radius); ++xx) {
          auto & cell = likelihood_[yy * width_ + xx];
          cell = std::max(cell, kernel[(yy - y + radius) * diameter + xx - x + radius]);
        }
      }
    }
  }
}

double LikelihoodField::response(const Pose2 & pose, const karto::PointVectorDouble & points) const
{
  const double c = std::cos(pose.GetHeading()) * scale_;
  const double s = std::sin(pose.GetHeading()) * scale_;
  const double tx = (pose.GetX() - offset_.GetX()) * scale_;
  const double ty = (pose.GetY() - offset_.GetY()) * scale_;
  double sum = 0.0;
  for (const auto & point : points) {
    const double x = tx + c * point.GetX() - s * point.GetY();
    const double y = ty + s * point.GetX() + c * point.GetY();
    if (x < 0 || y < 0 || x >= width_ - 1 || y >= height_ - 1) {
      continue;
    }
    const int ix = static_cast<int>(x);
    const int iy = static_cast<int>(y);
    const double fx = x - ix;
    const double fy = y - iy;
    const auto * row = likelihood_.data() + iy * width_ + ix;
    sum += (1 - fy) * ((1 - fx) * row[0] + fx * row[1]) +
      fy * ((1 - fx) * row[width_] + fx * row[width_ + 1]);
  }
  return sum / points.size();
}

FrozenMapMatcher::FrozenMapMatcher(const karto::OccupancyGrid & grid)
: lidar_(grid) {}

FrozenMapMatcher::FrozenMapMatcher(const karto::PointVectorDouble & lidar_hits,
  const karto::PointVectorDouble & lane_hits, double resolution)
: lidar_(field_from_hits(lidar_hits, resolution)), lanes_(field_from_hits(lane_hits, resolution)) {}

double FrozenMapMatcher::response(const Pose2 & pose, const karto::PointVectorDouble & points,
  const karto::PointVectorDouble & lanes) const
{
  // 센서별 평균 점수를 합친다. 빔 수가 많은 LiDAR가 차선을 압도하지 않게 가중치를 제한한다.
  const double lidar_weight = std::min<std::size_t>(points.size(), 32);
  const double lane_weight = lanes_ ? std::min<std::size_t>(lanes.size(), 32) : 0;
  double sum = 0;
  if (lidar_weight > 0) {
    sum += lidar_weight * lidar_.response(pose, points);
  }
  if (lane_weight > 0) {
    sum += lane_weight * lanes_->response(pose, lanes);
  }
  return sum / std::max(1.0, lidar_weight + lane_weight);
}

Match FrozenMapMatcher::track(
  const Pose2 & predicted, const karto::PointVectorDouble & points,
  double translation, double heading, const OdomPrior & prior,
  const karto::PointVectorDouble & lanes) const
{
  Match best{predicted, response(predicted, points, lanes)};
  double objective = best.response;
  const double c = std::cos(predicted.GetHeading());
  const double s = std::sin(predicted.GetHeading());
  const auto improve = [&](const Pose2 & pose) {
      if (!within(pose, predicted, translation, heading)) {
        return;
      }
      const double x = pose.GetX() - predicted.GetX();
      const double y = pose.GetY() - predicted.GetY();
      const double forward = (c * x + s * y) / prior.forward_stddev;
      const double lateral = (-s * x + c * y) / prior.lateral_stddev;
      const double yaw = karto::math::NormalizeAngle(pose.GetHeading() - predicted.GetHeading()) /
        prior.yaw_stddev;
      const double penalty = 0.012 * (forward * forward + lateral * lateral + yaw * yaw);
      // Bilinear interpolation and both sensor averages are bounded by one.
      // Keep a rounding allowance so near ties retain the original evaluation order.
      if (1.0 + 1e-10 - penalty < objective) {
        return;
      }
      const double score = response(pose, points, lanes);
      const double value = score - penalty;
      if (value > objective) {
        best = {pose, score};
        objective = value;
      }
    };
  visit_grid(predicted, translation, heading, 0.06, 0.04, improve);
  visit_grid(best.pose, 0.055, 0.035, 0.018, 0.012, improve);
  visit_grid(best.pose, 0.016, 0.012, 0.008, 0.006, improve);
  return best;
}

std::optional<Match> FrozenMapMatcher::recover(
  const Pose2 & predicted, const karto::PointVectorDouble & points,
  double translation, double heading, double min_response,
  const karto::PointVectorDouble & lanes) const
{
  std::vector<Match> coarse;
  visit_grid(predicted, translation, heading, 0.18, 0.060, [&](const Pose2 & pose) {
    if (within(pose, predicted, translation, heading)) {
      coarse.push_back({pose, response(pose, points, lanes)});
    }
  });
  std::sort(coarse.begin(), coarse.end(), [](const Match & a, const Match & b) {
    return a.response > b.response;
  });
  std::vector<Match> candidates;
  std::vector<Match> peaks;
  for (const auto & seed : coarse) {
    const bool already_sampled = std::any_of(
      candidates.begin(), candidates.end(), [&](const Match & other) {
        return within(seed.pose, other.pose, 0.38, 0.13);
      });
    if (already_sampled) {
      continue;
    }
    candidates.push_back(seed);
    Match peak = seed;
    const auto refine = [&](const Pose2 & pose) {
        if (within(pose, predicted, translation, heading)) {
          const double score = response(pose, points, lanes);
          if (score > peak.response) {
            peak = {pose, score};
          }
        }
      };
    visit_grid(seed.pose, 0.20, 0.065, 0.05, 0.018, refine);
    visit_grid(peak.pose, 0.045, 0.018, 0.015, 0.009, refine);
    peaks.push_back(peak);
    if (peaks.size() == 6) {
      break;
    }
  }
  const auto best = std::max_element(
    peaks.begin(), peaks.end(), [](const Match & a, const Match & b) {
      return a.response < b.response;
    });
  if (best == peaks.end() || best->response < min_response ||
    best->response < response(predicted, points, lanes) + 0.08)
  {
    return std::nullopt;
  }
  const bool ambiguous = std::any_of(peaks.begin(), peaks.end(), [&](const Match & peak) {
    return !within(peak.pose, best->pose, 0.30, 0.12) && peak.response > best->response - 0.045;
  });
  return ambiguous ? std::nullopt : std::optional<Match>(*best);
}
}  // namespace track_slam
