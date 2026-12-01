// SPDX-License-Identifier: Apache-2.0
#include "pose_graph.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

#include <Eigen/Eigenvalues>
#include <ceres/ceres.h>

namespace track_slam
{
namespace
{
using Pose = std::array<double, 3>;

Pose values(const karto::Pose2 & p)
{
  return {p.GetX(), p.GetY(), p.GetHeading()};
}

struct RelativePose
{
  Pose measured;
  Eigen::Matrix3d weight;

  template<typename T>
  bool operator()(const T * from, const T * to, T * error) const
  {
    using std::atan2;
    using std::cos;
    using std::sin;
    const T c = cos(from[2]);
    const T s = sin(from[2]);
    const T dx = to[0] - from[0];
    const T dy = to[1] - from[1];
    const T angle = to[2] - from[2] - T(measured[2]);
    const Eigen::Matrix<T, 3, 1> residual(
      c * dx + s * dy - T(measured[0]),
      -s * dx + c * dy - T(measured[1]),
      atan2(sin(angle), cos(angle)));
    Eigen::Map<Eigen::Matrix<T, 3, 1>> result(error);
    result = weight.cast<T>() * residual;
    return true;
  }
};

// 링크 공분산 → 정보 행렬 제곱근(가중치). 값이 이상하면 false.
bool link_weight(karto::LinkInfo & link, Pose & measured, Eigen::Matrix3d & weight)
{
  Eigen::Matrix3d cov;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      cov(row, col) = link.GetCovariance()(row, col);
    }
  }
  measured = values(link.GetPoseDifference());
  if (!cov.allFinite() ||
    !std::all_of(measured.begin(), measured.end(), [](double x) {return std::isfinite(x);}))
  {
    return false;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(0.5 * (cov + cov.transpose()));
  if (eig.info() != Eigen::Success) {
    return false;
  }
  const Eigen::Vector3d inverse_sigma = eig.eigenvalues().cwiseMax(1e-4).cwiseMin(0.25)
    .cwiseSqrt().cwiseInverse();
  weight = (inverse_sigma.asDiagonal() * eig.eigenvectors().transpose()).eval();
  return true;
}

bool add_constraint(
  ceres::Problem & problem, Pose & from, Pose & to, karto::LinkInfo & link)
{
  Pose measured;
  Eigen::Matrix3d weight;
  if (!link_weight(link, measured, weight)) {
    return false;
  }
  auto * cost = new ceres::AutoDiffCostFunction<RelativePose, 3, 3, 3>(
    new RelativePose{measured, weight});
  problem.AddResidualBlock(cost, new ceres::HuberLoss(2.0), from.data(), to.data());
  return true;
}
}  // namespace

double distance(const karto::Pose2 & a, const karto::Pose2 & b)
{
  return std::hypot(a.GetX() - b.GetX(), a.GetY() - b.GetY());
}

double heading_difference(const karto::Pose2 & a, const karto::Pose2 & b)
{
  return std::abs(karto::math::NormalizeAngle(a.GetHeading() - b.GetHeading()));
}

std::optional<std::vector<karto::Pose2>> optimize_loop(
  const karto::LocalizedRangeScanVector & scans, karto::MapperGraph & graph,
  const karto::LocalizedRangeScan & anchor, const karto::Pose2 & matched_pose,
  const karto::Matrix3 & covariance, double max_position_change, double max_heading_change)
{
  std::vector<Pose> estimates;
  estimates.reserve(scans.size());
  std::unordered_map<int, std::size_t> index;
  for (const auto * scan : scans) {
    index.emplace(scan->GetUniqueId(), estimates.size());
    estimates.push_back(values(scan->GetCorrectedPose()));
  }

  ceres::Problem problem;
  for (auto & estimate : estimates) {
    problem.AddParameterBlock(estimate.data(), 3);
  }
  problem.SetParameterBlockConstant(estimates.front().data());
  for (auto * edge : graph.GetEdges()) {
    auto * link = dynamic_cast<karto::LinkInfo *>(edge->GetLabel());
    if (link) {
      add_constraint(problem, estimates.at(index.at(edge->GetSource()->GetObject()->GetUniqueId())),
        estimates.at(index.at(edge->GetTarget()->GetObject()->GetUniqueId())), *link);
    }
  }
  karto::LinkInfo closure(anchor.GetCorrectedPose(), matched_pose, covariance);
  if (!add_constraint(problem, estimates.at(index.at(anchor.GetUniqueId())), estimates.back(), closure)) {
    return std::nullopt;
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.max_num_iterations = 30;
  options.num_threads = 1;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable()) {
    return std::nullopt;
  }

  const auto anchor_index = index.at(anchor.GetUniqueId());
  const karto::Pose2 corrected_anchor(
    estimates[anchor_index][0], estimates[anchor_index][1], estimates[anchor_index][2]);
  const auto corrected_target =
    karto::Transform(anchor.GetCorrectedPose(), corrected_anchor).TransformPose(matched_pose);
  const auto & last = estimates.back();
  const karto::Pose2 corrected_end(last[0], last[1], last[2]);
  if (distance(corrected_end, corrected_target) > 0.18 ||
    heading_difference(corrected_end, corrected_target) > 0.14)
  {
    return std::nullopt;
  }

  std::vector<karto::Pose2> corrected;
  corrected.reserve(estimates.size());
  for (std::size_t i = 0; i < estimates.size(); ++i) {
    const auto & p = estimates[i];
    const karto::Pose2 pose(p[0], p[1], karto::math::NormalizeAngle(p[2]));
    if (!std::isfinite(pose.GetX()) || !std::isfinite(pose.GetY()) ||
      !std::isfinite(pose.GetHeading()) ||
      distance(pose, scans[i]->GetCorrectedPose()) > max_position_change ||
      heading_difference(pose, scans[i]->GetCorrectedPose()) > max_heading_change)
    {
      return std::nullopt;
    }
    corrected.push_back(pose);
  }
  return corrected;
}

void CeresScanSolver::AddNode(karto::Vertex<karto::LocalizedRangeScan> * vertex)
{
  auto * scan = vertex->GetObject();
  nodes_.emplace_back(scan->GetUniqueId(), scan);
}

void CeresScanSolver::RemoveNode(kt_int32s id)
{
  nodes_.erase(std::remove_if(nodes_.begin(), nodes_.end(),
    [id](const auto & n) {return n.first == id;}), nodes_.end());
}

void CeresScanSolver::AddConstraint(karto::Edge<karto::LocalizedRangeScan> * edge)
{
  auto * link = dynamic_cast<karto::LinkInfo *>(edge->GetLabel());
  if (!link) {
    return;
  }
  Constraint c;
  c.source = edge->GetSource()->GetObject()->GetUniqueId();
  c.target = edge->GetTarget()->GetObject()->GetUniqueId();
  if (link_weight(*link, c.measured, c.weight)) {
    constraints_.push_back(c);
  }
}

void CeresScanSolver::RemoveConstraint(kt_int32s source_id, kt_int32s target_id)
{
  constraints_.erase(std::remove_if(constraints_.begin(), constraints_.end(),
    [&](const Constraint & c) {
      return (c.source == source_id && c.target == target_id) ||
      (c.source == target_id && c.target == source_id);
    }), constraints_.end());
}

void CeresScanSolver::Compute()
{
  corrections_.clear();
  if (nodes_.size() < 2) {
    return;
  }
  std::vector<Pose> estimates;
  estimates.reserve(nodes_.size());
  std::unordered_map<kt_int32s, std::size_t> index;
  for (const auto & [id, scan] : nodes_) {
    index.emplace(id, estimates.size());
    estimates.push_back(values(scan->GetCorrectedPose()));
  }
  ceres::Problem problem;
  for (auto & estimate : estimates) {
    problem.AddParameterBlock(estimate.data(), 3);
  }
  problem.SetParameterBlockConstant(estimates.front().data());   // 매핑 시작 위치 = map 원점
  for (const auto & c : constraints_) {
    const auto a = index.find(c.source);
    const auto b = index.find(c.target);
    if (a == index.end() || b == index.end()) {
      continue;
    }
    auto * cost = new ceres::AutoDiffCostFunction<RelativePose, 3, 3, 3>(
      new RelativePose{c.measured, c.weight});
    problem.AddResidualBlock(cost, new ceres::HuberLoss(2.0),
      estimates[a->second].data(), estimates[b->second].data());
  }
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.max_num_iterations = 50;
  options.num_threads = 2;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  ++computes_;
  if (!summary.IsSolutionUsable()) {
    return;   // 보정 없음: Karto는 기존 위치를 유지한다
  }
  corrections_.reserve(estimates.size());
  for (std::size_t i = 0; i < estimates.size(); ++i) {
    corrections_.emplace_back(nodes_[i].first,
      karto::Pose2(estimates[i][0], estimates[i][1], karto::math::NormalizeAngle(estimates[i][2])));
  }
}

}  // namespace track_slam
