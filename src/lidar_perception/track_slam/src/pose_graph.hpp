// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <optional>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include <karto_sdk/Mapper.h>

namespace track_slam
{
std::optional<std::vector<karto::Pose2>> optimize_loop(
  const karto::LocalizedRangeScanVector & scans, karto::MapperGraph & graph,
  const karto::LocalizedRangeScan & anchor, const karto::Pose2 & matched_pose,
  const karto::Matrix3 & covariance, double max_position_change, double max_heading_change);

// Karto 내장 루프 닫기(do_loop_closing)용 자세 그래프 최적화기. slam_toolbox의 CeresSolver처럼 Karto가
// AddNode/AddConstraint로 넘겨 주는 전체 그래프(순차 링크 + 루프 링크)를 Ceres로 최적화한다.
// 첫 노드(매핑 시작 위치 = map 원점)는 고정. Clear()는 보정 결과만 지우고 그래프는 유지한다.
class CeresScanSolver : public karto::ScanSolver
{
public:
  void Configure(rclcpp::Node::SharedPtr) override {}
  void Compute() override;
  const IdPoseVector & GetCorrections() const override {return corrections_;}
  void AddNode(karto::Vertex<karto::LocalizedRangeScan> * vertex) override;
  void RemoveNode(kt_int32s id) override;
  void AddConstraint(karto::Edge<karto::LocalizedRangeScan> * edge) override;
  void RemoveConstraint(kt_int32s source_id, kt_int32s target_id) override;
  void Clear() override {corrections_.clear();}
  std::size_t constraint_count() const {return constraints_.size();}
  std::size_t compute_count() const {return computes_;}

private:
  struct Constraint
  {
    kt_int32s source;
    kt_int32s target;
    std::array<double, 3> measured;
    Eigen::Matrix3d weight;
  };
  std::vector<std::pair<kt_int32s, karto::LocalizedRangeScan *>> nodes_;
  std::vector<Constraint> constraints_;
  IdPoseVector corrections_;
  std::size_t computes_ = 0;
};

double distance(const karto::Pose2 & a, const karto::Pose2 & b);
double heading_difference(const karto::Pose2 & a, const karto::Pose2 & b);
}  // namespace track_slam
