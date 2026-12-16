// SPDX-License-Identifier: Apache-2.0
#include "localization.hpp"
#include "pose_graph.hpp"
#include "track_slam/msg/frozen_course.hpp"
#include "track_slam/msg/localization_timing.hpp"
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

#include <algorithm>
#include <array>
#include <deque>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/grid_cells.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace track_slam
{
namespace
{
using LaserScan = sensor_msgs::msg::LaserScan;
using karto::LocalizedRangeScan;
using karto::LocalizedRangeScanVector;
using karto::Pose2;

using Points = karto::PointVectorDouble;
using Path = nav_msgs::msg::Path;

struct SensorHits
{
  Points lidar;
  Points lanes;
  bool deskewed = false;
};

using Course = msg::FrozenCourse;
using InitialPose = geometry_msgs::msg::PoseWithCovarianceStamped;

std::vector<float> pack_points(const Points & points)
{
  std::vector<float> xy;
  xy.reserve(2 * points.size());
  for (const auto & p : points) {
    xy.push_back(p.GetX());
    xy.push_back(p.GetY());
  }
  return xy;
}

Points unpack_points(const std::vector<float> & xy)
{
  if (xy.size() % 2 != 0) {
    throw std::invalid_argument("invalid sensor layer");
  }
  Points points;
  points.reserve(xy.size() / 2);
  for (std::size_t i = 0; i < xy.size(); i += 2) {
    if (!std::isfinite(xy[i]) || !std::isfinite(xy[i + 1])) {
      throw std::invalid_argument("invalid map point");
    }
    points.emplace_back(xy[i], xy[i + 1]);
  }
  return points;
}

void append_transformed(Points & output, const Points & input, const Pose2 & pose)
{
  const double c = std::cos(pose.GetHeading()), s = std::sin(pose.GetHeading());
  for (const auto & p : input) {
    output.emplace_back(pose.GetX() + c * p.GetX() - s * p.GetY(),
      pose.GetY() + s * p.GetX() + c * p.GetY());
  }
}

Points sampled(const Points & points, std::size_t limit)
{
  const auto count = std::min(limit, points.size());
  Points result;
  result.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    result.push_back(points[i * points.size() / count]);
  }
  return result;
}

geometry_msgs::msg::Quaternion quaternion(double yaw)
{
  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(rotation);
}

Pose2 planar_pose(const geometry_msgs::msg::Transform & transform)
{
  return {transform.translation.x, transform.translation.y, tf2::getYaw(transform.rotation)};
}

bool within(
  const Pose2 & a, const Pose2 & b, double max_distance, double max_heading)
{
  return distance(a, b) <= max_distance && heading_difference(a, b) <= max_heading;
}
}  // namespace

class TrackSlam : public rclcpp::Node
{
public:
  TrackSlam()
  : Node("track_slam"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_), tf_broadcaster_(*this)
  {
    const auto scan_topic = declare_parameter("scan_topic", std::string("/scan_fused"));
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    resolution_ = declare_parameter("resolution", 0.05);
    min_range_ = declare_parameter("min_laser_range", 0.06);
    max_range_ = declare_parameter("max_laser_range", 6.0);
    const auto min_distance = declare_parameter("min_keyframe_distance", 0.20);
    const auto min_heading = declare_parameter("min_keyframe_heading", 0.15);
    min_scan_interval_ = declare_parameter("min_scan_interval", 0.10);
    const auto map_interval = declare_parameter("map_update_interval", 1.0);
    min_lap_distance_ = declare_parameter("min_lap_distance", 15.0);
    closure_wait_ = declare_parameter("closure_wait", 1.5);
    closure_gate_distance_ = declare_parameter("closure_gate_distance", 1.5);
    closure_max_translation_ = declare_parameter("closure_max_translation", 0.50);
    closure_max_heading_ = declare_parameter("closure_max_heading", 0.26);
    closure_min_response_ = declare_parameter("closure_min_response", 0.42);
    // 연속 매핑 (slam_toolbox mapping처럼): 바퀴 수와 상관없이 Karto 루프 닫기를 계속 돌려 지도를 갱신하고
    // 고정(freeze)하지 않는다. course_mode=mapping일 때만 쓴다. 지도는 snapshot_interval마다, 또는
    // /track_slam/save_map 서비스로 /track_slam/course_snapshot에 내보내 lap_planner가 저장한다.
    continuous_ = declare_parameter("continuous_mapping", false);
    snapshot_interval_ = declare_parameter("snapshot_interval", 10.0);
    loop_search_distance_ = declare_parameter("loop_search_maximum_distance", 3.0);
    loop_min_response_coarse_ = declare_parameter("loop_match_minimum_response_coarse", 0.35);
    loop_min_response_fine_ = declare_parameter("loop_match_minimum_response_fine", 0.45);
    localization_max_translation_ = declare_parameter("localization_max_translation", 0.26);
    localization_max_heading_ = declare_parameter("localization_max_heading", 0.22);
    localization_min_response_ = declare_parameter("localization_min_response", 0.60);
    relocalization_max_translation_ = declare_parameter("relocalization_max_translation", 2.50);
    relocalization_max_heading_ = declare_parameter("relocalization_max_heading", 0.42);
    relocalization_min_response_ = declare_parameter("relocalization_min_response", 0.72);
    odom_prior_.forward_stddev = declare_parameter(
      "localization_odom_forward_stddev", odom_prior_.forward_stddev);
    odom_prior_.lateral_stddev = declare_parameter(
      "localization_odom_lateral_stddev", odom_prior_.lateral_stddev);
    odom_prior_.yaw_stddev = declare_parameter(
      "localization_odom_yaw_stddev", odom_prior_.yaw_stddev);

    if (!(resolution_ > 0.0 && min_range_ > 0.0 && max_range_ > min_range_ &&
      min_scan_interval_ > 0.0 && map_interval > 0.0 && min_distance > 0.0 &&
      min_heading > 0.0 && closure_wait_ > 0.0 && min_lap_distance_ > 0.0 &&
      closure_gate_distance_ > 0.0 && closure_max_translation_ > 0.0 &&
      closure_max_heading_ > 0.0 && closure_min_response_ > 0.0 && closure_min_response_ <= 1.0 &&
      localization_max_translation_ > 0.0 && localization_max_heading_ > 0.0 &&
      localization_min_response_ > 0.0 && localization_min_response_ <= 1.0 &&
      std::isfinite(relocalization_max_translation_) &&
      relocalization_max_translation_ > localization_max_translation_ &&
      relocalization_max_heading_ > localization_max_heading_ &&
      relocalization_max_heading_ <= karto::KT_PI &&
      relocalization_min_response_ >= localization_min_response_ &&
      relocalization_min_response_ <= 1.0 &&
      odom_prior_.forward_stddev > 0.0 && std::isfinite(odom_prior_.forward_stddev) &&
      odom_prior_.lateral_stddev > 0.0 && std::isfinite(odom_prior_.lateral_stddev) &&
      odom_prior_.yaw_stddev > 0.0 && std::isfinite(odom_prior_.yaw_stddev)))
    {
      throw std::invalid_argument("invalid track_slam scan or timing parameters");
    }
    configure_mapper(min_distance, min_heading);

    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", latched);
    lane_cells_pub_ = create_publisher<nav_msgs::msg::GridCells>("/track_slam/lane_cells", latched);
    reference_pub_ = create_publisher<nav_msgs::msg::Path>("/track_slam/reference", latched);
    valid_pub_ = create_publisher<std_msgs::msg::Bool>("/track_slam/localization_ok", 10);
    lap_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/lap", 10, [this](std_msgs::msg::Int32::ConstSharedPtr lap) {
        if (continuous_) {
          return;   // 연속 매핑은 바퀴 수로 폐합·고정하지 않는다
        }
        if (lap->data == 1 && !closure_deadline_ && !frozen_) {
          closure_deadline_ = now() + rclcpp::Duration::from_seconds(closure_wait_);
          // 수동 운전자가 선을 지나 멈춰도 마지막 키프레임으로 폐합할 수 있다.
          if (course_pub_ && !keyframes_.empty()) {
            auto & last = *keyframes_.back();
            if (try_close(last, last.GetOdometricPose())) {
              freeze(now(), true);
            }
          }
        }
      });
    separate_layers_ = declare_parameter("separate_sensor_layers", false);
    const auto course_mode = declare_parameter("course_mode", std::string("online"));
    if (continuous_ && course_mode != "mapping") {
      RCLCPP_WARN(get_logger(), "continuous_mapping은 course_mode=mapping에서만 쓴다. 끔");
      continuous_ = false;
      mapper_.setParamDoLoopClosing(false);
      mapper_.SetScanSolver(nullptr);
    }
    if (course_mode == "mapping") {
      course_pub_ = create_publisher<Course>("/track_slam/course_snapshot", latched);
      // 폐합이 검증되지 않은 초안 지도. lap_planner는 저장만 하고 경로를 만들지 않는다.
      draft_pub_ = create_publisher<Course>("/track_slam/course_draft", latched);
    } else if (course_mode == "saved") {
      correction_pub_ = create_publisher<sensor_msgs::msg::TimeReference>("/track_slam/correction_source", 10);
      timing_pub_ = create_publisher<msg::LocalizationTiming>("/track_slam/localization_timing", 10);
      if (declare_parameter("deskew_lidar", false) && separate_layers_) {
        cloud_sub_ = create_subscription<Cloud>("/point_cloud", rclcpp::SensorDataQoS().keep_last(2),
          [this](Cloud::ConstSharedPtr cloud) {
            clouds_.push_back(std::move(cloud));
            if (clouds_.size() > 4) {
              clouds_.pop_front();
            }
          });
      }
      course_sub_ = create_subscription<Course>("/track_slam/course_snapshot", latched,
        [this](Course::ConstSharedPtr course) {restore(*course);});
      pose_reset_pub_ = create_publisher<std_msgs::msg::Header>("/track_slam/pose_reset", 10);
      initial_pose_sub_ = create_subscription<InitialPose>(
        "/initialpose", 10, [this](InitialPose::ConstSharedPtr msg) {on_initial_pose(*msg);});
    }
    if (separate_layers_) {
      raw_filter_.subscribe(this, "/scan", rmw_qos_profile_sensor_data);
      fused_filter_.subscribe(this, scan_topic, rmw_qos_profile_sensor_data);
      scan_pair_ = std::make_unique<ScanPair>(raw_filter_, fused_filter_, 12);
      scan_pair_->registerCallback(
        [this](const LaserScan::ConstSharedPtr & raw, const LaserScan::ConstSharedPtr & fused,
          const auto & ...) {
          on_scan(*fused, raw.get());
        });
    } else {
      scan_sub_ = create_subscription<LaserScan>(
        scan_topic, rclcpp::SensorDataQoS().keep_last(2),
        [this](LaserScan::ConstSharedPtr scan) {on_scan(*scan);});
    }
    const std::array<std::string, 2> topics{"/lane/left_path", "/lane/right_path"};
    for (std::size_t i = 0; i < topics.size(); ++i) {
      lane_subs_[i] = create_subscription<Path>(topics[i], 10, [this, i](Path::ConstSharedPtr p) {
        auto & history = paths_[i];
        history.push_back(std::move(p));
        if (history.size() > 12) {
          history.pop_front();
        }
      });
    }
    map_timer_ = create_wall_timer(
      std::chrono::duration<double>(map_interval), [this]() {
        if (!frozen_ && !keyframes_.empty()) {
          publish_map(now());
        }
      });
    transform_timer_ = create_wall_timer(
      std::chrono::milliseconds(20), [this]() {publish_transform();});
    if (continuous_) {
      loop_pub_ = create_publisher<std_msgs::msg::Int32>("/track_slam/loop_closures", latched);
      std_msgs::msg::Int32 zero;
      zero.data = 0;
      loop_pub_->publish(zero);   // 연속 매핑 중임을 lap_planner에 알린다 (아직 루프 없음)
      snapshot_timer_ = create_wall_timer(
        std::chrono::duration<double>(snapshot_interval_), [this]() {publish_snapshot("자동");});
      save_srv_ = create_service<std_srvs::srv::Trigger>("/track_slam/save_map",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr res) {
          res->success = publish_snapshot("요청");
          res->message = res->success ?
          "지도 스냅숏을 보냈다 (lap_planner가 저장)" : "아직 키프레임이 없다";
        });
      RCLCPP_INFO(get_logger(),
        "연속 매핑: Karto 루프 닫기 켬 (탐색 %.1f m, 응답 %.2f/%.2f), %.0f s마다 자동 저장, "
        "즉시 저장: ros2 service call /track_slam/save_map std_srvs/srv/Trigger",
        loop_search_distance_, loop_min_response_coarse_, loop_min_response_fine_, snapshot_interval_);
    }
  }

  ~TrackSlam() override
  {
    mapper_.SetScanSolver(nullptr);   // solver_가 mapper_보다 먼저 소멸하므로 연결을 끊는다
  }

private:
  void restore(const Course & course)
  {
    if (frozen_) {
      return;
    }
    const auto & grid = course.grid;
    if (course.reference.poses.empty() || grid.header.frame_id != map_frame_ ||
      grid.info.resolution <= 0 || course.lidar_xy.empty())
    {
      RCLCPP_ERROR(get_logger(), "Invalid saved course");
      return;
    }
    frozen_matcher_ = std::make_unique<FrozenMapMatcher>(
      unpack_points(course.lidar_xy), unpack_points(course.lane_xy), grid.info.resolution);
    const auto & start = course.reference.poses.front().pose;
    start_seed_.emplace(start.position.x, start.position.y, tf2::getYaw(start.orientation));
    frozen_ = true;
    auto map = grid;
    auto lanes = course.lane_cells;
    auto reference = course.reference;
    map.header.stamp = now();
    reference.header.stamp = lanes.header.stamp = map.header.stamp;
    map_pub_->publish(map);
    lane_cells_pub_->publish(lanes);
    reference_pub_->publish(reference);
    RCLCPP_INFO(get_logger(), "Saved map loaded; waiting for start-line localization");
  }

  void on_initial_pose(const InitialPose & msg)
  {
    if (!frozen_matcher_ || msg.header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(), "2D Pose Estimate requires a loaded course and frame '%s'",
        map_frame_.c_str());
      return;
    }

    const auto & pose = msg.pose.pose;
    const auto & q = pose.orientation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
      !std::isfinite(norm) || norm < 1e-9)
    {
      RCLCPP_WARN(get_logger(), "Invalid 2D Pose Estimate");
      return;
    }
    const auto rotation = tf2::Quaternion(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    start_seed_.emplace(pose.position.x, pose.position.y, tf2::getYaw(rotation));
    pose_reset_stamp_ = now();
    failures_ = 0;
    recovering_ = true;  // Reuse the two-scan confirmation before declaring a valid pose.
    pending_recovery_.reset();
    last_recovery_attempt_.reset();
    publish_valid(false);
    std_msgs::msg::Header reset;
    reset.frame_id = map_frame_;
    reset.stamp = *pose_reset_stamp_;
    pose_reset_pub_->publish(reset);
    RCLCPP_INFO(get_logger(), "2D Pose Estimate received (%.2f, %.2f, %.2f rad); verifying scans",
      start_seed_->GetX(), start_seed_->GetY(), start_seed_->GetHeading());
  }

  void apply_pose_seed(const Pose2 & odom)
  {
    if (start_seed_) {
      correct_transform(odom, *start_seed_);
      start_seed_.reset();
    }
  }

  void configure_mapper(double min_distance, double min_heading)
  {
    mapper_.setParamUseScanMatching(true);
    mapper_.setParamDoLoopClosing(continuous_);
    if (continuous_) {
      // slam_toolbox 기본값 기준. 이 차량 트랙은 좁아서 루프 탐색 거리를 3 m로 둔다.
      mapper_.setParamLoopSearchMaximumDistance(loop_search_distance_);
      mapper_.setParamLoopMatchMaximumVarianceCoarse(3.0);
      mapper_.setParamLoopMatchMinimumResponseCoarse(loop_min_response_coarse_);
      mapper_.setParamLoopMatchMinimumResponseFine(loop_min_response_fine_);
      mapper_.SetScanSolver(&solver_);
    }
    mapper_.setParamUseScanBarycenter(true);
    mapper_.setParamMinimumTravelDistance(min_distance);
    mapper_.setParamMinimumTravelHeading(min_heading);
    mapper_.setParamLinkMatchMinimumResponseFine(0.10);
    mapper_.setParamLinkScanMaximumDistance(1.50);
    // The course selects its own bounded closure candidate and uses a separate matcher.
    mapper_.setParamLoopSearchSpaceDimension(1.0);
    mapper_.setParamLoopSearchSpaceResolution(0.025);
    mapper_.setParamLoopSearchSpaceSmearDeviation(0.075);
    mapper_.setParamCorrelationSearchSpaceDimension(0.10);
    mapper_.setParamCorrelationSearchSpaceResolution(0.01);
    mapper_.setParamCorrelationSearchSpaceSmearDeviation(0.10);
    mapper_.setParamDistanceVariancePenalty(0.01);
    mapper_.setParamAngleVariancePenalty(0.05);
    mapper_.setParamMinimumAnglePenalty(0.20);
    mapper_.setParamMinimumDistancePenalty(0.05);
    mapper_.setParamCoarseSearchAngleOffset(0.349);
    mapper_.setParamCoarseAngleResolution(0.0349);
    mapper_.setParamFineSearchAngleOffset(0.00349);
    mapper_.setParamUseResponseExpansion(false);
    mapper_.setParamScanBufferSize(10);
    mapper_.setParamScanBufferMaximumScanDistance(10.0);
    mapper_.setParamLoopMatchMinimumChainSize(10);
  }

  void configure_laser(const LaserScan & scan, const rclcpp::Time & stamp)
  {
    const auto offset = tf_buffer_.lookupTransform(
      base_frame_, scan.header.frame_id, stamp, rclcpp::Duration::from_seconds(0.04));
    tf2::Quaternion rotation;
    tf2::fromMsg(offset.transform.rotation, rotation);
    const tf2::Matrix3x3 axes(rotation);
    reversed_ = axes[2][2] < 0.0;
    const auto yaw = std::atan2(axes[1][0], axes[0][0]);
    scan_size_ = scan.ranges.size();
    scan_frame_ = scan.header.frame_id;
    angle_increment_ = scan.angle_increment;
    angle_min_ = scan.angle_min;
    const auto span = (scan_size_ - 1) * angle_increment_;
    const auto usable_min = std::max<double>(min_range_, scan.range_min);
    const auto usable_max = std::min<double>(max_range_, scan.range_max);
    if (!(usable_max > usable_min)) {
      throw std::invalid_argument("invalid laser range");
    }

    auto laser = std::unique_ptr<karto::LaserRangeFinder>(
      karto::LaserRangeFinder::CreateLaserRangeFinder(karto::LaserRangeFinder_Custom, laser_name_));
    laser->SetOffsetPose({offset.transform.translation.x, offset.transform.translation.y, yaw});
    laser->SetMinimumRange(usable_min);
    laser->SetMaximumRange(scan.range_max);
    laser->SetRangeThreshold(usable_max);
    laser->SetMinimumAngle(reversed_ ? -angle_min_ - span : angle_min_);
    laser->SetMaximumAngle(reversed_ ? -angle_min_ : angle_min_ + span);
    laser->SetAngularResolution(angle_increment_);
    laser->SetIs360Laser(false);
    dataset_.Add(laser.get());
    laser_ = laser.release();
    closure_matcher_.reset(karto::ScanMatcher::Create(&mapper_, 1.0, 0.025, 0.075, usable_max));
    if (!closure_matcher_) {
      throw std::runtime_error("could not create Karto loop closure matcher");
    }
  }

  std::unique_ptr<LocalizedRangeScan> make_scan(const LaserScan & scan)
  {
    karto::RangeReadingsVector readings;
    readings.reserve(scan_size_);
    std::size_t returns = 0;
    for (std::size_t i = 0; i < scan_size_; ++i) {
      const double range = scan.ranges[reversed_ ? scan_size_ - 1 - i : i];
      if (std::isfinite(range) && range > laser_->GetMinimumRange() && range < scan.range_max) {
        readings.push_back(range);
        returns += range < laser_->GetRangeThreshold();
      } else {
        readings.push_back(0.0);
      }
    }
    return returns >= 20 ? std::make_unique<LocalizedRangeScan>(laser_name_, readings) : nullptr;
  }

  SensorHits sensor_hits(const LaserScan & raw, const rclcpp::Time & stamp)
  {
    SensorHits hits;
    // 융합 전 원본으로 차선 뒤에 있는 실제 반사점도 보존한다.
    Points laser_points;
    for (std::size_t i = 0; i < raw.ranges.size(); ++i) {
      const double r = raw.ranges[i];
      if (!(r > laser_->GetMinimumRange() && r < laser_->GetRangeThreshold())) {
        continue;
      }
      const double a = raw.angle_min + static_cast<double>(i) * raw.angle_increment;
      laser_points.emplace_back(r * std::cos(a), (reversed_ ? -r : r) * std::sin(a));
    }
    append_transformed(hits.lidar, laser_points, laser_->GetOffsetPose());
    hits.lanes = camera_hits(stamp);
    return hits;
  }

  // Frozen-course tracking needs only the evenly spaced valid returns used by localize().
  SensorHits tracking_hits(const LaserScan & raw, const rclcpp::Time & stamp, const Pose2 & odom)
  {
    if (beam_directions_.size() != raw.ranges.size() ||
      cached_min_ != raw.angle_min || cached_increment_ != raw.angle_increment) {
      cached_min_ = raw.angle_min;
      cached_increment_ = raw.angle_increment;
      beam_directions_.clear();
      for (std::size_t i = 0; i < raw.ranges.size(); ++i) {
        const double angle = raw.angle_min + static_cast<double>(i) * raw.angle_increment;
        beam_directions_.emplace_back(std::cos(angle), std::sin(angle));
      }
    }
    valid_bins_.clear();
    for (std::size_t i = 0; i < raw.ranges.size(); ++i) {
      if (raw.ranges[i] > laser_->GetMinimumRange() && raw.ranges[i] < laser_->GetRangeThreshold()) {
        valid_bins_.push_back(i);
      }
    }
    const std::size_t count = std::min<std::size_t>(128, valid_bins_.size());
    Points selected;
    selected.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      const auto bin = valid_bins_[i * valid_bins_.size() / count];
      const auto & dir = beam_directions_[bin];
      const double range = raw.ranges[bin];
      selected.emplace_back(range * dir.GetX(), (reversed_ ? -range : range) * dir.GetY());
    }
    SensorHits hits;
    append_transformed(hits.lidar, selected, laser_->GetOffsetPose());
    if (cloud_sub_ && !selected.empty()) {
      hits.deskewed = deskew(raw, stamp, odom, hits.lidar);
    }
    hits.lanes = camera_hits(stamp);
    return hits;
  }

  bool deskew(const LaserScan & raw, const rclcpp::Time & stamp, const Pose2 & start, Points & points)
  {
    // The driver sorts LaserScan by angle. Use acquisition times from the same
    // revolution, never the sorted bin index or the previous revolution.
    const auto cloud = std::find_if(clouds_.rbegin(), clouds_.rend(), [&](const auto & c) {
      return c->header.stamp == raw.header.stamp && c->header.frame_id == raw.header.frame_id;
    });
    if (cloud == clouds_.rend() || !std::isfinite(raw.scan_time) ||
      raw.scan_time <= 0 || raw.scan_time > 0.30) {
      return false;
    }
    const auto & channels = (*cloud)->channels;
    const auto field = [&](const char * name) {
      return std::find_if(channels.begin(), channels.end(), [&](const auto & c) {return c.name == name;});
    };
    const auto bins = field("scan_bin"), times = field("stamps");
    if (bins == channels.end() || times == channels.end() || bins->values.size() != times->values.size()) {
      return false;
    }
    beam_times_.assign(raw.ranges.size(), -1.0f);
    for (std::size_t j = 0; j < bins->values.size(); ++j) {
      const float bin = bins->values[j];
      if (bin >= 0 && bin < beam_times_.size() && bin == std::floor(bin)) {
        beam_times_[static_cast<std::size_t>(bin)] = times->values[j];
      }
    }
    double duration = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto bin = valid_bins_[i * valid_bins_.size() / points.size()];
      const double t = beam_times_[bin];
      if (!(t >= 0.0 && t <= raw.scan_time * 1.01)) {
        return false;
      }
      duration = std::max(duration, t);
    }
    if (duration <= 0) {
      return false;
    }
    Pose2 end;
    try {
      end = planar_pose(tf_buffer_.lookupTransform(odom_frame_, base_frame_,
        stamp + rclcpp::Duration::from_seconds(duration), rclcpp::Duration::from_seconds(0)).transform);
    } catch (const tf2::TransformException &) {
      return false;
    }
    std::vector<double> fractions;
    fractions.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto bin = valid_bins_[i * valid_bins_.size() / points.size()];
      fractions.push_back(beam_times_[bin] / duration);
    }
    compensate_sweep(points, fractions, start, end);
    return true;
  }

  Points camera_hits(const rclcpp::Time & stamp)
  {
    Points result;
    for (const auto & history : paths_) {
      for (auto it = history.rbegin(); it != history.rend(); ++it) {
        const auto & path = **it;
        const rclcpp::Time exposure(path.header.stamp, stamp.get_clock_type());
        if (exposure > stamp) {
          continue;
        }
        if ((stamp - exposure).seconds() > 0.15 || path.poses.empty()) {
          break;
        }
        try {
          // 영상 촬영 시점과 LiDAR 스캔 시점 사이의 차량 이동을 보상한다.
          const auto tf = tf_buffer_.lookupTransform(base_frame_, stamp, path.header.frame_id,
            exposure, odom_frame_, rclcpp::Duration::from_seconds(0.015));
          Points lane;
          for (const auto & ps : path.poses) {
            const auto & p = ps.pose.position;
            if (std::isfinite(p.x) && std::isfinite(p.y)) {
              lane.emplace_back(p.x, p.y);
            }
          }
          append_transformed(result, lane, planar_pose(tf.transform));
        } catch (const tf2::TransformException & ex) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Lane TF unavailable: %s", ex.what());
        }
        break;
      }
    }
    return result;
  }

  void on_scan(const LaserScan & scan, const LaserScan * raw = nullptr)
  {
    if (course_sub_ && !frozen_) {
      return;
    }
    if (scan.ranges.size() < 20 || !std::isfinite(scan.angle_min) ||
      !std::isfinite(scan.angle_increment) || scan.angle_increment <= 0.0 ||
      !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max))
    {
      publish_valid(false);
      return;
    }
    const rclcpp::Time stamp(scan.header.stamp, get_clock()->get_clock_type());
    if ((now() - stamp).seconds() > 0.30 ||
      (pose_reset_stamp_ && stamp < *pose_reset_stamp_) ||
      (last_processed_ && (stamp - *last_processed_).seconds() < min_scan_interval_))
    {
      return;
    }

    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
    try {
      const auto odom = planar_pose(tf_buffer_.lookupTransform(
        odom_frame_, base_frame_, stamp, rclcpp::Duration::from_seconds(0.04)).transform);
      if (!laser_) {
        configure_laser(scan, stamp);
      }
      if (scan.header.frame_id != scan_frame_ || scan.ranges.size() != scan_size_ ||
        std::abs(scan.angle_increment - angle_increment_) > 1e-6 ||
        std::abs(scan.angle_min - angle_min_) > 1e-6)
      {
        publish_valid(false);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Laser geometry changed");
        return;
      }
      SensorHits hits;
      if (raw) {
        if (raw->header.frame_id != scan_frame_ || raw->ranges.size() != scan_size_ ||
          raw->angle_min != scan.angle_min || raw->angle_increment != scan.angle_increment)
        {
          publish_valid(false);
          return;
        }
        apply_pose_seed(odom);
        if (frozen_) {
          const auto prepared_at = Clock::now();
          hits = tracking_hits(*raw, stamp, odom);
          const auto match_at = Clock::now();
          last_processed_ = stamp;
          const bool valid = localize(hits, odom, stamp);
          const auto end = Clock::now();
          publish_valid(valid);
          if (timing_pub_) {
            using Ms = std::chrono::duration<float, std::milli>;
            msg::LocalizationTiming timing;
            timing.header = raw->header;
            timing.finished = now();
            timing.valid = valid;
            timing.deskewed = hits.deskewed;
            timing.tf_ms = Ms(prepared_at - begin).count();
            timing.preparation_ms = Ms(match_at - prepared_at).count();
            timing.match_ms = Ms(end - match_at).count();
            timing_pub_->publish(timing);
          }
          return;
        }
        hits = sensor_hits(*raw, stamp);
      }
      auto observation = make_scan(scan);
      last_processed_ = stamp;
      if (!observation) {
        publish_valid(false);
        return;
      }
      observation->SetTime(stamp.seconds());
      observation->SetOdometricPose(odom);
      observation->SetCorrectedPose(odom);

      if (frozen_) {
        apply_pose_seed(odom);
        observation->SetCorrectedPose(Pose2());
        hits.lidar = observation->GetPointReadings(true);
        publish_valid(localize(hits, odom, stamp));
      } else {
        add_keyframe(std::move(observation), odom, stamp, std::move(hits));
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Scan TF unavailable: %s", ex.what());
      publish_valid(false);
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "Scan rejected: %s", ex.what());
      publish_valid(false);
    }
  }

  void add_keyframe(
    std::unique_ptr<LocalizedRangeScan> scan, const Pose2 & odom, const rclcpp::Time & stamp,
    SensorHits hits)
  {
    const auto computes_before = solver_.compute_count();
    if (mapper_.Process(scan.get())) {
      if (continuous_ && solver_.compute_count() != computes_before) {
        ++loop_closures_;
        RCLCPP_INFO(get_logger(), "루프 닫힘 #%d: 키프레임 %zu개, 제약 %zu개 → 전체 자세 그래프 재최적화",
          loop_closures_, keyframes_.size() + 1, solver_.constraint_count());
        std_msgs::msg::Int32 n;
        n.data = loop_closures_;
        loop_pub_->publish(n);
      }
      if (!keyframes_.empty()) {
        odom_distance_ += distance(keyframes_.back()->GetOdometricPose(), odom);
      }
      auto * stored = scan.get();
      dataset_.Add(scan.release());
      keyframes_.push_back(stored);
      if (!separate_layers_) {
        hits.lanes = camera_hits(stamp);
      }
      keyframe_hits_.push_back(std::move(hits));
      if (odom_distance_ <= 2.5) {
        start_chain_.push_back(stored);
      }
      correct_transform(odom, stored->GetCorrectedPose());

      if (closure_deadline_ && stamp <= *closure_deadline_ && try_close(*stored, odom)) {
        freeze(stamp, true);
      }
    }
    if (closure_deadline_ && !frozen_ && stamp > *closure_deadline_ && !keyframes_.empty()) {
      freeze(stamp, false);
    }
  }

  bool try_close(LocalizedRangeScan & last, const Pose2 & odom)
  {
    if (odom_distance_ < min_lap_distance_ || start_chain_.size() < 5 ||
      !within(odom, start_chain_.front()->GetOdometricPose(), closure_gate_distance_, 0.70))
    {
      return false;
    }
    const auto mapped = last.GetCorrectedPose();
    Pose2 matched_laser;
    karto::Matrix3 covariance;
    const double response = closure_matcher_->MatchScan(
      &last, start_chain_, matched_laser, covariance, false);
    const auto matched = last.GetCorrectedAt(matched_laser);
    if (!(response >= closure_min_response_) ||
      !within(matched, mapped, closure_max_translation_, closure_max_heading_) ||
      !within(matched, odom, closure_max_translation_, closure_max_heading_))
    {
      RCLCPP_INFO(
        get_logger(), "Loop candidate rejected: score %.2f, map shift %.2f m, odom shift %.2f m",
        response, distance(matched, mapped), distance(matched, odom));
      return false;
    }
    const auto anchor = *std::min_element(
      start_chain_.begin(), start_chain_.end(), [&matched](const auto * a, const auto * b) {
        return distance(a->GetCorrectedPose(), matched) < distance(b->GetCorrectedPose(), matched);
      });
    const auto corrections = optimize_loop(
      keyframes_, *mapper_.GetGraph(), *anchor, matched, covariance,
      closure_max_translation_, closure_max_heading_);
    if (!corrections) {
      RCLCPP_INFO(get_logger(), "Loop candidate rejected by pose graph validation");
      return false;
    }
    for (std::size_t i = 0; i < keyframes_.size(); ++i) {
      keyframes_[i]->SetCorrectedPoseAndUpdate((*corrections)[i]);
    }
    correct_transform(odom, last.GetCorrectedPose());
    RCLCPP_INFO(
      get_logger(), "First-lap loop accepted: score %.2f, translation %.3f m",
      response, distance(last.GetCorrectedPose(), mapped));
    return true;
  }

  bool localize(
    const SensorHits & hits, const Pose2 & odom, const rclcpp::Time & stamp)
  {
    if (!frozen_matcher_) {
      return false;
    }
    const auto predicted = karto::Transform(Pose2(), map_from_odom_).TransformPose(odom);
    if (hits.lidar.size() + hits.lanes.size() < (separate_layers_ ? 8u : 20u)) {
      return false;
    }
    const auto reduced = hits.lidar.size() > 128 ? sampled(hits.lidar, 128) : Points{};
    const auto & points = reduced.empty() ? hits.lidar : reduced;
    const auto lanes = sampled(hits.lanes, 64);

    const auto tracked = frozen_matcher_->track(
      predicted, points, localization_max_translation_, localization_max_heading_, odom_prior_, lanes);
    if (!recovering_ && tracked.response >= localization_min_response_) {
      failures_ = 0;
      correct_transform(odom, tracked.pose, stamp);
      return true;
    }
    if (!recovering_ && ++failures_ < 3) {
      return false;
    }
    if (!recovering_) {
      recovering_ = true;
      RCLCPP_WARN(
        get_logger(), "Local scan match lost (score %.2f); widening search", tracked.response);
    }
    if (last_recovery_attempt_ && (stamp - *last_recovery_attempt_).seconds() < 0.25) {
      return false;
    }
    if (last_recovery_attempt_ && (stamp - *last_recovery_attempt_).seconds() > 0.75) {
      pending_recovery_.reset();
    }
    last_recovery_attempt_ = stamp;

    // Prefer the odom prediction again if subsequent local scans agree. Once lost,
    // require the same map-to-odom correction on two different scans before resuming.
    const auto recovered = tracked.response >= relocalization_min_response_ ?
      std::optional<Match>(tracked) : frozen_matcher_->recover(
      predicted, points, relocalization_max_translation_, relocalization_max_heading_,
      relocalization_min_response_, lanes);
    if (!recovered) {
      pending_recovery_.reset();
      return false;
    }
    const auto candidate = karto::Transform(odom, recovered->pose).TransformPose(Pose2());
    const bool confirmed = pending_recovery_ &&
      within(karto::Transform(Pose2(), *pending_recovery_).TransformPose(odom),
      recovered->pose, 0.16, 0.075);
    pending_recovery_ = candidate;
    if (!confirmed) {
      return false;
    }
    recovering_ = false;
    failures_ = 0;
    pending_recovery_.reset();
    correct_transform(odom, recovered->pose, stamp);
    publish_transform();
    RCLCPP_INFO(
      get_logger(), "Localization recovered: score %.2f, shift %.2f m",
      recovered->response, distance(recovered->pose, predicted));
    return true;
  }

  void correct_transform(const Pose2 & odom, const Pose2 & corrected,
    std::optional<rclcpp::Time> source = std::nullopt)
  {
    correction_source_ = source;
    map_from_odom_ = karto::Transform(odom, corrected).TransformPose(Pose2());
    have_map_transform_ = true;
  }

  void publish_transform()
  {
    const auto stamp = now();
    if (!have_map_transform_) {
      return;
    }
    // Keep the last map correction for dead reckoning. The planner separately gates on scan match validity.
    geometry_msgs::msg::TransformStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = map_frame_;
    message.child_frame_id = odom_frame_;
    message.transform.translation.x = map_from_odom_.GetX();
    message.transform.translation.y = map_from_odom_.GetY();
    message.transform.rotation = quaternion(map_from_odom_.GetHeading());
    tf_broadcaster_.sendTransform(message);
    if (correction_pub_ && correction_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::TimeReference trace;
      trace.header = message.header;
      if (correction_source_) {
        trace.time_ref = *correction_source_;
      }
      trace.source = "localization_scan";
      correction_pub_->publish(trace);
    }
  }

  void publish_valid(bool valid)
  {
    std_msgs::msg::Bool msg;
    msg.data = valid;
    valid_pub_->publish(msg);
  }

  bool publish_map(const rclcpp::Time & stamp, bool build_snapshot = false)
  {
    const auto grid = std::unique_ptr<karto::OccupancyGrid>(
      karto::OccupancyGrid::CreateFromScans(keyframes_, resolution_, 2, 0.10));
    if (!grid || grid->GetWidth() <= 0 || grid->GetHeight() <= 0) {
      return false;
    }
    SensorHits map;
    for (std::size_t i = 0; i < keyframe_hits_.size(); ++i) {
      const auto pose = keyframes_[i]->GetCorrectedPose();
      append_transformed(map.lanes, keyframe_hits_[i].lanes, pose);
      if ((frozen_ || build_snapshot) && separate_layers_) {
        append_transformed(map.lidar, keyframe_hits_[i].lidar, pose);
      }
    }
    if (frozen_) {
      if (separate_layers_) {
        frozen_matcher_ = std::make_unique<FrozenMapMatcher>(map.lidar, map.lanes, resolution_);
        RCLCPP_INFO(get_logger(), "Frozen sensor layers: %zu LiDAR hits, %zu lane hits",
          map.lidar.size(), map.lanes.size());
      } else {
        frozen_matcher_ = std::make_unique<FrozenMapMatcher>(*grid);
      }
      keyframe_hits_.clear();
    }
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = map_frame_;
    msg.info.map_load_time = stamp;
    msg.info.resolution = static_cast<float>(resolution_);
    msg.info.width = static_cast<uint32_t>(grid->GetWidth());
    msg.info.height = static_cast<uint32_t>(grid->GetHeight());
    const auto origin = grid->GetCoordinateConverter()->GetOffset();
    msg.info.origin.position.x = origin.GetX();
    msg.info.origin.position.y = origin.GetY();
    msg.info.origin.orientation.w = 1.0;
    nav_msgs::msg::GridCells lanes;
    lanes.header = msg.header;
    lanes.cell_width = lanes.cell_height = msg.info.resolution;
    // 차선 샘플 간격은 10 cm다. 인접한 5 cm 점유 셀까지 확인해 RViz 지도 셀과 맞춘다.
    std::vector<bool> lane_mask(msg.info.width * msg.info.height);
    for (const auto & point : map.lanes) {
      const auto cell = grid->WorldToGrid(point);
      for (int y = cell.GetY() - 1; y <= cell.GetY() + 1; ++y) {
        for (int x = cell.GetX() - 1; x <= cell.GetX() + 1; ++x) {
          if (grid->IsValidGridIndex({x, y})) {
            lane_mask[y * msg.info.width + x] = true;
          }
        }
      }
    }
    msg.data.reserve(static_cast<std::size_t>(msg.info.width) * msg.info.height);
    for (int y = 0; y < grid->GetHeight(); ++y) {
      const auto * row = grid->GetDataPointer() + y * grid->GetWidthStep();
      for (int x = 0; x < grid->GetWidth(); ++x) {
        const auto cell = row[x];
        if (cell == karto::GridStates_Occupied && lane_mask[y * msg.info.width + x]) {
          geometry_msgs::msg::Point center;
          center.x = origin.GetX() + (x + 0.5) * resolution_;
          center.y = origin.GetY() + (y + 0.5) * resolution_;
          center.z = 0.01;
          lanes.cells.push_back(center);
        }
        msg.data.push_back(
          cell == karto::GridStates_Occupied ? 100 : cell == karto::GridStates_Free ? 0 : -1);
      }
    }
    if ((frozen_ || build_snapshot) && course_pub_) {
      snapshot_ = std::make_unique<Course>();
      snapshot_->grid = msg;
      snapshot_->lane_cells = lanes;
      snapshot_->lidar_xy = pack_points(map.lidar);
      snapshot_->lane_xy = pack_points(map.lanes);
    }
    map_pub_->publish(msg);
    lane_cells_pub_->publish(lanes);
    return true;
  }

  nav_msgs::msg::Path make_reference(const rclcpp::Time & stamp) const
  {
    nav_msgs::msg::Path reference;
    reference.header.stamp = stamp;
    reference.header.frame_id = map_frame_;
    reference.poses.reserve(keyframes_.size());
    for (const auto * frame : keyframes_) {
      const auto & pose = frame->GetCorrectedPose();
      geometry_msgs::msg::PoseStamped p;
      p.header = reference.header;
      p.pose.position.x = pose.GetX();
      p.pose.position.y = pose.GetY();
      p.pose.orientation = quaternion(pose.GetHeading());
      reference.poses.push_back(p);
    }
    return reference;
  }

  // 연속 매핑: 현재 (루프 닫기로 보정된) 키프레임으로 지도·센서 레이어·궤적 스냅숏을 내보낸다.
  bool publish_snapshot(const char * why)
  {
    if (!continuous_ || frozen_ || keyframes_.empty() || !course_pub_) {
      return false;
    }
    const auto stamp = now();
    if (!publish_map(stamp, true) || !snapshot_) {
      return false;
    }
    snapshot_->reference = make_reference(stamp);
    course_pub_->publish(std::move(snapshot_));
    RCLCPP_INFO(get_logger(), "지도 스냅숏 (%s): 키프레임 %zu개, 루프 닫힘 %d회",
      why, keyframes_.size(), loop_closures_);
    return true;
  }

  void freeze(const rclcpp::Time & stamp, bool closed)
  {
    frozen_ = true;
    if (!publish_map(stamp)) {
      RCLCPP_ERROR(get_logger(), "Failed to publish a frozen map");
      return;
    }
    const auto reference = make_reference(stamp);
    if (!closed) {
      RCLCPP_WARN(get_logger(), "No validated first-lap loop; frozen draft for reactive driving");
      if (snapshot_ && draft_pub_) {
        snapshot_->reference = reference;
        draft_pub_->publish(std::move(snapshot_));
        RCLCPP_WARN(get_logger(), "Draft map published for saving (%zu keyframes)", keyframes_.size());
      }
      return;
    }
    reference_pub_->publish(reference);
    if (snapshot_) {
      snapshot_->reference = reference;
      course_pub_->publish(std::move(snapshot_));
    }
    RCLCPP_INFO(get_logger(), "Frozen map and reference published (%zu keyframes)", keyframes_.size());
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  karto::Dataset dataset_;
  karto::Mapper mapper_;
  const karto::Name laser_name_{"track_laser"};
  karto::LaserRangeFinder * laser_ = nullptr;
  std::unique_ptr<karto::ScanMatcher> closure_matcher_;
  std::unique_ptr<FrozenMapMatcher> frozen_matcher_;
  using ScanPair = message_filters::TimeSynchronizer<LaserScan, LaserScan>;
  message_filters::Subscriber<LaserScan> raw_filter_, fused_filter_;
  std::unique_ptr<ScanPair> scan_pair_;
  std::array<rclcpp::Subscription<Path>::SharedPtr, 2> lane_subs_;
  std::array<std::deque<Path::ConstSharedPtr>, 2> paths_;
  std::vector<SensorHits> keyframe_hits_;
  bool separate_layers_ = false;
  LocalizedRangeScanVector keyframes_;
  LocalizedRangeScanVector start_chain_;
  Pose2 map_from_odom_;
  std::optional<rclcpp::Time> last_processed_;
  std::optional<rclcpp::Time> closure_deadline_;
  std::optional<rclcpp::Time> last_recovery_attempt_;
  std::optional<Pose2> pending_recovery_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string scan_frame_;
  double resolution_;
  double min_range_;
  double max_range_;
  double min_scan_interval_;
  double min_lap_distance_;
  double closure_wait_;
  double closure_gate_distance_;
  double closure_max_translation_;
  double closure_max_heading_;
  double closure_min_response_;
  double localization_max_translation_;
  double localization_max_heading_;
  double localization_min_response_;
  double relocalization_max_translation_;
  double relocalization_max_heading_;
  double relocalization_min_response_;
  OdomPrior odom_prior_;
  std::unique_ptr<Course> snapshot_;
  std::optional<Pose2> start_seed_;
  std::optional<rclcpp::Time> pose_reset_stamp_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pose_reset_pub_;
  rclcpp::Subscription<InitialPose>::SharedPtr initial_pose_sub_;
  bool have_map_transform_ = false;
  rclcpp::Publisher<Course>::SharedPtr course_pub_;
  rclcpp::Publisher<Course>::SharedPtr draft_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr loop_pub_;
  rclcpp::TimerBase::SharedPtr snapshot_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  CeresScanSolver solver_;
  bool continuous_ = false;
  double snapshot_interval_ = 10.0;
  double loop_search_distance_ = 3.0;
  double loop_min_response_coarse_ = 0.35;
  double loop_min_response_fine_ = 0.45;
  int loop_closures_ = 0;
  rclcpp::Subscription<Course>::SharedPtr course_sub_;
  double angle_increment_ = 0.0;
  double angle_min_ = 0.0;
  double odom_distance_ = 0.0;
  using Cloud = sensor_msgs::msg::PointCloud;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  std::deque<Cloud::ConstSharedPtr> clouds_;
  Points beam_directions_;
  std::vector<std::size_t> valid_bins_;
  std::vector<float> beam_times_;
  float cached_min_ = 0, cached_increment_ = 0;
  std::optional<rclcpp::Time> correction_source_;
  rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr correction_pub_;
  rclcpp::Publisher<msg::LocalizationTiming>::SharedPtr timing_pub_;
  std::size_t scan_size_ = 0;
  int failures_ = 0;
  bool recovering_ = false;
  bool reversed_ = false;
  bool frozen_ = false;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::GridCells>::SharedPtr lane_cells_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr reference_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr lap_sub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::TimerBase::SharedPtr transform_timer_;
};
}  // namespace track_slam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<track_slam::TrackSlam>());
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("track_slam"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
