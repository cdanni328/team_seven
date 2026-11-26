// SPDX-License-Identifier: Apache-2.0
#include "localization.hpp"
#include "pose_graph.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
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
    reference_pub_ = create_publisher<nav_msgs::msg::Path>("/track_slam/reference", latched);
    valid_pub_ = create_publisher<std_msgs::msg::Bool>("/track_slam/localization_ok", 10);
    lap_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/lap", 10, [this](std_msgs::msg::Int32::ConstSharedPtr lap) {
        if (lap->data == 1 && !closure_deadline_ && !frozen_) {
          closure_deadline_ = now() + rclcpp::Duration::from_seconds(closure_wait_);
        }
      });
    scan_sub_ = create_subscription<LaserScan>(
      scan_topic, rclcpp::SensorDataQoS().keep_last(2),
      [this](LaserScan::ConstSharedPtr scan) {on_scan(*scan);});
    map_timer_ = create_wall_timer(
      std::chrono::duration<double>(map_interval), [this]() {
        if (!frozen_ && !keyframes_.empty()) {
          publish_map(now());
        }
      });
    transform_timer_ = create_wall_timer(
      std::chrono::milliseconds(20), [this]() {publish_transform();});
  }

private:
  void configure_mapper(double min_distance, double min_heading)
  {
    mapper_.setParamUseScanMatching(true);
    mapper_.setParamDoLoopClosing(false);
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

  void on_scan(const LaserScan & scan)
  {
    if (scan.ranges.size() < 20 || !std::isfinite(scan.angle_min) ||
      !std::isfinite(scan.angle_increment) || scan.angle_increment <= 0.0 ||
      !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max))
    {
      publish_valid(false);
      return;
    }
    const rclcpp::Time stamp(scan.header.stamp, get_clock()->get_clock_type());
    if ((now() - stamp).seconds() > 0.30 ||
      (last_processed_ && (stamp - *last_processed_).seconds() < min_scan_interval_))
    {
      return;
    }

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
        publish_valid(localize(*observation, odom, stamp));
      } else {
        add_keyframe(std::move(observation), odom, stamp);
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
    std::unique_ptr<LocalizedRangeScan> scan, const Pose2 & odom, const rclcpp::Time & stamp)
  {
    if (mapper_.Process(scan.get())) {
      if (!keyframes_.empty()) {
        odom_distance_ += distance(keyframes_.back()->GetOdometricPose(), odom);
      }
      auto * stored = scan.get();
      dataset_.Add(scan.release());
      keyframes_.push_back(stored);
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
    LocalizedRangeScan & observation, const Pose2 & odom, const rclcpp::Time & stamp)
  {
    if (!frozen_matcher_) {
      return false;
    }
    const auto predicted = karto::Transform(Pose2(), map_from_odom_).TransformPose(odom);
    observation.SetCorrectedPose(Pose2());
    const auto & returns = observation.GetPointReadings(true);
    if (returns.size() < 20) {
      return false;
    }
    karto::PointVectorDouble points;
    const auto count = std::min<std::size_t>(128, returns.size());
    points.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
      points.push_back(returns[i * returns.size() / count]);
    }

    const auto tracked = frozen_matcher_->track(
      predicted, points, localization_max_translation_, localization_max_heading_, odom_prior_);
    if (!recovering_ && tracked.response >= localization_min_response_) {
      failures_ = 0;
      correct_transform(odom, tracked.pose);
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
      relocalization_min_response_);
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
    correct_transform(odom, recovered->pose);
    publish_transform();
    RCLCPP_INFO(
      get_logger(), "Localization recovered: score %.2f, shift %.2f m",
      recovered->response, distance(recovered->pose, predicted));
    return true;
  }

  void correct_transform(const Pose2 & odom, const Pose2 & corrected)
  {
    map_from_odom_ = karto::Transform(odom, corrected).TransformPose(Pose2());
  }

  void publish_transform()
  {
    const auto stamp = now();
    if (keyframes_.empty()) {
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
  }

  void publish_valid(bool valid)
  {
    std_msgs::msg::Bool msg;
    msg.data = valid;
    valid_pub_->publish(msg);
  }

  bool publish_map(const rclcpp::Time & stamp)
  {
    const auto grid = std::unique_ptr<karto::OccupancyGrid>(
      karto::OccupancyGrid::CreateFromScans(keyframes_, resolution_, 2, 0.10));
    if (!grid || grid->GetWidth() <= 0 || grid->GetHeight() <= 0) {
      return false;
    }
    if (frozen_) {
      frozen_matcher_ = std::make_unique<FrozenMapMatcher>(*grid);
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
    msg.data.reserve(static_cast<std::size_t>(msg.info.width) * msg.info.height);
    for (int y = 0; y < grid->GetHeight(); ++y) {
      const auto * row = grid->GetDataPointer() + y * grid->GetWidthStep();
      for (int x = 0; x < grid->GetWidth(); ++x) {
        const auto cell = row[x];
        msg.data.push_back(
          cell == karto::GridStates_Occupied ? 100 : cell == karto::GridStates_Free ? 0 : -1);
      }
    }
    map_pub_->publish(msg);
    return true;
  }

  void freeze(const rclcpp::Time & stamp, bool closed)
  {
    frozen_ = true;
    if (!publish_map(stamp)) {
      RCLCPP_ERROR(get_logger(), "Failed to publish a frozen map");
      return;
    }
    if (!closed) {
      RCLCPP_WARN(get_logger(), "No validated first-lap loop; frozen draft for reactive driving");
      return;
    }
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
    reference_pub_->publish(reference);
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
  double angle_increment_ = 0.0;
  double angle_min_ = 0.0;
  double odom_distance_ = 0.0;
  std::size_t scan_size_ = 0;
  int failures_ = 0;
  bool recovering_ = false;
  bool reversed_ = false;
  bool frozen_ = false;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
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
