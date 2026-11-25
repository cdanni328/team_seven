// 원본 LiDAR의 빈 공간과 카메라 중심선을 같은 Pure Pursuit로 추종한다.
// /drive(mode_manager 최종 출력)를 구독해서 현재 속도와 '아직 바퀴에 도착 안 한 명령'을 알아낸다 (지연 보상).
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "duct_follower/duct_logic.hpp"

using ackermann_msgs::msg::AckermannDriveStamped;
using nav_msgs::msg::Path;
using sensor_msgs::msg::LaserScan;
using visualization_msgs::msg::Marker;

class DuctFollower : public rclcpp::Node
{
public:
  DuctFollower()
  : Node("duct_follower")
  {
    p_.max_speed = declare_parameter("max_speed", p_.max_speed);
    p_.bubble = declare_parameter("bubble", p_.bubble);
    p_.max_dist = declare_parameter("max_dist", p_.max_dist);
    p_.track_width = declare_parameter("track_width", p_.track_width);
    p_.fov_deg = declare_parameter("fov_deg", p_.fov_deg);
    p_.smooth_deg = declare_parameter("smooth_deg", p_.smooth_deg);
    p_.disp_thresh = declare_parameter("disp_thresh", p_.disp_thresh);
    p_.depth_weight = declare_parameter("depth_weight", p_.depth_weight);
    p_.max_steer = declare_parameter("max_steer", p_.max_steer);
    p_.lidar_pp = declare_parameter("lidar_pp", p_.lidar_pp);
    p_.wheelbase = declare_parameter("wheelbase", p_.wheelbase);
    p_.a_lat = declare_parameter("a_lat", p_.a_lat);
    p_.a_brake = declare_parameter("a_brake", p_.a_brake);
    p_.stop_margin = declare_parameter("stop_margin", p_.stop_margin);
    p_.car_half_w = declare_parameter("car_half_w", p_.car_half_w);
    p_.v_min = declare_parameter("v_min", p_.v_min);
    p_.q_l1 = declare_parameter("q_l1", p_.q_l1);
    p_.m_l1 = declare_parameter("m_l1", p_.m_l1);
    p_.l1_min = declare_parameter("l1_min", p_.l1_min);
    p_.l1_max = declare_parameter("l1_max", p_.l1_max);
    rate_hz_ = declare_parameter("rate_hz", 40.0);
    predict_t_ = declare_parameter("predict_t", 0.1);
    scan_timeout_ = declare_parameter("scan_timeout", 0.25);
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    const auto fused_topic = declare_parameter<std::string>("fused_scan_topic", "/scan_fused");
    lane_timeout_ = declare_parameter("lane_timeout", 0.25);
    lane_min_path_ = declare_parameter("lane_min_path", 1.0);
    lane_transition_speed_ = declare_parameter("lane_transition_speed", 0.65);
    const auto drive_feedback_topic = declare_parameter<std::string>("drive_feedback_topic", "/drive");
    const auto out_topic = declare_parameter<std::string>("out_topic", "/duct/drive");

    scan_sub_ = create_subscription<LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      [this](LaserScan::ConstSharedPtr msg) {scan_ = msg;});
    fused_sub_ = create_subscription<LaserScan>(
      fused_topic, rclcpp::SensorDataQoS(),
      [this](LaserScan::ConstSharedPtr msg) {fused_ = msg;});
    center_sub_ = create_subscription<Path>(
      "/lane/center_path", 10, [this](Path::ConstSharedPtr msg) {center_ = msg;});
    left_sub_ = create_subscription<Path>(
      "/lane/left_path", 10, [this](Path::ConstSharedPtr msg) {left_ = msg;});
    right_sub_ = create_subscription<Path>(
      "/lane/right_path", 10, [this](Path::ConstSharedPtr msg) {right_ = msg;});
    drive_sub_ = create_subscription<AckermannDriveStamped>(
      drive_feedback_topic, 10,
      [this](AckermannDriveStamped::ConstSharedPtr msg) {
        speed_now_ = msg->drive.speed;
        history_.emplace_back(
          now_s(), std::make_pair(static_cast<double>(msg->drive.speed), static_cast<double>(msg->drive.steering_angle)));
      });
    pub_ = create_publisher<AckermannDriveStamped>(out_topic, 10);
    lane_pub_ = create_publisher<AckermannDriveStamped>("/lane/drive", 10);
    lane_ok_pub_ = create_publisher<std_msgs::msg::Bool>("/lane/ok", 10);
    limit_pub_ = create_publisher<std_msgs::msg::Float32>("/control/speed_limit", 10);
    marker_pub_ = create_publisher<Marker>("/duct/target", 10);

    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {return on_params(params);});

    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this]() {step();});
    RCLCPP_INFO(
      get_logger(), "duct_follower 시작: 최고 %.1f m/s, 트랙폭 %.1f m, bubble %.2f m, LiDAR PP %s, 지연보상 %.2f s",
      p_.max_speed, p_.track_width, p_.bubble, p_.lidar_pp ? "켬" : "끔", predict_t_);
  }

private:
  double now_s() {return now().seconds();}

  bool fresh(const builtin_interfaces::msg::Time & stamp, double t, double timeout) const
  {
    const double age = t - (stamp.sec + 1e-9 * stamp.nanosec);
    return age >= -0.05 && age <= timeout;
  }

  bool scan_ready(const LaserScan::ConstSharedPtr & scan, double t) const
  {
    return scan && fresh(scan->header.stamp, t, scan_timeout_) &&
           std::isfinite(scan->angle_min) && std::isfinite(scan->angle_increment) &&
           scan->angle_increment > 0.0;
  }

  std::vector<float> corrected_scan(
    const LaserScan & scan, const duct_follower::Motion & motion) const
  {
    auto ranges = scan.ranges;
    for (auto & range : ranges) {
      if (range < scan.range_min || range > scan.range_max) {
        range = std::numeric_limits<float>::infinity();
      }
    }
    if (predict_t_ <= 0.0) {
      return ranges;
    }
    return duct_follower::future_scan(ranges, scan.angle_min, scan.angle_increment, motion);
  }

  std::vector<duct_follower::Point> camera_points(
    const Path::ConstSharedPtr & path, double t, const duct_follower::Motion & motion) const
  {
    std::vector<duct_follower::Point> result;
    if (!path || path->header.frame_id != "base_link" ||
      !fresh(path->header.stamp, t, lane_timeout_))
    {
      return result;
    }
    const double c = std::cos(motion.dyaw), s = std::sin(motion.dyaw);
    for (const auto & pose : path->poses) {
      const double dx = pose.pose.position.x - motion.dx;
      const double dy = pose.pose.position.y - motion.dy;
      const double x = c * dx + s * dy, y = -s * dx + c * dy;
      if (x > 0.05 && std::hypot(x, y) <= 3.0) {
        result.push_back({x, y});
      }
    }
    return result;
  }

  duct_follower::Command lane_command(
    double t, const duct_follower::Motion & motion, const std::vector<duct_follower::Point> & points,
    const std::vector<float> & ranges, bool lane_ok) const
  {
    if (lane_ok) {
      const double l1 = duct_follower::lookahead(speed_now_, p_);
      const auto target = *std::min_element(points.begin(), points.end(), [l1](auto a, auto b) {
        return std::abs(std::hypot(a.x, a.y) - l1) < std::abs(std::hypot(b.x, b.y) - l1);
      });
      auto cmd = duct_follower::pursue(target, points.back(), p_);
      const auto left = camera_points(left_, t, motion);
      const auto right = camera_points(right_, t, motion);
      const double k = std::tan(cmd.steering) / p_.wheelbase;
      if (!duct_follower::inside_lane(target.x, k, left, right, p_.car_half_w)) {
        cmd.speed = 0.0;
      }
      return cmd;
    }

    // 차선 끝에서는 양옆에 실제 벽이나 가상 벽이 보일 때만 통로를 따라 저속으로 연결한다.
    const bool use_fused = scan_ready(fused_, t) && scan_->header.frame_id == fused_->header.frame_id;
    const auto & scan = use_fused ? *fused_ : *scan_;
    const auto guide = use_fused ? corrected_scan(scan, motion) : ranges;
    if (!duct_follower::has_forward_corridor(guide, scan.angle_min, scan.angle_increment)) {
      return {};
    }
    const auto gap = duct_follower::plan(guide, scan.angle_min, scan.angle_increment, p_);
    auto cmd = duct_follower::follow_gap(gap, speed_now_, p_);
    cmd.speed = std::min({
      cmd.speed, lane_transition_speed_,
      duct_follower::obstacle_speed_limit(guide, scan.angle_min, scan.angle_increment, p_)});
    return cmd;
  }

  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & params)
  {
    // 트랙에서 `ros2 param set /duct_follower 이름 값`으로 바로 튜닝할 수 있게
    for (const auto & prm : params) {
      const auto & n = prm.get_name();
      if (n == "max_speed") {p_.max_speed = prm.as_double();}
      else if (n == "bubble") {p_.bubble = prm.as_double();}
      else if (n == "track_width") {p_.track_width = prm.as_double();}
      else if (n == "fov_deg") {p_.fov_deg = prm.as_double();}
      else if (n == "disp_thresh") {p_.disp_thresh = prm.as_double();}
      else if (n == "max_steer") {p_.max_steer = prm.as_double();}
      else if (n == "lidar_pp") {p_.lidar_pp = prm.as_bool();}
      else if (n == "a_lat") {p_.a_lat = prm.as_double();}
      else if (n == "a_brake") {p_.a_brake = prm.as_double();}
      else if (n == "stop_margin") {p_.stop_margin = prm.as_double();}
      else if (n == "predict_t") {predict_t_ = prm.as_double();}
    }
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    return res;
  }

  void step()
  {
    const double t = now_s();
    const auto c0 = std::chrono::steady_clock::now();

    // 지연 보상: 최근 predict_t초 동안 보낸 명령으로 미래 위치를 예측하고, LiDAR를 그 위치에서 본 모습으로 바꿈
    while (!history_.empty() && history_.front().first < t - predict_t_) {
      history_.pop_front();
    }
    duct_follower::Motion motion;
    if (predict_t_ > 0.0) {
      std::vector<std::pair<double, double>> cmds;
      for (const auto & h : history_) {
        cmds.push_back(h.second);
      }
      motion = duct_follower::integrate(cmds, 1.0 / rate_hz_, p_.wheelbase);
    }

    const auto center = camera_points(center_, t, motion);
    std_msgs::msg::Bool lane_ok;
    lane_ok.data = !center.empty() && std::hypot(center.back().x, center.back().y) >= lane_min_path_;
    lane_ok_pub_->publish(lane_ok);

    duct_follower::Command cmd, lane;
    double raw_limit = 0.0;
    if (scan_ready(scan_, t)) {
      const auto ranges = corrected_scan(*scan_, motion);
      raw_limit = duct_follower::obstacle_speed_limit(
        ranges, scan_->angle_min, scan_->angle_increment, p_);
      if (raw_limit > 0.0) {
        const auto gap = duct_follower::plan(ranges, scan_->angle_min, scan_->angle_increment, p_);
        cmd = duct_follower::follow_gap(gap, speed_now_, p_);
        lane = lane_command(t, motion, center, ranges, lane_ok.data);
        publish_marker(gap);
      }
    }
    std_msgs::msg::Float32 limit;
    limit.data = static_cast<float>(raw_limit);
    limit_pub_->publish(limit);
    publish(pub_, cmd, raw_limit);
    publish(lane_pub_, lane, raw_limit);

    calc_ms_.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count());
    if (calc_ms_.size() >= static_cast<size_t>(rate_hz_ * 5.0)) {
      double sum = 0.0, mx = 0.0;
      for (double v : calc_ms_) {sum += v; mx = std::max(mx, v);}
      RCLCPP_INFO(
        get_logger(), "⏱ 계산 시간 평균 %.1f ms, 최대 %.1f ms (한도 %.0f ms) | 명령 %.2f m/s %+.2f rad",
        sum / calc_ms_.size(), mx, 1000.0 / rate_hz_, std::min(cmd.speed, raw_limit), cmd.steering);
      calc_ms_.clear();
    }
  }

  void publish(
    const rclcpp::Publisher<AckermannDriveStamped>::SharedPtr & pub,
    const duct_follower::Command & cmd, double raw_limit)
  {
    AckermannDriveStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.drive.speed = static_cast<float>(std::min(cmd.speed, raw_limit));
    msg.drive.steering_angle = static_cast<float>(cmd.steering);
    pub->publish(msg);
  }

  void publish_marker(const duct_follower::PlanResult & pr)
  {
    Marker m;
    m.header.stamp = now();
    m.header.frame_id = scan_->header.frame_id;
    m.ns = "duct";
    m.id = 0;
    m.type = Marker::ARROW;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.05;
    m.scale.y = 0.12;
    m.scale.z = 0.12;
    m.color.r = 0.1f;
    m.color.g = 0.9f;
    m.color.b = 0.4f;
    m.color.a = 1.0f;
    m.lifetime = rclcpp::Duration::from_seconds(0.2);
    geometry_msgs::msg::Point a, b;
    b.x = pr.dist * std::cos(pr.angle);
    b.y = pr.dist * std::sin(pr.angle);
    m.points = {a, b};
    marker_pub_->publish(m);
  }

  duct_follower::Params p_;
  double rate_hz_{40.0}, predict_t_{0.1}, scan_timeout_{0.25};
  double lane_timeout_{0.25}, lane_min_path_{1.0}, lane_transition_speed_{0.65};
  LaserScan::ConstSharedPtr scan_, fused_;
  Path::ConstSharedPtr center_, left_, right_;
  double speed_now_{0.0};
  std::deque<std::pair<double, std::pair<double, double>>> history_;
  std::vector<double> calc_ms_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_, fused_sub_;
  rclcpp::Subscription<Path>::SharedPtr center_sub_, left_sub_, right_sub_;
  rclcpp::Subscription<AckermannDriveStamped>::SharedPtr drive_sub_;
  rclcpp::Publisher<AckermannDriveStamped>::SharedPtr pub_, lane_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lane_ok_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr limit_pub_;
  rclcpp::Publisher<Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DuctFollower>());
  rclcpp::shutdown();
  return 0;
}
