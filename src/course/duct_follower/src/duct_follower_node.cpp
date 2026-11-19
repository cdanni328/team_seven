// duct_follower: /scan → (Disparity Extender + Pure Pursuit) → /duct/drive
// /drive(mode_manager 최종 출력)를 구독해서 현재 속도와 '아직 바퀴에 도착 안 한 명령'을 알아낸다 (지연 보상).
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "duct_follower/duct_logic.hpp"

using ackermann_msgs::msg::AckermannDriveStamped;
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
    const auto drive_feedback_topic = declare_parameter<std::string>("drive_feedback_topic", "/drive");
    const auto out_topic = declare_parameter<std::string>("out_topic", "/duct/drive");

    scan_sub_ = create_subscription<LaserScan>(
      scan_topic, rclcpp::SensorDataQoS(),
      [this](LaserScan::ConstSharedPtr msg) {scan_ = msg; scan_time_ = now_s();});
    drive_sub_ = create_subscription<AckermannDriveStamped>(
      drive_feedback_topic, 10,
      [this](AckermannDriveStamped::ConstSharedPtr msg) {
        speed_now_ = msg->drive.speed;
        history_.emplace_back(
          now_s(), std::make_pair(static_cast<double>(msg->drive.speed), static_cast<double>(msg->drive.steering_angle)));
      });
    pub_ = create_publisher<AckermannDriveStamped>(out_topic, 10);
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
    if (!scan_ || t - scan_time_ > scan_timeout_) {
      publish(0.0, 0.0);  // LiDAR가 끊김 → 정지 명령 (mode_manager가 DUCT 모드일 때만 실제로 쓰임)
      return;
    }
    const auto c0 = std::chrono::steady_clock::now();
    std::vector<float> ranges(scan_->ranges.begin(), scan_->ranges.end());

    // 지연 보상: 최근 predict_t초 동안 보낸 명령으로 미래 위치를 예측하고, LiDAR를 그 위치에서 본 모습으로 바꿈
    if (predict_t_ > 0.0) {
      while (!history_.empty() && history_.front().first < t - predict_t_) {
        history_.pop_front();
      }
      std::vector<std::pair<double, double>> cmds;
      for (const auto & h : history_) {
        cmds.push_back(h.second);
      }
      const auto m = duct_follower::integrate(cmds, 1.0 / rate_hz_, p_.wheelbase);
      ranges = duct_follower::future_scan(ranges, scan_->angle_min, scan_->angle_increment, m);
    }

    duct_follower::PlanResult pr;
    const auto cmd = duct_follower::decide(
      ranges, scan_->angle_min, scan_->angle_increment, speed_now_, p_, &pr);
    const double steer = std::max(-p_.max_steer, std::min(p_.max_steer, cmd.steering));
    publish(cmd.speed, steer);
    publish_marker(pr);

    calc_ms_.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count());
    if (calc_ms_.size() >= static_cast<size_t>(rate_hz_ * 5.0)) {
      double sum = 0.0, mx = 0.0;
      for (double v : calc_ms_) {sum += v; mx = std::max(mx, v);}
      RCLCPP_INFO(
        get_logger(), "⏱ 계산 시간 평균 %.1f ms, 최대 %.1f ms (한도 %.0f ms) | 명령 %.2f m/s %+.2f rad",
        sum / calc_ms_.size(), mx, 1000.0 / rate_hz_, cmd.speed, steer);
      calc_ms_.clear();
    }
  }

  void publish(double speed, double steer)
  {
    AckermannDriveStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.drive.speed = static_cast<float>(speed);
    msg.drive.steering_angle = static_cast<float>(steer);
    pub_->publish(msg);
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
    geometry_msgs::msg::Point a, b;
    b.x = pr.dist * std::cos(pr.angle);
    b.y = pr.dist * std::sin(pr.angle);
    m.points = {a, b};
    marker_pub_->publish(m);
  }

  duct_follower::Params p_;
  double rate_hz_{40.0}, predict_t_{0.1}, scan_timeout_{0.25};
  LaserScan::ConstSharedPtr scan_;
  double scan_time_{-1e9};
  double speed_now_{0.0};
  std::deque<std::pair<double, std::pair<double, double>>> history_;
  std::vector<double> calc_ms_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<AckermannDriveStamped>::SharedPtr drive_sub_;
  rclcpp::Publisher<AckermannDriveStamped>::SharedPtr pub_;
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
