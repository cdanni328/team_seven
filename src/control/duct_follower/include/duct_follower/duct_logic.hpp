// duct_follower 판단 로직 (ROS 의존성 없음).
// 덕트(LiDAR) 구간: Disparity Extender로 빈 공간을 찾고, 그 점을 Pure Pursuit로 따라간다.
// 원본: Miru_reference before_allright_controller/src/disparity_extender.cpp
// 시뮬레이터 검증본(Python race_controller.py v1.5)과 같은 계산을 하도록 옮겼다.
#pragma once

#include <utility>
#include <vector>

namespace duct_follower
{

struct Params
{
  // Disparity Extender
  double max_speed = 4.0;      // 직선 최고속도 [m/s]
  double bubble = 0.2;         // 장애물 모서리 주변 안전거리 [m]
  double max_dist = 4.0;       // 이보다 먼 거리는 잘라냄 [m]
  double track_width = 3.0;    // 이 값의 절반보다 멀면 '빈 공간' [m]
  double fov_deg = 85.0;       // 앞쪽으로 볼 각도 [deg]
  double smooth_deg = 1.0;     // 거리값 평균 폭 [deg]
  double disp_thresh = 0.5;    // 이웃 빔 거리차가 이보다 크면 장애물 모서리 [m]
  double depth_weight = 0.5;   // 깊은 빈 공간 가산점
  double max_steer = 0.4;      // 조향 한계 [rad]
  // Pure Pursuit + 물리 속도 규칙 (lidar_pp = true)
  bool lidar_pp = true;
  double wheelbase = 0.33;
  double a_lat = 4.0;          // 코너 횡가속도 한계 [m/s^2]
  double a_brake = 4.0;        // 정면 장애물 제동력 [m/s^2]
  double stop_margin = 0.4;    // 장애물 앞 여유 [m]
  double car_half_w = 0.2;     // 정면 장애물 판단 폭 (차 반폭 + 여유) [m]
  double v_min = 1.0;
  double q_l1 = 0.5;           // L1 = q_l1 + m_l1 * 속도
  double m_l1 = 0.3;
  double l1_min = 0.5;
  double l1_max = 2.0;
  // 통과 가능 판정 (/duct/passable)
  double steer_search_step = 0.0;  // >0이면 고른 조향으로 통과 불가일 때 이 간격으로 주변 조향을 찾아 통과 가능한 것을 쓴다 [rad]
  double pass_check_dist = 1.0;  // 조향 원호를 따라 이 거리까지 차체가 지나갈 자리가 비어 있어야 통과 가능 [m]
  double lidar_x = 0.297;        // 후륜축 중심에서 LiDAR까지 앞쪽 거리 [m] (sensors_launch LASER_TF)
  double body_rear = -0.08;      // 후륜축 기준 차 뒤끝 [m]
  double body_front = 0.40;      // 후륜축 기준 차 앞끝 [m]
};

struct PlanResult
{
  double steering = 0.0;  // 빈 공간 방향 각도를 조향 한계로 자른 값 [rad]
  double speed = 0.0;     // 계단식 속도 (lidar_pp = false 일 때 사용)
  double angle = 0.0;     // 고른 방향 [rad], 차 기준 왼쪽 +
  double dist = 0.0;      // 그 방향의 거리 [m]
  bool found = false;     // 빈 공간 덩어리를 찾았는지 (못 찾으면 가장 먼 빔 방향을 고른 것)
};

struct Command
{
  double speed = 0.0;
  double steering = 0.0;
};

struct Motion
{
  double dx = 0.0;
  double dy = 0.0;
  double dyaw = 0.0;
};

// 빈 공간 찾기 (Disparity Extender).
// 개선 1: 빠진 빔(inf/NaN/0)은 옆 빔 값으로 채움 (원본은 max_dist로 바꿔 가짜 빈 틈이 생김)
// 개선 2: 장애물 모서리 찾기는 평균 내기 전 값으로 (원본은 평균 후 값이라 작은 모서리를 놓침)
PlanResult plan(const std::vector<float> & ranges, double angle_min, double angle_inc, const Params & p);

// 차 폭 안쪽 정면에서 가장 가까운 물체까지 앞쪽 거리 [m]. 없으면 +inf
double front_clearance(
  const std::vector<float> & ranges, double angle_min, double angle_inc, const Params & p);

// LiDAR 거리 목록을 '미래 차 위치'(dx, dy, dyaw)에서 본 거리 목록으로 바꾼다 (지연 보상).
std::vector<float> future_scan(
  const std::vector<float> & ranges, double angle_min, double angle_inc, const Motion & m);

// 최근 보낸 명령들(속도, 조향)을 순서대로 적용했을 때 차가 움직일 양 (자전거 모델)
Motion integrate(const std::vector<std::pair<double, double>> & cmds, double dt, double wheelbase);

Command follow_gap(const PlanResult & gap, double speed, const Params & p);
double obstacle_speed_limit(
  const std::vector<float> & ranges, double angle_min, double angle_inc, const Params & p);

// 후륜축이 steering 원호를 따라 check_dist까지 갈 때 차체 사각형(후륜축 기준 body_rear~body_front,
// 좌우 half_width)이 지나가는 자리에 반사점이 없으면 true. 회전할 때 차체 뒤쪽은 앞보다 안쪽을 지나므로
// LiDAR 원점의 원호 하나만 보면 옆의 박스에 닿는다 (track_1202 첫 코너 앞 박스 시뮬레이션).
bool arc_clear(
  const std::vector<float> & ranges, double angle_min, double angle_inc, double steering,
  const Params & p, double half_width);

// steering으로 arc_clear가 아니면 p.steer_search_step 간격으로 가까운 조향부터(같은 거리면 steering 쪽 방향 먼저)
// 조향 한계까지 찾아 처음 통과 가능한 조향을 돌려준다. 없거나 step이 0이면 NaN.
double clear_steering(
  const std::vector<float> & ranges, double angle_min, double angle_inc, double steering,
  const Params & p, double half_width);

// 최종 명령: lidar_pp면 빈 공간 점을 Pure Pursuit로 + 물리 속도, 아니면 원본 방식(각도 = 조향, 계단식 속도)
Command decide(
  const std::vector<float> & ranges, double angle_min, double angle_inc, double speed_now,
  const Params & p, PlanResult * plan_out = nullptr);

}  // namespace duct_follower
