#include "duct_follower/duct_logic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace duct_follower
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

bool valid_range(double r)
{
  return std::isfinite(r) && r > 0.01;
}

double clampd(double v, double lo, double hi)
{
  return std::min(std::max(v, lo), hi);
}
}  // namespace

PlanResult plan(const std::vector<float> & ranges, double angle_min, double angle_inc, const Params & p)
{
  PlanResult out;
  const long n = static_cast<long>(ranges.size());
  if (n == 0 || !(angle_inc > 0.0)) {
    out.speed = p.max_speed;
    out.dist = p.max_dist;
    return out;
  }

  // 1) 빠진 빔은 바로 옆(앞쪽 인덱스) 유효 빔 값으로 채우고 0 ~ max_dist로 자르기
  std::vector<double> r(n);
  double last = p.max_dist;
  for (long i = 0; i < n; ++i) {
    if (valid_range(ranges[i])) {
      last = ranges[i];
      break;
    }
  }
  for (long i = 0; i < n; ++i) {
    if (valid_range(ranges[i])) {
      last = ranges[i];
    }
    r[i] = clampd(last, 0.0, p.max_dist);
  }

  // 2) 앞쪽 FOV만 (인덱스가 커질수록 왼쪽)
  const double half = p.fov_deg * kPi / 180.0 / 2.0;
  const long lo = std::clamp<long>(static_cast<long>(std::ceil((-half - angle_min) / angle_inc)), 0, n);
  const long hi = std::clamp<long>(static_cast<long>(std::floor((half - angle_min) / angle_inc)) + 1, 0, n);
  if (hi - lo < 3) {
    out.speed = p.max_speed;
    out.dist = p.max_dist;
    return out;
  }

  // 3) 이동평균 (전체 배열 기준으로 계산 후 FOV만 사용)
  const long w = std::max<long>(1, static_cast<long>(std::nearbyint(p.smooth_deg * kPi / 180.0 / angle_inc)));
  const long before = w / 2;
  const long after = (w - 1) / 2;
  const long m = hi - lo;
  std::vector<double> proc(m);
  for (long k = 0; k < m; ++k) {
    const long i = lo + k;
    const long a = std::max<long>(0, i - before);
    const long b = std::min<long>(n, i + after + 1);
    double sum = 0.0;
    for (long j = a; j < b; ++j) {
      sum += r[j];
    }
    proc[k] = sum / static_cast<double>(b - a);
  }

  // 4) 빈 공간 표시
  std::vector<char> freeb(m);
  for (long k = 0; k < m; ++k) {
    freeb[k] = proc[k] >= p.track_width / 2.0 ? 1 : 0;
  }

  // 5) 모서리(평균 전 값 기준) 옆을 bubble만큼 막기
  for (long k = 0; k + 1 < m; ++k) {
    const double diff = r[lo + k + 1] - r[lo + k];
    if (std::abs(diff) <= p.disp_thresh) {
      continue;
    }
    if (diff > 0) {  // k가 가까움 → 왼쪽(k+1 쪽)으로 부풀림
      const double near_r = std::max(r[lo + k], 0.05);
      const long cnt = static_cast<long>(std::ceil(std::atan2(p.bubble, near_r) / angle_inc));
      for (long j = k + 1; j < std::min(m, k + 1 + cnt); ++j) {
        freeb[j] = 0;
      }
    } else {  // k+1이 가까움 → 오른쪽(k 쪽)으로 부풀림
      const double near_r = std::max(r[lo + k + 1], 0.05);
      const long cnt = static_cast<long>(std::ceil(std::atan2(p.bubble, near_r) / angle_inc));
      for (long j = std::max<long>(0, k + 1 - cnt); j < k + 1; ++j) {
        freeb[j] = 0;
      }
    }
  }

  // 6) 점수 최고인 빈 공간 덩어리
  long best_b = 0, best_e = 0;
  double best_score = 0.0;
  long i = 0;
  while (i < m) {
    if (!freeb[i]) {
      ++i;
      continue;
    }
    const long b = i;
    double sum = 0.0;
    while (i < m && freeb[i]) {
      sum += proc[i];
      ++i;
    }
    const long length = i - b;
    const double mean_r = sum / static_cast<double>(length);
    const double score = static_cast<double>(length) * (1.0 + p.depth_weight * mean_r / p.max_dist);
    if (score > best_score) {
      best_b = b;
      best_e = i - 1;
      best_score = score;
    }
  }
  long sel;
  if (best_e > best_b) {
    sel = (best_b + best_e) / 2;
    out.found = true;
  } else {
    sel = static_cast<long>(std::distance(proc.begin(), std::max_element(proc.begin(), proc.end())));
  }

  // 7) 방향 → 조향, 8) 계단식 속도
  out.angle = angle_min + static_cast<double>(lo + sel) * angle_inc;
  out.steering = clampd(out.angle, -p.max_steer, p.max_steer);
  const double s = std::abs(out.steering);
  if (s > kPi / 6.0) {
    out.speed = 0.3 * p.max_speed;
  } else if (s > kPi / 18.0) {
    out.speed = 0.45 * p.max_speed;
  } else if (s > kPi / 60.0) {
    out.speed = 0.8 * p.max_speed;
  } else {
    out.speed = p.max_speed;
  }
  out.dist = proc[sel];
  return out;
}

double front_clearance(
  const std::vector<float> & ranges, double angle_min, double angle_inc, const Params & p)
{
  double best = std::numeric_limits<double>::infinity();
  const double lim = 60.0 * kPi / 180.0;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!valid_range(r)) {
      continue;
    }
    const double a = angle_min + static_cast<double>(i) * angle_inc;
    if (std::abs(a) > lim) {
      continue;
    }
    const double x = r * std::cos(a);
    const double y = r * std::sin(a);
    if (x > 0.0 && std::abs(y) < p.car_half_w && x < best) {
      best = x;
    }
  }
  return best;
}

std::vector<float> future_scan(
  const std::vector<float> & ranges, double angle_min, double angle_inc, const Motion & mo)
{
  const long n = static_cast<long>(ranges.size());
  std::vector<float> out(n, std::numeric_limits<float>::infinity());
  std::vector<double> best(n, std::numeric_limits<double>::infinity());
  const double c = std::cos(mo.dyaw), s = std::sin(mo.dyaw);
  for (long i = 0; i < n; ++i) {
    const double r = ranges[i];
    if (!valid_range(r)) {
      continue;
    }
    const double a = angle_min + static_cast<double>(i) * angle_inc;
    const double ex = r * std::cos(a) - mo.dx;
    const double ey = r * std::sin(a) - mo.dy;
    const double fx = c * ex + s * ey;
    const double fy = -s * ex + c * ey;
    const long j = static_cast<long>(std::nearbyint((std::atan2(fy, fx) - angle_min) / angle_inc));
    if (j >= 0 && j < n) {
      const double d = std::hypot(fx, fy);
      if (d < best[j]) {
        best[j] = d;
        out[j] = static_cast<float>(d);
      }
    }
  }
  return out;
}

Motion integrate(const std::vector<std::pair<double, double>> & cmds, double dt, double wheelbase)
{
  Motion m;
  for (const auto & cmd : cmds) {
    const double v = cmd.first, st = cmd.second;
    m.dx += v * std::cos(m.dyaw) * dt;
    m.dy += v * std::sin(m.dyaw) * dt;
    m.dyaw += v / wheelbase * std::tan(st) * dt;
  }
  return m;
}

Command decide(
  const std::vector<float> & ranges, double angle_min, double angle_inc, double speed_now,
  const Params & p, PlanResult * plan_out)
{
  const PlanResult pr = plan(ranges, angle_min, angle_inc, p);
  if (plan_out) {
    *plan_out = pr;
  }
  auto cmd = follow_gap(pr, speed_now, p);
  cmd.speed = std::min(cmd.speed, obstacle_speed_limit(ranges, angle_min, angle_inc, p));
  return cmd;
}

Command follow_gap(const PlanResult & pr, double speed, const Params & p)
{
  if (!p.lidar_pp) {
    return {pr.speed, pr.steering};
  }
  const double lookahead = clampd(p.q_l1 + p.m_l1 * speed, p.l1_min, p.l1_max);
  const double d = std::max(0.3, std::min(pr.dist, lookahead));
  const double k = 2.0 * std::sin(pr.angle) / d;
  const double v_curve = std::abs(k) < 1e-6 ? p.max_speed : std::sqrt(p.a_lat / std::abs(k));
  return {
    std::min(p.max_speed, std::max(p.v_min, v_curve)),
    clampd(std::atan(p.wheelbase * k), -p.max_steer, p.max_steer)
  };
}

bool arc_clear(
  const std::vector<float> & ranges, double angle_min, double angle_inc, double steering,
  const Params & p, double half_width)
{
  const double k = std::tan(steering) / p.wheelbase;
  struct Pose {double x, y, c, s;};
  std::vector<Pose> poses;   // 후륜축 자세 (현재 자리 s = 0은 빼고)
  for (double t = 0.05; t <= p.pass_check_dist + 1e-9; t += 0.05) {
    const double th = k * t;
    const double x = std::abs(k) < 1e-6 ? t : std::sin(th) / k;
    const double y = std::abs(k) < 1e-6 ? 0.0 : (1.0 - std::cos(th)) / k;
    poses.push_back({x, y, std::cos(th), std::sin(th)});
  }
  const double reach = p.pass_check_dist + p.body_front + half_width + 0.05;
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!valid_range(r)) {
      continue;
    }
    const double a = angle_min + static_cast<double>(i) * angle_inc;
    const double px = p.lidar_x + r * std::cos(a);   // 후륜축 기준
    const double py = r * std::sin(a);
    if (std::hypot(px, py) > reach) {
      continue;
    }
    for (const auto & q : poses) {
      const double dx = px - q.x, dy = py - q.y;
      const double bx = q.c * dx + q.s * dy;
      const double by = -q.s * dx + q.c * dy;
      if (bx >= p.body_rear && bx <= p.body_front && std::abs(by) < half_width) {
        return false;
      }
    }
  }
  return true;
}

double obstacle_speed_limit(
  const std::vector<float> & ranges, double angle_min, double angle_inc, const Params & p)
{
  if (!std::isfinite(angle_min) || !std::isfinite(angle_inc) || angle_inc <= 0.0 ||
    std::none_of(ranges.begin(), ranges.end(), valid_range))
  {
    return 0.0;
  }
  const double front = front_clearance(ranges, angle_min, angle_inc, p);
  return std::sqrt(2.0 * p.a_brake * std::max(0.0, front - p.stop_margin));
}

double clear_steering(
  const std::vector<float> & ranges, double angle_min, double angle_inc, double steering,
  const Params & p, double half_width)
{
  if (arc_clear(ranges, angle_min, angle_inc, steering, p, half_width)) {
    return steering;
  }
  if (!(p.steer_search_step > 0.0)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double first = steering >= 0.0 ? 1.0 : -1.0;
  for (double delta = p.steer_search_step; delta <= 2.0 * p.max_steer + 1e-9; delta += p.steer_search_step) {
    for (const double sign : {first, -first}) {
      const double s = steering + sign * delta;
      if (std::abs(s) > p.max_steer + 1e-9) {
        continue;
      }
      if (arc_clear(ranges, angle_min, angle_inc, s, p, half_width)) {
        return s;
      }
    }
  }
  return std::numeric_limits<double>::quiet_NaN();
}

}  // namespace duct_follower
