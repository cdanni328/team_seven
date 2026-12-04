// duct_logic 회귀 테스트: colcon test --packages-select duct_follower
// 가상 복도(벽 y = ±1 m)에 박스를 놓고 LiDAR 거리를 직접 계산해서 판단이 맞는지 본다.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "duct_follower/duct_logic.hpp"

namespace
{
constexpr int kN = 1080;
constexpr double kAmin = -2.35;
constexpr double kInc = 4.7 / kN;

struct Box {double x0, x1, y0, y1;};

double cast(double th, double yl, double yr, const std::vector<Box> & boxes)
{
  const double dx = std::cos(th), dy = std::sin(th);
  double best = 30.0;
  for (double yw : {yl, yr}) {
    if (std::abs(dy) > 1e-9) {
      const double t = yw / dy;
      if (t > 0) {best = std::min(best, t);}
    }
  }
  for (const auto & b : boxes) {
    double tmin = -1e9, tmax = 1e9;
    const double d[2] = {dx, dy}, lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1};
    bool miss = false;
    for (int k = 0; k < 2; ++k) {
      if (std::abs(d[k]) < 1e-12) {
        if (!(lo[k] <= 0 && 0 <= hi[k])) {miss = true;}
        continue;
      }
      const double t1 = lo[k] / d[k], t2 = hi[k] / d[k];
      tmin = std::max(tmin, std::min(t1, t2));
      tmax = std::min(tmax, std::max(t1, t2));
    }
    if (!miss && tmax >= tmin && tmax > 0) {best = std::min(best, std::max(tmin, 0.0));}
  }
  return best;
}

std::vector<float> scan(double yl, double yr, const std::vector<Box> & boxes)
{
  std::vector<float> r(kN);
  for (int i = 0; i < kN; ++i) {r[i] = static_cast<float>(cast(kAmin + i * kInc, yl, yr, boxes));}
  return r;
}

duct_follower::Params params()
{
  duct_follower::Params p;
  p.track_width = 2.0;  // 이 테스트 복도는 폭 2 m
  return p;
}
}  // namespace

TEST(DuctLogic, StraightCorridorGoesStraight)
{
  const auto r = scan(1.0, -1.0, {});
  const auto res = duct_follower::plan(r, kAmin, kInc, params());
  EXPECT_NEAR(res.steering, 0.0, 1e-9);
}

TEST(DuctLogic, BoxOnRightSteersLeft)
{
  const auto r = scan(1.0, -1.0, {{1.5, 1.8, -0.5, 0.2}});
  EXPECT_GT(duct_follower::plan(r, kAmin, kInc, params()).steering, 0.1);
}

TEST(DuctLogic, BoxOnLeftSteersRight)
{
  const auto r = scan(1.0, -1.0, {{1.5, 1.8, -0.2, 0.5}});
  EXPECT_LT(duct_follower::plan(r, kAmin, kInc, params()).steering, -0.1);
}

TEST(DuctLogic, DroppedBeamsDoNotChangeDecision)
{
  // 개선 1: 빠진 빔(inf, 0)을 옆 값으로 채우므로 결과가 크게 달라지지 않아야 한다
  auto r = scan(1.0, -1.0, {{1.5, 1.8, -0.5, 0.2}});
  const auto clean = duct_follower::plan(r, kAmin, kInc, params());
  for (int i = 0; i < kN; i += 17) {r[i] = (i % 2) ? std::numeric_limits<float>::infinity() : 0.0f;}
  const auto dropped = duct_follower::plan(r, kAmin, kInc, params());
  EXPECT_GT(dropped.steering, 0.1);
  EXPECT_NEAR(dropped.angle, clean.angle, 0.1);
}

TEST(DuctLogic, FrontObstacleSlowsDown)
{
  auto p = params();
  const auto open = duct_follower::decide(scan(1.0, -1.0, {}), kAmin, kInc, 2.0, p);
  const auto blocked = duct_follower::decide(scan(1.0, -1.0, {{0.8, 1.0, -0.6, 0.6}}), kAmin, kInc, 2.0, p);
  EXPECT_LT(blocked.speed, open.speed);
}

TEST(DuctLogic, CloseObstacleOverridesMinimumSpeed)
{
  const auto obstacle = scan(1.0, -1.0, {{0.25, 0.5, -0.25, 0.25}});
  EXPECT_DOUBLE_EQ(duct_follower::decide(obstacle, kAmin, kInc, 1.0, params()).speed, 0.0);
  const std::vector<float> no_returns(kN, 0.0f);
  EXPECT_DOUBLE_EQ(duct_follower::decide(no_returns, kAmin, kInc, 1.0, params()).speed, 0.0);
}

TEST(DuctLogic, PurePursuitFollowsGapDirection)
{
  auto p = params();
  const duct_follower::PlanResult gap{0.1, 1.0, 0.1, 0.8};
  const auto command = duct_follower::follow_gap(gap, 0.0, p);
  const double expected = std::atan(2.0 * p.wheelbase * std::sin(gap.angle) / p.q_l1);
  EXPECT_NEAR(command.steering, expected, 1e-9);
}

TEST(DuctLogic, FutureScanWithoutMotionIsIdentity)
{
  const auto r = scan(1.0, -1.0, {{1.5, 1.8, -0.5, 0.2}});
  const auto f = duct_follower::future_scan(r, kAmin, kInc, duct_follower::Motion{});
  int same = 0;
  for (int i = 0; i < kN; ++i) {
    if (std::abs(f[i] - r[i]) < 1e-4) {++same;}
  }
  EXPECT_GT(same, kN * 0.99);
}

TEST(DuctLogic, IntegrateStraight)
{
  const auto m = duct_follower::integrate({{2.0, 0.0}, {2.0, 0.0}, {2.0, 0.0}, {2.0, 0.0}}, 0.025, 0.33);
  EXPECT_NEAR(m.dx, 0.2, 1e-9);
  EXPECT_NEAR(m.dy, 0.0, 1e-9);
  EXPECT_NEAR(m.dyaw, 0.0, 1e-9);
}

TEST(DuctLogic, ArcClearChecksTheSweptBody)
{
  duct_follower::Params p;
  p.lidar_x = 0.0;   // 테스트 스캔은 차 기준점에서 쏜 것으로 본다
  // 1.3 m 앞 정면 박스: 곧게 가면 차 앞끝(+0.40 m)이 닿고, 왼쪽으로 크게 꺾으면 차체가 박스 옆을 지난다
  const auto r = scan(1.0, -1.0, {{1.3, 1.5, -0.15, 0.15}});
  EXPECT_FALSE(duct_follower::arc_clear(r, kAmin, kInc, 0.0, p, 0.2));
  EXPECT_TRUE(duct_follower::arc_clear(r, kAmin, kInc, 0.4, p, 0.2));
  // 빈 복도는 통과 가능, 좁은 복도(벽 ±0.15 m)는 불가
  EXPECT_TRUE(duct_follower::arc_clear(scan(1.0, -1.0, {}), kAmin, kInc, 0.0, p, 0.2));
  EXPECT_FALSE(duct_follower::arc_clear(scan(0.15, -0.15, {}), kAmin, kInc, 0.0, p, 0.2));
  // 왼쪽으로 꺾을 때 차 앞 왼쪽 옆에 있는 박스: 원호 한 줄은 비켜 가지만 차체가 쓸고 지나가며 닿는다
  const auto side = scan(1.0, -1.0, {{0.25, 0.45, 0.18, 0.35}});
  EXPECT_FALSE(duct_follower::arc_clear(side, kAmin, kInc, 0.3, p, 0.2));
}

TEST(DuctLogic, ClearSteeringFindsNearestPassableSteering)
{
  duct_follower::Params p;
  p.lidar_x = 0.0;
  const auto r = scan(1.0, -1.0, {{1.3, 1.5, -0.15, 0.15}});   // 정면 박스: 직진은 불가, 크게 꺾으면 가능
  p.steer_search_step = 0.0;
  EXPECT_TRUE(std::isnan(duct_follower::clear_steering(r, kAmin, kInc, 0.0, p, 0.2)));   // 탐색 끔
  p.steer_search_step = 0.05;
  const double s = duct_follower::clear_steering(r, kAmin, kInc, 0.05, p, 0.2);
  ASSERT_TRUE(std::isfinite(s));
  EXPECT_GT(std::abs(s), 0.05);
  EXPECT_TRUE(duct_follower::arc_clear(r, kAmin, kInc, s, p, 0.2));
  EXPECT_GT(s, 0.0);                                  // 같은 거리면 원래 조향 쪽(왼쪽) 먼저
  // 이미 통과 가능한 조향은 그대로
  EXPECT_DOUBLE_EQ(duct_follower::clear_steering(scan(1.0, -1.0, {}), kAmin, kInc, 0.1, p, 0.2), 0.1);
  // 좁은 복도는 어떤 조향으로도 불가
  EXPECT_TRUE(std::isnan(duct_follower::clear_steering(scan(0.15, -0.15, {}), kAmin, kInc, 0.0, p, 0.2)));
}

TEST(DuctLogic, PlanReportsWhetherAGapWasFound)
{
  EXPECT_TRUE(duct_follower::plan(scan(1.0, -1.0, {}), kAmin, kInc, params()).found);
  // 사방이 0.5 m 안에 막혀 빈 공간(트랙폭/2 = 1 m 이상)이 없으면 found = false
  EXPECT_FALSE(duct_follower::plan(scan(0.4, -0.4, {{0.5, 0.7, -1.0, 1.0}}), kAmin, kInc, params()).found);
}
