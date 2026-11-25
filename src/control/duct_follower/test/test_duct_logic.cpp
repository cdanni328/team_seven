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

TEST(DuctLogic, CenterTargetUsesTheSamePursuitAsGapTarget)
{
  auto p = params();
  const duct_follower::PlanResult gap{0.1, 1.0, 0.1, 0.8};
  const double distance = duct_follower::lookahead(0.0, p);
  const duct_follower::Point target{distance * std::cos(gap.angle), distance * std::sin(gap.angle)};
  const auto lane = duct_follower::pursue(target, target, p);
  const auto duct = duct_follower::follow_gap(gap, 0.0, p);
  EXPECT_DOUBLE_EQ(lane.steering, duct.steering);
  EXPECT_DOUBLE_EQ(lane.speed, duct.speed);
}

TEST(DuctLogic, CameraEdgeCanRejectPredictedTurn)
{
  const std::vector<duct_follower::Point> left{{0.3, 0.35}, {1.2, 0.35}};
  const std::vector<duct_follower::Point> right{{0.3, -0.35}, {1.2, -0.35}};
  EXPECT_TRUE(duct_follower::inside_lane(1.0, 0.0, left, right, 0.2));
  EXPECT_FALSE(duct_follower::inside_lane(1.0, 0.4, left, right, 0.2));
  EXPECT_FALSE(duct_follower::inside_lane(1.0, -0.4, left, right, 0.2));
}

TEST(DuctLogic, TransitionRequiresEvidenceOnBothSides)
{
  EXPECT_TRUE(duct_follower::has_forward_corridor(scan(0.8, -0.8, {}), kAmin, kInc));
  EXPECT_FALSE(duct_follower::has_forward_corridor(scan(0.8, -3.0, {}), kAmin, kInc));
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
