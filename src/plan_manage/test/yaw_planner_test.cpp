#include <gtest/gtest.h>
#include <plan_manage/yaw_planner.h>
#include <limits>

namespace
{
diff_planner::YawPlanner::Problem problem(double duration, double start, double target)
{
  diff_planner::YawPlanner::Problem p;
  poly_traj::CoefficientMat coefficients = poly_traj::CoefficientMat::Zero();
  coefficients(0, 4) = 1.0;
  p.pos_traj.emplace_back(duration, coefficients);
  p.head_state << start, 0.0, 0.0;
  p.use_terminal_yaw = true;
  p.terminal_yaw = target;
  p.max_yaw_rate = 0.8;
  return p;
}

double delta(double a, double b) { return std::atan2(std::sin(b - a), std::cos(b - a)); }

TEST(YawPlanner, ShortFlightLeavesYawForStationaryCompletion)
{
  diff_planner::YawPlanner planner;
  auto p = problem(0.4, 0.0, M_PI);
  poly_traj::Trajectory yaw;
  ASSERT_TRUE(planner.solve(p, yaw));
  EXPECT_NEAR(yaw.getTotalDuration(), 0.4, 1e-8);
  EXPECT_GT(std::abs(delta(yaw.getPos(0.4)(0), M_PI)), 2.0);
  EXPECT_GT(yaw.getPos(0.4)(0), 0.0);
  for (double t = 0; t <= 0.4; t += 0.0001)
    ASSERT_LE(std::abs(yaw.getVel(t)(0)), p.max_yaw_rate + 1e-4);
  EXPECT_NEAR(yaw.getVel(0.4)(0), 0.0, 1e-8);
}

TEST(YawPlanner, AmpleTimeReachesYawAcrossWrapBoundary)
{
  diff_planner::YawPlanner planner;
  auto p = problem(5.0, 179.0 * M_PI / 180.0, -179.0 * M_PI / 180.0);
  poly_traj::Trajectory yaw;
  ASSERT_TRUE(planner.solve(p, yaw));
  EXPECT_NEAR(delta(yaw.getPos(5.0)(0), p.terminal_yaw), 0.0, 1e-8);
  EXPECT_GT(yaw.getPos(5.0)(0), p.head_state(0));
}

TEST(YawPlanner, RefinementFailureNeverReturnsOverLimitCandidate)
{
  diff_planner::YawPlanner planner;
  auto p = problem(0.05, 0.0, 2.0);
  p.head_state(1) = 10.0; // The initial state itself violates the rate limit.
  poly_traj::Trajectory yaw;
  ASSERT_TRUE(planner.solve(p, yaw));
  for (double t = 0.0; t <= 0.05; t += 0.001)
  {
    EXPECT_NEAR(yaw.getPos(t)(0), 0.0, 1e-10);
    EXPECT_NEAR(yaw.getVel(t)(0), 0.0, 1e-10);
  }
}

TEST(YawPlanner, RejectsInvalidProblem)
{
  diff_planner::YawPlanner planner;
  auto p = problem(1.0, 0.0, 0.2);
  poly_traj::Trajectory yaw;
  p.max_yaw_rate = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(planner.solve(p, yaw));
  p.max_yaw_rate = 1.0;
  p.terminal_yaw = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(planner.solve(p, yaw));
}
} // namespace

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  ros::Time::init();
  return RUN_ALL_TESTS();
}
