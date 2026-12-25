#include <gtest/gtest.h>
#include <plan_manage/path_process.hpp>

namespace diff_planner
{
namespace
{
using Eigen::Vector3d;
using Path = std::vector<Vector3d>;

TEST(PathProcess, Replan31ProducesTwoTimedPieces)
{
  const Vector3d start(4.897154, -0.700482, 0.701330);
  const Vector3d velocity(0.064554, 0.010867, -0.030103);
  const Vector3d goal(4.9, -0.7, 0.7);
  const Path guide{start, goal};
  Path vertices{start, goal};
  std::vector<double> stamps{0.0};
  extendGuideStampWithPM(guide, start, 1, 3.0, 1.5, velocity.norm(), 0.0,
                         computePathLength(guide), stamps);
  mergeShortPathVertices(vertices, guide, stamps, 1.2, 0.05);
  ASSERT_TRUE(fillPathVerticesToMinPieces(vertices, guide, 2));
  ASSERT_EQ(vertices.size(), 3u);
  EXPECT_EQ(vertices.front(), start);
  EXPECT_TRUE(vertices[1].isApprox(0.5 * (start + goal)));
  EXPECT_EQ(vertices.back(), goal);

  Eigen::VectorXd durations;
  allocatePieceDurationsFromGuidePath(vertices, guide, stamps, durations);
  ASSERT_EQ(durations.size(), 2);
  EXPECT_TRUE(durations.allFinite());
  EXPECT_GT(durations.minCoeff(), 0.0);
  EXPECT_NEAR(durations.sum(), stamps.back(), 1e-9);
}

TEST(PathProcess, RejectsUnsplittablePathsWithoutLosingEndpoints)
{
  const Vector3d start = Vector3d::Zero();
  for (double length : {0.0, 0.0005, 0.001, 0.0019, 0.002})
  {
    const Path guide{start, Vector3d(length, 0, 0)};
    Path vertices = guide;
    EXPECT_FALSE(fillPathVerticesToMinPieces(vertices, guide, 2)) << length;
    EXPECT_EQ(vertices, guide);
  }
  Path singleton{start};
  EXPECT_FALSE(fillPathVerticesToMinPieces(singleton, singleton, 2));
  EXPECT_EQ(singleton.size(), 1u);
}

TEST(PathProcess, DoesNotReplaceGoalWithNearbyInteriorSample)
{
  const Path guide{Vector3d::Zero(), Vector3d(0.004, 0, 0)};
  const Path original{guide.front(), Vector3d(0.0025, 0, 0)};
  Path vertices = original;
  EXPECT_FALSE(fillPathVerticesToMinPieces(vertices, guide, 2));
  EXPECT_EQ(vertices, original);
}

TEST(PathProcess, FollowsBentGuideAndDoesNotResampleEnoughPieces)
{
  const Path guide{Vector3d::Zero(), Vector3d(1, 0, 0), Vector3d(1, 1, 0)};
  Path vertices{guide.front(), guide.back()};
  ASSERT_TRUE(fillPathVerticesToMinPieces(vertices, guide, 2));
  EXPECT_EQ(vertices, guide);
  ASSERT_TRUE(fillPathVerticesToMinPieces(vertices, guide, 4));
  ASSERT_EQ(vertices.size(), 5u);
  EXPECT_EQ(vertices[1], Vector3d(0.5, 0, 0));
  EXPECT_EQ(vertices[3], Vector3d(1, 0.5, 0));
  const Path original = vertices;
  ASSERT_TRUE(fillPathVerticesToMinPieces(vertices, guide, 2));
  EXPECT_EQ(vertices, original);
}
} // namespace
} // namespace diff_planner

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  ros::Time::init();
  return RUN_ALL_TESTS();
}
