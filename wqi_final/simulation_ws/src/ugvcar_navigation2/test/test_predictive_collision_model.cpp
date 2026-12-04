#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"
#include "ugvcar_navigation2/predictive_collision_model.hpp"

using ugvcar_navigation2::MovingCircle2D;
using ugvcar_navigation2::TimedPoint2D;

TEST(PredictiveCollisionModel, TrafficFrameCanLeadSimulationClockByOneTick)
{
  using ugvcar_navigation2::isCurrentTrafficObservation;
  EXPECT_TRUE(isCurrentTrafficObservation(-0.02, 0.75));
  EXPECT_TRUE(isCurrentTrafficObservation(-0.10, 0.75));
  EXPECT_FALSE(isCurrentTrafficObservation(-0.11, 0.75));
  EXPECT_TRUE(isCurrentTrafficObservation(0.75, 0.75));
  EXPECT_FALSE(isCurrentTrafficObservation(0.76, 0.75));
  EXPECT_FALSE(isCurrentTrafficObservation(std::numeric_limits<double>::quiet_NaN(), 0.75));
}

TEST(PredictiveCollisionModel, CollisionFreeDetourIsPreferredToSpinning)
{
  const std::vector<TimedPoint2D> road{{0, 0, 0}, {-4, 0, 0}, {-4, 4, 0}, {4, 4, 0}, {4, 0, 0}};
  const ugvcar_navigation2::PredictiveCollisionResult safe{};
  const double advance = ugvcar_navigation2::pathAlignedProgressSpeed(
    road, {0, 0, 0}, {-1.2, 0, 3}, 3);
  const double rotation = ugvcar_navigation2::pathAlignedProgressSpeed(
    road, {0, 0, 0}, {0, 0, 3}, 3);
  EXPECT_DOUBLE_EQ(rotation, 0.0);
  EXPECT_LT(
    ugvcar_navigation2::collisionFreeMotionPenalty(safe, advance, .05, .00025),
    ugvcar_navigation2::collisionFreeMotionPenalty(safe, rotation, .05, .00025));
}

TEST(PredictiveCollisionModel, RoadProgressMayInitiallyMoveAwayFromBuilding)
{
  const std::vector<TimedPoint2D> road{{0, 0, 0}, {-5, 0, 0}, {-5, 8, 0}, {2, 8, 0}};
  EXPECT_NEAR(
    ugvcar_navigation2::pathAlignedProgressSpeed(
      road, {0, 0, 0}, {-0.4, 0, 1},
      1), 0.4, 1e-9);
  EXPECT_LT(ugvcar_navigation2::pathAlignedProgressSpeed(road, {0, 0, 0}, {0, 0.4, 1}, 1), 0.0);
  EXPECT_LT(ugvcar_navigation2::pathAlignedProgressSpeed(road, {-1, 0, 0}, {-0.6, 0, 1}, 1), 0.0);
}

TEST(PredictiveCollisionModel, ReturningToRoadBeatsMovingFartherOutside)
{
  const std::vector<TimedPoint2D> road{{0, 0, 0}, {8, 0, 0}};
  EXPECT_GT(ugvcar_navigation2::pathAlignedProgressSpeed(road, {1, 0.8, 0}, {1, 0.4, 1}, 1), 0.0);
  EXPECT_LT(ugvcar_navigation2::pathAlignedProgressSpeed(road, {1, 0.8, 0}, {1.1, 1.2, 1}, 1), 0.0);
}

TEST(PredictiveCollisionModel, PathProgressDoesNotJumpAcrossNearbyHairpin)
{
  const std::vector<TimedPoint2D> road{{0, 0, 0}, {10, 0, 0}, {10, 0.2, 0}, {0, 0.2, 0}};
  EXPECT_LT(ugvcar_navigation2::pathAlignedProgressSpeed(road, {1, 0, 0}, {1, 0.2, 1}, 1), 0.0);
  EXPECT_DOUBLE_EQ(ugvcar_navigation2::pathAlignedProgressSpeed({}, {0, 0, 0}, {1, 0, 1}, 1), 0.0);
  EXPECT_THROW(
    ugvcar_navigation2::pathAlignedProgressSpeed(
      road, {0, 0, 0}, {1, 0, 1},
      0), std::invalid_argument);
}

TEST(PredictiveCollisionModel, DetectsFasterObstacleCatchingFromBehind)
{
  const std::vector<TimedPoint2D> trajectory{{0.0, 0.0, 0.0}, {2.0, 0.0, 5.0}};
  const std::vector<MovingCircle2D> obstacles{{-2.0, 0.0, 0.8, 0.0, 0.45}};
  const auto result = ugvcar_navigation2::evaluatePredictiveCollision(
    trajectory, obstacles, 0.4, 0.2, 5.0);

  ASSERT_TRUE(std::isfinite(result.earliest_collision_time));
  EXPECT_NEAR(result.earliest_collision_time, 2.375, 1.0e-6);
}

TEST(PredictiveCollisionModel, IgnoresParallelObstacleWithConstantGap)
{
  const std::vector<TimedPoint2D> trajectory{{0.0, 0.0, 0.0}, {2.0, 0.0, 5.0}};
  const std::vector<MovingCircle2D> obstacles{{-2.0, 0.0, 0.4, 0.0, 0.45}};
  const auto result = ugvcar_navigation2::evaluatePredictiveCollision(
    trajectory, obstacles, 0.4, 0.2, 5.0);

  EXPECT_FALSE(std::isfinite(result.earliest_collision_time));
  EXPECT_NEAR(result.minimum_clearance, 0.95, 1.0e-6);
}

TEST(PredictiveCollisionModel, DetectsDiagonalCrossingBetweenSamples)
{
  const std::vector<TimedPoint2D> trajectory{{0.0, 0.0, 0.0}, {2.0, 0.0, 5.0}};
  const std::vector<MovingCircle2D> obstacles{{1.0, -2.0, 0.0, 0.8, 0.3}};
  const auto result = ugvcar_navigation2::evaluatePredictiveCollision(
    trajectory, obstacles, 0.3, 0.2, 5.0);

  EXPECT_TRUE(std::isfinite(result.earliest_collision_time));
  EXPECT_LT(result.earliest_collision_time, 2.5);
}

TEST(PredictiveCollisionModel, CurvedDetourCanRemainCollisionFree)
{
  const std::vector<MovingCircle2D> obstacles{{1.0, 0.0, 0.0, 0.0, 0.25}};
  const std::vector<TimedPoint2D> straight{{0.0, 0.0, 0.0}, {2.0, 0.0, 4.0}};
  const std::vector<TimedPoint2D> detour{
    {0.0, 0.0, 0.0}, {0.5, 0.8, 1.5}, {1.5, 0.8, 2.5}, {2.0, 0.0, 4.0}};

  const auto straight_result = ugvcar_navigation2::evaluatePredictiveCollision(
    straight, obstacles, 0.2, 0.1, 4.0);
  const auto detour_result = ugvcar_navigation2::evaluatePredictiveCollision(
    detour, obstacles, 0.2, 0.1, 4.0);
  EXPECT_TRUE(std::isfinite(straight_result.earliest_collision_time));
  EXPECT_FALSE(std::isfinite(detour_result.earliest_collision_time));
  EXPECT_GT(detour_result.minimum_clearance, 0.0);
}

TEST(PredictiveCollisionModel, RejectsInvalidHorizon)
{
  const std::vector<TimedPoint2D> trajectory{{0.0, 0.0, 0.0}};
  EXPECT_THROW(
    ugvcar_navigation2::evaluatePredictiveCollision(
      trajectory, {}, 0.2, 0.1, 0.0),
    std::invalid_argument);
}

TEST(PredictiveCollisionModel, LongerHorizonRejectsWaitingForAnApproachingObstacle)
{
  const std::vector<TimedPoint2D> stationary{{0.0, 0.0, 0.0}, {0.0, 0.0, 8.0}};
  const std::vector<MovingCircle2D> obstacles{{6.0, 0.0, -0.6, 0.0, 0.45}};
  const auto short_result = ugvcar_navigation2::evaluatePredictiveCollision(
    stationary, obstacles, 0.6, 0.3, 4.0);
  const auto long_result = ugvcar_navigation2::evaluatePredictiveCollision(
    stationary, obstacles, 0.6, 0.3, 8.0);
  EXPECT_FALSE(std::isfinite(short_result.earliest_collision_time));
  EXPECT_NEAR(long_result.earliest_collision_time, 7.75, 1.0e-6);
}

TEST(PredictiveCollisionModel, ShortRolloutStillChecksLateEndpointCollision)
{
  const std::vector<TimedPoint2D> trajectory{{0.0, 0.0, 0.0}, {1.2, 0.0, 3.0}};
  const std::vector<MovingCircle2D> obstacles{{6.0, 0.0, -0.6, 0.0, 0.45}};
  const auto short_result = ugvcar_navigation2::evaluatePredictiveCollision(
    trajectory, obstacles, 0.6, 0.3, 3.0);
  const auto long_result = ugvcar_navigation2::evaluatePredictiveCollision(
    trajectory, obstacles, 0.6, 0.3, 8.0);
  EXPECT_FALSE(std::isfinite(short_result.earliest_collision_time));
  EXPECT_NEAR(long_result.earliest_collision_time, 5.75, 1.0e-6);
}

TEST(PredictiveCollisionModel, ScoresWideClearanceBelowMarginalClearance)
{
  const ugvcar_navigation2::PredictiveCollisionResult wide{
    std::numeric_limits<double>::infinity(), 1.2};
  const ugvcar_navigation2::PredictiveCollisionResult marginal{
    std::numeric_limits<double>::infinity(), 0.2};

  const double wide_score = ugvcar_navigation2::predictiveTrajectoryScore(
    wide, 4.0, 0.8, 0.0001);
  const double marginal_score = ugvcar_navigation2::predictiveTrajectoryScore(
    marginal, 4.0, 0.8, 0.0001);
  EXPECT_DOUBLE_EQ(wide_score, 0.0);
  EXPECT_GT(marginal_score, wide_score);
  EXPECT_LT(marginal_score, 1.0);
}

TEST(PredictiveCollisionModel, CollidingCandidateWithLongerTtcScoresLower)
{
  const ugvcar_navigation2::PredictiveCollisionResult early{0.5, -0.1};
  const ugvcar_navigation2::PredictiveCollisionResult late{3.0, -0.1};
  EXPECT_GT(
    ugvcar_navigation2::predictiveTrajectoryScore(
      early, 4.0, 0.8, 0.0001),
    ugvcar_navigation2::predictiveTrajectoryScore(
      late, 4.0, 0.8, 0.0001));
}

TEST(PredictiveCollisionModel, CollisionFreeMotionPreferenceIsBoundedAndOptional)
{
  const ugvcar_navigation2::PredictiveCollisionResult safe{};
  EXPECT_DOUBLE_EQ(
    ugvcar_navigation2::collisionFreeMotionPenalty(safe, 0.0, 0.05, 0.00005),
    0.00005);
  EXPECT_DOUBLE_EQ(ugvcar_navigation2::collisionFreeMotionPenalty(safe, 0.05, 0.05, 0.00005), 0.0);
  EXPECT_DOUBLE_EQ(ugvcar_navigation2::collisionFreeMotionPenalty(safe, 0.0, 0.05, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(
    ugvcar_navigation2::collisionFreeMotionPenalty(
      safe, -0.4, 0.05,
      0.00005), 0.00005);
}

TEST(PredictiveCollisionModel, MotionPreferenceCannotOverrideCollisionOrTtcRanking)
{
  const ugvcar_navigation2::PredictiveCollisionResult safe{};
  const ugvcar_navigation2::PredictiveCollisionResult collision{7.5, -0.1};
  EXPECT_DOUBLE_EQ(
    ugvcar_navigation2::collisionFreeMotionPenalty(
      collision, 0.0, 0.05,
      0.00005), 0.0);
  const double stopped = ugvcar_navigation2::predictiveTrajectoryScore(safe, 8.0, 0.45, 0.0001) +
    ugvcar_navigation2::collisionFreeMotionPenalty(safe, 0.0, 0.05, 0.00005);
  EXPECT_LT(stopped, ugvcar_navigation2::predictiveTrajectoryScore(collision, 8.0, 0.45, 0.0001));
}

TEST(PredictiveCollisionModel, MotionPreferenceRejectsInvalidParameters)
{
  const ugvcar_navigation2::PredictiveCollisionResult safe{};
  EXPECT_THROW(
    ugvcar_navigation2::collisionFreeMotionPenalty(
      safe, 0.0, 0.0,
      0.00005), std::invalid_argument);
  EXPECT_THROW(
    ugvcar_navigation2::collisionFreeMotionPenalty(
      safe, 0.0, 0.05,
      1.0), std::invalid_argument);
}

TEST(PredictiveCollisionModel, InitialSoftOverlapPrefersEscapeOverWaitingAndDeepening)
{
  const std::vector<MovingCircle2D> obstacles{{0.0, 1.0, 0.0, 0.0, 0.35}};
  const auto escape = ugvcar_navigation2::evaluatePredictiveCollision(
    {{0.0, 0.0, 0.0}, {0.0, -2.0, 3.0}}, obstacles, 0.6, 0.3, 3.0);
  const auto stopped = ugvcar_navigation2::evaluatePredictiveCollision(
    {{0.0, 0.0, 0.0}, {0.0, 0.0, 3.0}}, obstacles, 0.6, 0.3, 3.0);
  const auto deeper = ugvcar_navigation2::evaluatePredictiveCollision(
    {{0.0, 0.0, 0.0}, {0.0, 0.75, 3.0}}, obstacles, 0.6, 0.3, 3.0);
  EXPECT_DOUBLE_EQ(escape.earliest_collision_time, 0.0);
  EXPECT_DOUBLE_EQ(deeper.earliest_collision_time, 0.0);
  EXPECT_LT(escape.collision_exposure, stopped.collision_exposure);
  EXPECT_LT(stopped.collision_exposure, deeper.collision_exposure);
  EXPECT_LT(
    ugvcar_navigation2::predictiveTrajectoryScore(escape, 3.0, 0.45, 0.0001),
    ugvcar_navigation2::predictiveTrajectoryScore(stopped, 3.0, 0.45, 0.0001));
  EXPECT_LT(
    ugvcar_navigation2::predictiveTrajectoryScore(stopped, 3.0, 0.45, 0.0001),
    ugvcar_navigation2::predictiveTrajectoryScore(deeper, 3.0, 0.45, 0.0001));
  EXPECT_LT(deeper.minimum_clearance, stopped.minimum_clearance);
}

TEST(RecentTraffic, AvoidsWaitingInACrossingAfterTheActorHasMovedAway)
{
  ugvcar_navigation2::RecentTraffic traffic;
  traffic.update(10, 10, {{2, 0, 0.6, 0, 0.35}}, 8, 1.65);
  traffic.update(13, 13, {{3.8, 0, 0.6, 0, 0.35}}, 8, 1.65);
  const double hold = traffic.exposure({{0, 0, 0}});
  const double enter = traffic.exposure({{0, 0, 0}, {2, 0, 2}, {2, 0, 3}});
  const double pass = traffic.exposure({{0, 0, 0}, {0, 2.1, 1}, {2, 2.1, 3}});
  EXPECT_GT(enter, hold);
  EXPECT_GT(enter, pass);
  EXPECT_GT(traffic.exposure({{2, 0, 0}}), traffic.exposure({{2, 0, 0}, {2, 3, 3}}));
}

TEST(RecentTraffic, UsesMeasuredPositionsAndExpiresOnTheSensorClock)
{
  ugvcar_navigation2::RecentTraffic traffic;
  traffic.update(10.2, 10, {{1.2, 0, 1, 0, .3}}, 8, .7);
  traffic.update(10.3, 10, {{1.3, 0, 1, 0, .3}}, 8, .7);
  EXPECT_EQ(traffic.size(), 1u);
  EXPECT_DOUBLE_EQ(traffic.exposure({{1, 0, 0}}), 1.0);
  traffic.update(16, 16, {}, 8, .7);
  EXPECT_DOUBLE_EQ(traffic.exposure({{1, 0, 0}}), .5);
  traffic.update(18, 18, {}, 8, .7);
  EXPECT_DOUBLE_EQ(traffic.exposure({{1, 0, 0}}), 0.0);
  traffic.update(19, 19, {{2, 0, 0, 0, .3}}, 8, .7);
  traffic.update(1, 1, {}, 8, .7);
  EXPECT_EQ(traffic.size(), 0u);
}

TEST(PredictiveCollisionModel, ReverseRequiresThreatToStoppedRobotAndSafeImprovement)
{
  using ugvcar_navigation2::trafficEscapeScore;
  const auto inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(trafficEscapeScore(-0.3, inf, inf));
  EXPECT_FALSE(trafficEscapeScore(-0.3, 0.4, 0.8));
  EXPECT_FALSE(trafficEscapeScore(-0.3, -0.2, 0.01));
  EXPECT_FALSE(trafficEscapeScore(-0.3, 0.08, 0.11));
  EXPECT_FALSE(trafficEscapeScore(-0.3, -0.2, inf));
  const auto reverse = trafficEscapeScore(-0.3, -0.06, 0.23);
  ASSERT_TRUE(reverse);
  EXPECT_LT(*reverse, trafficEscapeScore(0.0, -0.06, -0.06).value());
  EXPECT_DOUBLE_EQ(trafficEscapeScore(0.4, 0.4, 0.5).value(), 0.0);
}
