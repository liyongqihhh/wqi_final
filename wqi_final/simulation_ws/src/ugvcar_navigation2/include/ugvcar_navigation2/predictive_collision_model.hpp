#ifndef UGVCAR_NAVIGATION2__PREDICTIVE_COLLISION_MODEL_HPP_
#define UGVCAR_NAVIGATION2__PREDICTIVE_COLLISION_MODEL_HPP_

#include <deque>
#include <limits>
#include <optional>
#include <vector>

namespace ugvcar_navigation2
{

struct TimedPoint2D
{
  double x{0.0};
  double y{0.0};
  double time{0.0};
};

struct MovingCircle2D
{
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.0};
};

bool isCurrentTrafficObservation(double signed_age, double timeout);

// Short-lived observations in the controller's fixed frame. History is a soft
// preference for where to pass or wait when an observed obstacle turns back.
class RecentTraffic
{
public:
  void update(
    double now, double stamp, const std::vector<MovingCircle2D> & tracks,
    double memory, double robot_clearance);
  double exposure(const std::vector<TimedPoint2D> & trajectory) const;
  std::size_t size() const {return samples_.size();}

private:
  struct Sample
  {
    double stamp, x, y, inverse_radius_squared, weight;
  };
  std::deque<Sample> samples_;
  double last_observation_{-std::numeric_limits<double>::infinity()};
  double last_update_{-std::numeric_limits<double>::infinity()};
};

struct PredictiveCollisionResult
{
  double earliest_collision_time{std::numeric_limits<double>::infinity()};
  double minimum_clearance{std::numeric_limits<double>::infinity()};
  double collision_exposure{0.0};
};

PredictiveCollisionResult evaluatePredictiveCollision(
  const std::vector<TimedPoint2D> & trajectory,
  const std::vector<MovingCircle2D> & obstacles,
  double robot_radius,
  double safety_margin,
  double horizon);

std::optional<double> trafficEscapeScore(
  double velocity, double hold_clearance, double trajectory_clearance);

double predictiveTrajectoryScore(
  const PredictiveCollisionResult & result,
  double horizon,
  double preferred_clearance,
  double clearance_weight);

double collisionFreeMotionPenalty(
  const PredictiveCollisionResult & result,
  double progress_speed,
  double minimum_speed,
  double weight);

// Signed arc progress plus return-to-path progress; path samples use XY only.
double pathAlignedProgressSpeed(
  const std::vector<TimedPoint2D> & path,
  const TimedPoint2D & start,
  const TimedPoint2D & end,
  double duration);

}  // namespace ugvcar_navigation2

#endif  // UGVCAR_NAVIGATION2__PREDICTIVE_COLLISION_MODEL_HPP_
