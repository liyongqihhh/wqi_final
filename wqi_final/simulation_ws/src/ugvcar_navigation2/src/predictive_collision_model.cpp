#include "ugvcar_navigation2/predictive_collision_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ugvcar_navigation2
{

bool isCurrentTrafficObservation(double signed_age, double timeout)
{
  // Gazebo can deliver a sensor frame before the matching 10 Hz /clock update.
  return std::isfinite(signed_age) && signed_age >= -0.1 && signed_age <= timeout;
}

void RecentTraffic::update(
  double now, double stamp, const std::vector<MovingCircle2D> & tracks,
  double memory, double robot_clearance)
{
  if (now < last_update_ || memory <= 0.0) {
    samples_.clear();
    last_observation_ = -std::numeric_limits<double>::infinity();
  }
  last_update_ = now;
  if (memory <= 0.0) {
    return;
  }
  while (!samples_.empty() && now - samples_.front().stamp >= memory) {
    samples_.pop_front();
  }
  // Sample each sensor frame at most once. At campus traffic speeds 0.4 s is
  // less than one obstacle diameter. Subtract the age projection that the live
  // collision predictor applies, so history contains measured positions.
  if (!tracks.empty() && stamp <= now && now - stamp < memory &&
    stamp - last_observation_ >= 0.4)
  {
    const double age = now - stamp;
    for (const auto & track : tracks) {
      const double radius = robot_clearance + track.radius;
      const double x = track.x - age * track.vx;
      const double y = track.y - age * track.vy;
      if (radius > 0.0 && std::isfinite(radius) && std::isfinite(x) && std::isfinite(y)) {
        samples_.push_back({stamp, x, y, 1.0 / (radius * radius), 1.0});
      }
    }
    last_observation_ = stamp;
  }
  for (auto & sample : samples_) {
    sample.weight = std::clamp(2.0 * (1.0 - (now - sample.stamp) / memory), 0.0, 1.0);
  }
}

double RecentTraffic::exposure(const std::vector<TimedPoint2D> & trajectory) const
{
  if (samples_.empty() || trajectory.empty()) {
    return 0.0;
  }
  // Sample the next three seconds equally for stopped, turning and moving
  // candidates, independent of DWB's speed-dependent pose spacing.
  double sum = 0.0;
  std::size_t index = 0;
  for (int step = 1; step <= 6; ++step) {
    const double t = step * 0.5;
    while (index + 1 < trajectory.size() && trajectory[index + 1].time <= t) {
      ++index;
    }
    const auto & point = trajectory[index];
    double x = point.x;
    double y = point.y;
    if (index + 1 < trajectory.size()) {
      const auto & next = trajectory[index + 1];
      const double fraction = (t - point.time) / (next.time - point.time);
      x += fraction * (next.x - point.x);
      y += fraction * (next.y - point.y);
    }
    double risk = 0.0;
    for (const auto & sample : samples_) {
      const double dx = x - sample.x;
      const double dy = y - sample.y;
      risk = std::max(
        risk, sample.weight *
        (1.0 - (dx * dx + dy * dy) * sample.inverse_radius_squared));
    }
    sum += risk;
  }
  return sum / 6.0;
}

double pathAlignedProgressSpeed(
  const std::vector<TimedPoint2D> & path,
  const TimedPoint2D & start,
  const TimedPoint2D & end,
  const double duration)
{
  if (!std::isfinite(duration) || duration <= 0.0) {
    throw std::invalid_argument("Path progress duration must be positive");
  }
  if (path.size() < 2) {
    return 0.0;
  }
  const auto project = [&](const TimedPoint2D & point, double begin, double limit) {
      double best_distance = std::numeric_limits<double>::infinity();
      double best_arc = 0.0;
      double arc = 0.0;
      for (std::size_t i = 1; i < path.size(); ++i) {
        const auto & a = path[i - 1];
        const auto & b = path[i];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double length = std::hypot(dx, dy);
        if (length <= 1.0e-9) {
          continue;
        }
        if (arc + length >= begin && arc <= limit) {
          const double lower = std::max(0.0, (begin - arc) / length);
          const double upper = std::min(1.0, (limit - arc) / length);
          const double ratio = std::clamp(
            ((point.x - a.x) * dx + (point.y - a.y) * dy) / (length * length),
            lower, upper);
          const double distance =
            std::hypot(point.x - a.x - ratio * dx, point.y - a.y - ratio * dy);
          if (distance < best_distance) {
            best_distance = distance;
            best_arc = arc + ratio * length;
          }
        }
        arc += length;
      }
      return std::make_pair(best_arc, best_distance);
    };
  const auto origin = project(start, 0.0, std::numeric_limits<double>::infinity());
  if (!std::isfinite(origin.second)) {
    return 0.0;
  }
  // Do not jump to a later branch of a hairpin/self-intersection.
  const double reach = 2.0 * std::hypot(end.x - start.x, end.y - start.y) + 0.5;
  const auto finish = project(end, std::max(0.0, origin.first - reach), origin.first + reach);
  if (!std::isfinite(finish.second)) {
    return 0.0;
  }
  return (finish.first - origin.first + 2.0 * (origin.second - finish.second)) / duration;
}

namespace
{
constexpr double kEpsilon = 1.0e-12;

void evaluateSegment(
  const TimedPoint2D & start,
  const TimedPoint2D & end,
  const MovingCircle2D & obstacle,
  const double combined_radius,
  PredictiveCollisionResult & result)
{
  const double duration = end.time - start.time;
  if (duration < -kEpsilon) {
    throw std::invalid_argument("Predictive trajectory times must be ordered");
  }
  const double obstacle_x = obstacle.x + obstacle.vx * start.time;
  const double obstacle_y = obstacle.y + obstacle.vy * start.time;
  const double relative_x = start.x - obstacle_x;
  const double relative_y = start.y - obstacle_y;
  const double start_distance = std::hypot(relative_x, relative_y);
  result.minimum_clearance = std::min(
    result.minimum_clearance, start_distance - combined_radius);
  if (start_distance <= combined_radius) {
    result.earliest_collision_time = std::min(
      result.earliest_collision_time, start.time);
  }
  if (duration <= kEpsilon) {
    return;
  }

  const double robot_vx = (end.x - start.x) / duration;
  const double robot_vy = (end.y - start.y) / duration;
  const double relative_vx = robot_vx - obstacle.vx;
  const double relative_vy = robot_vy - obstacle.vy;
  const double speed_squared =
    relative_vx * relative_vx + relative_vy * relative_vy;
  if (speed_squared <= kEpsilon) {
    result.collision_exposure += duration * std::clamp(
      1.0 - start_distance / combined_radius, 0.0, 1.0);
    return;
  }

  const double closest_time = std::clamp(
    -(relative_x * relative_vx + relative_y * relative_vy) /
    speed_squared,
    0.0,
    duration);
  const double closest_x = relative_x + relative_vx * closest_time;
  const double closest_y = relative_y + relative_vy * closest_time;
  result.minimum_clearance = std::min(
    result.minimum_clearance,
    std::hypot(closest_x, closest_y) - combined_radius);

  // TTC is zero for every candidate if the robot already touches the soft
  // safety envelope. Keep evaluating the future: otherwise escaping and
  // deepening penetration are indistinguishable to the controller.
  if (std::hypot(closest_x, closest_y) < combined_radius) {
    const int steps = std::max(1, static_cast<int>(std::ceil(duration / 0.1)));
    const double step = duration / steps;
    auto deficit = [&](const double t) {
        return std::clamp(
          1.0 - std::hypot(
            relative_x + relative_vx * t, relative_y + relative_vy * t) / combined_radius,
          0.0, 1.0);
      };
    double previous = deficit(0.0);
    for (int i = 1; i <= steps; ++i) {
      const double next = deficit(i * step);
      result.collision_exposure += 0.5 * (previous + next) * step;
      previous = next;
    }
  }

  const double b = 2.0 * (
    relative_x * relative_vx + relative_y * relative_vy);
  const double c =
    relative_x * relative_x + relative_y * relative_y -
    combined_radius * combined_radius;
  const double discriminant = b * b - 4.0 * speed_squared * c;
  if (discriminant < 0.0) {
    return;
  }
  const double root =
    (-b - std::sqrt(std::max(0.0, discriminant))) /
    (2.0 * speed_squared);
  if (root >= 0.0 && root <= duration) {
    result.earliest_collision_time = std::min(
      result.earliest_collision_time, start.time + root);
  }
}
}  // namespace

PredictiveCollisionResult evaluatePredictiveCollision(
  const std::vector<TimedPoint2D> & trajectory,
  const std::vector<MovingCircle2D> & obstacles,
  const double robot_radius,
  const double safety_margin,
  const double horizon)
{
  if (
    trajectory.empty() || robot_radius <= 0.0 || safety_margin < 0.0 ||
    horizon <= 0.0 || !std::isfinite(robot_radius) ||
    !std::isfinite(safety_margin) || !std::isfinite(horizon))
  {
    throw std::invalid_argument("Predictive collision parameters are invalid");
  }
  for (const auto & point : trajectory) {
    if (
      !std::isfinite(point.x) || !std::isfinite(point.y) ||
      !std::isfinite(point.time) || point.time < 0.0)
    {
      throw std::invalid_argument("Predictive trajectory contains invalid data");
    }
  }

  PredictiveCollisionResult result;
  for (const auto & obstacle : obstacles) {
    if (
      !std::isfinite(obstacle.x) || !std::isfinite(obstacle.y) ||
      !std::isfinite(obstacle.vx) || !std::isfinite(obstacle.vy) ||
      !std::isfinite(obstacle.radius) || obstacle.radius <= 0.0)
    {
      continue;
    }
    const double combined_radius =
      robot_radius + safety_margin + obstacle.radius;
    for (std::size_t index = 0; index + 1 < trajectory.size(); ++index) {
      if (trajectory[index].time > horizon) {
        break;
      }
      TimedPoint2D end = trajectory[index + 1];
      if (end.time > horizon) {
        const double duration = end.time - trajectory[index].time;
        const double ratio = duration > kEpsilon ?
          (horizon - trajectory[index].time) / duration : 0.0;
        end.x = trajectory[index].x +
          ratio * (end.x - trajectory[index].x);
        end.y = trajectory[index].y +
          ratio * (end.y - trajectory[index].y);
        end.time = horizon;
      }
      evaluateSegment(
        trajectory[index], end, obstacle, combined_radius, result);
      if (end.time >= horizon) {
        break;
      }
    }

    const TimedPoint2D & last = trajectory.back();
    if (last.time < horizon) {
      evaluateSegment(
        last,
        TimedPoint2D{last.x, last.y, horizon},
        obstacle,
        combined_radius,
        result);
    } else if (trajectory.size() == 1) {
      evaluateSegment(last, last, obstacle, combined_radius, result);
    }
  }
  result.collision_exposure /= horizon;
  return result;
}

std::optional<double> trafficEscapeScore(
  double velocity, double hold_clearance, double trajectory_clearance)
{
  // Use measured surface clearance. Missing tracks leave hold_clearance at
  // infinity. Never admit reverse just to shorten or realign a global path.
  if (velocity < -1.0e-6 && !(hold_clearance < 0.25 &&
    std::isfinite(trajectory_clearance) && trajectory_clearance >= 0.05 &&
    trajectory_clearance >= hold_clearance + 0.10))
  {
    return std::nullopt;
  }
  if (!(hold_clearance < 0.25)) {
    return 0.0;
  }
  // When standing still is threatened, put physical clearance ahead of
  // comfort-margin and path-progress preferences for every candidate.
  return 3.0 * std::clamp((0.25 - trajectory_clearance) / 0.20, 0.0, 1.0);
}

double predictiveTrajectoryScore(
  const PredictiveCollisionResult & result,
  const double horizon,
  const double preferred_clearance,
  const double clearance_weight)
{
  if (
    horizon <= 0.0 || preferred_clearance <= 0.0 ||
    clearance_weight < 0.0 || !std::isfinite(horizon) ||
    !std::isfinite(preferred_clearance) || !std::isfinite(clearance_weight))
  {
    throw std::invalid_argument("Predictive score parameters are invalid");
  }
  if (std::isfinite(result.earliest_collision_time)) {
    const double normalized_time = std::clamp(
      result.earliest_collision_time / horizon, 0.0, 1.0);
    // Every collision-free candidate scores below one. If every candidate
    // collides, the smallest value is the trajectory with the largest TTC.
    return 1.0 + (1.0 - normalized_time) +
           (result.earliest_collision_time <= kEpsilon ? 0.25 * result.collision_exposure : 0.0);
  }
  if (!std::isfinite(result.minimum_clearance)) {
    return 0.0;
  }
  const double clearance_deficit = std::clamp(
    (preferred_clearance - result.minimum_clearance) / preferred_clearance,
    0.0,
    1.0);
  return clearance_weight * clearance_deficit;
}

double collisionFreeMotionPenalty(
  const PredictiveCollisionResult & result,
  const double progress_speed,
  const double minimum_speed,
  const double weight)
{
  if (!std::isfinite(progress_speed) || !std::isfinite(minimum_speed) ||
    !std::isfinite(weight) || minimum_speed <= 0.0 || weight < 0.0 || weight >= 1.0)
  {
    throw std::invalid_argument("Collision-free motion preference is invalid");
  }
  // Never reward colliding motion or alter the maximum-TTC fallback ranking.
  if (std::isfinite(result.earliest_collision_time)) {
    return 0.0;
  }
  // The caller supplies signed route-progress speed, not wheel/body speed.
  // Circling or moving away must not receive a progress reward.
  return weight * (1.0 - std::clamp(progress_speed / minimum_speed, 0.0, 1.0));
}

}  // namespace ugvcar_navigation2
