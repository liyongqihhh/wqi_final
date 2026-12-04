#include "ugvcar_navigation2/predictive_collision_critic.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "dwb_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/create_publisher.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace ugvcar_navigation2
{

void PredictiveCollisionCritic::onInit()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Predictive collision critic parent node expired");
  }
  const std::string prefix = dwb_plugin_name_ + "." + name_ + ".";
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "tracks_topic",
    rclcpp::ParameterValue(std::string("/ugv/tracked_dynamic_obstacles")));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "robot_radius", rclcpp::ParameterValue(0.22));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "safety_margin", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "track_timeout", rclcpp::ParameterValue(0.75));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "prediction_horizon", rclcpp::ParameterValue(3.0));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "physical_stop_horizon", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "preferred_clearance", rclcpp::ParameterValue(0.8));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "clearance_weight", rclcpp::ParameterValue(0.0001));
  node->get_parameter(prefix + "tracks_topic", tracks_topic_);
  node->get_parameter(prefix + "robot_radius", robot_radius_);
  node->get_parameter(prefix + "safety_margin", safety_margin_);
  node->get_parameter(prefix + "track_timeout", track_timeout_);
  node->get_parameter(prefix + "prediction_horizon", prediction_horizon_);
  node->get_parameter(prefix + "physical_stop_horizon", physical_stop_horizon_);
  node->get_parameter(prefix + "preferred_clearance", preferred_clearance_);
  node->get_parameter(prefix + "clearance_weight", clearance_weight_);
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "motion_preference_weight", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "motion_preference_distance", rclcpp::ParameterValue(4.0));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "motion_preference_min_speed", rclcpp::ParameterValue(0.05));
  node->get_parameter(prefix + "motion_preference_weight", motion_preference_weight_);
  node->get_parameter(prefix + "motion_preference_distance", motion_preference_distance_);
  node->get_parameter(prefix + "motion_preference_min_speed", motion_preference_min_speed_);
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "traffic_memory", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "traffic_memory_weight", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "escape_horizon", rclcpp::ParameterValue(0.0));
  node->get_parameter(prefix + "escape_horizon", escape_horizon_);
  node->get_parameter(prefix + "traffic_memory", traffic_memory_);
  node->get_parameter(prefix + "traffic_memory_weight", traffic_memory_weight_);
  if (!std::isfinite(traffic_memory_) || traffic_memory_ < 0.0 ||
    !std::isfinite(traffic_memory_weight_) || traffic_memory_weight_ < 0.0 ||
    !std::isfinite(motion_preference_weight_) || motion_preference_weight_ < 0.0 ||
    motion_preference_weight_ + clearance_weight_ + traffic_memory_weight_ >= 1.0 ||
    !std::isfinite(motion_preference_distance_) || motion_preference_distance_ <= 0.0 ||
    !std::isfinite(motion_preference_min_speed_) || motion_preference_min_speed_ <= 0.0)
  {
    throw std::runtime_error("Predictive motion preference parameters are invalid");
  }
  if (
    robot_radius_ <= 0.0 || safety_margin_ < 0.0 ||
    track_timeout_ <= 0.0 || prediction_horizon_ <= 0.0 ||
    preferred_clearance_ <= 0.0 || clearance_weight_ < 0.0 ||
    !std::isfinite(physical_stop_horizon_) || physical_stop_horizon_ < 0.0 ||
    physical_stop_horizon_ > prediction_horizon_ ||
    !std::isfinite(escape_horizon_) || escape_horizon_ < 0.0 ||
    escape_horizon_ > prediction_horizon_)
  {
    throw std::runtime_error("Predictive collision critic parameters are invalid");
  }

  tracks_subscription_ = node->create_subscription<
    ugvcar_navigation2_interfaces::msg::DynamicObstacleArray>(
    tracks_topic_, rclcpp::SensorDataQoS(),
    std::bind(
      &PredictiveCollisionCritic::tracksCallback, this,
      std::placeholders::_1));
  auto parameters_interface = node->get_node_parameters_interface();
  auto topics_interface = node->get_node_topics_interface();
  status_publisher_ = rclcpp::create_publisher<std_msgs::msg::String>(
    parameters_interface,
    topics_interface,
    "/ugv/predictive_dwa/status",
    rclcpp::QoS(10));
  RCLCPP_INFO(
    node->get_logger(),
    "Predictive DWA critic listening on %s",
    tracks_topic_.c_str());
}

void PredictiveCollisionCritic::reset()
{
  motion_preference_active_ = false;
  reference_path_.clear();
  prepared_obstacles_.clear();
  evaluations_.clear();
  physical_rejections_ = 0;
}

bool PredictiveCollisionCritic::prepare(
  const geometry_msgs::msg::Pose2D & pose,
  const nav_2d_msgs::msg::Twist2D &,
  const geometry_msgs::msg::Pose2D & goal,
  const nav_2d_msgs::msg::Path2D & global_plan)
{
  current_pose_ = pose;
  track_age_ = std::numeric_limits<double>::quiet_NaN();
  hold_clearance_ = std::numeric_limits<double>::infinity();
  reference_path_.clear();
  reference_path_.reserve(global_plan.poses.size());
  for (const auto & point : global_plan.poses) {
    reference_path_.push_back(TimedPoint2D{point.x, point.y, 0.0});
  }
  motion_preference_active_ = false;
  evaluations_.clear();
  physical_rejections_ = 0;
  ugvcar_navigation2_interfaces::msg::DynamicObstacleArray tracks;
  {
    std::lock_guard<std::mutex> lock(tracks_mutex_);
    if (!received_tracks_) {
      prepared_obstacles_.clear();
      return true;
    }
    tracks = latest_tracks_;
  }

  auto node = node_.lock();
  if (!node) {
    return false;
  }
  const rclcpp::Time stamp(tracks.header.stamp);
  const auto clock_sample = node->now();
  const double now = clock_sample.seconds();
  if (stamp.nanoseconds() > 0) {
    track_age_ = (clock_sample - stamp).seconds();
  }
  if (track_age_ > track_timeout_) {
    prepared_obstacles_.clear();
    recent_traffic_.update(now, stamp.seconds(), {}, traffic_memory_, robot_radius_);
    return true;
  }
  try {
    prepared_obstacles_ = transformTracks(tracks, std::max(0.0, track_age_));
    if (motion_preference_weight_ > 0.0 && std::hypot(goal.x - pose.x, goal.y - pose.y) > 0.6) {
      motion_preference_active_ = std::any_of(
        prepared_obstacles_.begin(), prepared_obstacles_.end(),
        [&](const MovingCircle2D & obstacle) {
          return std::hypot(obstacle.x - pose.x, obstacle.y - pose.y) - obstacle.radius <
          motion_preference_distance_;
        });
    }
  } catch (const tf2::TransformException & exception) {
    prepared_obstacles_.clear();
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 2000,
      "Predictive DWA track transform failed: %s", exception.what());
  }
  if (!isCurrentTrafficObservation(track_age_, track_timeout_)) {
    recent_traffic_.update(now, now, {}, traffic_memory_, robot_radius_);
    return true;
  }
  if (escape_horizon_ > 0.0 && !prepared_obstacles_.empty()) {
    hold_clearance_ = evaluatePredictiveCollision(
      {{pose.x, pose.y, 0.0}}, prepared_obstacles_, robot_radius_, 0.0,
      escape_horizon_).minimum_clearance;
  }
  recent_traffic_.update(
    now, std::min(stamp.seconds(), now), prepared_obstacles_, traffic_memory_,
    robot_radius_ + safety_margin_);
  return true;
}

double PredictiveCollisionCritic::scoreTrajectory(
  const dwb_msgs::msg::Trajectory2D & trajectory)
{
  std::vector<TimedPoint2D> samples;
  samples.reserve(trajectory.poses.size() + 1);
  samples.push_back(TimedPoint2D{current_pose_.x, current_pose_.y, 0.0});
  const std::size_t count = std::min(
    trajectory.poses.size(), trajectory.time_offsets.size());
  for (std::size_t index = 0; index < count; ++index) {
    const rclcpp::Duration offset(trajectory.time_offsets[index]);
    const double time = offset.seconds();
    if (time <= samples.back().time || time > prediction_horizon_ + 1.0e-6) {
      continue;
    }
    samples.push_back(
      TimedPoint2D{
        trajectory.poses[index].x,
        trajectory.poses[index].y,
        time});
  }

  const PredictiveCollisionResult result = evaluatePredictiveCollision(
    samples,
    prepared_obstacles_,
    robot_radius_,
    safety_margin_,
    prediction_horizon_);
  // A moving command must not win by maximizing time to an imminent physical
  // contact. Zero linear velocity still lets Nav2 hold or rotate within its
  // measured footprint. The longer braking envelope remains a soft forecast.
  if (
    physical_stop_horizon_ > 0.0 && std::abs(trajectory.velocity.x) > 1.0e-6 &&
    result.earliest_collision_time <= physical_stop_horizon_ &&
    std::isfinite(
      evaluatePredictiveCollision(
        samples, prepared_obstacles_, robot_radius_, 0.0,
        physical_stop_horizon_).earliest_collision_time))
  {
    ++physical_rejections_;
    throw dwb_core::IllegalTrajectoryException(name_, "Imminent physical contact");
  }
  double escape_penalty = 0.0;
  if (escape_horizon_ > 0.0) {
    double clearance = std::numeric_limits<double>::infinity();
    if (hold_clearance_ < 0.25) {
      clearance = evaluatePredictiveCollision(
        samples, prepared_obstacles_, robot_radius_, 0.0, escape_horizon_).minimum_clearance;
    }
    const auto escape = trafficEscapeScore(trajectory.velocity.x, hold_clearance_, clearance);
    if (!escape.has_value()) {
      throw dwb_core::IllegalTrajectoryException(name_, "Reverse would not safely clear traffic");
    }
    escape_penalty = *escape;
  }
  double progress_speed = 0.0;
  if (!trajectory.poses.empty() && !trajectory.time_offsets.empty()) {
    const double duration = rclcpp::Duration(trajectory.time_offsets.back()).seconds();
    const auto & end = trajectory.poses.back();
    if (duration > 1.0e-6) {
      progress_speed = pathAlignedProgressSpeed(
        reference_path_, TimedPoint2D{current_pose_.x, current_pose_.y, 0.0},
        TimedPoint2D{end.x, end.y, duration}, duration);
    }
  }
  const double recent_exposure = recent_traffic_.exposure(samples);
  evaluations_.push_back(
    CandidateEvaluation{
      trajectory.velocity.x,
      trajectory.velocity.theta,
      result.earliest_collision_time,
      result.minimum_clearance,
      progress_speed,
      result.collision_exposure, recent_exposure});
  return predictiveTrajectoryScore(
    result, prediction_horizon_, preferred_clearance_, clearance_weight_) +
         escape_penalty + recent_exposure * traffic_memory_weight_ +
         collisionFreeMotionPenalty(
    result, progress_speed, motion_preference_min_speed_,
    motion_preference_active_ ? motion_preference_weight_ : 0.0);
}

void PredictiveCollisionCritic::debrief(
  const nav_2d_msgs::msg::Twist2D & command)
{
  if (!status_publisher_) {
    return;
  }
  const CandidateEvaluation * selected = nullptr;
  double best_error = std::numeric_limits<double>::infinity();
  for (const auto & evaluation : evaluations_) {
    const double error = std::hypot(
      evaluation.linear_velocity - command.x,
      evaluation.angular_velocity - command.theta);
    if (error < best_error) {
      best_error = error;
      selected = &evaluation;
    }
  }

  std_msgs::msg::String status;
  std::ostringstream stream;
  stream << "algorithm=predictive_dwa;dynamic_tracks="
         << prepared_obstacles_.size()
         << ";track_age=" << track_age_
         << ";candidate_trajectories=" << evaluations_.size()
         << ";hold_clearance=" << hold_clearance_
         << ";traffic_memory_samples=" << recent_traffic_.size()
         << ";physical_rejections=" << physical_rejections_
         << ";selected_v=" << command.x
         << ";selected_w=" << command.theta;
  if (selected != nullptr) {
    stream << ";selected_ttc=";
    if (std::isfinite(selected->collision_time)) {
      stream << selected->collision_time;
    } else {
      stream << "inf";
    }
    stream << ";minimum_clearance=" << selected->minimum_clearance
           << ";collision_free="
           << (std::isfinite(selected->collision_time) ? "false" : "true");
  }
  stream << ";motion_preference_active=" << (motion_preference_active_ ? "true" : "false");
  stream << ";progress_reference=local_path";
  if (selected) {
    stream << ";selected_path_progress_speed=" << selected->path_progress_speed;
    stream << ";selected_goal_progress_speed=" << selected->path_progress_speed;
    stream << ";selected_recent_exposure=" << selected->recent_exposure;
    stream << ";selected_collision_exposure=" << selected->collision_exposure;
  }
  status.data = stream.str();
  status_publisher_->publish(status);
}

void PredictiveCollisionCritic::tracksCallback(
  const ugvcar_navigation2_interfaces::msg::DynamicObstacleArray::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(tracks_mutex_);
  latest_tracks_ = *message;
  received_tracks_ = true;
}

std::vector<MovingCircle2D> PredictiveCollisionCritic::transformTracks(
  const ugvcar_navigation2_interfaces::msg::DynamicObstacleArray & message,
  const double age) const
{
  std::vector<MovingCircle2D> result;
  result.reserve(message.obstacles.size());
  const std::string target_frame = costmap_ros_->getGlobalFrameID();
  tf2::Transform transform;
  transform.setIdentity();
  if (!message.header.frame_id.empty() && message.header.frame_id != target_frame) {
    const auto stamped = costmap_ros_->getTfBuffer()->lookupTransform(
      target_frame, message.header.frame_id, tf2::TimePointZero);
    tf2::fromMsg(stamped.transform, transform);
  }
  for (const auto & obstacle : message.obstacles) {
    if (obstacle.radius <= 0.0) {
      continue;
    }
    const tf2::Vector3 source_position(
      obstacle.position.x + obstacle.velocity.x * age,
      obstacle.position.y + obstacle.velocity.y * age,
      obstacle.position.z + obstacle.velocity.z * age);
    const tf2::Vector3 source_velocity(
      obstacle.velocity.x,
      obstacle.velocity.y,
      obstacle.velocity.z);
    const tf2::Vector3 position = transform * source_position;
    const tf2::Vector3 velocity = transform.getBasis() * source_velocity;
    result.push_back(
      MovingCircle2D{
        position.x(), position.y(), velocity.x(), velocity.y(), obstacle.radius});
  }
  return result;
}

}  // namespace ugvcar_navigation2

PLUGINLIB_EXPORT_CLASS(
  ugvcar_navigation2::PredictiveCollisionCritic,
  dwb_core::TrajectoryCritic)
