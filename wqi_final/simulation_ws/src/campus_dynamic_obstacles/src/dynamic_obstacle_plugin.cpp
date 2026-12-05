#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/UpdateInfo.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Vector3.hh>
#include "campus_dynamic_obstacles/bounded_random_motion.hpp"

namespace gazebo
{
class CampusDynamicObstaclePlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = std::move(model);
    speed_ = sdf->HasElement("speed") ? sdf->Get<double>("speed") : 0.4;
    tolerance_ = sdf->HasElement("arrival_tolerance") ?
      sdf->Get<double>("arrival_tolerance") : 0.25;
    max_acceleration_ = sdf->HasElement("max_acceleration") ?
      sdf->Get<double>("max_acceleration") : 1.2;
    orient_to_motion_ = sdf->HasElement("orient_to_motion") &&
      sdf->Get<bool>("orient_to_motion");
    loop_ = sdf->HasElement("loop") && sdf->Get<bool>("loop");
    speed_ = std::max(0.01, speed_);
    tolerance_ = std::max(0.05, tolerance_);
    max_acceleration_ = std::max(0.1, max_acceleration_);
    if (sdf->HasElement("activation_model")) {
      auto entry = sdf->GetElement("activation_model");
      while (entry) {
        activation_models_.push_back(entry->Get<std::string>());
        entry = entry->GetNextElement("activation_model");
      }
      activation_point_ = sdf->Get<ignition::math::Vector3d>("activation_point");
      activation_distance_ = sdf->Get<double>("activation_distance");
      activation_minimum_speed_ = sdf->Get<double>("activation_minimum_speed");
      active_ = false;
    }

    if (sdf->HasElement("waypoint")) {
      auto waypoint = sdf->GetElement("waypoint");
      while (waypoint) {
        waypoints_.push_back(waypoint->Get<ignition::math::Vector3d>());
        waypoint = waypoint->GetNextElement("waypoint");
      }
    }

    if (waypoints_.size() < 2U) {
      gzerr << "CampusDynamicObstaclePlugin requires at least two waypoints\n";
      return;
    }
    if (sdf->HasElement("motion_mode") && sdf->Get<std::string>("motion_mode") == "bounded_random") {
      const auto lower = sdf->Get<ignition::math::Vector3d>("bounds_min");
      const auto upper = sdf->Get<ignition::math::Vector3d>("bounds_max");
      try {
        random_motion_ = std::make_unique<campus_dynamic_obstacles::BoundedRandomMotion>(
          campus_dynamic_obstacles::Vector{lower.X(), lower.Y(), lower.Z()},
          campus_dynamic_obstacles::Vector{upper.X(), upper.Y(), upper.Z()},
          speed_, max_acceleration_, sdf->Get<unsigned int>("random_seed"));
      } catch (const std::exception & error) {
        gzerr << "Invalid random obstacle configuration: " << error.what() << "\n";
        return;
      }
    }

    model_->SetGravityMode(false);
    model_->SetAutoDisable(false);
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(
        &CampusDynamicObstaclePlugin::OnUpdate, this, std::placeholders::_1));
  }

private:
  void AdvanceTarget()
  {
    if (loop_) {
      target_index_ = (target_index_ + 1U) % waypoints_.size();
      return;
    }
    if (forward_) {
      if (target_index_ + 1U >= waypoints_.size()) {
        forward_ = false;
        target_index_ = waypoints_.size() - 2U;
      } else {
        ++target_index_;
      }
    } else if (target_index_ == 0U) {
      forward_ = true;
      target_index_ = 1U;
    } else {
      --target_index_;
    }
  }

  void AimAlongVelocity(const ignition::math::Vector3d & velocity)
  {
    double turn = 0.;
    if (orient_to_motion_ && std::hypot(velocity.X(), velocity.Y()) >= .065) {
      const double target = std::atan2(velocity.Y(), velocity.X());
      const double delta = target - model_->WorldPose().Rot().Yaw();
      turn = std::clamp(3. * std::atan2(std::sin(delta), std::cos(delta)), -1.35, 1.35);
    }
    model_->SetAngularVel({0., 0., turn});
  }

  void OnUpdate(const common::UpdateInfo & info)
  {
    if (!model_ || waypoints_.empty()) {
      return;
    }
    if (!active_) {
      if (info.simTime.Double() >= last_gate_check_ &&
        info.simTime.Double() - last_gate_check_ < 0.1) {return;}
      last_gate_check_ = info.simTime.Double();
      // A one-time experimental encounter trigger, never a yielding or
      // pursuit controller. Once released, actors ignore all robot motion.
      for (const auto & name : activation_models_) {
        const auto robot = model_->GetWorld()->ModelByName(name);
        if (robot && robot->WorldLinearVel().Length() >= activation_minimum_speed_ &&
          robot->WorldPose().Pos().Distance(activation_point_) <= activation_distance_)
        {
          active_ = true;
          gzmsg << "DYNAMIC_ENCOUNTER_ACTIVATED actor=" << model_->GetName()
                << " trigger=" << name << " sim=" << info.simTime.Double() << "\n";
          break;
        }
      }
      if (!active_) {
        model_->SetLinearVel(ignition::math::Vector3d::Zero);
        model_->SetAngularVel(ignition::math::Vector3d::Zero);
        last_update_time_seconds_ = info.simTime.Double();
        return;
      }
    }
    const auto position = model_->WorldPose().Pos();
    if (random_motion_) {
      const double now = info.simTime.Double();
      const double dt = last_update_time_seconds_ < 0. ? 0. :
        std::clamp(now - last_update_time_seconds_, 0., .1);
      last_update_time_seconds_ = now;
      const auto velocity = model_->WorldLinearVel();
      const auto next = random_motion_->Step(
        {position.X(), position.Y(), position.Z()},
        {velocity.X(), velocity.Y(), velocity.Z()}, dt);
      model_->SetLinearVel({next[0], next[1], next[2]});
      AimAlongVelocity({next[0], next[1], next[2]});
      return;
    }
    auto delta = waypoints_[target_index_] - position;
    if (delta.Length() <= tolerance_) {
      AdvanceTarget();
      delta = waypoints_[target_index_] - position;
    }
    if (delta.Length() < 1e-6) {
      model_->SetLinearVel(ignition::math::Vector3d::Zero);
      return;
    }
    delta.Normalize();
    const auto desired_velocity = delta * speed_;
    const double now = info.simTime.Double();
    if (last_update_time_seconds_ < 0.0) {
      last_update_time_seconds_ = now;
      model_->SetLinearVel(ignition::math::Vector3d::Zero);
      return;
    }
    const double dt = std::clamp(
      now - last_update_time_seconds_, 0.0, 0.1);
    last_update_time_seconds_ = now;
    auto velocity = model_->WorldLinearVel();
    auto change = desired_velocity - velocity;
    const double max_change = max_acceleration_ * dt;
    if (change.Length() > max_change && max_change > 0.0) {
      change.Normalize();
      change *= max_change;
    }
    velocity += change;
    model_->SetLinearVel(velocity);
    AimAlongVelocity(velocity);
  }

  physics::ModelPtr model_;
  std::unique_ptr<campus_dynamic_obstacles::BoundedRandomMotion> random_motion_;
  event::ConnectionPtr update_connection_;
  std::vector<ignition::math::Vector3d> waypoints_;
  std::size_t target_index_{1U};
  bool forward_{true};
  bool orient_to_motion_{false};
  bool loop_{false};
  double speed_{0.4};
  double tolerance_{0.25};
  double max_acceleration_{1.2};
  double last_update_time_seconds_{-1.0};
  bool active_{true};
  std::vector<std::string> activation_models_;
  ignition::math::Vector3d activation_point_;
  double activation_distance_{0.0};
  double activation_minimum_speed_{0.05};
  double last_gate_check_{-1.0};
};

GZ_REGISTER_MODEL_PLUGIN(CampusDynamicObstaclePlugin)
}  // namespace gazebo
