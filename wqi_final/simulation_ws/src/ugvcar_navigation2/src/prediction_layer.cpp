#include "ugvcar_navigation2/prediction_layer.hpp"
#include "ugvcar_navigation2/predictive_collision_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace ugvcar_navigation2
{
void PredictionLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("Prediction layer has no lifecycle node");}
  declareParameter("topic", rclcpp::ParameterValue("/points_dynamic_predictions"));
  declareParameter("timeout", rclcpp::ParameterValue(0.75));
  declareParameter("traffic_memory", rclcpp::ParameterValue(0.0));
  declareParameter(
    "marking_cost", rclcpp::ParameterValue(
      static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE)));
  std::string topic;
  int marking_cost;
  node->get_parameter(name_ + ".topic", topic);
  node->get_parameter(name_ + ".timeout", timeout_);
  node->get_parameter(name_ + ".traffic_memory", memory_duration_);
  if (!std::isfinite(memory_duration_) || memory_duration_ < 0.0) {
    throw std::runtime_error("Traffic memory duration must be finite and nonnegative");
  }
  node->get_parameter(name_ + ".marking_cost", marking_cost);
  if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
    throw std::runtime_error("Prediction layer timeout must be positive and finite");
  }
  if (marking_cost <= 0 || marking_cost > nav2_costmap_2d::LETHAL_OBSTACLE) {
    throw std::runtime_error("Prediction layer marking_cost must be between 1 and 254");
  }
  marking_cost_ = static_cast<std::uint8_t>(marking_cost);
  enabled_ = true;
  current_ = false;
  subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {receive(message);});
}

void PredictionLayer::receive(sensor_msgs::msg::PointCloud2::ConstSharedPtr message)
{
  if (message->header.frame_id.empty()) {return;}
  std::lock_guard<std::mutex> lock(mutex_);
  latest_ = std::move(message);
}

void PredictionLayer::reset()
{
  // Clearing a costmap must not erase the latest observed obstacle snapshot.
  current_ = false;
}

void PredictionLayer::rememberFootprint(double stamp)
{
  if (memory_duration_ <= 0.0 || stamp - last_sample_ < 0.4 || points_.empty()) {
    return;
  }
  last_sample_ = stamp;
  // Buffer measured obstacle surface points by the carrier's planning radius.
  // Store world coordinates so a rolling grid origin cannot move old traffic.
  const auto * grid = layered_costmap_->getCostmap();
  const double radius = layered_costmap_->getCircumscribedRadius();
  const double cells = radius / grid->getResolution();
  const int extent = static_cast<int>(std::ceil(cells));
  for (const auto & p : points_) {
    unsigned int x, y;
    if (!grid->worldToMap(p.x, p.y, x, y)) {continue;}
    for (int j = -extent; j <= extent; ++j) {
      for (int i = -extent; i <= extent; ++i) {
        if (i * i + j * j > cells * cells) {continue;}
        const int col = static_cast<int>(x) + i;
        const int row = static_cast<int>(y) + j;
        if (col < 0 || row < 0 || col >= static_cast<int>(grid->getSizeInCellsX()) ||
          row >= static_cast<int>(grid->getSizeInCellsY())) {continue;}
        double wx, wy;
        grid->mapToWorld(col, row, wx, wy);
        recent_cells_[{wx, wy}] = stamp;
      }
    }
  }
}

void PredictionLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  const double padding = layered_costmap_->getCostmap()->getResolution();
  const auto include = [&](double x, double y, double margin) {
      *min_x = std::min(*min_x, x - margin);
      *min_y = std::min(*min_y, y - margin);
      *max_x = std::max(*max_x, x + margin);
      *max_y = std::max(*max_y, y + margin);
    };
  // The master resets this union before recomposing static/peer/prediction
  // layers and inflation. Include old points even when the new cloud is empty.
  for (const auto & p : points_) {
    include(p.x, p.y, padding);
  }
  const auto now = clock_->now();
  const bool rewind = now.seconds() < update_time_;
  update_time_ = now.seconds();
  if (rewind) {last_sample_ = -std::numeric_limits<double>::infinity();}
  for (auto it = recent_cells_.begin(); it != recent_cells_.end(); ) {
    // Include expired cells once more so Nav2 recomposes the underlying layers.
    const auto & p = it->first;
    include(p.first, p.second, padding);
    if (rewind || update_time_ - it->second >= memory_duration_) {
      it = recent_cells_.erase(it);
    } else {
      ++it;
    }
  }
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cloud = latest_;
  }
  current_ = false;
  if (cloud) {
    const rclcpp::Time stamp(cloud->header.stamp);
    const double age = (now - stamp).seconds();
    if (stamp.nanoseconds() > 0 && isCurrentTrafficObservation(age, timeout_)) {
      try {
        geometry_msgs::msg::TransformStamped transform;
        const bool needs_transform = cloud->header.frame_id != layered_costmap_->getGlobalFrameID();
        // Transform at acquisition time: a cached body-frame cloud must not
        // rotate around the robot as it turns on subsequent costmap updates.
        if (needs_transform && cloud->width * cloud->height > 0) {
          transform = tf_->lookupTransform(
            layered_costmap_->getGlobalFrameID(), cloud->header.frame_id,
            rclcpp::Time(cloud->header.stamp));
        }
        std::vector<geometry_msgs::msg::Point> next;
        if (cloud->width * cloud->height > 0) {
          sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x"), y(*cloud, "y"),
          z(*cloud, "z");
          for (; x != x.end(); ++x, ++y, ++z) {
            if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {continue;}
            geometry_msgs::msg::PointStamped point;
            point.point.x = *x;
            point.point.y = *y;
            point.point.z = *z;
            if (needs_transform) {tf2::doTransform(point, point, transform);}
            if (point.point.z >= 0.0 && point.point.z <= 2.0) {next.push_back(point.point);}
          }
        }
        points_ = std::move(next);
        rememberFootprint(std::min(stamp.seconds(), update_time_));
        current_ = true;
      } catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 2000, "Prediction snapshot unavailable: %s", error.what());
      }
    }
  }
  // On missing data/TF retain the last snapshot and mark non-current so the
  // planner cannot treat a lost predictor as an empty, safe road.
  const double margin = padding +
    (memory_duration_ > 0.0 ? layered_costmap_->getCircumscribedRadius() : 0.0);
  for (const auto & p : points_) {
    include(p.x, p.y, margin);
  }
}

void PredictionLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j, int max_i, int max_j)
{
  for (const auto & entry : recent_cells_) {
    unsigned int x, y;
    if (!grid.worldToMap(entry.first.first, entry.first.second, x, y) ||
      static_cast<int>(x) < min_i || static_cast<int>(x) >= max_i ||
      static_cast<int>(y) < min_j || static_cast<int>(y) >= max_j) {continue;}
    const double weight = std::clamp(
      2.0 * (1.0 - (update_time_ - entry.second) /
      memory_duration_), 0.0, 1.0);
    const auto cost = static_cast<unsigned char>(nav2_costmap_2d::MAX_NON_OBSTACLE * weight);
    if (grid.getCost(x, y) < cost) {grid.setCost(x, y, cost);}
  }
  for (const auto & point : points_) {
    unsigned int x, y;
    if (grid.worldToMap(point.x, point.y, x, y) &&
      static_cast<int>(x) >= min_i && static_cast<int>(x) < max_i &&
      static_cast<int>(y) >= min_j && static_cast<int>(y) < max_j)
    {
      // Soft forecasts must preserve harder occupancy and unknown cells.
      if (marking_cost_ == nav2_costmap_2d::LETHAL_OBSTACLE ||
        grid.getCost(x, y) < marking_cost_)
      {
        grid.setCost(x, y, marking_cost_);
      }
    }
  }
}
}  // namespace ugvcar_navigation2

PLUGINLIB_EXPORT_CLASS(ugvcar_navigation2::PredictionLayer, nav2_costmap_2d::Layer)
