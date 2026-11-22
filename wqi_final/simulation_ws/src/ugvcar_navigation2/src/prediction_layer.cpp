#include "ugvcar_navigation2/prediction_layer.hpp"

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
  std::string topic;
  node->get_parameter(name_ + ".topic", topic);
  node->get_parameter(name_ + ".timeout", timeout_);
  if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
    throw std::runtime_error("Prediction layer timeout must be positive and finite");
  }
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

void PredictionLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  const double padding = layered_costmap_->getCostmap()->getResolution();
  const auto include = [&](const auto & points) {
      for (const auto & p : points) {
        *min_x = std::min(*min_x, p.x - padding);
        *min_y = std::min(*min_y, p.y - padding);
        *max_x = std::max(*max_x, p.x + padding);
        *max_y = std::max(*max_y, p.y + padding);
      }
    };
  // The master resets this union before recomposing static/peer/prediction
  // layers and inflation. Include old points even when the new cloud is empty.
  include(points_);
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cloud = latest_;
  }
  current_ = false;
  if (cloud) {
    const double age = (clock_->now() - rclcpp::Time(cloud->header.stamp)).seconds();
    if (age >= 0.0 && age <= timeout_) {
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
        current_ = true;
      } catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 2000, "Prediction snapshot unavailable: %s", error.what());
      }
    }
  }
  // On missing data/TF retain the last snapshot and mark non-current so the
  // planner cannot treat a lost predictor as an empty, safe road.
  include(points_);
}

void PredictionLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j, int max_i, int max_j)
{
  for (const auto & point : points_) {
    unsigned int x, y;
    if (grid.worldToMap(point.x, point.y, x, y) &&
      static_cast<int>(x) >= min_i && static_cast<int>(x) < max_i &&
      static_cast<int>(y) >= min_j && static_cast<int>(y) < max_j)
    {
      grid.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
}
}  // namespace ugvcar_navigation2

PLUGINLIB_EXPORT_CLASS(ugvcar_navigation2::PredictionLayer, nav2_costmap_2d::Layer)
