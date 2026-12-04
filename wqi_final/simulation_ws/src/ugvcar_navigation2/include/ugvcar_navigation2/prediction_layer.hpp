#ifndef UGVCAR_NAVIGATION2__PREDICTION_LAYER_HPP_
#define UGVCAR_NAVIGATION2__PREDICTION_LAYER_HPP_

#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace ugvcar_navigation2
{
// Predictions are complete snapshots, not persistent laser observations.
class PredictionLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void reset() override;
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;

protected:
  void receive(sensor_msgs::msg::PointCloud2::ConstSharedPtr message);

private:
  void rememberFootprint(double stamp);
  std::map<std::pair<double, double>, double> recent_cells_;
  double memory_duration_{0.0};
  double last_sample_{-std::numeric_limits<double>::infinity()};
  double update_time_{0.0};
  std::mutex mutex_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr latest_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  std::vector<geometry_msgs::msg::Point> points_;
  double timeout_{0.75};
  std::uint8_t marking_cost_;
};
}  // namespace ugvcar_navigation2
#endif  // UGVCAR_NAVIGATION2__PREDICTION_LAYER_HPP_
