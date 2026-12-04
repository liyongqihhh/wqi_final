#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "ugvcar_navigation2/dstar_lite.hpp"
#include "ugvcar_navigation2/prediction_layer.hpp"

class TestPredictionLayer : public ugvcar_navigation2::PredictionLayer
{
public:
  using PredictionLayer::receive;
};

class PredictionLayerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
    node = std::make_shared<nav2_util::LifecycleNode>(
      "prediction_layer_test", "",
      rclcpp::NodeOptions());
    tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf->setUsingDedicatedThread(true);
    grid = std::make_unique<nav2_costmap_2d::LayeredCostmap>("map", false, false);
    grid->resizeMap(100, 50, .2, -10, -5);
    layer = std::make_shared<TestPredictionLayer>();
    grid->addPlugin(layer);
    layer->initialize(grid.get(), "prediction", tf.get(), node, nullptr);
  }

  sensor_msgs::msg::PointCloud2::SharedPtr cloud(
    const std::vector<std::pair<double, double>> & points)
  {
    auto message = std::make_shared<sensor_msgs::msg::PointCloud2>();
    message->header.frame_id = "map";
    message->header.stamp = node->now();
    sensor_msgs::PointCloud2Modifier modifier(*message);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(*message, "x"), y(*message, "y"), z(*message, "z");
    for (const auto & p : points) {
      *x = p.first; *y = p.second; *z = .2;
      ++x; ++y; ++z;
    }
    return message;
  }

  void snapshot(const std::vector<std::pair<double, double>> & points)
  {
    layer->receive(cloud(points));
    grid->updateMap(-8, 0, 0);
  }

  unsigned char cost(double x, double y)
  {
    unsigned int i, j;
    EXPECT_TRUE(grid->getCostmap()->worldToMap(x, y, i, j));
    return grid->getCostmap()->getCost(i, j);
  }

  nav2_util::LifecycleNode::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> grid;
  std::shared_ptr<TestPredictionLayer> layer;
};

TEST_F(PredictionLayerTest, BaselineObstacleLayerKeepsOldForecastAfterEmptyObservation)
{
  // Reproduce the existing marking-only prediction source using real Nav2.
  auto accumulating = std::make_shared<nav2_costmap_2d::ObstacleLayer>();
  grid->addPlugin(accumulating);
  accumulating->initialize(grid.get(), "old_predictions", tf.get(), node, nullptr);
  accumulating->setDefaultValue(nav2_costmap_2d::FREE_SPACE);
  accumulating->resetMap(0, 0, 100, 50);
  auto message = cloud({{2, 0}});
  nav2_costmap_2d::Observation observation(*message, 14.0, 0.0);
  accumulating->addStaticObservation(observation, true, false);
  grid->updateMap(-8, 0, 0);
  ASSERT_EQ(cost(2, 0), 254);
  accumulating->clearStaticObservations(true, true);
  auto empty = cloud({});
  nav2_costmap_2d::Observation next(*empty, 14.0, 0.0);
  accumulating->addStaticObservation(next, true, false);
  grid->updateMap(-8, 0, 0);
  EXPECT_EQ(cost(2, 0), 254);  // Empty observations do not clear the layer grid.
}

TEST_F(PredictionLayerTest, MovesAndDisappearsWithoutGhostTrail)
{
  snapshot({{2, 0}});
  ASSERT_EQ(cost(2, 0), 254);
  snapshot({{4, 1}});
  EXPECT_EQ(cost(2, 0), 0);
  EXPECT_EQ(cost(4, 1), 254);
  snapshot({});
  EXPECT_EQ(cost(4, 1), 0);
  EXPECT_TRUE(layer->isCurrent());
}

TEST_F(PredictionLayerTest, AlsoClearsInflationAroundTheOldSnapshot)
{
  auto inflation = std::make_shared<nav2_costmap_2d::InflationLayer>();
  grid->addPlugin(inflation);
  inflation->initialize(grid.get(), "inflation", tf.get(), node, nullptr);
  snapshot({{2, 0}});
  ASSERT_GT(cost(2.2, 0), 0);
  snapshot({{5, 0}});
  EXPECT_EQ(cost(2, 0), 0);
  EXPECT_EQ(cost(2.2, 0), 0);
  EXPECT_EQ(cost(5, 0), 254);
}

TEST_F(PredictionLayerTest, Full360RayClearingCanLeaveForecastPointsBetweenRays)
{
  // Match the real sensor's 360 angular samples, including its clearing scan.
  // At long range ray spacing exceeds the 0.2 m regional grid resolution.
  grid->resizeMap(160, 160, .2, -16, -16);
  auto accumulating = std::make_shared<nav2_costmap_2d::ObstacleLayer>();
  grid->addPlugin(accumulating);
  accumulating->initialize(grid.get(), "ray_predictions", tf.get(), node, nullptr);
  accumulating->setDefaultValue(nav2_costmap_2d::FREE_SPACE);
  accumulating->resetMap(0, 0, 160, 160);
  std::vector<std::pair<double, double>> ring, rays;
  for (int i = 0; i < 2000; ++i) {
    const double a = i * 2 * M_PI / 2000;
    ring.emplace_back(13.5 * std::cos(a), 13.5 * std::sin(a));
  }
  for (int i = 0; i < 360; ++i) {
    const double a = -M_PI + i * 2 * M_PI / 359;
    rays.emplace_back(14.0 * std::cos(a), 14.0 * std::sin(a));
  }
  auto marked = cloud(ring);
  nav2_costmap_2d::Observation mark(*marked, 14.0, 0.0);
  accumulating->addStaticObservation(mark, true, false);
  grid->updateMap(0, 0, 0);
  const auto occupied = [&]() {
      const auto raw = grid->getCostmap()->getCharMap();
      return std::count(raw, raw + 160 * 160, nav2_costmap_2d::LETHAL_OBSTACLE);
    };
  const auto before = occupied();
  ASSERT_GT(before, 0);
  accumulating->clearStaticObservations(true, true);
  auto cleared = cloud(rays);
  geometry_msgs::msg::Point origin;
  nav2_costmap_2d::Observation clear(origin, *cleared, 14.0, 0.0, 15.0, 0.0);
  accumulating->addStaticObservation(clear, false, true);
  grid->updateMap(0, 0, 0);
  EXPECT_GT(occupied(), 0);
  EXPECT_LT(occupied(), before);
}

TEST_F(PredictionLayerTest, DoesNotEraseAnotherLayersObstacle)
{
  auto physical = std::make_shared<nav2_costmap_2d::ObstacleLayer>();
  grid->addPlugin(physical);
  physical->initialize(grid.get(), "physical", tf.get(), node, nullptr);
  physical->setDefaultValue(nav2_costmap_2d::FREE_SPACE);
  physical->resetMap(0, 0, 100, 50);
  auto message = cloud({{2, 0}});
  nav2_costmap_2d::Observation observation(*message, 14.0, 0.0);
  physical->addStaticObservation(observation, true, false);
  snapshot({{2, 0}, {4, 0}});
  snapshot({});
  EXPECT_EQ(cost(2, 0), 254);
  EXPECT_EQ(cost(4, 0), 0);
}

TEST_F(PredictionLayerTest, StaleOrMissingTransformsFailClosedAndFreshEmptyCloudReleases)
{
  grid->updateMap(-8, 0, 0);
  EXPECT_FALSE(layer->isCurrent());
  snapshot({{2, 0}});
  auto stale = cloud({});
  stale->header.stamp = node->now() - rclcpp::Duration::from_seconds(2.0);
  layer->receive(stale);
  grid->updateMap(-8, 0, 0);
  EXPECT_FALSE(layer->isCurrent());
  EXPECT_EQ(cost(2, 0), 254);
  auto missing_tf = cloud({{4, 0}});
  missing_tf->header.frame_id = "missing_laser_frame";
  layer->receive(missing_tf);
  grid->updateMap(-8, 0, 0);
  EXPECT_FALSE(layer->isCurrent());
  EXPECT_EQ(cost(2, 0), 254);
  snapshot({});
  EXPECT_TRUE(layer->isCurrent());
  EXPECT_EQ(cost(2, 0), 0);
}

TEST_F(PredictionLayerTest, ClockLagAllowsNewOccupancyButRejectsImplausiblyEarlyClearing)
{
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
  const auto now = node->now();
  auto observed = cloud({{2, 0}});
  observed->header.stamp = now + rclcpp::Duration::from_seconds(.02);
  layer->receive(observed);
  grid->updateMap(-8, 0, 0);
  EXPECT_TRUE(layer->isCurrent());
  EXPECT_EQ(cost(2, 0), 254);

  auto empty = cloud({});
  empty->header.stamp = now + rclcpp::Duration::from_seconds(.20);
  layer->receive(empty);
  grid->updateMap(-8, 0, 0);
  EXPECT_FALSE(layer->isCurrent());
  EXPECT_EQ(cost(2, 0), 254);
}

TEST_F(PredictionLayerTest, DStarDetoursThenReopensCrossingWithSameGoal)
{
  // A crossing obstacle forms a temporary wall. The same D* search must
  // recover the direct route after it moves away, without a clear service.
  ugvcar_navigation2::DStarLiteGrid planner(100, 50, .2, 253, false, 3.0, 1000000);
  const auto plan = [&]() {
      auto map = grid->getCostmap();
      std::vector<uint8_t> costs(map->getCharMap(), map->getCharMap() + 5000);
      return planner.plan(25 * 100 + 10, 25 * 100 + 90, costs);
    };
  snapshot({});
  auto direct = plan();
  ASSERT_FALSE(direct.cells.empty());
  std::vector<std::pair<double, double>> wall;
  for (int j = -15; j <= 15; ++j) {
    wall.emplace_back(.1, j * .2 + .1);
  }
  snapshot(wall);
  auto detour = plan();
  ASSERT_FALSE(detour.cells.empty());
  const auto length = [](const auto & cells) {
      double result = 0;
      for (size_t i = 1; i < cells.size(); ++i) {
        result += std::hypot(
          static_cast<int>(cells[i] % 100) - static_cast<int>(cells[i - 1] % 100),
          static_cast<int>(cells[i] / 100) - static_cast<int>(cells[i - 1] / 100));
      }
      return result;
    };
  EXPECT_GT(length(detour.cells), length(direct.cells));
  snapshot({});
  auto reopened = plan();
  EXPECT_TRUE(reopened.reused_search);
  EXPECT_EQ(reopened.cells, direct.cells);
}

TEST_F(PredictionLayerTest, ClearRequestKeepsFreshObservedPredictions)
{
  snapshot({{2, 0}});
  layer->reset();
  grid->updateMap(-8, 0, 0);
  EXPECT_FALSE(layer->isClearable());
  EXPECT_EQ(cost(2, 0), 254);
}

TEST_F(PredictionLayerTest, MeasuredCrossingRemainsTraversableAndItsCostExpires)
{
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
  auto * clock = node->get_clock()->get_clock_handle();
  ASSERT_EQ(rcl_enable_ros_time_override(clock), RCL_RET_OK);
  node->declare_parameter("crossing.traffic_memory", 8.0);
  auto crossing = std::make_shared<TestPredictionLayer>();
  grid->addPlugin(crossing);
  crossing->initialize(grid.get(), "crossing", tf.get(), node, nullptr);
  grid->setFootprint(nav2_costmap_2d::makeFootprintFromRadius(.60));
  const auto observe = [&](int seconds, const std::vector<std::pair<double, double>> & points) {
      ASSERT_EQ(rcl_set_ros_time_override(clock, seconds * 1000000000LL), RCL_RET_OK);
      ASSERT_EQ(node->now().nanoseconds(), seconds * 1000000000LL);
      crossing->receive(cloud(points));
      grid->updateMap(-8, 0, 0);
    };
  observe(10, {{2.1, .1}});
  ASSERT_EQ(cost(2.1, .1), nav2_costmap_2d::LETHAL_OBSTACLE);
  observe(12, {});
  const auto recent = cost(2.5, .1);
  EXPECT_GT(recent, 0);
  EXPECT_LT(recent, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  EXPECT_EQ(cost(2.1, .1), recent);
  observe(16, {});
  EXPECT_LT(cost(2.5, .1), recent);
  EXPECT_GT(cost(2.5, .1), 0);
  observe(18, {});
  EXPECT_EQ(cost(2.5, .1), 0);
  EXPECT_EQ(cost(2.1, .1), 0);
}

TEST_F(PredictionLayerTest, SoftForecastKeepsANarrowRoadRoutableAndPreservesHardObstacles)
{
  node->declare_parameter("forecast.marking_cost", 180);
  auto forecast = std::make_shared<TestPredictionLayer>();
  grid->addPlugin(forecast);
  forecast->initialize(grid.get(), "forecast", tf.get(), node, nullptr);
  ugvcar_navigation2::DStarLiteGrid planner(100, 50, .2, 253, false, 3.0, 1000000);
  const auto route = [&]() {
      auto map = grid->getCostmap();
      std::vector<std::uint8_t> costs(5000, nav2_costmap_2d::LETHAL_OBSTACLE);
      // Only one row is traversable in this corridor.
      std::copy_n(map->getCharMap() + 2500, 100, costs.begin() + 2500);
      return planner.plan(2510, 2590, costs).cells;
    };
  forecast->receive(cloud({{.1, .1}}));
  snapshot({});
  EXPECT_EQ(cost(.1, .1), 180);
  EXPECT_FALSE(route().empty());

  snapshot({{.1, .1}});
  EXPECT_EQ(cost(.1, .1), 254);
  EXPECT_TRUE(route().empty());

  snapshot({});
  EXPECT_EQ(cost(.1, .1), 180);
  EXPECT_FALSE(route().empty());
  forecast->receive(cloud({}));
  grid->updateMap(-8, 0, 0);
  EXPECT_EQ(cost(.1, .1), 0);
}

TEST_F(PredictionLayerTest, UsesAcquisitionTransformRatherThanLatestRobotHeading)
{
  const auto now = node->now();
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "laser";
  transform.transform.rotation.w = 1;
  transform.transform.translation.x = 1;
  transform.header.stamp = now - rclcpp::Duration::from_seconds(.2);
  ASSERT_TRUE(tf->setTransform(transform, "test"));
  auto message = cloud({{2, 0}});
  message->header.frame_id = "laser";
  message->header.stamp = transform.header.stamp;
  transform.header.stamp = now - rclcpp::Duration::from_seconds(.1);
  transform.transform.translation.x = 5;
  ASSERT_TRUE(tf->setTransform(transform, "test"));
  layer->receive(message);
  grid->updateMap(-8, 0, 0);
  EXPECT_TRUE(layer->isCurrent());
  EXPECT_EQ(cost(3, 0), 254);
  EXPECT_EQ(cost(7, 0), 0);
  grid->updateMap(-8, 0, 0);
  EXPECT_EQ(cost(3, 0), 254);
}

TEST_F(PredictionLayerTest, MalformedCloudDoesNotEraseLastValidSnapshot)
{
  snapshot({{2, 0}});
  auto invalid = cloud({{4, 0}});
  invalid->fields.clear();
  layer->receive(invalid);
  grid->updateMap(-8, 0, 0);
  EXPECT_FALSE(layer->isCurrent());
  EXPECT_EQ(cost(2, 0), 254);
}
