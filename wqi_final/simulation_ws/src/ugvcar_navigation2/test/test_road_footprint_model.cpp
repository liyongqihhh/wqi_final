#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"
#include "ugvcar_navigation2/road_footprint_model.hpp"

TEST(RoadFootprintModel, ClearCentreIsNotEnoughForTheWholeVehicle)
{
  std::vector<int8_t> road(144, 100);
  for (int y = 0; y < 12; ++y) {
    for (int x = 3; x <= 8; ++x) {
      road[y * 12 + x] = 0;
    }
  }
  const auto allowed = ugvcar_navigation2::roadFootprintMask(road, 12, 12, 1.0, 1.0);
  EXPECT_FALSE(allowed[6 * 12 + 3]);
  EXPECT_TRUE(allowed[6 * 12 + 4]);
  EXPECT_TRUE(allowed[6 * 12 + 7]);
  EXPECT_FALSE(allowed[6 * 12 + 8]);
  EXPECT_FALSE(allowed[4]);
}

TEST(RoadFootprintModel, ExistingSoftShoulderRemainsUsableButUnknownDoesNot)
{
  std::vector<int8_t> road(144, 35);
  auto allowed = ugvcar_navigation2::roadFootprintMask(road, 12, 12, 1.0, 1.0);
  EXPECT_TRUE(allowed[6 * 12 + 6]);
  road[6 * 12 + 7] = -1;
  allowed = ugvcar_navigation2::roadFootprintMask(road, 12, 12, 1.0, 1.0);
  EXPECT_FALSE(allowed[6 * 12 + 6]);
}

TEST(RoadFootprintModel, RejectsInconsistentGeometry)
{
  EXPECT_THROW(
    ugvcar_navigation2::roadFootprintMask({}, 12, 12, 1.0, 1.0),
    std::invalid_argument);
}

TEST(RoadFootprintModel, DoNotCountGlobalGridPaddingTwiceOnAShoulderDeparture)
{
  constexpr unsigned int width = 60, height = 60;
  // OccupancyGrid resolutions are float32, not exact double-precision 0.2.
  const double resolution = static_cast<double>(0.2F);
  std::vector<int8_t> road(width * height, 100);
  for (unsigned int y = 0; y < height; ++y) {
    for (unsigned int x = 10; x < 30; ++x) {
      road[y * width + x] = 0;
    }
  }
  const auto physical = ugvcar_navigation2::roadFootprintMask(road, width, height, resolution, .60);
  const auto padded = ugvcar_navigation2::roadFootprintMask(road, width, height, resolution, 1.15);
  const auto corrected =
    ugvcar_navigation2::roadFootprintMask(road, width, height, resolution, .75);
  const unsigned int start = 30 * width + 13;
  ASSERT_TRUE(physical[start]);  // The entire 0.60 m vehicle is on the road.
  const auto nearest = [&](const std::vector<bool> & allowed) {
      double distance = std::numeric_limits<double>::infinity();
      for (unsigned int y = 0; y < height; ++y) {
        for (unsigned int x = 0; x < width; ++x) {
          if (allowed[y * width + x]) {
            distance = std::min(
              distance, resolution * std::hypot(
                static_cast<int>(x) - 13, static_cast<int>(y) - 30));
          }
        }
      }
      return distance;
    };
  EXPECT_GT(nearest(padded), .60);  // Old strict start-tolerance check fails.
  EXPECT_LT(nearest(corrected), .60);
  EXPECT_FALSE(corrected[30 * width + 10]);  // Road-edge footprint remains forbidden.
}
