cmake_minimum_required(VERSION 3.8)
project(ugvcar_navigation2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(dwb_core REQUIRED)
find_package(dwb_critics REQUIRED)
find_package(dwb_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ugvcar_navigation2_interfaces REQUIRED)

add_executable(managed_filter_info_server src/managed_filter_info_server.cpp)
ament_target_dependencies(managed_filter_info_server nav2_map_server nav2_util rclcpp)
install(TARGETS managed_filter_info_server DESTINATION lib/${PROJECT_NAME})

add_library(ugvcar_navigation_algorithms SHARED
  src/dstar_lite.cpp
  src/dynamic_path_policy.cpp
  src/road_footprint_model.cpp
  src/path_heading_model.cpp
  src/predictive_collision_model.cpp
)
target_include_directories(ugvcar_navigation_algorithms PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(ugvcar_dstar_lite_planner SHARED
  src/dstar_lite_planner.cpp
)
target_include_directories(ugvcar_dstar_lite_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  ugvcar_dstar_lite_planner
  ugvcar_navigation_algorithms
)
ament_target_dependencies(
  ugvcar_dstar_lite_planner
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  tf2
)

add_library(ugvcar_predictive_collision_critic SHARED
  src/approach_path_align_critic.cpp
  src/path_heading_critic.cpp
  src/predictive_collision_critic.cpp
)
target_include_directories(ugvcar_predictive_collision_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  ugvcar_predictive_collision_critic
  ugvcar_navigation_algorithms
)
ament_target_dependencies(
  ugvcar_predictive_collision_critic
  dwb_core
  dwb_critics
  dwb_msgs
  geometry_msgs
  nav_2d_msgs
  nav2_costmap_2d
  nav2_util
  pluginlib
  rclcpp
  std_msgs
  tf2
  tf2_geometry_msgs
  ugvcar_navigation2_interfaces
)

pluginlib_export_plugin_description_file(
  nav2_core dstar_lite_planner_plugin.xml
)
pluginlib_export_plugin_description_file(
  dwb_core predictive_collision_critic_plugin.xml
)

add_library(nav2_dynamic_obstacle_cleared_condition_bt_node SHARED
  src/dynamic_obstacle_cleared_condition.cpp
)

add_library(ugvcar_prediction_layer SHARED src/prediction_layer.cpp)
target_link_libraries(ugvcar_prediction_layer ugvcar_navigation_algorithms)
target_include_directories(ugvcar_prediction_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ugvcar_prediction_layer
  geometry_msgs nav2_costmap_2d nav2_util pluginlib rclcpp sensor_msgs tf2 tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_costmap_2d prediction_layer_plugin.xml)
target_compile_definitions(
  nav2_dynamic_obstacle_cleared_condition_bt_node
  PRIVATE BT_PLUGIN_EXPORT
)
target_include_directories(nav2_dynamic_obstacle_cleared_condition_bt_node PRIVATE include)
target_link_libraries(nav2_dynamic_obstacle_cleared_condition_bt_node ugvcar_navigation_algorithms)
ament_target_dependencies(
  nav2_dynamic_obstacle_cleared_condition_bt_node
  behaviortree_cpp_v3
  nav2_behavior_tree
  nav_msgs
  rclcpp
  std_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(test_navigation_config test/test_navigation_config.py)
  ament_add_pytest_test(test_campus_ugv_launch test/test_campus_ugv_launch.py)
  ament_add_pytest_test(test_managed_filter_info test/test_managed_filter_info.py TIMEOUT 90)
  ament_add_pytest_test(
    test_dynamic_obstacle_prediction
    test/test_dynamic_obstacle_prediction.py
  )
  ament_add_gtest(test_dstar_lite test/test_dstar_lite.cpp)
  target_link_libraries(test_dstar_lite ugvcar_navigation_algorithms)
  target_include_directories(test_dstar_lite PRIVATE include)
  ament_add_gtest(test_prediction_layer test/test_prediction_layer.cpp)
  target_link_libraries(test_prediction_layer ugvcar_prediction_layer ugvcar_navigation_algorithms)
  ament_target_dependencies(test_prediction_layer nav2_costmap_2d nav2_util sensor_msgs)
  ament_add_gtest(test_dynamic_navigation_tree test/test_dynamic_navigation_tree.cpp)
  ament_target_dependencies(test_dynamic_navigation_tree behaviortree_cpp_v3 nav_msgs)
  target_compile_definitions(test_dynamic_navigation_tree PRIVATE
    BT_TEST_PLUGIN="$<TARGET_FILE:nav2_dynamic_obstacle_cleared_condition_bt_node>"
    BT_TEST_XML="${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/navigate_to_pose_dynamic_replanning.xml")
  add_dependencies(test_dynamic_navigation_tree nav2_dynamic_obstacle_cleared_condition_bt_node)
  ament_add_gtest(test_dynamic_path_policy test/test_dynamic_path_policy.cpp)
  target_link_libraries(test_dynamic_path_policy ugvcar_navigation_algorithms)
  ament_add_gtest(test_road_footprint_model test/test_road_footprint_model.cpp)
  target_link_libraries(test_road_footprint_model ugvcar_navigation_algorithms)
  target_include_directories(test_dynamic_path_policy PRIVATE include)
  ament_add_gtest(
    test_predictive_collision_model
    test/test_predictive_collision_model.cpp
  )
  target_link_libraries(
    test_predictive_collision_model ugvcar_navigation_algorithms
  )
  target_include_directories(test_predictive_collision_model PRIVATE include)
  ament_add_gtest(test_approach_path_align test/test_approach_path_align.cpp)
  target_link_libraries(test_approach_path_align ugvcar_predictive_collision_critic)
  ament_target_dependencies(test_approach_path_align dwb_critics geometry_msgs nav_2d_msgs)
  target_include_directories(test_approach_path_align PRIVATE include)
  ament_add_gtest(
    test_path_heading_model
    test/test_path_heading_model.cpp
  )
  target_link_libraries(test_path_heading_model ugvcar_navigation_algorithms)
  target_include_directories(test_path_heading_model PRIVATE include)
endif()

install(DIRECTORY launch maps config behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/dynamic_obstacle_predictor.py
  scripts/gazebo_ground_truth_localizer.py
  scripts/wait_for_ugv_ready.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  ugvcar_prediction_layer
  nav2_dynamic_obstacle_cleared_condition_bt_node
  ugvcar_navigation_algorithms
  ugvcar_dstar_lite_planner
  ugvcar_predictive_collision_critic
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES
  scripts/dynamic_obstacle_prediction.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(ugvcar_navigation_algorithms)

ament_package()
