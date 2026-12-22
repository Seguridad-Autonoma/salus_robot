cmake_minimum_required(VERSION 3.8)
project(salus_navigation_bt)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_core REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(nav2_regulated_pure_pursuit_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(salus_interfaces REQUIRED)

add_library(salus_path_health_condition_bt_node SHARED
  src/path_health_condition.cpp
)
target_include_directories(salus_path_health_condition_bt_node PRIVATE include)
target_compile_features(salus_path_health_condition_bt_node PRIVATE cxx_std_17)
target_compile_definitions(salus_path_health_condition_bt_node PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(salus_path_health_condition_bt_node
  behaviortree_cpp_v3 nav2_behavior_tree nav_msgs geometry_msgs rclcpp salus_interfaces tf2_ros
)
install(TARGETS salus_path_health_condition_bt_node LIBRARY DESTINATION lib)

add_library(salus_observed_rpp SHARED src/observed_rpp.cpp)
target_include_directories(salus_observed_rpp PRIVATE include)
target_compile_features(salus_observed_rpp PRIVATE cxx_std_17)
ament_target_dependencies(salus_observed_rpp
  nav2_core nav2_controller nav2_regulated_pure_pursuit_controller pluginlib salus_interfaces)
find_library(POSITION_GOAL_CHECKER position_goal_checker REQUIRED)
target_link_libraries(salus_observed_rpp ${POSITION_GOAL_CHECKER})
pluginlib_export_plugin_description_file(nav2_core controller_plugins.xml)
install(TARGETS salus_observed_rpp LIBRARY DESTINATION lib)

add_library(salus_sim_rate_bt_node SHARED src/sim_rate.cpp)
target_compile_definitions(salus_sim_rate_bt_node PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(salus_sim_rate_bt_node behaviortree_cpp_v3 rclcpp)
install(TARGETS salus_sim_rate_bt_node LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sim_rate test/test_sim_rate.cpp)
  target_compile_definitions(test_sim_rate PRIVATE
    SIM_RATE_PLUGIN="$<TARGET_FILE:salus_sim_rate_bt_node>")
  add_dependencies(test_sim_rate salus_sim_rate_bt_node)
  ament_target_dependencies(test_sim_rate behaviortree_cpp_v3 rclcpp)
  ament_add_gtest(test_adaptive_lookahead test/test_adaptive_lookahead.cpp)
  target_include_directories(test_adaptive_lookahead PRIVATE include)
  target_compile_features(test_adaptive_lookahead PRIVATE cxx_std_17)
  ament_target_dependencies(test_adaptive_lookahead geometry_msgs)
  ament_add_gtest(test_guarded_control test/test_guarded_control.cpp)
  target_include_directories(test_guarded_control PRIVATE include)
  ament_target_dependencies(test_guarded_control
    behaviortree_cpp_v3 nav2_behavior_tree nav_msgs geometry_msgs rclcpp salus_interfaces)
  ament_add_gtest(test_rolling_clock test/test_rolling_clock.cpp)
  target_include_directories(test_rolling_clock PRIVATE include)
  target_compile_definitions(test_rolling_clock PRIVATE
    ROLLING_PLUGIN="$<TARGET_FILE:salus_path_health_condition_bt_node>")
  add_dependencies(test_rolling_clock salus_path_health_condition_bt_node)
  ament_target_dependencies(test_rolling_clock
    behaviortree_cpp_v3 geometry_msgs rclcpp tf2_ros)
  ament_add_gtest(test_transit_visit test/test_transit_visit.cpp)
  target_include_directories(test_transit_visit PRIVATE include)
  target_compile_features(test_transit_visit PRIVATE cxx_std_17)
  target_compile_definitions(test_transit_visit PRIVATE
    VISIT_PLUGIN="$<TARGET_FILE:salus_path_health_condition_bt_node>")
  add_dependencies(test_transit_visit salus_path_health_condition_bt_node)
  ament_target_dependencies(test_transit_visit behaviortree_cpp_v3 nav_msgs rclcpp)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
