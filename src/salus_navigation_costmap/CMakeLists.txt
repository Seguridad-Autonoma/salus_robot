cmake_minimum_required(VERSION 3.8)
project(salus_navigation_costmap)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_smac_planner REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(salus_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(salus_clearance_planner SHARED
  src/planner_clearance_costs.cpp
  src/clearance_aware_smac_planner.cpp)
target_compile_features(salus_clearance_planner PUBLIC cxx_std_17)
target_include_directories(salus_clearance_planner PUBLIC include)
ament_target_dependencies(salus_clearance_planner
  nav2_core nav2_smac_planner lifecycle_msgs nav2_costmap_2d pluginlib rclcpp)

add_library(${PROJECT_NAME} SHARED
  src/route_preference_layer.cpp
  src/vector_keepout_geometry.cpp
  src/vector_keepout_layer.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC include)
ament_target_dependencies(${PROJECT_NAME} geometry_msgs nav2_costmap_2d nav_msgs pluginlib rclcpp salus_interfaces tf2 tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core clearance_planner.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d vector_keepout_layer.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_detour test/test_detour.cpp)
  target_include_directories(test_detour PRIVATE src)
  ament_target_dependencies(test_detour nav2_costmap_2d)
  ament_add_gtest(test_clearance_plugin test/test_clearance_plugin.cpp)
  ament_target_dependencies(test_clearance_plugin nav2_core nav2_costmap_2d lifecycle_msgs pluginlib)
  ament_add_gtest(test_planner_clearance_costs test/test_planner_clearance_costs.cpp src/planner_clearance_costs.cpp)
  target_include_directories(test_planner_clearance_costs PRIVATE include)
  ament_add_gtest(test_vector_keepout_geometry test/test_vector_keepout_geometry.cpp src/vector_keepout_geometry.cpp)
  target_include_directories(test_vector_keepout_geometry PRIVATE include)
endif()

install(TARGETS ${PROJECT_NAME} salus_clearance_planner DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(FILES vector_keepout_layer.xml DESTINATION share/${PROJECT_NAME})
ament_package()
