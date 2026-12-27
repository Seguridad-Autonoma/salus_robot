# Loaded only by project(rslidar_sdk) in the pinned real workspace.
# Add a second executable after the SDK has configured its ROS 2 dependencies.
function(salus_add_rs16_driver)
  if(NOT POINT_TYPE STREQUAL "XYZI" OR NOT TARGET rslidar_sdk_node)
    message(FATAL_ERROR "Expected the pinned XYZI rslidar_sdk_node")
  endif()
  set(clock_dir "${CMAKE_CURRENT_FUNCTION_LIST_DIR}")
  set(common "${CMAKE_CURRENT_BINARY_DIR}/salus_shutdown")
  set(overlay "${CMAKE_CURRENT_BINARY_DIR}/salus_xyzirt")
  set(driver "${PROJECT_SOURCE_DIR}/src/rs_driver/src")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${clock_dir}/shutdown_overlay.py" "${PROJECT_SOURCE_DIR}/src/source/source_driver.hpp"
    "${clock_dir}/relative_clock.hpp" "${clock_dir}/relative_overlay.py"
    "${driver}/rs_driver/driver/decoder/decoder_RS16.hpp")
  execute_process(COMMAND python3 -B "${clock_dir}/relative_overlay.py" "${driver}" "${overlay}"
    COMMAND_ERROR_IS_FATAL ANY)
  execute_process(COMMAND python3 -B "${clock_dir}/shutdown_overlay.py" "${PROJECT_SOURCE_DIR}" "${common}"
    COMMAND_ERROR_IS_FATAL ANY)
  target_include_directories(rslidar_sdk_node BEFORE PRIVATE "${common}")
  get_target_property(sources rslidar_sdk_node SOURCES)
  add_executable(salus_rs16_xyzirt ${sources})
  target_include_directories(salus_rs16_xyzirt BEFORE PRIVATE "${overlay}" "${common}")
  target_compile_options(salus_rs16_xyzirt PRIVATE -UPOINT_TYPE_XYZI -DPOINT_TYPE_XYZIRT)
  target_link_libraries(salus_rs16_xyzirt ${YAML_CPP_LIBRARIES} ${rs_driver_LIBRARIES})
  ament_target_dependencies(salus_rs16_xyzirt rclcpp std_msgs sensor_msgs rslidar_msg)
  install(TARGETS salus_rs16_xyzirt DESTINATION lib/rslidar_sdk)
endfunction()
cmake_language(DEFER CALL salus_add_rs16_driver)
