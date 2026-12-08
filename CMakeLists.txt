cmake_minimum_required(VERSION 3.16)
project(ly_sensing LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(ly_sensing_core SHARED
  src/core/config.cpp
  src/core/counter_map.cpp
  src/core/esdf_map.cpp
  src/core/inf_map.cpp
  src/core/ly_sensing.cpp
  src/core/prob_map.cpp
  src/core/raycaster.cpp
  src/core/sliding_map.cpp
  src/core/terrain.cpp
)
add_library(ly_sensing::core ALIAS ly_sensing_core)
set_target_properties(ly_sensing_core PROPERTIES EXPORT_NAME core CXX_EXTENSIONS OFF)
target_compile_features(ly_sensing_core PUBLIC cxx_std_17)
target_compile_options(ly_sensing_core PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(ly_sensing_core PUBLIC ORIGIN_AT_CORNER)
target_include_directories(ly_sensing_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ly_sensing_core PUBLIC Eigen3::Eigen pcl_common)

add_executable(ly_sensing_node
  src/ros/cloud_conversion.cpp
  src/ros/node.cpp
  src/ros/parameters.cpp
  src/ros/terrain_cloud.cpp
  src/ros/visualization.cpp
)
set_target_properties(ly_sensing_node PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(ly_sensing_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(ly_sensing_node
  rclcpp rcl_interfaces builtin_interfaces std_msgs sensor_msgs nav_msgs geometry_msgs
  visualization_msgs message_filters pcl_conversions tf2 tf2_ros
)
target_link_libraries(ly_sensing_node ly_sensing_core)

install(TARGETS ly_sensing_core EXPORT export_ly_sensing
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS ly_sensing_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch licenses DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_ly_sensing HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_map_update test/test_map_update.cpp)
  if(TARGET test_map_update)
    target_link_libraries(test_map_update ly_sensing_core)
  endif()
  ament_add_gtest(test_map_fading test/test_map_fading.cpp)
  if(TARGET test_map_fading)
    target_compile_options(test_map_fading PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(test_map_fading ly_sensing_core)
  endif()
  ament_add_gtest(test_terrain test/test_terrain.cpp)
  if(TARGET test_terrain)
    target_compile_options(test_terrain PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(test_terrain ly_sensing_core)
  endif()
  ament_add_gtest(test_visualization test/test_visualization.cpp src/ros/visualization.cpp)
  if(TARGET test_visualization)
    target_compile_options(test_visualization PRIVATE -Wall -Wextra -Wpedantic)
    target_include_directories(test_visualization PRIVATE src/ros)
    ament_target_dependencies(test_visualization
      rclcpp std_msgs sensor_msgs geometry_msgs visualization_msgs pcl_conversions)
    target_link_libraries(test_visualization ly_sensing_core)
  endif()
  add_launch_test(test/test_tf_pipeline.py TIMEOUT 60)
  add_launch_test(test/test_fading_pipeline.py TIMEOUT 45)
  add_launch_test(test/test_terrain_pipeline.py TIMEOUT 45)
endif()

ament_package(CONFIG_EXTRAS cmake/core_dependencies.cmake)
