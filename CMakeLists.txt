cmake_minimum_required(VERSION 3.16)
project(ly_sensing LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io kdtree)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(yaml-cpp REQUIRED)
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

add_library(ly_sensing_terrain SHARED src/core/terrain.cpp src/core/terrain_accumulator.cpp)
add_library(ly_sensing::terrain ALIAS ly_sensing_terrain)
set_target_properties(ly_sensing_terrain PROPERTIES EXPORT_NAME terrain CXX_EXTENSIONS OFF)
target_compile_features(ly_sensing_terrain PUBLIC cxx_std_17)
target_compile_options(ly_sensing_terrain PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(ly_sensing_terrain PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(ly_sensing_terrain PUBLIC Eigen3::Eigen)

add_executable(terrain_analysis_node src/ros/terrain_node.cpp src/ros/terrain_parameters.cpp
  src/ros/terrain_conversion.cpp src/ros/terrain_cloud.cpp src/ros/terrain_worker.cpp)
set_target_properties(terrain_analysis_node PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(terrain_analysis_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(terrain_analysis_node rclcpp rcl_interfaces builtin_interfaces std_msgs
  sensor_msgs nav_msgs geometry_msgs message_filters tf2 tf2_ros)
target_link_libraries(terrain_analysis_node ly_sensing_terrain Threads::Threads)

add_library(ly_sensing_dynamic SHARED src/core/dynamic_obstacles.cpp)
add_library(ly_sensing::dynamic ALIAS ly_sensing_dynamic)
set_target_properties(ly_sensing_dynamic PROPERTIES EXPORT_NAME dynamic CXX_EXTENSIONS OFF)
target_compile_options(ly_sensing_dynamic PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(ly_sensing_dynamic PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ly_sensing_dynamic PUBLIC ly_sensing_core
  PRIVATE pcl_kdtree opencv_core opencv_imgproc)

add_executable(dynamic_obstacles_node
  src/ros/dynamic_obstacles_node.cpp src/ros/cloud_conversion.cpp src/ros/parameters.cpp)
set_target_properties(dynamic_obstacles_node PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(dynamic_obstacles_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(dynamic_obstacles_node
  rclcpp rcl_interfaces builtin_interfaces std_msgs sensor_msgs nav_msgs
  message_filters pcl_conversions)
target_link_libraries(dynamic_obstacles_node ly_sensing_dynamic pcl_io yaml-cpp)

add_executable(ly_sensing_node
  src/ros/cloud_conversion.cpp
  src/ros/node.cpp
  src/ros/parameters.cpp
  src/ros/visualization.cpp
)
set_target_properties(ly_sensing_node PROPERTIES CXX_EXTENSIONS OFF)
target_compile_options(ly_sensing_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(ly_sensing_node
  rclcpp rcl_interfaces builtin_interfaces std_msgs sensor_msgs nav_msgs geometry_msgs
  visualization_msgs message_filters pcl_conversions tf2 tf2_ros
)
target_link_libraries(ly_sensing_node ly_sensing_core Threads::Threads)

install(TARGETS ly_sensing_core ly_sensing_dynamic ly_sensing_terrain EXPORT export_ly_sensing
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS ly_sensing_node dynamic_obstacles_node terrain_analysis_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch licenses docs DESTINATION share/${PROJECT_NAME})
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
  ament_add_gtest(test_terrain_worker test/test_terrain_worker.cpp src/ros/terrain_worker.cpp)
  if(TARGET test_terrain_worker)
    target_compile_options(test_terrain_worker PRIVATE -Wall -Wextra -Wpedantic)
    target_include_directories(test_terrain_worker PRIVATE src/ros)
    target_link_libraries(test_terrain_worker ly_sensing_terrain Threads::Threads)
  endif()
  ament_add_gtest(test_terrain test/test_terrain.cpp)
  if(TARGET test_terrain)
    target_compile_options(test_terrain PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(test_terrain ly_sensing_terrain)
  endif()
  ament_add_gtest(test_visualization test/test_visualization.cpp src/ros/visualization.cpp)
  if(TARGET test_visualization)
    target_compile_options(test_visualization PRIVATE -Wall -Wextra -Wpedantic)
    target_include_directories(test_visualization PRIVATE src/ros)
    ament_target_dependencies(test_visualization
      rclcpp std_msgs sensor_msgs geometry_msgs visualization_msgs pcl_conversions)
    target_link_libraries(test_visualization ly_sensing_core)
  endif()
  ament_add_gtest(test_dynamic_obstacles test/test_dynamic_obstacles.cpp)
  if(TARGET test_dynamic_obstacles)
    target_compile_options(test_dynamic_obstacles PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(test_dynamic_obstacles ly_sensing_dynamic)
  endif()
  add_launch_test(test/test_dynamic_pipeline.py TIMEOUT 90)
  add_launch_test(test/test_dynamic_disabled_pipeline.py TIMEOUT 90)
  add_launch_test(test/test_dynamic_defaults.py TIMEOUT 45)
  add_launch_test(test/test_dynamic_config.py TIMEOUT 45)
  add_launch_test(test/test_tf_pipeline.py TIMEOUT 60)
  add_launch_test(test/test_fading_pipeline.py TIMEOUT 45)
  add_launch_test(test/test_terrain_pipeline.py TIMEOUT 45)
  add_launch_test(test/test_terrain_config.py TIMEOUT 45)
  add_launch_test(test/test_unified_launch.py TIMEOUT 60)
endif()

ament_package(CONFIG_EXTRAS cmake/core_dependencies.cmake)
