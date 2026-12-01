cmake_minimum_required(VERSION 3.11)
project(negative_obstacle_layer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wold-style-cast)
endif()

set(PACKAGE_DEPENDENCIES
    ament_cmake
    Eigen3
    generate_parameter_library
    geometry_msgs
    nav2_costmap_2d
    nav_msgs
    pluginlib
    rclcpp
    rclcpp_lifecycle
    sensor_msgs
    std_msgs
    tf2
    tf2_eigen
    tf2_ros)

foreach(PACKAGE IN ITEMS ${PACKAGE_DEPENDENCIES})
  find_package(${PACKAGE} REQUIRED)
endforeach()

# Core library: the detection algorithm without ROS
add_library(
  ${PROJECT_NAME}_core SHARED
  src/core/column_point.cpp
  src/core/column_classifier.cpp
  src/core/column_splitter.cpp
  src/core/dead_zone.cpp
  src/core/drop_evidence_finder.cpp
  src/core/drop_detector.cpp
  src/core/drop_grid.cpp
  src/core/footprint.cpp
  src/core/gravity_aligner.cpp
  src/core/passability_floor.cpp
  src/core/passable_ground.cpp)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_core PUBLIC Eigen3::Eigen)
target_include_directories(
  ${PROJECT_NAME}_core
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<INSTALL_INTERFACE:include>)

# ROS adapter: parameters and conversions shared by the Nav2 layer and the node
generate_parameter_library(${PROJECT_NAME}_parameters
                           src/negative_obstacle_layer_parameters.yaml)

add_library(${PROJECT_NAME}_ros SHARED src/params_conversion.cpp
                                       src/ros/conversions.cpp)
target_link_libraries(${PROJECT_NAME}_ros ${PROJECT_NAME}_core
                      ${PROJECT_NAME}_parameters)
ament_target_dependencies(${PROJECT_NAME}_ros geometry_msgs nav_msgs rclcpp
                          sensor_msgs std_msgs)

# Nav2 costmap layer
add_library(${PROJECT_NAME} SHARED src/negative_obstacle_layer.cpp)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_ros)
ament_target_dependencies(
  ${PROJECT_NAME}
  nav2_costmap_2d
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  std_msgs
  tf2
  tf2_eigen
  tf2_ros)
pluginlib_export_plugin_description_file(nav2_costmap_2d
                                         negative_obstacle_layer_plugins.xml)

# Standalone node for development on recordings
generate_parameter_library(negative_obstacle_node_parameters
                           src/negative_obstacle_node_parameters.yaml)

add_library(negative_obstacle_node SHARED src/negative_obstacle_node.cpp)
target_link_libraries(negative_obstacle_node ${PROJECT_NAME}_ros
                      negative_obstacle_node_parameters)
ament_target_dependencies(
  negative_obstacle_node
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_eigen
  tf2_ros)

add_executable(negative_obstacle_node_main src/negative_obstacle_node_main.cpp)
target_link_libraries(negative_obstacle_node_main negative_obstacle_node)
set_target_properties(negative_obstacle_node_main
                      PROPERTIES OUTPUT_NAME negative_obstacle_node)

install(
  TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_parameters ${PROJECT_NAME}_ros
          ${PROJECT_NAME} negative_obstacle_node_parameters
          negative_obstacle_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS negative_obstacle_node_main
        RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(${PROJECT_NAME}_test_column_point
                  test/core/test_column_point.cpp)
  target_link_libraries(${PROJECT_NAME}_test_column_point ${PROJECT_NAME}_core)

  ament_add_gtest(${PROJECT_NAME}_test_passability_floor
                  test/core/test_passability_floor.cpp)
  target_link_libraries(${PROJECT_NAME}_test_passability_floor
                        ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_passability_floor
                             PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_drop_evidence_finder
                  test/core/test_drop_evidence_finder.cpp)
  target_link_libraries(${PROJECT_NAME}_test_drop_evidence_finder
                        ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_drop_evidence_finder
                             PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_column_splitter
                  test/core/test_column_splitter.cpp)
  target_link_libraries(${PROJECT_NAME}_test_column_splitter
                        ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_column_splitter PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_passable_ground
                  test/core/test_passable_ground.cpp)
  target_link_libraries(${PROJECT_NAME}_test_passable_ground
                        ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_passable_ground PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_column_classifier
                  test/core/test_column_classifier.cpp)
  target_link_libraries(${PROJECT_NAME}_test_column_classifier
                        ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_column_classifier
                             PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_dead_zone test/core/test_dead_zone.cpp)
  target_link_libraries(${PROJECT_NAME}_test_dead_zone ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_dead_zone PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_drop_detector
                  test/core/test_drop_detector.cpp)
  target_link_libraries(${PROJECT_NAME}_test_drop_detector ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_drop_detector PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_footprint test/core/test_footprint.cpp)
  target_link_libraries(${PROJECT_NAME}_test_footprint ${PROJECT_NAME}_core)

  ament_add_gtest(${PROJECT_NAME}_test_drop_grid test/core/test_drop_grid.cpp)
  target_link_libraries(${PROJECT_NAME}_test_drop_grid ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_drop_grid PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_gravity_aligner
                  test/core/test_gravity_aligner.cpp)
  target_link_libraries(${PROJECT_NAME}_test_gravity_aligner
                        ${PROJECT_NAME}_core)
  target_include_directories(${PROJECT_NAME}_test_gravity_aligner PRIVATE test)

  ament_add_gtest(${PROJECT_NAME}_test_conversions
                  test/ros/test_conversions.cpp)
  target_link_libraries(${PROJECT_NAME}_test_conversions ${PROJECT_NAME}_ros)

  ament_add_gtest(${PROJECT_NAME}_test_params_conversion
                  test/test_params_conversion.cpp)
  target_link_libraries(${PROJECT_NAME}_test_params_conversion
                        ${PROJECT_NAME}_ros)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${PACKAGE_DEPENDENCIES})

ament_package()
