cmake_minimum_required(VERSION 3.10)
project(go2_calib)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree registration sample_consensus segmentation)

# Estimators without ROS, shared by the nodes and the tests.
add_library(go2_calib_core SHARED
  src/stationary_detector.cpp
  src/gyro_aligner.cpp
  src/plane_fitter.cpp
  src/cloud_preprocessor.cpp
  src/cloud_accumulator.cpp
  src/cloud_registrar.cpp
  src/floor_leveler.cpp
  src/pair_aligner.cpp
  src/planar_hand_eye.cpp
  src/depth_projector.cpp
  src/extrinsic_filter.cpp
  src/extrinsic_writer.cpp
)
target_include_directories(go2_calib_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_compile_definitions(go2_calib_core PUBLIC ${PCL_DEFINITIONS})
target_link_libraries(go2_calib_core PUBLIC Eigen3::Eigen ${PCL_LIBRARIES})

# ROS nodes, built as components.
add_library(go2_calib_nodes SHARED
  src/ros_helpers.cpp
  src/stationary_gate.cpp
  src/posture_gate.cpp
  src/extrinsic_publisher.cpp
  src/imu_calib_node.cpp
  src/floor_calib_node.cpp
  src/depth_to_cloud_node.cpp
  src/cloud_pair_calib_node.cpp
  src/motion_calib_node.cpp
)
target_link_libraries(go2_calib_nodes PUBLIC go2_calib_core)

# Foxy has no exported targets for most packages, and Kilted deprecates ament_target_dependencies.
set(ROS_DEPS rclcpp rclcpp_components std_msgs sensor_msgs geometry_msgs nav_msgs tf2_ros pcl_conversions)
if("$ENV{ROS_DISTRO}" STREQUAL "foxy")
  ament_target_dependencies(go2_calib_nodes PUBLIC ${ROS_DEPS})
else()
  target_link_libraries(go2_calib_nodes PUBLIC
    rclcpp::rclcpp
    rclcpp_components::component
    ${std_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    tf2_ros::tf2_ros
    pcl_conversions::pcl_conversions
  )
endif()

rclcpp_components_register_node(go2_calib_nodes
  PLUGIN "go2_calib::ImuCalibNode" EXECUTABLE imu_calib_node)
rclcpp_components_register_node(go2_calib_nodes
  PLUGIN "go2_calib::FloorCalibNode" EXECUTABLE floor_calib_node)
rclcpp_components_register_node(go2_calib_nodes
  PLUGIN "go2_calib::DepthToCloudNode" EXECUTABLE depth_to_cloud_node)
rclcpp_components_register_node(go2_calib_nodes
  PLUGIN "go2_calib::CloudPairCalibNode" EXECUTABLE cloud_pair_calib_node)
rclcpp_components_register_node(go2_calib_nodes
  PLUGIN "go2_calib::MotionCalibNode" EXECUTABLE motion_calib_node)

install(TARGETS go2_calib_core go2_calib_nodes
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_core
    test/test_math_utils.cpp
    test/test_stationary_detector.cpp
    test/test_gyro_aligner.cpp
    test/test_plane_fitter.cpp
    test/test_cloud_registrar.cpp
    test/test_pair_aligner.cpp
    test/test_planar_hand_eye.cpp
    test/test_depth_projector.cpp
    test/test_extrinsic_filter.cpp
    test/test_extrinsic_writer.cpp
    TIMEOUT 300
  )
  target_link_libraries(test_core go2_calib_core)
endif()

ament_package()
