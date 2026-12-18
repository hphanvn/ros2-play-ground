cmake_minimum_required(VERSION 3.16)
project(teleop_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(teleop_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(teleop_safety_lib
  src/safety_filter.cpp
)
target_include_directories(teleop_safety_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(teleop_kinematics_lib
  src/arm_kinematics.cpp
)
target_include_directories(teleop_kinematics_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(teleop_kinematics_lib PUBLIC Eigen3::Eigen)

add_executable(qos_receiver_node
  src/qos_receiver_node.cpp
)
target_include_directories(qos_receiver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(qos_receiver_node
  rclcpp
  teleop_msgs
)

add_executable(safety_controller_node
  src/safety_controller_node.cpp
)
target_link_libraries(safety_controller_node
  teleop_safety_lib
)
ament_target_dependencies(safety_controller_node
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  lifecycle_msgs
  geometry_msgs
  sensor_msgs
  teleop_msgs
)

add_executable(cartesian_ik_node
  src/cartesian_ik_node.cpp
)
target_link_libraries(cartesian_ik_node
  teleop_kinematics_lib
)
ament_target_dependencies(cartesian_ik_node
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
)

add_executable(interactive_ee_marker_node
  src/interactive_ee_marker_node.cpp
)
target_link_libraries(interactive_ee_marker_node
  teleop_kinematics_lib
)
ament_target_dependencies(interactive_ee_marker_node
  rclcpp
  interactive_markers
  visualization_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
)

add_executable(force_feedback_node
  src/force_feedback_node.cpp
)
target_link_libraries(force_feedback_node
  teleop_kinematics_lib
)
ament_target_dependencies(force_feedback_node
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
)

add_executable(gazebo_scene_markers_node
  src/gazebo_scene_markers_node.cpp
)
ament_target_dependencies(gazebo_scene_markers_node
  rclcpp
  geometry_msgs
  visualization_msgs
)

add_executable(rt_bridge_node
  src/rt_bridge_node.cpp
)
target_include_directories(rt_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rt_bridge_node
  rclcpp
  geometry_msgs
  teleop_msgs
)
target_link_libraries(rt_bridge_node pthread)

add_library(teleop_zero_copy_components SHARED
  src/zero_copy_components.cpp
)
target_include_directories(teleop_zero_copy_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(teleop_zero_copy_components
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
)
rclcpp_components_register_nodes(teleop_zero_copy_components
  "teleop_core::SensorProducerComponent"
  "teleop_core::ZeroCopyConsumerComponent"
)

install(TARGETS
  teleop_safety_lib
  teleop_kinematics_lib
  teleop_zero_copy_components
  qos_receiver_node
  safety_controller_node
  cartesian_ik_node
  interactive_ee_marker_node
  force_feedback_node
  gazebo_scene_markers_node
  rt_bridge_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_safety_filter test/test_safety_filter.cpp)
  target_link_libraries(test_safety_filter teleop_safety_lib)

  ament_add_gtest(test_arm_kinematics test/test_arm_kinematics.cpp)
  target_link_libraries(test_arm_kinematics teleop_kinematics_lib)

  ament_add_gtest(test_pose_tracking_ik test/test_pose_tracking_ik.cpp)
  target_link_libraries(test_pose_tracking_ik teleop_kinematics_lib)

  ament_add_gtest(test_contact_model test/test_contact_model.cpp)
  target_link_libraries(test_contact_model teleop_kinematics_lib)

  ament_add_gtest(test_spsc_ring_buffer test/test_spsc_ring_buffer.cpp)
  target_include_directories(test_spsc_ring_buffer PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(teleop_safety_lib teleop_kinematics_lib teleop_zero_copy_components)
ament_package()
