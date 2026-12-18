cmake_minimum_required(VERSION 3.16)
project(external_sdk_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(external_sdk_bridge_node
  src/external_sdk_bridge_node.cpp
)
target_include_directories(external_sdk_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(external_sdk_bridge_node
  rclcpp
  sensor_msgs
  std_msgs
)

add_executable(sim_camera_node
  src/sim_camera_node.cpp
)
target_include_directories(sim_camera_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sim_camera_node
  geometry_msgs
  rclcpp
  sensor_msgs
)

install(TARGETS
  external_sdk_bridge_node
  sim_camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_external_sdk_bridge
    test/test_external_sdk_bridge.cpp
  )
  target_include_directories(test_external_sdk_bridge PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
endif()

ament_export_include_directories(include)
ament_package()
