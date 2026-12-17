cmake_minimum_required(VERSION 3.16)
project(teleop_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_lab1_qos_pipeline.py TIMEOUT 45)
  add_launch_test(test/test_lab2_lab3_safety_lifecycle.py TIMEOUT 45)
  add_launch_test(test/test_lab5_lab6_control_and_sync.py TIMEOUT 60)
  add_launch_test(test/test_sim_gazebo.py TIMEOUT 120)
endif()

ament_package()
