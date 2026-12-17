cmake_minimum_required(VERSION 3.16)
project(arm_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  rviz
  worlds
  meshes
  materials
  DESTINATION share/${PROJECT_NAME}
)

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/arm_description.dsv.in")

ament_package()
