cmake_minimum_required(VERSION 3.8)
project(rover_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    body
    control
    mesh
    launch
    rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN ".git" EXCLUDE
)

install(
  FILES
    robot.urdf.xacro
    configuration.urdf.xacro
    utils.urdf.xacro
    metadata.yaml
    WHAT_IS_INCLUDED.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
