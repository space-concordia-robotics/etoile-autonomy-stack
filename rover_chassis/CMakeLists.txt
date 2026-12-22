cmake_minimum_required(VERSION 3.8)
project(rover_chassis)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(helpers REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(rover_chassis_control SHARED
  src/signs.cpp
  src/chassis_config.cpp
  src/ackermann.cpp
  src/diff.cpp
  src/odometry.cpp
  src/chassis_drive.cpp
)
target_include_directories(rover_chassis_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(rover_chassis_control PUBLIC cxx_std_17)
ament_target_dependencies(rover_chassis_control
  geometry_msgs
  nav_msgs
  rclcpp
  helpers
  sensor_msgs
  std_msgs
  tf2_ros
)

add_executable(chassis_drive src/chassis_drive_main.cpp)
target_compile_features(chassis_drive PUBLIC cxx_std_17)
target_link_libraries(chassis_drive rover_chassis_control)
ament_target_dependencies(chassis_drive rclcpp)

install(TARGETS rover_chassis_control chassis_drive
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/teleop_keyboard.py DESTINATION lib/${PROJECT_NAME} RENAME teleop_keyboard)

ament_export_include_directories(include)
ament_export_libraries(rover_chassis_control)
ament_export_dependencies(helpers)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kinematics test/test_kinematics.cpp)
  target_link_libraries(test_kinematics rover_chassis_control)
  target_compile_definitions(test_kinematics PRIVATE
    CHASSIS_DRIVE_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/chassis_drive.yaml"
  )
  ament_add_gtest(test_chassis_drive test/test_chassis_drive.cpp)
  target_link_libraries(test_chassis_drive rover_chassis_control)
endif()

ament_package()
