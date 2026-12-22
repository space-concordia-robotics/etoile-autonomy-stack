cmake_minimum_required(VERSION 3.8)
project(sim_worlds)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/generate_route_hill.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME generate_route_hill
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_worlds test/test_worlds.py)
  ament_add_pytest_test(test_launch test/test_launch.py)
endif()

ament_package()
