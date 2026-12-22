cmake_minimum_required(VERSION 3.8)
project(sensors)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_mid360s_config test/test_mid360s_config.py)
  ament_add_pytest_test(test_mid360s_net test/test_mid360s_net.py)
  ament_add_pytest_test(test_transducer_config test/test_transducer_config.py)
endif()

ament_package()
