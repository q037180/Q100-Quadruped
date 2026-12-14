cmake_minimum_required(VERSION 3.8)
project(quadruped_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/quadruped_gait.py scripts/q100_teleop.py
        scripts/q100_state.py scripts/q100_ctrl.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_config test/test_config.py TIMEOUT 60)

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_smoke_mock.py TIMEOUT 180)
endif()

ament_package()
