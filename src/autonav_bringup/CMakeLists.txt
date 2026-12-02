cmake_minimum_required(VERSION 3.16)
project(autonav_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch params rviz
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/measure_navigation.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Checks that every launch file builds a LaunchDescription and that the parameter files
  # name plugins that actually exist -- a typo there only shows up at bringup otherwise.
  ament_add_pytest_test(test_bringup test/test_bringup.py TIMEOUT 120)
endif()

ament_package()
