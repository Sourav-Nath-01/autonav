cmake_minimum_required(VERSION 3.16)
project(autonav_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/generate_world.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test/test_description.py TIMEOUT 60)
endif()

ament_package()
