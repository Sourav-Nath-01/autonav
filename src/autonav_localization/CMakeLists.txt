cmake_minimum_required(VERSION 3.16)
project(autonav_localization)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(autonav_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

# ------------------------------------------------------------------ shared library
# Map loading and message<->core conversions live in a library rather than in the node
# sources so they can be unit-tested without starting a ROS graph.
add_library(autonav_localization SHARED
  src/map_loader.cpp
  src/conversions.cpp
)
target_include_directories(autonav_localization PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(autonav_localization PUBLIC
  autonav_core::autonav_core
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
)
# yaml-cpp exports different target names across distributions.
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(autonav_localization PRIVATE yaml-cpp::yaml-cpp)
else()
  target_link_libraries(autonav_localization PRIVATE ${YAML_CPP_LIBRARIES})
  target_include_directories(autonav_localization PRIVATE ${YAML_CPP_INCLUDE_DIRS})
endif()
target_compile_options(autonav_localization PRIVATE -Wall -Wextra -Wpedantic)

# ------------------------------------------------------------------ nodes
foreach(node_name ekf_node mcl_node map_server_node)
  add_executable(${node_name} src/${node_name}.cpp)
  target_link_libraries(${node_name} PRIVATE
    autonav_localization
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_compile_options(${node_name} PRIVATE -Wall -Wextra -Wpedantic)
  install(TARGETS ${node_name} DESTINATION lib/${PROJECT_NAME})
endforeach()

# ------------------------------------------------------------------ install
install(TARGETS autonav_localization
  EXPORT autonav_localizationTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch params DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/measure_localization.py DESTINATION lib/${PROJECT_NAME})

# ------------------------------------------------------------------ tests
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  foreach(test_name test_conversions test_map_loader)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} autonav_localization)
    target_compile_options(${test_name} PRIVATE -Wall -Wextra)
  endforeach()

  # Point the suite at the map in the source tree: it asserts the shipped warehouse map
  # really decodes into free interior / walls / unknown exterior. The test skips if absent.
  target_compile_definitions(test_map_loader PRIVATE
    AUTONAV_WAREHOUSE_MAP_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../autonav_description/maps/warehouse.yaml")
endif()

ament_export_targets(autonav_localizationTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  autonav_core geometry_msgs nav_msgs sensor_msgs tf2 tf2_geometry_msgs)
ament_package()
