cmake_minimum_required(VERSION 3.16)
project(autonav_nav2_plugins)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(autonav_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# autonav_core is a plain-CMake package, so it is linked via its exported imported
# target below rather than through ament_target_dependencies.
set(AUTONAV_PLUGIN_DEPS
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_geometry_msgs
  tf2_ros
)

# Both plugins live in one library, which is what plugins.xml names.
add_library(autonav_nav2_plugins SHARED
  src/conversions.cpp
  src/astar_global_planner.cpp
  src/pure_pursuit_controller.cpp
)
target_include_directories(autonav_nav2_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(autonav_nav2_plugins PUBLIC ${AUTONAV_PLUGIN_DEPS})
target_link_libraries(autonav_nav2_plugins PUBLIC autonav_core::autonav_core)
target_compile_options(autonav_nav2_plugins PRIVATE -Wall -Wextra -Wpedantic)

pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS autonav_nav2_plugins
  EXPORT autonav_nav2_pluginsTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # The geometry glue is pure arithmetic, so it is tested without a costmap or a ROS graph.
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions autonav_nav2_plugins)
  target_compile_options(test_conversions PRIVATE -Wall -Wextra)

  # This one does build a real Costmap2D and run the planner against it, still without a graph.
  ament_add_gtest(test_astar_on_costmap test/test_astar_on_costmap.cpp)
  target_link_libraries(test_astar_on_costmap autonav_nav2_plugins)
  target_compile_options(test_astar_on_costmap PRIVATE -Wall -Wextra)

  # Loads both plugins through pluginlib exactly as Nav2 does, so a plugins.xml or export
  # mistake fails here instead of at bringup time.
  ament_add_gtest(test_plugin_loading test/test_plugin_loading.cpp)
  target_link_libraries(test_plugin_loading autonav_nav2_plugins)
  target_compile_options(test_plugin_loading PRIVATE -Wall -Wextra)
endif()

ament_export_include_directories(include)
ament_export_libraries(autonav_nav2_plugins)
ament_export_targets(autonav_nav2_pluginsTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(autonav_core ${AUTONAV_PLUGIN_DEPS})
ament_package()
