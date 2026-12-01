cmake_minimum_required(VERSION 3.16)
project(autonav_core VERSION 0.1.0 LANGUAGES CXX)

# Plain CMake package (no ROS dependency). colcon builds it like any other package and the
# ROS 2 packages consume it with find_package(autonav_core).

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# Static library that will be linked into shared Nav2 plugins -> needs position-independent code.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(autonav_core STATIC
  src/ekf.cpp
  src/occupancy_grid.cpp
  src/particle_filter.cpp
  src/astar_planner.cpp
  src/pure_pursuit.cpp
)
add_library(autonav_core::autonav_core ALIAS autonav_core)
target_include_directories(autonav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(autonav_core PUBLIC Eigen3::Eigen)
target_compile_options(autonav_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow)

# ---------------------------------------------------------------------------- install / export
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS autonav_core
  EXPORT autonav_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT autonav_coreTargets
  NAMESPACE autonav_core::
  DESTINATION ${CMAKE_INSTALL_DATADIR}/autonav_core/cmake
)
configure_package_config_file(
  cmake/autonav_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/autonav_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_DATADIR}/autonav_core/cmake
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/autonav_coreConfigVersion.cmake
  COMPATIBILITY SameMajorVersion
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/autonav_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/autonav_coreConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_DATADIR}/autonav_core/cmake
)
# Lets `ros2 pkg` / ament_index find this package after a colcon install.
install(FILES package.xml DESTINATION ${CMAKE_INSTALL_DATADIR}/autonav_core)

# ---------------------------------------------------------------------------- tests
include(CTest)  # defines BUILD_TESTING (ON by default)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  include(GoogleTest)

  set(AUTONAV_TESTS
    test_geometry
    test_ekf
    test_occupancy_grid
    test_particle_filter
    test_astar_planner
    test_pure_pursuit
  )
  foreach(test_name IN LISTS AUTONAV_TESTS)
    add_executable(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE autonav_core GTest::gtest_main)
    target_compile_options(${test_name} PRIVATE -Wall -Wextra)
    gtest_discover_tests(${test_name} DISCOVERY_TIMEOUT 30)
  endforeach()
endif()

# ---------------------------------------------------------------------------- benchmarks
option(AUTONAV_BUILD_BENCHMARKS "Build the Monte Carlo benchmarks" OFF)
if(AUTONAV_BUILD_BENCHMARKS)
  add_executable(pf_benchmark benchmarks/pf_benchmark.cpp)
  target_include_directories(pf_benchmark PRIVATE test)
  target_link_libraries(pf_benchmark PRIVATE autonav_core)
endif()
