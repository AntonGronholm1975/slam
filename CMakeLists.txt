cmake_minimum_required(VERSION 3.22)  # Ubuntu 22.04, JetPack 6
project(slam VERSION 0.1.0 LANGUAGES CXX)

option(SLAM_BUILD_TESTS "Build tests" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

include(GNUInstallDirs)

# Conda ships its own libstdc++, OpenCV and others that do not match the system compiler.
option(SLAM_IGNORE_CONDA "Do not use libraries from a conda installation found on PATH" ON)
if(SLAM_IGNORE_CONDA)
  string(REPLACE ":" ";" slam_path "$ENV{PATH}")
  foreach(dir IN LISTS slam_path)
    if(dir MATCHES "^(.*(conda|miniforge|mambaforge)[0-9]*(/envs/[^/]+)?)/(bin|condabin)/?$")
      if(CMAKE_VERSION VERSION_LESS 3.23)  # no CMAKE_IGNORE_PREFIX_PATH
        message(WARNING "Conda is on PATH (${CMAKE_MATCH_1}) and may provide wrong libraries. "
          "Run `conda deactivate` or use CMake 3.23 or newer.")
      endif()
      list(APPEND CMAKE_IGNORE_PREFIX_PATH "${CMAKE_MATCH_1}")
    endif()
  endforeach()
endif()

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.7 REQUIRED)

set(SLAM_WARNINGS -Wall -Wextra -Wpedantic)

function(slam_add_library name)
  add_library(slam_${name} ${ARGN})
  add_library(slam::${name} ALIAS slam_${name})
  set_target_properties(slam_${name} PROPERTIES EXPORT_NAME ${name})
  target_include_directories(slam_${name} PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
  target_compile_options(slam_${name} PRIVATE ${SLAM_WARNINGS})
  target_compile_features(slam_${name} PUBLIC cxx_std_17)
endfunction()

slam_add_library(core src/core/camera.cpp src/core/plugin.cpp)
target_link_libraries(slam_core
  PUBLIC Eigen3::Eigen
  PRIVATE nlohmann_json::nlohmann_json ${CMAKE_DL_LIBS})

slam_add_library(map src/map/bundle.cpp src/map/floorplan.cpp)
target_link_libraries(slam_map PUBLIC slam::core PRIVATE nlohmann_json::nlohmann_json)

find_package(Threads REQUIRED)
slam_add_library(nav src/nav/follower.cpp src/nav/planner.cpp)
target_link_libraries(slam_nav PUBLIC slam::map Threads::Threads)

find_package(OpenCV 4 QUIET COMPONENTS core imgproc imgcodecs videoio highgui calib3d)
option(SLAM_BUILD_TOOLS "Build the command line tool (needs OpenCV)" ${OpenCV_FOUND})
set(slam_has_orbslam3 OFF)
if(OpenCV_FOUND AND EXISTS ${PROJECT_SOURCE_DIR}/plugins/orbslam3/ORB_SLAM3/CMakeLists.txt)
  set(slam_has_orbslam3 ON)
endif()
option(SLAM_BUILD_ORBSLAM3 "Build the GPL ORB-SLAM3 engine plugin" ${slam_has_orbslam3})
option(SLAM_BUILD_VIEWER "Build the viewer into the slam tool (downloads Rerun and Apache Arrow)" OFF)
message(STATUS "slam: tools ${SLAM_BUILD_TOOLS}, ORB-SLAM3 plugin ${SLAM_BUILD_ORBSLAM3}, "
  "viewer ${SLAM_BUILD_VIEWER}")

if(SLAM_BUILD_TOOLS)
  find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs videoio highgui calib3d)
  add_subdirectory(tools)
endif()
if(SLAM_BUILD_ORBSLAM3)
  add_subdirectory(plugins/orbslam3)
endif()

if(SLAM_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

include(CMakePackageConfigHelpers)
install(TARGETS slam_core slam_map slam_nav EXPORT slamTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/slam DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT slamTargets NAMESPACE slam:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/slam)
configure_package_config_file(cmake/slamConfig.cmake.in slamConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/slam)
write_basic_package_version_file(slamConfigVersion.cmake COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/slamConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/slamConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/slam)
