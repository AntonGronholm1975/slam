cmake_minimum_required(VERSION 3.16)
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

slam_add_library(map src/map/bundle.cpp)
target_link_libraries(slam_map PUBLIC slam::core PRIVATE nlohmann_json::nlohmann_json)

if(SLAM_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

include(CMakePackageConfigHelpers)
install(TARGETS slam_core slam_map EXPORT slamTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/slam DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT slamTargets NAMESPACE slam:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/slam)
configure_package_config_file(cmake/slamConfig.cmake.in slamConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/slam)
write_basic_package_version_file(slamConfigVersion.cmake COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/slamConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/slamConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/slam)
