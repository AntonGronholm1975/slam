find_package(GTest REQUIRED)

add_library(slam_engine_fake MODULE fake_engine.cpp)
target_link_libraries(slam_engine_fake PRIVATE slam::core)
target_compile_options(slam_engine_fake PRIVATE ${SLAM_WARNINGS})

add_executable(slam_tests test_core.cpp test_floorplan.cpp test_nav.cpp)
target_link_libraries(slam_tests PRIVATE slam::core slam::map slam::nav GTest::gtest_main)
target_compile_definitions(slam_tests PRIVATE FAKE_ENGINE_PATH="$<TARGET_FILE:slam_engine_fake>")
target_compile_options(slam_tests PRIVATE ${SLAM_WARNINGS})
add_dependencies(slam_tests slam_engine_fake)

add_executable(slam_source_tests test_source.cpp)
target_include_directories(slam_source_tests PRIVATE ${PROJECT_SOURCE_DIR}/tools)
target_link_libraries(slam_source_tests PRIVATE GTest::gtest_main)
target_compile_options(slam_source_tests PRIVATE ${SLAM_WARNINGS})

include(GoogleTest)
gtest_discover_tests(slam_tests)
gtest_discover_tests(slam_source_tests)

find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  add_test(NAME script_tests COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_scripts.py)
  add_test(NAME motor_bridge_tests COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_motor_bridge.py)
  if(SLAM_BUILD_TOOLS)
    add_test(NAME map_error_tests
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_map_errors.py
              $<TARGET_FILE:slam_cli> $<TARGET_FILE:slam_engine_fake>)
    add_test(NAME viewer_tests
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_viewer.py
              $<TARGET_FILE:slam_cli> $<TARGET_FILE:slam_engine_fake> ${SLAM_BUILD_VIEWER})
    add_library(slam_test_no_rename MODULE no_rename.cpp)
    add_test(NAME plan_transfer_tests
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_plan_transfer.py
              $<TARGET_FILE:slam_cli> $<TARGET_FILE:slam_test_no_rename>)
  endif()
endif()
