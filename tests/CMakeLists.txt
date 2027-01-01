find_package(GTest REQUIRED)

add_library(slam_engine_fake MODULE fake_engine.cpp)
target_link_libraries(slam_engine_fake PRIVATE slam::core)
target_compile_options(slam_engine_fake PRIVATE ${SLAM_WARNINGS})

add_executable(slam_tests test_core.cpp)
target_link_libraries(slam_tests PRIVATE slam::core slam::map GTest::gtest_main)
target_compile_definitions(slam_tests PRIVATE FAKE_ENGINE_PATH="$<TARGET_FILE:slam_engine_fake>")
target_compile_options(slam_tests PRIVATE ${SLAM_WARNINGS})
add_dependencies(slam_tests slam_engine_fake)

include(GoogleTest)
gtest_discover_tests(slam_tests)
