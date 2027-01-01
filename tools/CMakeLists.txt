add_executable(slam_cli calibrate.cpp main.cpp mapping.cpp navigate.cpp plan.cpp source.cpp)
set_target_properties(slam_cli PROPERTIES OUTPUT_NAME slam)
target_link_libraries(slam_cli PRIVATE
  slam::core slam::map slam::nav nlohmann_json::nlohmann_json ${OpenCV_LIBS})
target_compile_options(slam_cli PRIVATE ${SLAM_WARNINGS})

install(TARGETS slam_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
