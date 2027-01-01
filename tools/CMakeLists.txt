add_executable(slam_cli calibrate.cpp main.cpp mapping.cpp navigate.cpp plan.cpp source.cpp viewer.cpp)
set_target_properties(slam_cli PROPERTIES OUTPUT_NAME slam)
target_link_libraries(slam_cli PRIVATE
  slam::core slam::map slam::nav nlohmann_json::nlohmann_json ${OpenCV_LIBS})
target_compile_options(slam_cli PRIVATE ${SLAM_WARNINGS})

if(SLAM_BUILD_VIEWER)
  # Keep scripts/install_viewer.sh on the same version: the program and the SDK must match.
  set(SLAM_RERUN_VERSION 0.47.0)
  include(FetchContent)
  if(POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
  endif()
  FetchContent_Declare(rerun_sdk
    URL https://github.com/rerun-io/rerun/releases/download/${SLAM_RERUN_VERSION}/rerun_cpp_sdk.zip
    URL_HASH SHA256=4a85141465008e875c8d845104e996f1b1d506f866bea3e70973eede55de1bce)
  FetchContent_MakeAvailable(rerun_sdk)
  target_link_libraries(slam_cli PRIVATE rerun_sdk)
  target_compile_definitions(slam_cli PRIVATE SLAM_WITH_VIEWER)
endif()

install(TARGETS slam_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
