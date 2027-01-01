if(CMAKE_VERSION VERSION_LESS 3.18)
  message(FATAL_ERROR "The ORB-SLAM3 plugin needs CMake 3.18 or newer")
endif()

add_subdirectory(ORB_SLAM3 EXCLUDE_FROM_ALL)

add_library(slam_engine_orbslam3 MODULE orbslam3_engine.cpp)
target_link_libraries(slam_engine_orbslam3 PRIVATE slam::core ORB_SLAM3 ${CMAKE_DL_LIBS})
target_compile_options(slam_engine_orbslam3 PRIVATE ${SLAM_WARNINGS})
set_target_properties(slam_engine_orbslam3 PROPERTIES CXX_VISIBILITY_PRESET hidden)
# Keep the engine's symbols private to the plugin.
target_link_options(slam_engine_orbslam3 PRIVATE LINKER:--exclude-libs,ALL)

# The plugin looks for the vocabulary in ../share/slam relative to itself.
set(SLAM_VOCABULARY ${CMAKE_BINARY_DIR}/share/slam/ORBvoc.txt)
if(NOT EXISTS ${SLAM_VOCABULARY})
  message(STATUS "Unpacking the ORB vocabulary")
  file(ARCHIVE_EXTRACT
    INPUT ${CMAKE_CURRENT_SOURCE_DIR}/ORB_SLAM3/Vocabulary/ORBvoc.txt.tar.gz
    DESTINATION ${CMAKE_BINARY_DIR}/share/slam)
endif()

install(TARGETS slam_engine_orbslam3 LIBRARY DESTINATION ${CMAKE_INSTALL_BINDIR})
install(FILES ${SLAM_VOCABULARY} DESTINATION ${CMAKE_INSTALL_DATADIR}/slam)
install(FILES ORB_SLAM3/LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/slam RENAME LICENSE.orbslam3)
