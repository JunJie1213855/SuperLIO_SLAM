cmake_minimum_required(VERSION 3.16)
project(kiss_matcher VERSION 0.3.0 LANGUAGES CXX)
include(GNUInstallDirs)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(TBB REQUIRED)
find_package(OpenMP REQUIRED)
find_package(robin REQUIRED CONFIG)
find_package(flann REQUIRED)
find_library(LZ4_LIBRARY lz4 REQUIRED)
include(cmake/CompilerOptions.cmake)

add_library(kiss_matcher_core STATIC
  core/kiss_matcher/ROBINMatching.cpp
  core/kiss_matcher/FasterPFH.cpp
  core/kiss_matcher/KISSMatcher.cpp
  core/kiss_matcher/GncSolver.cpp)
add_library(kiss_matcher::kiss_matcher_core ALIAS kiss_matcher_core)
set_target_properties(kiss_matcher_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(kiss_matcher_core PUBLIC
  Eigen3::Eigen robin::robin flann::flann_cpp OpenMP::OpenMP_CXX TBB::tbb ${LZ4_LIBRARY})
set_global_target_properties(kiss_matcher_core)
target_include_directories(kiss_matcher_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/core>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

install(TARGETS kiss_matcher_core EXPORT kiss_matcher-export
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(EXPORT kiss_matcher-export DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kiss_matcher
  NAMESPACE kiss_matcher:: FILE kiss_matcherTargets.cmake)
install(DIRECTORY core/kiss_matcher DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
  FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h" PATTERN "LICENSE")
install(FILES cmake/kiss_matcherConfig.cmake cmake/Findflann.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kiss_matcher)
