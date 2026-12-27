cmake_minimum_required(VERSION 3.18)
project(rpgo VERSION 0.1.0 LANGUAGES C CXX)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree registration features search)
find_package(GTSAM REQUIRED)
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED)

get_filename_component(RPGO_SOURCE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}" REALPATH)
get_filename_component(RPGO_SHARED_THIRD_PARTY_DIR "${RPGO_SOURCE_ROOT}/../../thirdparty" ABSOLUTE)
get_filename_component(RPGO_LEGACY_THIRD_PARTY_DIR "${RPGO_SOURCE_ROOT}/../Location/SuperLIO/third_party" ABSOLUTE)

# Upgrade the old defaults in existing build trees and retain custom paths.
get_filename_component(RPGO_CACHED_THIRD_PARTY_DIR "${RPGO_THIRD_PARTY_DIR}" ABSOLUTE)
if(RPGO_CACHED_THIRD_PARTY_DIR STREQUAL RPGO_LEGACY_THIRD_PARTY_DIR)
  set(RPGO_THIRD_PARTY_DIR "${RPGO_SHARED_THIRD_PARTY_DIR}" CACHE PATH "Third-party source root" FORCE)
endif()
set(RPGO_THIRD_PARTY_DIR "${RPGO_SHARED_THIRD_PARTY_DIR}" CACHE PATH "Third-party source root")

set(RPGO_SMALL_GICP_DIR "${RPGO_THIRD_PARTY_DIR}/small_gicp" CACHE PATH "small_gicp source root")
add_subdirectory("${RPGO_SMALL_GICP_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/small_gicp" EXCLUDE_FROM_ALL)

option(RPGO_WITH_KISS_MATCHER "Build KISS-Matcher coarse registration" ON)
set(RPGO_KISS_MATCHER_DIR "${RPGO_THIRD_PARTY_DIR}/kiss-matcher-simplify"
    CACHE PATH "Shared KISS-Matcher source root")
if(RPGO_WITH_KISS_MATCHER)
  add_subdirectory("${RPGO_KISS_MATCHER_DIR}/cpp/kiss_matcher"
                   "${CMAKE_CURRENT_BINARY_DIR}/kiss_matcher" EXCLUDE_FROM_ALL)
endif()
set(RPGO_SCAN_CONTEXT_DIR "${RPGO_SOURCE_ROOT}/../Descriptor/SC/cpp/module/Scancontext" CACHE PATH "Scan Context core sources")
set(RPGO_SOLID_DIR "${RPGO_SOURCE_ROOT}/../Descriptor/SOLID/cpp" CACHE PATH "SOLiD core sources")
if(NOT EXISTS "${RPGO_SCAN_CONTEXT_DIR}/Scancontext.cpp")
  message(FATAL_ERROR "Missing RPGO dependency: ${RPGO_SCAN_CONTEXT_DIR}/Scancontext.cpp")
endif()

# PCM, graph solvers and clique search are native RPGO sources. No external
# Kimera project or separate runtime library is required.
add_library(rpgo_core SHARED
  src/core/Backend.cpp
  src/core/SessionRecorder.cpp
  src/core/StageTiming.cpp
  src/core/GraphOptimizer.cpp
  src/core/GenericSolver.cpp
  src/core/RobustSolver.cpp
  src/core/Devices.cpp
  src/core/GicpRegistration.cpp
  src/core/CoarseRegistration.cpp
  src/core/KissMatcherRegistration.cpp
  src/core/LoopRegistration.cpp
  src/core/SubmapWindow.cpp
  src/core/MapWriter.cpp
  src/utils/Logger.cpp
  src/utils/RegistrationLog.cpp
  src/utils/GraphUtils.cpp
  src/max_clique_finder/findClique.cpp
  src/max_clique_finder/findCliqueHeu.cpp
  src/max_clique_finder/graphIO.cpp
  src/max_clique_finder/utils.cpp
  ${RPGO_SCAN_CONTEXT_DIR}/Scancontext.cpp
  ${RPGO_SOLID_DIR}/src/extractor.cpp)
set_source_files_properties(${RPGO_SOLID_DIR}/src/extractor.cpp PROPERTIES COMPILE_DEFINITIONS SOLID_USE_PCL)
install(DIRECTORY licenses/ DESTINATION share/${PROJECT_NAME}/licenses)

add_library(rpgo::rpgo ALIAS rpgo_core)
target_compile_features(rpgo_core PUBLIC cxx_std_20)
target_include_directories(rpgo_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  ${PCL_INCLUDE_DIRS})
target_include_directories(rpgo_core PRIVATE ${RPGO_SCAN_CONTEXT_DIR} ${RPGO_SOLID_DIR}/include)
target_link_libraries(rpgo_core PUBLIC Eigen3::Eigen ${PCL_LIBRARIES}
  PRIVATE gtsam small_gicp::small_gicp Threads::Threads OpenMP::OpenMP_CXX)
if(RPGO_WITH_KISS_MATCHER)
  target_compile_definitions(rpgo_core PRIVATE RPGO_HAS_KISS_MATCHER)
  target_link_libraries(rpgo_core PRIVATE kiss_matcher::kiss_matcher_core)
endif()
set_target_properties(rpgo_core PROPERTIES OUTPUT_NAME rpgo EXPORT_NAME rpgo INSTALL_RPATH "$ORIGIN;$<TARGET_FILE_DIR:gtsam>")
install(TARGETS rpgo_core EXPORT rpgoTargets LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
configure_package_config_file(cmake/rpgoConfig.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/rpgoConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rpgo)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/rpgoConfigVersion.cmake VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(EXPORT rpgoTargets NAMESPACE rpgo:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rpgo)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/rpgoConfig.cmake ${CMAKE_CURRENT_BINARY_DIR}/rpgoConfigVersion.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/rpgo)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
  set(rpgo_tests_default ON)
else()
  set(rpgo_tests_default OFF)
endif()
option(RPGO_BUILD_TESTING "Build standalone RPGO integration tests" ${rpgo_tests_default})
if(RPGO_BUILD_TESTING)
  enable_testing()
  add_executable(rpgo_registration_log_test test/registration_log_test.cpp)
  target_link_libraries(rpgo_registration_log_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_registration_log_test COMMAND rpgo_registration_log_test)
  add_executable(rpgo_pcm3d_util_test test/pcm3d_util_test.cpp)
  target_link_libraries(rpgo_pcm3d_util_test PRIVATE rpgo::rpgo gtsam)
  add_test(NAME rpgo_pcm3d_util_test COMMAND rpgo_pcm3d_util_test)
  add_executable(rpgo_pcm_test test/pcm_test.cpp)
  target_link_libraries(rpgo_pcm_test PRIVATE rpgo::rpgo gtsam)
  add_test(NAME rpgo_pcm_test COMMAND rpgo_pcm_test)
  add_executable(rpgo_backend_test test/backend_test.cpp)
  target_link_libraries(rpgo_backend_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_backend_test COMMAND rpgo_backend_test)
  set_tests_properties(rpgo_backend_test PROPERTIES TIMEOUT 120)
  add_executable(rpgo_odom_covariance_test test/odom_covariance_test.cpp)
  target_link_libraries(rpgo_odom_covariance_test PRIVATE rpgo::rpgo gtsam)
  add_test(NAME rpgo_odom_covariance_test COMMAND rpgo_odom_covariance_test)
  add_executable(rpgo_descriptor_config_test test/descriptor_config_test.cpp)
  target_include_directories(rpgo_descriptor_config_test PRIVATE
    ${RPGO_SCAN_CONTEXT_DIR} ${RPGO_SOLID_DIR}/include)
  target_link_libraries(rpgo_descriptor_config_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_descriptor_config_test COMMAND rpgo_descriptor_config_test)
  set_tests_properties(rpgo_descriptor_config_test PROPERTIES TIMEOUT 120)
  add_executable(rpgo_map_writer_test test/map_writer_test.cpp)
  target_link_libraries(rpgo_map_writer_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_map_writer_test COMMAND rpgo_map_writer_test)
  add_executable(rpgo_submap_registration_test test/submap_registration_test.cpp)
  target_link_libraries(rpgo_submap_registration_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_submap_registration_test COMMAND rpgo_submap_registration_test)
  add_executable(rpgo_kiss_registration_test test/kiss_registration_test.cpp)
  target_link_libraries(rpgo_kiss_registration_test PRIVATE rpgo::rpgo)
  add_test(NAME rpgo_kiss_registration_test COMMAND rpgo_kiss_registration_test)
endif()

# ROS is optional; ordinary CMake consumers can force OFF even in a sourced shell.
set(rpgo_ros_default OFF)
if("$ENV{ROS_VERSION}" STREQUAL "2")
  set(rpgo_ros_default ON)
endif()
option(RPGO_BUILD_ROS2 "Build the independent ROS 2 adapter and interfaces" ${rpgo_ros_default})
if(RPGO_BUILD_ROS2)
  find_package(ament_cmake REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  set(rpgo_ros_dependencies rclcpp std_msgs std_srvs sensor_msgs geometry_msgs nav_msgs visualization_msgs tf2_ros pcl_conversions)
  foreach(dependency IN LISTS rpgo_ros_dependencies)
    find_package(${dependency} REQUIRED)
  endforeach()
  rosidl_generate_interfaces(${PROJECT_NAME} "ros2/msg/KeyFrame.msg"
    DEPENDENCIES std_msgs geometry_msgs sensor_msgs)
  rosidl_get_typesupport_target(rpgo_cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
  add_executable(rpgo_backend_node ros2/src/backend_node.cpp ros2/src/LoopBackendNode.cpp ros2/src/GenericLioInput.cpp)
  target_compile_features(rpgo_backend_node PRIVATE cxx_std_20)
  target_include_directories(rpgo_backend_node PRIVATE ros2/include)
  ament_target_dependencies(rpgo_backend_node ${rpgo_ros_dependencies})
  target_link_libraries(rpgo_backend_node rpgo::rpgo ${rpgo_cpp_typesupport})
  option(WITH_JEMALLOC "Link algorithm executables with jemalloc" OFF)
  if(WITH_JEMALLOC)
    find_library(JEMALLOC_LIBRARY NAMES jemalloc REQUIRED)
    target_link_libraries(rpgo_backend_node "-Wl,--push-state,--no-as-needed" ${JEMALLOC_LIBRARY} "-Wl,--pop-state")
  endif()
  set(rpgo_runtime_dirs "$<TARGET_FILE_DIR:gtsam>\n$<TARGET_FILE_DIR:rpgo_core>\n")
  file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/loop_runtime_library_dirs.txt" CONTENT "${rpgo_runtime_dirs}")
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/loop_runtime_library_dirs.txt DESTINATION share/${PROJECT_NAME}/config)
  install(TARGETS rpgo_backend_node DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY ros2/launch/ DESTINATION share/${PROJECT_NAME}/launch)
  install(DIRECTORY ros2/rviz/ DESTINATION share/${PROJECT_NAME}/rviz)
  # Retire exact filenames formerly installed at the config root. Other user
  # configuration files and the runtime-library manifest remain untouched.
  install(CODE [[
    foreach(legacy IN ITEMS slam.yaml unitree_slam.yaml adapter.yaml
        loop_indoor_gicp.yaml loop_outdoor_gicp.yaml se3_lio.yaml
        se3_lio_avia.yaml se3_lio_nclt.yaml se3_lio_unitree.yaml
        superlio_unitree.yaml superlio_urbannav.yaml)
      file(REMOVE "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/share/rpgo/config/${legacy}")
    endforeach()
  ]])
  install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
  ament_export_targets(rpgoTargets HAS_LIBRARY_TARGET NAMESPACE rpgo::)
  ament_export_dependencies(Eigen3 PCL GTSAM Threads OpenMP rosidl_default_runtime)
  ament_package()
endif()

option(RPGO_BUILD_SESSION_RECHECK "Build offline cached-session correction tool" ON)
if(RPGO_BUILD_SESSION_RECHECK)
  find_package(yaml-cpp REQUIRED)
  add_library(rpgo_offline_session STATIC tools/OfflineSession.cpp)
  set_target_properties(rpgo_offline_session PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_include_directories(rpgo_offline_session PRIVATE src/core ${RPGO_SCAN_CONTEXT_DIR} ${RPGO_SOLID_DIR}/include)
  target_link_libraries(rpgo_offline_session PUBLIC rpgo::rpgo gtsam yaml-cpp PRIVATE OpenMP::OpenMP_CXX)
  add_executable(rpgo_session_recheck tools/session_recheck.cpp)
  target_link_libraries(rpgo_session_recheck PRIVATE rpgo_offline_session)
  set_target_properties(rpgo_session_recheck PROPERTIES INSTALL_RPATH "$ORIGIN/..;$ORIGIN/../${CMAKE_INSTALL_LIBDIR};$<TARGET_FILE_DIR:gtsam>")
  if(RPGO_BUILD_ROS2)
    install(TARGETS rpgo_session_recheck DESTINATION lib/${PROJECT_NAME})
  else()
    install(TARGETS rpgo_session_recheck DESTINATION ${CMAKE_INSTALL_BINDIR})
  endif()
endif()


option(RPGO_BUILD_OFFLINE_PYTHON "Build the pybind11 offline RPGO module" ${RPGO_BUILD_SESSION_RECHECK})
if(RPGO_BUILD_SESSION_RECHECK AND RPGO_BUILD_OFFLINE_PYTHON)
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
  set(PYBIND11_FINDPYTHON ON)
  find_package(pybind11 CONFIG REQUIRED)
  pybind11_add_module(_rpgo_offline NO_EXTRAS tools/offline_python.cpp)
  target_link_libraries(_rpgo_offline PRIVATE rpgo_offline_session)
  set_target_properties(_rpgo_offline PROPERTIES
    INSTALL_RPATH "$ORIGIN/..;$ORIGIN/../${CMAKE_INSTALL_LIBDIR};$<TARGET_FILE_DIR:gtsam>")
  if(RPGO_BUILD_ROS2)
    install(TARGETS _rpgo_offline LIBRARY DESTINATION lib/${PROJECT_NAME})
  else()
    install(TARGETS _rpgo_offline LIBRARY DESTINATION ${CMAKE_INSTALL_BINDIR})
  endif()
endif()
