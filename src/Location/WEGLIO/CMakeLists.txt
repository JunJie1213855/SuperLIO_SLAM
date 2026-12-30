cmake_minimum_required(VERSION 3.16)
project(weg_lio VERSION 2.0 LANGUAGES CXX C)

# LIO must keep up with high-rate IMU and large point clouds during bag replay.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 编译期选择分配器：直接链接到算法可执行程序，不依赖 launch 或 LD_PRELOAD。
option(WITH_JEMALLOC "Link algorithm executables with jemalloc" OFF)
if(WITH_JEMALLOC)
  find_library(JEMALLOC_LIBRARY NAMES jemalloc)
  if(NOT JEMALLOC_LIBRARY OR NOT EXISTS "${JEMALLOC_LIBRARY}")
    message(FATAL_ERROR
      "WITH_JEMALLOC=ON requires jemalloc. Install libjemalloc-dev "
      "or set -DJEMALLOC_LIBRARY=/absolute/path/libjemalloc.so")
  endif()
  message(STATUS "WEGLIO allocator: jemalloc (${JEMALLOC_LIBRARY})")
else()
  message(STATUS "WEGLIO allocator: system")
endif()

option(WEG_LIO_CORE_ONLY "Build numerical frontend without ROS or RPGO" OFF)
option(BUILD_TESTING "Build tests" ON)

find_package(TBB REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree registration features search)
find_package(Glog REQUIRED)
find_package(gflags REQUIRED)
add_library(basic_core
  basic/src/Manifold.cpp
  basic/src/logs.cpp
)
target_include_directories(basic_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/basic/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}/basic>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(basic_core PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} glog gflags)

add_library(adaptive_voxel_filter STATIC src/lio/AdaptiveVoxelFilter.cpp)
set_target_properties(adaptive_voxel_filter PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(adaptive_voxel_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(adaptive_voxel_filter PUBLIC basic_core)

add_library(lio_core
  src/lio/ESKF.cpp
  src/lio/LioConfig.cpp
  src/lio/LioFrontend.cpp
  src/lio/PlaneObservationModel.cpp
  src/lio/MeasurementSynchronizer.cpp
  src/lio/MapRecorder.cpp)
target_include_directories(lio_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(lio_core PUBLIC basic_core adaptive_voxel_filter TBB::tbb)
target_compile_options(lio_core PRIVATE -Werror=unused-result)


if(BUILD_TESTING)
  enable_testing()
  add_executable(core_contract_test test/core_contract_test.cpp)
  target_link_libraries(core_contract_test PRIVATE lio_core)
  add_test(NAME core_contract_test COMMAND core_contract_test)
  set_tests_properties(core_contract_test PROPERTIES TIMEOUT 45)
endif()

if(WEG_LIO_CORE_ONLY)
  install(TARGETS basic_core adaptive_voxel_filter lio_core
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
  install(DIRECTORY basic/include/ DESTINATION include/${PROJECT_NAME}/basic)
  return()
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(rpgo CONFIG REQUIRED)
find_package(yaml-cpp REQUIRED)


# Record the actual libraries selected by CMake, for isolated launch-time lookup.
# ROS and /usr/local can both provide libgtsam.so.4 with incompatible ABIs.
set(WEG_LIO_RUNTIME_LIBRARY_DIRS "$<TARGET_FILE_DIR:gtsam>")
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/runtime_library_dirs.txt"
  CONTENT "${WEG_LIO_RUNTIME_LIBRARY_DIRS}\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/runtime_library_dirs.txt"
  DESTINATION share/${PROJECT_NAME}/config)

add_library(relocation_registration STATIC
  src/lio/RelocationRegistration.cpp
  src/lio/RelocationSession.cpp)
set_target_properties(relocation_registration PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(relocation_registration PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(relocation_registration PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../Descriptor/SOLID/cpp/include)
target_link_libraries(relocation_registration PUBLIC rpgo::rpgo PRIVATE yaml-cpp)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CloudPose.msg"
  "msg/CloudPose2.msg"
  "msg/ObservationCount.msg"
  DEPENDENCIES std_msgs geometry_msgs sensor_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(lio
  src/lio/weg_lio.cpp
  src/lio/weg_lio_reloc.cpp
  src/lio/DynamicInitialization.cpp
  src/ros/ROSWrapper.cpp
  src/ros/ObservationPublisher.cpp)
target_include_directories(lio PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_definitions(lio PRIVATE ROOT="${CMAKE_CURRENT_SOURCE_DIR}/")
ament_target_dependencies(lio PUBLIC
  rclcpp std_msgs geometry_msgs sensor_msgs visualization_msgs nav_msgs
  pcl_conversions livox_ros_driver2 tf2_ros rosidl_default_runtime)
target_link_libraries(lio PUBLIC lio_core relocation_registration ${cpp_typesupport_target})
target_compile_options(lio PRIVATE -Werror=unused-result)

add_executable(weg_lio_node src/apps/weg_lio_node.cpp)
target_link_libraries(weg_lio_node PRIVATE lio)

add_executable(weg_lio_offline_node src/apps/weg_lio_offline_node.cpp)
target_link_libraries(weg_lio_offline_node PRIVATE lio)

add_executable(weg_lio_relocation_node src/apps/weg_lio_relocation_node.cpp)
target_link_libraries(weg_lio_relocation_node PRIVATE lio)

if(WITH_JEMALLOC)
  foreach(node_target IN ITEMS weg_lio_node weg_lio_relocation_node weg_lio_offline_node)
    # 分配通常发生在间接依赖中，--as-needed 可能误删 jemalloc 的动态依赖。
    # 只在该库周围关闭裁剪，并恢复之前的链接器状态；库由进程启动时自动加载。
    target_link_libraries(${node_target} PRIVATE
      "-Wl,--push-state,--no-as-needed" "${JEMALLOC_LIBRARY}" "-Wl,--pop-state")
  endforeach()
endif()

install(TARGETS basic_core adaptive_voxel_filter lio_core lio
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS
  weg_lio_node weg_lio_relocation_node weg_lio_offline_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY basic/include/ DESTINATION include/${PROJECT_NAME}/basic)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY rviz/ DESTINATION share/${PROJECT_NAME}/rviz)
install(PROGRAMS scripts/plot_observation_count.py scripts/benchmark_lio.py
  DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(ros_adapter_test test/ros_adapter_test.cpp)
  target_link_libraries(ros_adapter_test PRIVATE lio)
  add_test(NAME ros_adapter_test COMMAND ros_adapter_test
    ${CMAKE_CURRENT_SOURCE_DIR}/config/common)
  set_tests_properties(ros_adapter_test PROPERTIES TIMEOUT 45
    ENVIRONMENT "ROS_DOMAIN_ID=50;ROS_LOCALHOST_ONLY=1")
  add_test(NAME observation_count_plot_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/test_observation_count_plot.py)
  set_tests_properties(observation_count_plot_test PROPERTIES ENVIRONMENT "MPLBACKEND=Agg")
  add_executable(adaptive_voxel_filter_test test/adaptive_voxel_filter_test.cpp)
  target_link_libraries(adaptive_voxel_filter_test PRIVATE adaptive_voxel_filter)
  add_test(NAME adaptive_voxel_filter_test COMMAND adaptive_voxel_filter_test)
  add_executable(lio_downsample_test test/lio_downsample_test.cpp)
  target_link_libraries(lio_downsample_test PRIVATE lio)
  add_test(NAME lio_downsample_test COMMAND lio_downsample_test)
  add_executable(dalio_observation_test test/plane_observation_test.cpp)
  target_compile_definitions(dalio_observation_test PRIVATE WEG_LIO_TEST_DALIO)
  target_link_libraries(dalio_observation_test PRIVATE lio)
  add_test(NAME dalio_observation_test COMMAND dalio_observation_test)
  set_tests_properties(dalio_observation_test PROPERTIES TIMEOUT 45
    ENVIRONMENT "ROS_DOMAIN_ID=46;ROS_LOCALHOST_ONLY=1")
  add_executable(plane_observation_test test/plane_observation_test.cpp)
  target_link_libraries(plane_observation_test PRIVATE lio)
  add_test(NAME plane_observation_test COMMAND plane_observation_test)
  set_tests_properties(plane_observation_test PROPERTIES TIMEOUT 45
    ENVIRONMENT "ROS_DOMAIN_ID=45;ROS_LOCALHOST_ONLY=1")
  set_tests_properties(lio_downsample_test PROPERTIES TIMEOUT 45
    ENVIRONMENT "ROS_DOMAIN_ID=48;ROS_LOCALHOST_ONLY=1")
  add_executable(relocation_pcd_check test/relocation_pcd_check.cpp)
  target_link_libraries(relocation_pcd_check PRIVATE relocation_registration)
  add_executable(relocation_registration_test test/relocation_registration_test.cpp)
  target_link_libraries(relocation_registration_test PRIVATE relocation_registration)
  add_test(NAME relocation_registration_test COMMAND relocation_registration_test)
  add_executable(relocation_state_test test/relocation_state_test.cpp)
  target_link_libraries(relocation_state_test PRIVATE lio)
  add_test(NAME relocation_state_test COMMAND relocation_state_test)
  add_executable(dynamic_initialization_test test/dynamic_initialization_test.cpp)
  target_link_libraries(dynamic_initialization_test PRIVATE lio)
  add_test(NAME dynamic_initialization_test COMMAND dynamic_initialization_test)
  add_executable(relocation_motion_test test/relocation_motion_test.cpp)
  target_link_libraries(relocation_motion_test PRIVATE lio)
  add_test(NAME relocation_motion_test COMMAND relocation_motion_test)
  add_test(NAME relocation_window_test COMMAND relocation_motion_test window)
  set_tests_properties(relocation_window_test PROPERTIES TIMEOUT 90 RUN_SERIAL TRUE
    ENVIRONMENT "ROS_DOMAIN_ID=49;ROS_LOCALHOST_ONLY=1;OMP_NUM_THREADS=2;OMP_WAIT_POLICY=PASSIVE")
  add_test(NAME relocation_dynamic_test COMMAND relocation_motion_test dynamic)
  set_tests_properties(relocation_dynamic_test PROPERTIES TIMEOUT 90 ENVIRONMENT "OMP_NUM_THREADS=2;OMP_WAIT_POLICY=PASSIVE")
  add_test(NAME relocation_motion_adaptive_test COMMAND relocation_motion_test adaptive)
  add_test(NAME relocation_orientation_test COMMAND relocation_motion_test imu_orientation)
  set_tests_properties(relocation_motion_test relocation_motion_adaptive_test relocation_orientation_test PROPERTIES TIMEOUT 45
    RUN_SERIAL TRUE
    ENVIRONMENT "ROS_DOMAIN_ID=49;ROS_LOCALHOST_ONLY=1")
endif()

if(BUILD_TESTING)
  get_property(weg_lio_tests DIRECTORY PROPERTY TESTS)
  foreach(test_name IN LISTS weg_lio_tests)
    set_property(TEST ${test_name} APPEND PROPERTY ENVIRONMENT
      "LD_LIBRARY_PATH=${CMAKE_CURRENT_BINARY_DIR}:$ENV{LD_LIBRARY_PATH}")
  endforeach()
endif()
