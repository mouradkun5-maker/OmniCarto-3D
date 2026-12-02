cmake_minimum_required(VERSION 3.16)
project(omnicarto_ros2 VERSION 0.1.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Default build type for SLAM performance" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-psabi)
endif()

# Prefer system Python3 and system libraries over Conda environment when Conda is in PATH (CMake 3.16+)
find_program(OMNICARTO_CONDA_EXE NAMES conda)
if(OMNICARTO_CONDA_EXE)
  get_filename_component(OMNICARTO_CONDA_BIN_DIR "${OMNICARTO_CONDA_EXE}" DIRECTORY)
  get_filename_component(OMNICARTO_CONDA_ROOT "${OMNICARTO_CONDA_BIN_DIR}" DIRECTORY)
  string(REPLACE "${OMNICARTO_CONDA_ROOT}/bin:" "" _OMNICARTO_CLEAN_PATH "$ENV{PATH}")
  string(REPLACE ":${OMNICARTO_CONDA_ROOT}/bin" "" _OMNICARTO_CLEAN_PATH "${_OMNICARTO_CLEAN_PATH}")
  string(REPLACE "${OMNICARTO_CONDA_ROOT}/condabin:" "" _OMNICARTO_CLEAN_PATH "${_OMNICARTO_CLEAN_PATH}")
  string(REPLACE ":${OMNICARTO_CONDA_ROOT}/condabin" "" _OMNICARTO_CLEAN_PATH "${_OMNICARTO_CLEAN_PATH}")
  set(ENV{PATH} "${_OMNICARTO_CLEAN_PATH}")
  list(APPEND CMAKE_IGNORE_PATH
    "${OMNICARTO_CONDA_ROOT}/lib"
    "${OMNICARTO_CONDA_ROOT}/include"
    "${OMNICARTO_CONDA_ROOT}/bin"
  )
endif()
if(NOT DEFINED Python3_EXECUTABLE AND EXISTS "/usr/bin/python3")
  set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "System Python3 for ROS2 rosidl" FORCE)
  set(PYTHON_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "System Python3 for ROS2 ament" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(omnicarto_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(yaml-cpp REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
  set(OMNICARTO_ROS2_YAML_TARGET yaml-cpp::yaml-cpp)
else()
  set(OMNICARTO_ROS2_YAML_TARGET yaml-cpp)
endif()

# ------------------------------------------------------------------------------
# ROS2 Service Interface Generation
# ------------------------------------------------------------------------------
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SaveMap.srv"
  "srv/SwitchMode.srv"
  "srv/TriggerRelocalization.srv"
  DEPENDENCIES geometry_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

# ------------------------------------------------------------------------------
# Shared ROS2 Conversions & LifecycleNode Component Library
# ------------------------------------------------------------------------------
add_library(omnicarto_ros2_component SHARED
  src/livox_cdr_decoder.cc
  src/ros_conversions.cc
  src/tf_extrinsic_resolver.cc
  src/omnicarto_node.cc
)

target_include_directories(omnicarto_ros2_component
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(omnicarto_ros2_component
  rclcpp
  rclcpp_lifecycle
  rclcpp_components
  lifecycle_msgs
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)

target_link_libraries(omnicarto_ros2_component
  omnicarto_core::omnicarto_core
  ${OMNICARTO_ROS2_YAML_TARGET}
  "${cpp_typesupport_target}"
)

rclcpp_components_register_nodes(omnicarto_ros2_component "omnicarto_ros2::OmniCartoNode")

# ------------------------------------------------------------------------------
# Standalone Lifecycle Node Executable: omnicarto_node
# ------------------------------------------------------------------------------
add_executable(omnicarto_node src/omnicarto_node_main.cc)
target_link_libraries(omnicarto_node omnicarto_ros2_component)

# ------------------------------------------------------------------------------
# Offline Full-Speed Bag Runner & Synthetic Bag Generator
# ------------------------------------------------------------------------------
set(OMNICARTO_OFFLINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../tools/offline_runner")

add_executable(offline_runner "${OMNICARTO_OFFLINE_DIR}/offline_runner.cc")
ament_target_dependencies(offline_runner
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2_msgs
  visualization_msgs
)
target_link_libraries(offline_runner
  omnicarto_ros2_component
  omnicarto_core::omnicarto_core
)

add_executable(generate_synthetic_bag "${OMNICARTO_OFFLINE_DIR}/generate_synthetic_bag.cc")
ament_target_dependencies(generate_synthetic_bag
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  sensor_msgs
  nav_msgs
)
target_link_libraries(generate_synthetic_bag
  omnicarto_ros2_component
  omnicarto_core::omnicarto_core
)

# ------------------------------------------------------------------------------
# Install Targets, Launch Files, RViz2 Config & Platform Templates
# ------------------------------------------------------------------------------
install(TARGETS omnicarto_ros2_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  omnicarto_node
  offline_runner
  generate_synthetic_bag
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../config")
  install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../config"
    DESTINATION share/${PROJECT_NAME}
  )
endif()

install(PROGRAMS
  test/lifecycle_integration_test.py
  scripts/ground_truth_path_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# ------------------------------------------------------------------------------
# Unit Tests (colcon test / ctest)
# ------------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(fastcdr REQUIRED)

  # Livox CustomMsg XCDR1 decoder vs. hand-written spec encoder AND eProsima Fast-CDR reference
  ament_add_gtest(test_livox_cdr_decoder test/test_livox_cdr_decoder.cc)
  target_link_libraries(test_livox_cdr_decoder omnicarto_ros2_component fastcdr)

  # Streaming bounded-window sensor event sorter used by offline_runner
  ament_add_gtest(test_streaming_event_sorter test/test_streaming_event_sorter.cc)
  target_include_directories(test_streaming_event_sorter PRIVATE "${OMNICARTO_OFFLINE_DIR}")
  target_link_libraries(test_streaming_event_sorter omnicarto_core::omnicarto_core)

  # `/tf_static` extrinsic resolver, strict validation & fallback modes
  ament_add_gtest(test_tf_extrinsic_resolver test/test_tf_extrinsic_resolver.cc)
  target_link_libraries(test_tf_extrinsic_resolver omnicarto_ros2_component)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
