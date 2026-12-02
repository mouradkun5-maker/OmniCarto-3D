cmake_minimum_required(VERSION 3.16)
project(OmniCarto3D VERSION 0.1.0 LANGUAGES CXX)

# ------------------------------------------------------------------------------
# Build Options
# ------------------------------------------------------------------------------
option(BUILD_ROS2 "Build ROS2 Lifecycle adapter layer (omnicarto_ros2)" OFF)
option(BUILD_TESTS "Build GoogleTest unit tests" ON)
option(ENABLE_ASAN "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(ENABLE_TSAN "Enable ThreadSanitizer" OFF)

if(ENABLE_ASAN AND ENABLE_TSAN)
  message(FATAL_ERROR "ENABLE_ASAN and ENABLE_TSAN cannot be enabled simultaneously.")
endif()

# Default to Release with debug symbols if not specified
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the type of build." FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(BUILD_TESTS)
  enable_testing()
endif()

# ------------------------------------------------------------------------------
# Core Pure C++ Library (Zero Middleware Dependency)
# ------------------------------------------------------------------------------
add_subdirectory(omnicarto_core)

# ------------------------------------------------------------------------------
# Standalone Productivity Tools (omap_cli, offline_runner)
# ------------------------------------------------------------------------------
if(NOT TARGET omap_cli AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tools/omap_cli/CMakeLists.txt")
  add_subdirectory(tools/omap_cli)
endif()

if(NOT TARGET config_validator_cli AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tools/config_validator_cli/CMakeLists.txt")
  add_subdirectory(tools/config_validator_cli)
endif()

# ------------------------------------------------------------------------------
# Optional ROS2 Wrapper Layer
# ------------------------------------------------------------------------------
if(BUILD_ROS2)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/omnicarto_ros2/CMakeLists.txt")
    add_subdirectory(omnicarto_ros2)
  else()
    message(FATAL_ERROR
      "BUILD_ROS2=ON was requested, but omnicarto_ros2/CMakeLists.txt is not yet present "
      "(scheduled for Phase 4).")
  endif()
endif()

# ------------------------------------------------------------------------------
# Configuration Summary
# ------------------------------------------------------------------------------
message(STATUS "========================================================")
message(STATUS "OmniCarto-3D v${PROJECT_VERSION} Build Summary")
message(STATUS "  Build Type   : ${CMAKE_BUILD_TYPE}")
message(STATUS "  C++ Standard : C++${CMAKE_CXX_STANDARD}")
message(STATUS "  BUILD_ROS2   : ${BUILD_ROS2}")
message(STATUS "  BUILD_TESTS  : ${BUILD_TESTS}")
message(STATUS "  ENABLE_ASAN  : ${ENABLE_ASAN}")
message(STATUS "  ENABLE_TSAN  : ${ENABLE_TSAN}")
message(STATUS "========================================================")
