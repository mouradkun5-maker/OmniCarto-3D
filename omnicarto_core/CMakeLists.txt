cmake_minimum_required(VERSION 3.16)
project(omnicarto_core VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Default build type for SLAM performance" FORCE)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(BUILD_TESTS "Build omnicarto_core unit tests" ON)
option(OMNICARTO_USE_PROTOBUF "Enable Protobuf support if available" ON)
option(OMNICARTO_USE_GTSAM "Enable GTSAM backend support if available" ON)
option(ENABLE_ASAN "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(ENABLE_TSAN "Enable ThreadSanitizer" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Avoid accidentally linking Conda user-space shared libs (libzstd/liblz4/libz/libgomp/fmt) inferred
# from PATH, which conflict with system and ROS2 runtime libraries on CMake >= 3.16.
find_program(OMNICARTO_CONDA_EXE NAMES conda)
if(OMNICARTO_CONDA_EXE)
  get_filename_component(OMNICARTO_CONDA_REAL "${OMNICARTO_CONDA_EXE}" REALPATH)
  get_filename_component(OMNICARTO_CONDA_BIN_DIR "${OMNICARTO_CONDA_REAL}" DIRECTORY)
  get_filename_component(OMNICARTO_CONDA_ROOT "${OMNICARTO_CONDA_BIN_DIR}" DIRECTORY)
  if(NOT OMNICARTO_CONDA_ROOT STREQUAL "/"
     AND NOT OMNICARTO_CONDA_ROOT STREQUAL "/usr"
     AND NOT OMNICARTO_CONDA_ROOT STREQUAL "/usr/local")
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
endif()

# ------------------------------------------------------------------------------
# Core Dependency Probing
# ------------------------------------------------------------------------------
find_package(Threads REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(spdlog REQUIRED)

# Normalize yaml-cpp target across versions 0.7 and 0.8+
if(TARGET yaml-cpp::yaml-cpp)
  set(OMNICARTO_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(OMNICARTO_YAML_CPP_TARGET yaml-cpp)
else()
  message(FATAL_ERROR "yaml-cpp found, but neither yaml-cpp::yaml-cpp nor yaml-cpp target exists.")
endif()

# Parallelism backends: TBB and OpenMP
# Note: Under ThreadSanitizer (ENABLE_TSAN=ON), system-installed precompiled libtbb.so / libgomp.so
# are not compiled with -fsanitize=thread, so TSan cannot observe their internal work-stealing
# happens-before fences. Disable uninstrumented TBB/OpenMP under TSan so std::thread / mutex /
# shared_mutex / condition_variable concurrency paths are verified cleanly without false positives.
if(ENABLE_TSAN)
  set(OMNICARTO_HAS_TBB 0)
  set(OMNICARTO_HAS_OPENMP 0)
  message(STATUS "[omnicarto_core] ENABLE_TSAN=ON: disabling uninstrumented system TBB/OpenMP.")
else()
  find_package(TBB QUIET)
  if(TBB_FOUND AND TARGET TBB::tbb)
    set(OMNICARTO_HAS_TBB 1)
    message(STATUS "[omnicarto_core] Found oneTBB: ${TBB_VERSION}")
  else()
    set(OMNICARTO_HAS_TBB 0)
    message(STATUS "[omnicarto_core] oneTBB not found; falling back to OpenMP/std::thread.")
  endif()

  find_package(OpenMP QUIET)
  if(OpenMP_CXX_FOUND)
    set(OMNICARTO_HAS_OPENMP 1)
    message(STATUS "[omnicarto_core] Found OpenMP: ${OpenMP_CXX_VERSION}")
  else()
    set(OMNICARTO_HAS_OPENMP 0)
    message(STATUS "[omnicarto_core] OpenMP not found.")
  endif()
endif()

# Protobuf (.omap binary schema)
set(OMNICARTO_HAS_PROTOBUF 0)
set(OMNICARTO_PROTO_SRCS "")
set(OMNICARTO_PROTO_HDRS "")
if(OMNICARTO_USE_PROTOBUF)
  find_package(Protobuf QUIET)
  if(Protobuf_FOUND)
    set(OMNICARTO_HAS_PROTOBUF 1)
    message(STATUS "[omnicarto_core] Found Protobuf: ${Protobuf_VERSION}")
    protobuf_generate_cpp(OMNICARTO_PROTO_SRCS OMNICARTO_PROTO_HDRS
      "${CMAKE_CURRENT_SOURCE_DIR}/proto/omap.proto"
    )
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      set_source_files_properties(${OMNICARTO_PROTO_SRCS} PROPERTIES COMPILE_OPTIONS "-w")
    endif()
  else()
    message(STATUS "[omnicarto_core] Protobuf not found; .omap serialization disabled.")
  endif()
endif()

# Lossless compression codecs for .omap: Zstd, LZ4, ZLIB
find_path(OMNICARTO_ZSTD_INCLUDE_DIR NAMES zstd.h)
find_library(OMNICARTO_ZSTD_LIBRARY NAMES zstd)
if(OMNICARTO_ZSTD_INCLUDE_DIR AND OMNICARTO_ZSTD_LIBRARY)
  set(OMNICARTO_HAS_ZSTD 1)
  message(STATUS "[omnicarto_core] Found Zstd: ${OMNICARTO_ZSTD_LIBRARY}")
else()
  set(OMNICARTO_HAS_ZSTD 0)
endif()

find_path(OMNICARTO_LZ4_INCLUDE_DIR NAMES lz4.h)
find_library(OMNICARTO_LZ4_LIBRARY NAMES lz4)
if(OMNICARTO_LZ4_INCLUDE_DIR AND OMNICARTO_LZ4_LIBRARY)
  set(OMNICARTO_HAS_LZ4 1)
  message(STATUS "[omnicarto_core] Found LZ4: ${OMNICARTO_LZ4_LIBRARY}")
else()
  set(OMNICARTO_HAS_LZ4 0)
endif()

find_package(ZLIB QUIET)
if(ZLIB_FOUND)
  set(OMNICARTO_HAS_ZLIB 1)
  message(STATUS "[omnicarto_core] Found ZLIB: ${ZLIB_VERSION_STRING}")
else()
  set(OMNICARTO_HAS_ZLIB 0)
endif()

set(OMNICARTO_HAS_GTSAM 0)
if(OMNICARTO_USE_GTSAM)
  find_package(GTSAM QUIET)
  if(GTSAM_FOUND)
    set(OMNICARTO_HAS_GTSAM 1)
    message(STATUS "[omnicarto_core] Found GTSAM: ${GTSAM_VERSION}")
  else()
    message(STATUS "[omnicarto_core] GTSAM not found; using native sparse manifold solver.")
  endif()
endif()

# ------------------------------------------------------------------------------
# Compiler Warnings & Sanitizers
# ------------------------------------------------------------------------------
set(OMNICARTO_COMPILE_OPTIONS "")
set(OMNICARTO_LINK_OPTIONS "")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  list(APPEND OMNICARTO_COMPILE_OPTIONS
    -Wall
    -Wextra
    -Wpedantic
    -Wshadow
    -Wnon-virtual-dtor
    -Wnull-dereference
    -Wformat=2
    -Wno-psabi
  )
  if(ENABLE_ASAN)
    list(APPEND OMNICARTO_COMPILE_OPTIONS
      -fsanitize=address,undefined
      -fno-omit-frame-pointer
      $<$<CXX_COMPILER_ID:GNU>:-fno-var-tracking-assignments>
    )
    list(APPEND OMNICARTO_LINK_OPTIONS -fsanitize=address,undefined)
  endif()
  if(ENABLE_TSAN)
    list(APPEND OMNICARTO_COMPILE_OPTIONS -fsanitize=thread -fno-omit-frame-pointer)
    list(APPEND OMNICARTO_LINK_OPTIONS -fsanitize=thread)
  endif()
endif()

# ------------------------------------------------------------------------------
# Library Target: omnicarto_core
# ------------------------------------------------------------------------------
set(OMNICARTO_CORE_SOURCES
  src/common/logger.cc
  src/common/timer.cc
  src/sensor/extrinsic_tree.cc
  src/config/config_loader.cc
  src/config/config_validator.cc
  src/frontend/multi_lidar_time_slicer.cc
  src/frontend/continuous_deskewer.cc
  src/frontend/spatial_map.cc
  src/frontend/degeneracy_detector.cc
  src/frontend/ieskf.cc
  src/frontend/lio_frontend.cc
  src/backend/global_descriptor.cc
  src/backend/submap_manager.cc
  src/backend/factor_graph_optimizer.cc
  src/backend/landmark_manager.cc
  src/backend/rtk_manager.cc
  src/backend/loop_closure_detector.cc
  src/backend/pose_graph_backend.cc
  src/io/omap_io.cc
  src/localization/prior_map.cc
  src/localization/global_relocalizer.cc
  src/localization/pure_localization_engine.cc
  src/map_builder.cc
  ${OMNICARTO_PROTO_SRCS}
)

add_library(omnicarto_core ${OMNICARTO_CORE_SOURCES})
add_library(omnicarto_core::omnicarto_core ALIAS omnicarto_core)
set_target_properties(omnicarto_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(omnicarto_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}
)

target_compile_definitions(omnicarto_core
  PUBLIC
    OMNICARTO_HAS_TBB=${OMNICARTO_HAS_TBB}
    OMNICARTO_HAS_OPENMP=${OMNICARTO_HAS_OPENMP}
    OMNICARTO_HAS_PROTOBUF=${OMNICARTO_HAS_PROTOBUF}
    OMNICARTO_HAS_GTSAM=${OMNICARTO_HAS_GTSAM}
    OMNICARTO_HAS_ZSTD=${OMNICARTO_HAS_ZSTD}
    OMNICARTO_HAS_LZ4=${OMNICARTO_HAS_LZ4}
    OMNICARTO_HAS_ZLIB=${OMNICARTO_HAS_ZLIB}
)

target_compile_options(omnicarto_core PRIVATE ${OMNICARTO_COMPILE_OPTIONS})
target_link_options(omnicarto_core PUBLIC ${OMNICARTO_LINK_OPTIONS})

target_link_libraries(omnicarto_core
  PUBLIC
    Threads::Threads
    Eigen3::Eigen
    ${OMNICARTO_YAML_CPP_TARGET}
    spdlog::spdlog
)

if(OMNICARTO_HAS_TBB)
  target_link_libraries(omnicarto_core PUBLIC TBB::tbb)
endif()

if(OMNICARTO_HAS_OPENMP)
  target_link_libraries(omnicarto_core PUBLIC OpenMP::OpenMP_CXX)
endif()

if(OMNICARTO_HAS_PROTOBUF)
  if(TARGET protobuf::libprotobuf)
    target_link_libraries(omnicarto_core PRIVATE protobuf::libprotobuf)
  else()
    target_include_directories(omnicarto_core SYSTEM PRIVATE ${Protobuf_INCLUDE_DIRS})
    target_link_libraries(omnicarto_core PRIVATE ${Protobuf_LIBRARIES})
  endif()
endif()

if(OMNICARTO_HAS_ZSTD)
  target_include_directories(omnicarto_core SYSTEM PRIVATE ${OMNICARTO_ZSTD_INCLUDE_DIR})
  target_link_libraries(omnicarto_core PRIVATE ${OMNICARTO_ZSTD_LIBRARY})
endif()

if(OMNICARTO_HAS_LZ4)
  target_include_directories(omnicarto_core SYSTEM PRIVATE ${OMNICARTO_LZ4_INCLUDE_DIR})
  target_link_libraries(omnicarto_core PRIVATE ${OMNICARTO_LZ4_LIBRARY})
endif()

if(OMNICARTO_HAS_ZLIB)
  target_link_libraries(omnicarto_core PRIVATE ZLIB::ZLIB)
endif()

if(OMNICARTO_HAS_GTSAM)
  if(GTSAM_INCLUDE_DIR)
    target_include_directories(omnicarto_core SYSTEM PUBLIC ${GTSAM_INCLUDE_DIR})
  endif()
  if(TARGET gtsam)
    get_target_property(_GTSAM_INCS gtsam INTERFACE_INCLUDE_DIRECTORIES)
    if(_GTSAM_INCS)
      set_target_properties(gtsam PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_GTSAM_INCS}")
    endif()
  endif()
  target_link_libraries(omnicarto_core PUBLIC gtsam)
endif()

# ------------------------------------------------------------------------------
# Unit Tests
# ------------------------------------------------------------------------------
if(BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)

  set(OMNICARTO_TSAN_TEST_LAUNCHER "")
  if(ENABLE_TSAN AND CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64")
    find_program(OMNICARTO_SETARCH_BIN setarch)
    if(OMNICARTO_SETARCH_BIN)
      set(OMNICARTO_TSAN_TEST_LAUNCHER ${OMNICARTO_SETARCH_BIN} x86_64 -R)
    endif()
  endif()

  function(omnicarto_add_test test_name test_src)
    add_executable(${test_name} ${test_src})
    target_compile_options(${test_name} PRIVATE ${OMNICARTO_COMPILE_OPTIONS})
    target_link_options(${test_name} PRIVATE ${OMNICARTO_LINK_OPTIONS})
    target_link_libraries(${test_name}
      PRIVATE
        omnicarto_core::omnicarto_core
        GTest::gtest
        GTest::gtest_main
    )
    target_compile_definitions(${test_name}
      PRIVATE
        OMNICARTO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/.."
        OMNICARTO_BINARY_DIR="${CMAKE_BINARY_DIR}"
    )
    if(OMNICARTO_TSAN_TEST_LAUNCHER)
      add_test(NAME ${test_name} COMMAND ${OMNICARTO_TSAN_TEST_LAUNCHER} $<TARGET_FILE:${test_name}>)
    else()
      add_test(NAME ${test_name} COMMAND ${test_name})
    endif()
  endfunction()

  omnicarto_add_test(test_common_math_and_timer tests/test_common_math_and_timer.cc)
  omnicarto_add_test(test_ring_buffer tests/test_ring_buffer.cc)
  omnicarto_add_test(test_sensor_and_extrinsic_tree tests/test_sensor_and_extrinsic_tree.cc)
  omnicarto_add_test(test_config_loader_and_validator tests/test_config_loader_and_validator.cc)
  omnicarto_add_test(test_slicer_and_deskewer tests/test_slicer_and_deskewer.cc)
  omnicarto_add_test(test_ivox_map tests/test_ivox_map.cc)
  omnicarto_add_test(test_ieskf_and_frontend tests/test_ieskf_and_frontend.cc)
  omnicarto_add_test(test_pose_graph_backend tests/test_pose_graph_backend.cc)
  omnicarto_add_test(test_omap_io tests/test_omap_io.cc)
  omnicarto_add_test(test_localization_and_map_builder tests/test_localization_and_map_builder.cc)
endif()

# ------------------------------------------------------------------------------
# Standalone CLI Tool: omap_cli (built here when invoked directly by colcon)
# ------------------------------------------------------------------------------
if(NOT TARGET omap_cli AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../tools/omap_cli/main.cc")
  add_executable(omap_cli "${CMAKE_CURRENT_SOURCE_DIR}/../tools/omap_cli/main.cc")
  target_compile_options(omap_cli PRIVATE ${OMNICARTO_COMPILE_OPTIONS})
  target_link_options(omap_cli PRIVATE ${OMNICARTO_LINK_OPTIONS})
  target_link_libraries(omap_cli PRIVATE omnicarto_core::omnicarto_core)
  install(TARGETS omap_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(NOT TARGET config_validator_cli AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../tools/config_validator_cli/main.cc")
  add_executable(config_validator_cli "${CMAKE_CURRENT_SOURCE_DIR}/../tools/config_validator_cli/main.cc")
  target_compile_options(config_validator_cli PRIVATE ${OMNICARTO_COMPILE_OPTIONS})
  target_link_options(config_validator_cli PRIVATE ${OMNICARTO_LINK_OPTIONS})
  target_link_libraries(config_validator_cli PRIVATE omnicarto_core::omnicarto_core)
  install(TARGETS config_validator_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# ------------------------------------------------------------------------------
# Installation & CMake Package Config Export
# ------------------------------------------------------------------------------
install(TARGETS omnicarto_core
  EXPORT omnicarto_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(DIRECTORY include/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

set(OMNICARTO_CMAKE_CONFIG_DEST "${CMAKE_INSTALL_LIBDIR}/cmake/omnicarto_core")

configure_package_config_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/omnicarto_coreConfig.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/omnicarto_coreConfig.cmake"
  INSTALL_DESTINATION "${OMNICARTO_CMAKE_CONFIG_DEST}"
)

write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/omnicarto_coreConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(EXPORT omnicarto_coreTargets
  FILE omnicarto_coreTargets.cmake
  NAMESPACE omnicarto_core::
  DESTINATION "${OMNICARTO_CMAKE_CONFIG_DEST}"
)

install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/omnicarto_coreConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/omnicarto_coreConfigVersion.cmake"
  DESTINATION "${OMNICARTO_CMAKE_CONFIG_DEST}"
)

# Export from build tree as well so external builds can find_package directly against build dir
export(EXPORT omnicarto_coreTargets
  FILE "${CMAKE_CURRENT_BINARY_DIR}/omnicarto_coreTargets.cmake"
  NAMESPACE omnicarto_core::
)
