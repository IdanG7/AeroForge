cmake_minimum_required(VERSION 3.21)
project(Tiercel VERSION 0.1.0 LANGUAGES CXX)

# ──────────────────────────────────────────────────────────────────────────
# Project options
# ──────────────────────────────────────────────────────────────────────────

option(TIERCEL_WITH_DJI "Enable DJI SDK integration" OFF)
option(TIERCEL_WITH_IMGUI "Enable ImGui HUD" ON)
option(TIERCEL_ENABLE_SANITIZERS "Enable AddressSanitizer and UBSan (Debug only)" OFF)
option(TIERCEL_BUILD_TESTS "Build unit tests" ON)
option(TIERCEL_BUILD_APPS "Build applications" ON)

# ──────────────────────────────────────────────────────────────────────────
# C++ standard
# ──────────────────────────────────────────────────────────────────────────

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Export compile commands for clangd/clang-tidy
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ──────────────────────────────────────────────────────────────────────────
# CMake modules
# ──────────────────────────────────────────────────────────────────────────

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# ──────────────────────────────────────────────────────────────────────────
# Compiler warnings
# ──────────────────────────────────────────────────────────────────────────

if(MSVC)
  add_compile_options(/W4 /WX)
  # Disable specific warnings that are too noisy
  add_compile_options(/wd4127) # conditional expression is constant
  add_compile_options(/utf-8)  # UTF-8 source and execution
else()
  add_compile_options(-Wall -Wextra -Werror -pedantic)
  add_compile_options(-Wno-unused-parameter)
endif()

# ──────────────────────────────────────────────────────────────────────────
# Sanitizers (Debug builds only)
# ──────────────────────────────────────────────────────────────────────────

if(TIERCEL_ENABLE_SANITIZERS AND CMAKE_BUILD_TYPE STREQUAL "Debug")
  if(NOT MSVC)
    add_compile_options(-fsanitize=address -fsanitize=undefined -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address -fsanitize=undefined)
    message(STATUS "Sanitizers enabled: AddressSanitizer and UBSan")
  else()
    message(WARNING "Sanitizers not supported on MSVC")
  endif()
endif()

# ──────────────────────────────────────────────────────────────────────────
# Dependencies
# ──────────────────────────────────────────────────────────────────────────

# Only modules from the main OpenCV repository are used (no opencv_contrib).
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio video features2d objdetect dnn)
find_package(Eigen3 REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(msgpack-cxx REQUIRED)

if(TIERCEL_WITH_IMGUI)
  find_package(imgui REQUIRED)
  find_package(glfw3 REQUIRED)
  find_package(OpenGL REQUIRED)
endif()

if(TIERCEL_BUILD_TESTS)
  find_package(Catch2 3 REQUIRED)
  include(CTest)
  enable_testing()
endif()

# ──────────────────────────────────────────────────────────────────────────
# Core library
# ──────────────────────────────────────────────────────────────────────────

add_library(tc_core STATIC
  # Core
  src/core/frame_pool.cpp
  src/core/timing.cpp
  src/core/sha256.cpp

  # Math
  src/math/pid.cpp
  src/math/kalman.cpp
  src/math/frames.cpp
  src/math/assignment.cpp

  # Config
  src/config/loader.cpp

  # IO
  src/io/webcam_capture.cpp
  src/io/recording.cpp

  # Evaluation
  src/eval/evaluation.cpp
  src/eval/evaluation_multi.cpp

  # Mock drone
  src/dji/mock_drone.cpp
)

target_include_directories(tc_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(tc_core
  PUBLIC
    opencv_core
    opencv_imgproc
    opencv_videoio
    Eigen3::Eigen
    fmt::fmt
    spdlog::spdlog
    yaml-cpp::yaml-cpp
  PRIVATE
    nlohmann_json::nlohmann_json
)

target_compile_definitions(tc_core
  PUBLIC
    $<$<BOOL:${TIERCEL_WITH_DJI}>:TIERCEL_WITH_DJI>
    $<$<BOOL:${TIERCEL_WITH_IMGUI}>:TIERCEL_WITH_IMGUI>
    TIERCEL_VERSION="${PROJECT_VERSION}"
)

# ──────────────────────────────────────────────────────────────────────────
# UI library (optional, if ImGui enabled)
# ──────────────────────────────────────────────────────────────────────────

if(TIERCEL_WITH_IMGUI)
  add_library(tc_ui STATIC
    src/ui/hud.cpp
  )

  target_include_directories(tc_ui
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
  )

  target_link_libraries(tc_ui
    PUBLIC
      tc_core
      imgui::imgui
      glfw
      OpenGL::GL
  )

  # Silence OpenGL deprecation warnings on macOS
  if(APPLE)
    target_compile_definitions(tc_ui PRIVATE GL_SILENCE_DEPRECATION)
  endif()
endif()

# ──────────────────────────────────────────────────────────────────────────
# Vision library (detectors)
# ──────────────────────────────────────────────────────────────────────────

add_library(tc_vision STATIC
  src/vision/detector_colorball.cpp
  src/vision/detector_aruco.cpp
  src/vision/detector_person_yolox.cpp
)

target_include_directories(tc_vision
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(tc_vision
  PUBLIC
    tc_core
    opencv_imgproc
    opencv_objdetect
    opencv_dnn
)

# ──────────────────────────────────────────────────────────────────────────
# Tracking library
# ──────────────────────────────────────────────────────────────────────────

add_library(tc_tracking STATIC
  src/tracking/kalman_tracker.cpp
  src/tracking/template_tracker.cpp
  src/tracking/vit_tracker.cpp
  src/tracking/pytracking_iface.cpp
  src/tracking/norfair_tracker.cpp
  src/tracking/bytetrack_tracker.cpp
  src/ipc/socket_client.cpp
  src/ipc/msgpack_serializer.cpp
)

target_include_directories(tc_tracking
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(tc_tracking
  PUBLIC
    tc_core
    opencv_imgproc
    opencv_imgcodecs
    opencv_video
    opencv_features2d
    msgpack-cxx
  PRIVATE
    nlohmann_json::nlohmann_json
)

# ──────────────────────────────────────────────────────────────────────────
# Estimation library
# ──────────────────────────────────────────────────────────────────────────

add_library(tc_estimate STATIC
  src/estimate/estimator_size_based.cpp
  src/estimate/estimator_ground_plane.cpp
)

target_include_directories(tc_estimate
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(tc_estimate
  PUBLIC
    tc_core
)

# ──────────────────────────────────────────────────────────────────────────
# Control library
# ──────────────────────────────────────────────────────────────────────────

add_library(tc_control STATIC
  src/control/controller_pid_velocity.cpp
  src/safety/safety_gate.cpp
)

target_include_directories(tc_control
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(tc_control
  PUBLIC
    tc_core
)

# ──────────────────────────────────────────────────────────────────────────
# Perception library (pose, owner lock, people count, gestures)
# ──────────────────────────────────────────────────────────────────────────

add_library(tc_perception STATIC
  src/perception/perception.cpp
  src/perception/perception_log.cpp
  src/perception/pose_dnn.cpp
  src/perception/owner_aruco.cpp
  src/perception/people_counter.cpp
  src/perception/gesture_arm.cpp
  src/perception/taught_features.cpp
  src/perception/taught_teach.cpp
  src/perception/taught_store.cpp
  src/perception/taught_schedule.cpp
  src/perception/taught_measure.cpp
  src/perception/taught_live.cpp
  src/perception/taught_overlay.cpp
  src/perception/gesture_taught.cpp
  src/perception/keypoint_replay.cpp
)

target_include_directories(tc_perception
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(tc_perception
  PUBLIC
    tc_core
    tc_vision
  PRIVATE
    nlohmann_json::nlohmann_json
)

# Gestures and voice produce intents, and intents are not connected to control. What
# guarantees that is the code: perception is never handed a drone, a gate or a pipeline.
# The two checks below only catch the obvious ways of undoing it (they are tripwires, not
# proof: every library here is static and shares one include directory).
get_target_property(_af_perception_links tc_perception LINK_LIBRARIES)
foreach(_forbidden tc_control tc_pipeline)
  if(_forbidden IN_LIST _af_perception_links)
    message(FATAL_ERROR "tc_perception must not link ${_forbidden} (intents stay separate from control)")
  endif()
endforeach()
file(GLOB _af_perception_sources CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/src/perception/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/src/perception/*.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/include/tiercel/perception.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/include/tiercel/taught_gestures.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/include/tiercel/taught_schedule.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/include/tiercel/taught_measure.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/include/tiercel/taught_live.hpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/include/tiercel/taught_overlay.hpp")
foreach(_source IN LISTS _af_perception_sources)
  file(STRINGS "${_source}" _forbidden_includes
    REGEX "#[ ]*include.*(safety|dji_iface|pipeline)[.]hpp")
  if(_forbidden_includes)
    message(FATAL_ERROR
      "${_source} includes a control, drone or pipeline header (${_forbidden_includes}). "
      "Perception must stay separate from control.")
  endif()
endforeach()

# ──────────────────────────────────────────────────────────────────────────
# Pipeline library (builds the module chain from a config)
# ──────────────────────────────────────────────────────────────────────────

add_library(tc_pipeline STATIC
  src/pipeline/pipeline.cpp
)

target_include_directories(tc_pipeline
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(tc_pipeline
  PUBLIC
    tc_core
    tc_vision
    tc_tracking
    tc_estimate
    tc_control
)

# ──────────────────────────────────────────────────────────────────────────
# DJI library (optional, gated by build flag)
# ──────────────────────────────────────────────────────────────────────────

if(TIERCEL_WITH_DJI)
  message(FATAL_ERROR
    "TIERCEL_WITH_DJI=ON is not available: there is no desktop DJI backend in this "
    "repository (src/dji/dji_sdk_wrapper.cpp does not exist). The DJI Mini 2 is reached "
    "through the iOS bridge described in docs/HARDWARE_COMPATIBILITY.md.")
  add_library(tc_dji STATIC
    src/dji/dji_sdk_wrapper.cpp
  )

  target_include_directories(tc_dji
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
  )

  target_link_libraries(tc_dji
    PUBLIC
      tc_core
      # TODO: Add DJI SDK link when available
  )
endif()

# ──────────────────────────────────────────────────────────────────────────
# Applications
# ──────────────────────────────────────────────────────────────────────────

if(TIERCEL_BUILD_APPS)
  add_subdirectory(apps)
endif()

# ──────────────────────────────────────────────────────────────────────────
# Tests
# ──────────────────────────────────────────────────────────────────────────

if(TIERCEL_BUILD_TESTS)
  add_subdirectory(tests)
endif()

# ──────────────────────────────────────────────────────────────────────────
# Installation
# ──────────────────────────────────────────────────────────────────────────

include(GNUInstallDirs)

install(TARGETS tc_core tc_vision tc_tracking tc_estimate tc_control tc_pipeline tc_perception
  EXPORT TiercelTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

if(TIERCEL_WITH_IMGUI)
  install(TARGETS tc_ui
    EXPORT TiercelTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  )
endif()

install(DIRECTORY include/tiercel
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

# ──────────────────────────────────────────────────────────────────────────
# Status summary
# ──────────────────────────────────────────────────────────────────────────

message(STATUS "")
message(STATUS "╔════════════════════════════════════════════════════════╗")
message(STATUS "║           Tiercel ${PROJECT_VERSION} Configuration           ║")
message(STATUS "╚════════════════════════════════════════════════════════╝")
message(STATUS "Build type:        ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ standard:      C++${CMAKE_CXX_STANDARD}")
message(STATUS "Install prefix:    ${CMAKE_INSTALL_PREFIX}")
message(STATUS "")
message(STATUS "Options:")
message(STATUS "  DJI SDK:         ${TIERCEL_WITH_DJI}")
message(STATUS "  ImGui HUD:       ${TIERCEL_WITH_IMGUI}")
message(STATUS "  Sanitizers:      ${TIERCEL_ENABLE_SANITIZERS}")
message(STATUS "  Build tests:     ${TIERCEL_BUILD_TESTS}")
message(STATUS "  Build apps:      ${TIERCEL_BUILD_APPS}")
message(STATUS "")
message(STATUS "Dependencies:")
message(STATUS "  OpenCV:          ${OpenCV_VERSION}")
message(STATUS "  Eigen3:          ${Eigen3_VERSION}")
message(STATUS "  fmt:             ${fmt_VERSION}")
message(STATUS "  spdlog:          ${spdlog_VERSION}")
message(STATUS "  yaml-cpp:        ${yaml-cpp_VERSION}")
if(TIERCEL_WITH_IMGUI)
  message(STATUS "  imgui:           found")
  message(STATUS "  glfw3:           found")
endif()
message(STATUS "")
