# ──────────────────────────────────────────────────────────────────────────
# Unit Tests
# ──────────────────────────────────────────────────────────────────────────

function(af_add_unit_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE af_pipeline af_perception Catch2::Catch2WithMain)
  catch_discover_tests(${name})
endfunction()

af_add_unit_test(test_ring_buffer)
af_add_unit_test(test_pid)
af_add_unit_test(test_kalman)
af_add_unit_test(test_estimators)
af_add_unit_test(test_control_sim)
af_add_unit_test(test_safety_gate)
af_add_unit_test(test_config)

af_add_unit_test(test_norfair)
af_add_unit_test(test_recording)
af_add_unit_test(test_evaluation)
af_add_unit_test(test_sha256)
af_add_unit_test(test_assignment)
af_add_unit_test(test_perception)
af_add_unit_test(test_evaluation_multi)
af_add_unit_test(test_bytetrack)
af_add_unit_test(test_owner_aruco)

af_add_unit_test(test_people_counter)
# This test drives the core class directly, and its header is internal (under src/)
target_include_directories(test_people_counter PRIVATE ${CMAKE_SOURCE_DIR}/src/perception)

# Arm gestures and keypoint replay. The tests drive the classifier in src/perception directly.
af_add_unit_test(test_gesture_arm)
target_include_directories(test_gesture_arm PRIVATE ${CMAKE_SOURCE_DIR}/src)
af_add_unit_test(test_keypoint_replay)
target_include_directories(test_keypoint_replay PRIVATE ${CMAKE_SOURCE_DIR}/src)

# Person detector. Not added through af_add_unit_test: its discovered tests need
# properties. Model and still images are found from the source directory. CI fetches every
# model before the build (.github/workflows/ci.yml), so there a missing model is a failure,
# not a skip.
add_executable(test_person_detector test_person_detector.cpp)
target_link_libraries(test_person_detector PRIVATE af_pipeline opencv_imgcodecs nlohmann_json::nlohmann_json
                                           Catch2::Catch2WithMain)
target_include_directories(test_person_detector PRIVATE "${CMAKE_SOURCE_DIR}/src/vision")
target_compile_definitions(test_person_detector PRIVATE AF_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
catch_discover_tests(test_person_detector PROPERTIES ENVIRONMENT "AEROFORGE_REQUIRE_MODELS=1")

# Pose. Reads models/ and tests/data/pose/ from the source tree. The MediaPipe model has a
# manifest, so tools/fetch_models.cmake fetches it in CI and its tests must not skip there;
# the RTMPose model has no manifest (zip only) and its test skips when absent.
add_executable(test_pose test_pose.cpp)
target_link_libraries(test_pose PRIVATE af_perception nlohmann_json::nlohmann_json opencv_imgcodecs
                                        Catch2::Catch2WithMain)
target_compile_definitions(test_pose PRIVATE AF_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
catch_discover_tests(test_pose PROPERTIES ENVIRONMENT "AEROFORGE_REQUIRE_MODELS=1")
