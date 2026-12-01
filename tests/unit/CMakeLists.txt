# ──────────────────────────────────────────────────────────────────────────
# Unit Tests
# ──────────────────────────────────────────────────────────────────────────

function(tc_add_unit_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE tc_pipeline tc_perception Catch2::Catch2WithMain)
  catch_discover_tests(${name})
endfunction()

tc_add_unit_test(test_ring_buffer)
tc_add_unit_test(test_pid)
tc_add_unit_test(test_kalman)
tc_add_unit_test(test_estimators)
tc_add_unit_test(test_control_sim)
tc_add_unit_test(test_safety_gate)
tc_add_unit_test(test_config)

tc_add_unit_test(test_norfair)
tc_add_unit_test(test_recording)
tc_add_unit_test(test_evaluation)
tc_add_unit_test(test_sha256)
tc_add_unit_test(test_assignment)
tc_add_unit_test(test_perception)
tc_add_unit_test(test_evaluation_multi)
tc_add_unit_test(test_bytetrack)
tc_add_unit_test(test_owner_aruco)

tc_add_unit_test(test_people_counter)
# This test drives the core class directly, and its header is internal (under src/)
target_include_directories(test_people_counter PRIVATE ${CMAKE_SOURCE_DIR}/src/perception)

# Arm gestures and keypoint replay. The tests drive the classifier in src/perception directly.
tc_add_unit_test(test_gesture_arm)
target_include_directories(test_gesture_arm PRIVATE ${CMAKE_SOURCE_DIR}/src)
tc_add_unit_test(test_keypoint_replay)
target_include_directories(test_keypoint_replay PRIVATE ${CMAKE_SOURCE_DIR}/src)

# Taught gestures (B9). Each file belongs to one milestone; see plans/stage-b9-taught-gestures.md.
tc_add_unit_test(test_taught_features)
target_include_directories(test_taught_features PRIVATE ${CMAKE_SOURCE_DIR}/src)
tc_add_unit_test(test_taught_teach)
tc_add_unit_test(test_taught_schedule)
target_link_libraries(test_taught_schedule PRIVATE nlohmann_json::nlohmann_json)
# The windowed teaching (B9.7): what a run measures, the logic behind the keys, and the drawing
tc_add_unit_test(test_taught_measure)
tc_add_unit_test(test_taught_live)
tc_add_unit_test(test_taught_overlay)
# Only for the hidden test that writes pictures of the overlay as PNG files
target_link_libraries(test_taught_overlay PRIVATE opencv_imgcodecs)
tc_add_unit_test(test_taught_store)
# Reads the fixtures in tests/data/taught and edits them with nlohmann to make malformed files
target_link_libraries(test_taught_store PRIVATE nlohmann_json::nlohmann_json)
target_compile_definitions(test_taught_store PRIVATE TC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
# The temporary file of a save is created by an internal function (src/perception/taught_internal.hpp)
target_include_directories(test_taught_store PRIVATE ${CMAKE_SOURCE_DIR}/src)
tc_add_unit_test(test_gesture_taught)
target_include_directories(test_gesture_taught PRIVATE ${CMAKE_SOURCE_DIR}/src)

# Person detector. Not added through tc_add_unit_test: its discovered tests need
# properties. Model and still images are found from the source directory. CI fetches every
# model before the build (.github/workflows/ci.yml), so there a missing model is a failure,
# not a skip.
add_executable(test_person_detector test_person_detector.cpp)
target_link_libraries(test_person_detector PRIVATE tc_pipeline opencv_imgcodecs nlohmann_json::nlohmann_json
                                           Catch2::Catch2WithMain)
target_include_directories(test_person_detector PRIVATE "${CMAKE_SOURCE_DIR}/src/vision")
target_compile_definitions(test_person_detector PRIVATE TC_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
catch_discover_tests(test_person_detector PROPERTIES ENVIRONMENT "TIERCEL_REQUIRE_MODELS=1")

# Pose. Reads models/ and tests/data/pose/ from the source tree. The MediaPipe model has a
# manifest, so tools/fetch_models.cmake fetches it in CI and its tests must not skip there;
# the RTMPose model has no manifest (zip only) and its test skips when absent.
add_executable(test_pose test_pose.cpp)
target_link_libraries(test_pose PRIVATE tc_perception nlohmann_json::nlohmann_json opencv_imgcodecs
                                        Catch2::Catch2WithMain)
target_compile_definitions(test_pose PRIVATE TC_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
catch_discover_tests(test_pose PROPERTIES ENVIRONMENT "TIERCEL_REQUIRE_MODELS=1")
