# ──────────────────────────────────────────────────────────────────────────
# Integration Tests
# ──────────────────────────────────────────────────────────────────────────

add_executable(test_detector_colorball test_detector_colorball.cpp)
target_link_libraries(test_detector_colorball PRIVATE af_pipeline Catch2::Catch2WithMain)
catch_discover_tests(test_detector_colorball)

add_executable(test_tracking_pipeline test_tracking_pipeline.cpp)
target_link_libraries(test_tracking_pipeline PRIVATE af_pipeline Catch2::Catch2WithMain)
catch_discover_tests(test_tracking_pipeline)

# ──────────────────────────────────────────────────────────────────────────
# Headless smoke tests of the real application (no window, no camera)
# ──────────────────────────────────────────────────────────────────────────

add_executable(af_make_fixture ../tools/make_fixture.cpp)
target_link_libraries(af_make_fixture PRIVATE af_core)

if(AEROFORGE_BUILD_APPS)
  set(AF_FIXTURE_VIDEO "${CMAKE_CURRENT_BINARY_DIR}/synthetic_tracking.avi")
  set(AF_CONFIG_DIR "${CMAKE_SOURCE_DIR}/configs")

  set(AF_FIXTURE_TRUTH "${CMAKE_CURRENT_BINARY_DIR}/synthetic_tracking_truth.jsonl")
  set(AF_FIXTURE_RECORDING "${CMAKE_CURRENT_BINARY_DIR}/synthetic_recording")

  add_test(NAME smoke.make_fixture
    COMMAND af_make_fixture "${AF_FIXTURE_VIDEO}" 90 "${AF_FIXTURE_TRUTH}")
  set_tests_properties(smoke.make_fixture PROPERTIES FIXTURES_SETUP af_video)

  # Replays the synthetic clip and follows the target selected with --roi
  # (the target starts at x=100, y=120 and is 64 px square, see tests/support/synthetic.hpp)
  add_test(NAME smoke.headless_replay
    COMMAND aeroforge-track --headless
            --config "${AF_CONFIG_DIR}/track_interactive.yml"
            --input "${AF_FIXTURE_VIDEO}" --roi 100,120,64,64)
  set_tests_properties(smoke.headless_replay PROPERTIES
    FIXTURES_REQUIRED af_video
    PASS_REGULAR_EXPRESSION "\"frames\": 90[^}]*\"frames_fresh_target\": (89|90)"
    TIMEOUT 120)

  # Record a run, replay the recording with its own target selection, and score the
  # tracker against the fixture's exact ground truth. A tracker regression fails here.
  add_test(NAME smoke.record_clean
    COMMAND "${CMAKE_COMMAND}" -E rm -rf "${AF_FIXTURE_RECORDING}")
  set_tests_properties(smoke.record_clean PROPERTIES FIXTURES_SETUP af_recording_clean)

  add_test(NAME smoke.record
    COMMAND aeroforge-track --headless
            --config "${AF_CONFIG_DIR}/track_interactive.yml"
            --input "${AF_FIXTURE_VIDEO}" --roi 100,120,64,64
            --record "${AF_FIXTURE_RECORDING}")
  set_tests_properties(smoke.record PROPERTIES
    FIXTURES_REQUIRED "af_video;af_recording_clean" FIXTURES_SETUP af_recording TIMEOUT 120)

  add_test(NAME smoke.replay_and_score
    COMMAND aeroforge-track --headless
            --config "${AF_CONFIG_DIR}/track_interactive.yml"
            --input "${AF_FIXTURE_RECORDING}" --replay-events
            --eval "${AF_FIXTURE_TRUTH}" --eval-min-auc 0.80)
  set_tests_properties(smoke.replay_and_score PROPERTIES
    FIXTURES_REQUIRED "af_video;af_recording" TIMEOUT 120)
  # Measured on Windows x64 (OpenCV 4.11): success AUC 0.868 for the template tracker and
  # 0.784 for the learned one, the same on repeated runs. The thresholds leave a margin.

  # The learned tracker on the same recording. Its model path is relative to the
  # repository root.
  add_test(NAME smoke.replay_and_score_vit
    COMMAND aeroforge-track --headless
            --config "${AF_CONFIG_DIR}/track_vit.yml"
            --input "${AF_FIXTURE_RECORDING}" --replay-events
            --eval "${AF_FIXTURE_TRUTH}" --eval-min-auc 0.70
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
  set_tests_properties(smoke.replay_and_score_vit PROPERTIES
    FIXTURES_REQUIRED "af_video;af_recording" TIMEOUT 120)

  # The score gate itself must be able to fail: no tracker reaches a success AUC of 1.0.
  # Matching the message (not just a non-zero exit) keeps a crash from passing this test.
  add_test(NAME smoke.score_gate_fails
    COMMAND aeroforge-track --headless
            --config "${AF_CONFIG_DIR}/track_interactive.yml"
            --input "${AF_FIXTURE_RECORDING}" --replay-events
            --eval "${AF_FIXTURE_TRUTH}" --eval-min-auc 1.0)
  set_tests_properties(smoke.score_gate_fails PROPERTIES
    FIXTURES_REQUIRED "af_video;af_recording"
    PASS_REGULAR_EXPRESSION "is below the required" TIMEOUT 120)

  # A minimum score without ground truth is a usage error, not a silent pass
  add_test(NAME smoke.min_auc_needs_eval
    COMMAND aeroforge-track --headless
            --config "${AF_CONFIG_DIR}/track_interactive.yml"
            --input "${AF_FIXTURE_VIDEO}" --eval-min-auc 0.5)
  set_tests_properties(smoke.min_auc_needs_eval PROPERTIES
    FIXTURES_REQUIRED af_video PASS_REGULAR_EXPRESSION "needs --eval" TIMEOUT 60)

  add_test(NAME smoke.help COMMAND aeroforge-track --help)
  set_tests_properties(smoke.help PROPERTIES PASS_REGULAR_EXPRESSION "--headless")

  # Failure paths must exit non-zero with a message, never crash or hang
  add_test(NAME smoke.missing_config
    COMMAND aeroforge-track --headless --config does_not_exist.yml)
  add_test(NAME smoke.missing_video
    COMMAND aeroforge-track --headless
            --config "${AF_CONFIG_DIR}/track_interactive.yml" --input does_not_exist.avi)
  add_test(NAME smoke.bad_argument COMMAND aeroforge-track --no-such-flag)
  set_tests_properties(smoke.missing_config smoke.missing_video smoke.bad_argument PROPERTIES
    WILL_FAIL TRUE TIMEOUT 60)
endif()
