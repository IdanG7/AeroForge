# ──────────────────────────────────────────────────────────────────────────
# Integration Tests
# ──────────────────────────────────────────────────────────────────────────

add_executable(test_detector_colorball test_detector_colorball.cpp)
target_link_libraries(test_detector_colorball PRIVATE tc_pipeline Catch2::Catch2WithMain)
catch_discover_tests(test_detector_colorball)

add_executable(test_tracking_pipeline test_tracking_pipeline.cpp)
target_link_libraries(test_tracking_pipeline PRIVATE tc_pipeline Catch2::Catch2WithMain)
catch_discover_tests(test_tracking_pipeline)

# ──────────────────────────────────────────────────────────────────────────
# Headless smoke tests of the real application (no window, no camera)
# ──────────────────────────────────────────────────────────────────────────

# Every model named by a manifest in models/ is present and has the expected SHA-256.
# Never downloads: run `cmake -P tools/fetch_models.cmake` to get missing files.
add_test(NAME models.present_and_verified
  COMMAND "${CMAKE_COMMAND}" -DCHECK_ONLY=ON -P "${CMAKE_SOURCE_DIR}/tools/fetch_models.cmake")
set_tests_properties(models.present_and_verified PROPERTIES TIMEOUT 60)

add_executable(tc_make_fixture ../tools/make_fixture.cpp)
target_link_libraries(tc_make_fixture PRIVATE tc_core)

if(TIERCEL_BUILD_APPS)
  set(TC_FIXTURE_VIDEO "${CMAKE_CURRENT_BINARY_DIR}/synthetic_tracking.avi")
  set(TC_CONFIG_DIR "${CMAKE_SOURCE_DIR}/configs")

  set(TC_FIXTURE_TRUTH "${CMAKE_CURRENT_BINARY_DIR}/synthetic_tracking_truth.jsonl")
  set(TC_FIXTURE_RECORDING "${CMAKE_CURRENT_BINARY_DIR}/synthetic_recording")

  add_test(NAME smoke.make_fixture
    COMMAND tc_make_fixture "${TC_FIXTURE_VIDEO}" 90 "${TC_FIXTURE_TRUTH}")
  set_tests_properties(smoke.make_fixture PROPERTIES FIXTURES_SETUP tc_video)

  # Replays the synthetic clip and follows the target selected with --roi
  # (the target starts at x=100, y=120 and is 64 px square, see tests/support/synthetic.hpp)
  add_test(NAME smoke.headless_replay
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64)
  set_tests_properties(smoke.headless_replay PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "\"frames\": 90[^}]*\"frames_fresh_target\": (89|90)"
    TIMEOUT 120)

  # Record a run, replay the recording with its own target selection, and score the
  # tracker against the fixture's exact ground truth. A tracker regression fails here.
  add_test(NAME smoke.record_clean
    COMMAND "${CMAKE_COMMAND}" -E rm -rf "${TC_FIXTURE_RECORDING}")
  set_tests_properties(smoke.record_clean PROPERTIES FIXTURES_SETUP tc_recording_clean)

  add_test(NAME smoke.record
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --record "${TC_FIXTURE_RECORDING}")
  set_tests_properties(smoke.record PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_recording_clean" FIXTURES_SETUP tc_recording TIMEOUT 120)

  add_test(NAME smoke.replay_and_score
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_RECORDING}" --replay-events
            --eval "${TC_FIXTURE_TRUTH}" --eval-min-auc 0.80)
  set_tests_properties(smoke.replay_and_score PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_recording" TIMEOUT 120)
  # Measured on Windows x64 (OpenCV 4.11): success AUC 0.868 for the template tracker and
  # 0.784 for the learned one, the same on repeated runs. The thresholds leave a margin.

  # The learned tracker on the same recording. Its model path is relative to the
  # repository root.
  add_test(NAME smoke.replay_and_score_vit
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_vit.yml"
            --input "${TC_FIXTURE_RECORDING}" --replay-events
            --eval "${TC_FIXTURE_TRUTH}" --eval-min-auc 0.70
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
  set_tests_properties(smoke.replay_and_score_vit PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_recording" TIMEOUT 120)

  # The score gate itself must be able to fail: no tracker reaches a success AUC of 1.0.
  # Matching the message (not just a non-zero exit) keeps a crash from passing this test.
  add_test(NAME smoke.score_gate_fails
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_RECORDING}" --replay-events
            --eval "${TC_FIXTURE_TRUTH}" --eval-min-auc 1.0)
  set_tests_properties(smoke.score_gate_fails PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_recording"
    PASS_REGULAR_EXPRESSION "is below the required" TIMEOUT 120)

  # A minimum score without ground truth is a usage error, not a silent pass
  add_test(NAME smoke.min_auc_needs_eval
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --eval-min-auc 0.5)
  set_tests_properties(smoke.min_auc_needs_eval PROPERTIES
    FIXTURES_REQUIRED tc_video PASS_REGULAR_EXPRESSION "needs --eval" TIMEOUT 60)

  # A config that asks for gestures and has a controller is refused before anything runs
  add_test(NAME smoke.intents_never_with_controller
    COMMAND tiercel-track --headless
            --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/gesture_with_controller.yml"
            --input "${TC_FIXTURE_VIDEO}")
  set_tests_properties(smoke.intents_never_with_controller PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "produces intents and the pipeline has a controller" TIMEOUT 60)

  # An empty perception list is the same as none: the run and its report are unchanged
  add_test(NAME smoke.empty_perception_list
    COMMAND tiercel-track --headless
            --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/empty_perception.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64)
  set_tests_properties(smoke.empty_perception_list PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "\"frames\": 90[^}]*\"frames_fresh_target\": (89|90)"
    FAIL_REGULAR_EXPRESSION "\"perception\"" TIMEOUT 120)

  # The whole people chain (detector, tracker, owner lock, pose, count, gestures) is built
  # from the shipped config and run on the synthetic clip. The clip has no people in it:
  # this proves the chain constructs, runs and reports, not that it finds anyone. Needs the
  # model files (cmake -P tools/fetch_models.cmake).
  add_test(NAME smoke.people_chain_runs
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_people.yml"
            --input "${TC_FIXTURE_VIDEO}" --max-frames 20
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
  set_tests_properties(smoke.people_chain_runs PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "\"perception\": {\"modules\": \\[\"owner_aruco\", \"pose_rtmpose\", \"people_count\", \"gesture_arm\"\\], \"intents\": 0, \"intents_to_control\": 0}"
    TIMEOUT 180)

  # Recording a run that looks for people needs the consent flag; the refusal comes before
  # anything is opened or written
  add_test(NAME smoke.recording_people_needs_consent
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_people.yml"
            --input "${TC_FIXTURE_VIDEO}" --max-frames 5
            --record "${CMAKE_CURRENT_BINARY_DIR}/people_recording_refused"
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
  set_tests_properties(smoke.recording_people_needs_consent PROPERTIES
    FIXTURES_REQUIRED tc_video PASS_REGULAR_EXPRESSION "needs --record-consent" TIMEOUT 60)

  # With the flag, the recording notes the consent in its meta.json
  set(TC_PEOPLE_RECORDING "${CMAKE_CURRENT_BINARY_DIR}/people_recording_consented")
  add_test(NAME smoke.recording_people_clean
    COMMAND "${CMAKE_COMMAND}" -E rm -rf "${TC_PEOPLE_RECORDING}")
  set_tests_properties(smoke.recording_people_clean PROPERTIES
    FIXTURES_SETUP tc_people_recording_clean)

  add_test(NAME smoke.recording_people_consented
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_people.yml"
            --input "${TC_FIXTURE_VIDEO}" --max-frames 5
            --record "${TC_PEOPLE_RECORDING}" --record-consent
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
  set_tests_properties(smoke.recording_people_consented PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_people_recording_clean"
    FIXTURES_SETUP tc_people_recording TIMEOUT 180)

  add_test(NAME smoke.recording_people_consent_noted
    COMMAND "${CMAKE_COMMAND}" -E cat "${TC_PEOPLE_RECORDING}/meta.json")
  set_tests_properties(smoke.recording_people_consent_noted PROPERTIES
    FIXTURES_REQUIRED tc_people_recording
    PASS_REGULAR_EXPRESSION "\"people_consent\": true" TIMEOUT 30)

  add_test(NAME smoke.help COMMAND tiercel-track --help)
  set_tests_properties(smoke.help PROPERTIES PASS_REGULAR_EXPRESSION "--headless")

  # Failure paths must exit non-zero with a message, never crash or hang
  add_test(NAME smoke.missing_config
    COMMAND tiercel-track --headless --config does_not_exist.yml)
  add_test(NAME smoke.missing_video
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml" --input does_not_exist.avi)
  add_test(NAME smoke.bad_argument COMMAND tiercel-track --no-such-flag)
  set_tests_properties(smoke.missing_config smoke.missing_video smoke.bad_argument PROPERTIES
    WILL_FAIL TRUE TIMEOUT 60)
endif()

# ──────────────────────────────────────────────────────────────────────────
# Multi-person and gesture scoring, and metric gates (stage B, milestone B1)
# ──────────────────────────────────────────────────────────────────────────

add_executable(tc_make_people_truth ../tools/make_people_truth.cpp)
target_link_libraries(tc_make_people_truth PRIVATE tc_core)

if(TIERCEL_BUILD_APPS)
  set(TC_FIXTURE_PEOPLE "${CMAKE_CURRENT_BINARY_DIR}/synthetic_people_truth.jsonl")
  set(TC_DATA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/data")

  # The fixture's single-target truth in the people format (target = person 1 = owner)
  add_test(NAME smoke.make_people_truth
    COMMAND tc_make_people_truth "${TC_FIXTURE_TRUTH}" "${TC_FIXTURE_PEOPLE}")
  set_tests_properties(smoke.make_people_truth PROPERTIES
    FIXTURES_REQUIRED tc_video FIXTURES_SETUP tc_people_truth)

  # A gate on a metric of the single-target score that the tracker meets (measured AUC 0.868)
  add_test(NAME smoke.gate_passes
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_RECORDING}" --replay-events
            --eval "${TC_FIXTURE_TRUTH}"
            --gate success_auc>=0.80 --gate losses<=5)
  set_tests_properties(smoke.gate_passes PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_recording"
    FAIL_REGULAR_EXPRESSION "gate failed" TIMEOUT 120)

  # A gate that no tracker meets must fail with its message (not just a non-zero exit)
  add_test(NAME smoke.gate_fails
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_RECORDING}" --replay-events
            --eval "${TC_FIXTURE_TRUTH}"
            --gate success_auc>=0.99)
  set_tests_properties(smoke.gate_fails PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_recording"
    PASS_REGULAR_EXPRESSION "gate failed: success_auc = 0\\.[0-9]+, required >= 0\\.99" TIMEOUT 120)

  # A metric name that no active evaluation has is a usage error, not a pass
  add_test(NAME smoke.gate_unknown_metric
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --eval "${TC_FIXTURE_TRUTH}"
            --gate no_such_metric>=1)
  set_tests_properties(smoke.gate_unknown_metric PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "unknown metric 'no_such_metric'"
    FAIL_REGULAR_EXPRESSION "\"frames\"" TIMEOUT 60)

  # A metric of another evaluation is unknown too when that evaluation is not on
  add_test(NAME smoke.gate_metric_of_inactive_evaluation
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --eval "${TC_FIXTURE_TRUTH}"
            --gate id_switches<=0)
  set_tests_properties(smoke.gate_metric_of_inactive_evaluation PROPERTIES
    FIXTURES_REQUIRED tc_video PASS_REGULAR_EXPRESSION "unknown metric 'id_switches'" TIMEOUT 60)

  add_test(NAME smoke.gate_needs_an_evaluation
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --gate success_auc>=0.5)
  set_tests_properties(smoke.gate_needs_an_evaluation PROPERTIES
    FIXTURES_REQUIRED tc_video PASS_REGULAR_EXPRESSION "--gate needs --eval" TIMEOUT 60)

  add_test(NAME smoke.gate_bad_syntax
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}"
            --eval "${TC_FIXTURE_TRUTH}" --gate success_auc=0.5)
  set_tests_properties(smoke.gate_bad_syntax PROPERTIES
    FIXTURES_REQUIRED tc_video PASS_REGULAR_EXPRESSION "--gate must be" TIMEOUT 60)

  # Single-target scoring of a multi-person tracker would score an arbitrary person. The
  # refusal must be ours, reached before the (not yet implemented) tracker is built.
  add_test(NAME smoke.eval_refuses_multi_person_tracker
    COMMAND tiercel-track --headless
            --config "${TC_DATA_DIR}/multi_person_tracker.yml"
            --input "${TC_FIXTURE_VIDEO}"
            --eval "${TC_FIXTURE_TRUTH}")
  set_tests_properties(smoke.eval_refuses_multi_person_tracker PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "multi-person tracker 'bytetrack'"
    FAIL_REGULAR_EXPRESSION "not implemented yet" TIMEOUT 60)

  # People scoring through the whole application: one person who is also the owner
  add_test(NAME smoke.eval_people
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --eval-people "${TC_FIXTURE_PEOPLE}"
            --gate recall>=0.80 --gate precision>=0.80 --gate id_switches<=0)
  set_tests_properties(smoke.eval_people PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_people_truth"
    PASS_REGULAR_EXPRESSION "\"evaluation_people\": \\{\"frames\": 90"
    FAIL_REGULAR_EXPRESSION "gate failed" TIMEOUT 120)

  add_test(NAME smoke.eval_people_gate_fails
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --eval-people "${TC_FIXTURE_PEOPLE}"
            --gate true_positives<=0)
  set_tests_properties(smoke.eval_people_gate_fails PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_people_truth"
    PASS_REGULAR_EXPRESSION "gate failed: true_positives = [0-9]+, required <= 0" TIMEOUT 120)

  # No count module is configured, so a count gate cannot be met: "not measured" fails it
  add_test(NAME smoke.eval_people_gate_unmeasured
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --eval-people "${TC_FIXTURE_PEOPLE}"
            --gate count_in_range>=1)
  set_tests_properties(smoke.eval_people_gate_unmeasured PROPERTIES
    FIXTURES_REQUIRED "tc_video;tc_people_truth"
    PASS_REGULAR_EXPRESSION "gate failed: count_in_range was not measured" TIMEOUT 120)

  # Gesture scoring through the application. The config has no gesture module, so the
  # recall window in the data file is never answered: a missed recall.
  add_test(NAME smoke.eval_gestures_missed_recall
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --eval-gestures "${TC_DATA_DIR}/gestures_recall.jsonl"
            --gate missed_recall<=0)
  set_tests_properties(smoke.eval_gestures_missed_recall PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "gate failed: missed_recall = 1, required <= 0"
    TIMEOUT 120)

  add_test(NAME smoke.eval_gestures_no_false_triggers
    COMMAND tiercel-track --headless
            --config "${TC_CONFIG_DIR}/track_interactive.yml"
            --input "${TC_FIXTURE_VIDEO}" --roi 100,120,64,64
            --eval-gestures "${TC_DATA_DIR}/gestures_recall.jsonl"
            --gate false_triggers<=0)
  set_tests_properties(smoke.eval_gestures_no_false_triggers PROPERTIES
    FIXTURES_REQUIRED tc_video
    PASS_REGULAR_EXPRESSION "\"evaluation_gestures\": \\{\"frames\": 90, \"duration_s\": 3\\.000, \"events\": 1"
    FAIL_REGULAR_EXPRESSION "gate failed" TIMEOUT 120)
endif()
