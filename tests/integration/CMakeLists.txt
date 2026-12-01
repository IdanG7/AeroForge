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

# Synthetic keypoint logs, blank videos and truth windows for teaching a gesture (B9.6)
add_executable(tc_make_taught_log ../tools/make_taught_log.cpp)
target_link_libraries(tc_make_taught_log PRIVATE tc_core tc_perception)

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

# ──────────────────────────────────────────────────────────────────────────
# Teaching a gesture without a window, and running with what was taught (B9.6)
#
# Everything is synthetic: stick figures with noise (tests/support/synthetic_pose.hpp), written
# as a perception log and replayed by `keypoint_replay` over a blank video. Nothing here has
# been tried on a live camera, and no taught gesture reaches control.
# ──────────────────────────────────────────────────────────────────────────

if(TIERCEL_BUILD_APPS)
  # Checks the files the runs below leave behind (test_taught_headless.cpp)
  add_executable(test_taught_headless test_taught_headless.cpp)
  target_link_libraries(test_taught_headless PRIVATE tc_perception nlohmann_json::nlohmann_json
                                                     Catch2::Catch2WithMain)

  # A test of the application that must end with an exact exit code, which ctest cannot say on
  # its own (expect_exit.cmake). COMMAND is the program and its arguments.
  #   EXIT n        the exit code
  #   MATCH regex   standard output and error together must match. It travels through a command
  #                 line and a CMake list: no double quotes and no semicolons in it, and square
  #                 brackets only in balanced pairs, as in verdict[^a-z]+ok (an unbalanced one
  #                 would swallow what follows it)
  #   FORBID regex  and must not match this
  #   ABSENT path   and nothing may exist at this path afterwards
  #   WORKING_DIRECTORY dir   where the command runs
  function(tc_add_exit_test name)
    cmake_parse_arguments(T "" "EXIT;MATCH;FORBID;ABSENT;WORKING_DIRECTORY"
                          "COMMAND;FIXTURES_REQUIRED;FIXTURES_SETUP" ${ARGN})
    string(REPLACE ";" "|" _command "${T_COMMAND}")
    set(_args "-DCOMMAND=${_command}" "-DEXPECT_EXIT=${T_EXIT}")
    if(T_MATCH)
      list(APPEND _args "-DEXPECT_OUTPUT=${T_MATCH}")
    endif()
    if(T_FORBID)
      list(APPEND _args "-DFORBID_OUTPUT=${T_FORBID}")
    endif()
    if(T_ABSENT)
      list(APPEND _args "-DEXPECT_ABSENT=${T_ABSENT}")
    endif()
    if(T_WORKING_DIRECTORY)
      list(APPEND _args "-DWORKING_DIRECTORY=${T_WORKING_DIRECTORY}")
    endif()
    add_test(NAME ${name}
      COMMAND "${CMAKE_COMMAND}" ${_args} -P "${CMAKE_CURRENT_SOURCE_DIR}/expect_exit.cmake")
    set_tests_properties(${name} PROPERTIES TIMEOUT 300)
    if(T_FIXTURES_REQUIRED)
      set_tests_properties(${name} PROPERTIES FIXTURES_REQUIRED "${T_FIXTURES_REQUIRED}")
    endif()
    if(T_FIXTURES_SETUP)
      set_tests_properties(${name} PROPERTIES FIXTURES_SETUP "${T_FIXTURES_SETUP}")
    endif()
  endfunction()

  set(TC_TAUGHT_DIR "${CMAKE_CURRENT_BINARY_DIR}/taught")
  set(TC_TAUGHT_FILE "${TC_TAUGHT_DIR}/store/taught_gestures.json")
  set(TC_SCORE_LOG "${TC_TAUGHT_DIR}/score.jsonl")
  set(TC_SCORE_VIDEO "${TC_TAUGHT_DIR}/score.avi")
  set(TC_SCORE_TRUTH "${TC_TAUGHT_DIR}/score_truth.jsonl")
  set(TC_SCORE_REPORT "${TC_TAUGHT_DIR}/score_report.json")
  # The window's logic with scripted keys (B9.7): the gesture it saved and the report it printed
  set(TC_WINDOW_FILE "${TC_TAUGHT_DIR}/store_window/taught_gestures.json")
  set(TC_WINDOW_REPORT "${TC_TAUGHT_DIR}/window_report.json")
  set(TC_WINDOW_KEYS_FILE "${TC_TAUGHT_DIR}/store_window_keys/taught_gestures.json")
  set(TC_WINDOW_KEYS_REPORT "${TC_TAUGHT_DIR}/window_keys_report.json")
  set(TC_WINDOW_ESC_REPORT "${TC_TAUGHT_DIR}/window_esc_report.json")
  set(TC_WINDOW_DISCARD_FILE "${TC_TAUGHT_DIR}/store_window_discard/taught_gestures.json")
  set(TC_WINDOW_DISCARD_REPORT "${TC_TAUGHT_DIR}/window_discard_report.json")
  set(_track "$<TARGET_FILE:tiercel-track>")

  # One config per taught pose, each with its own log and video; one for the scored run. The poses
  # of the design that teach reliably on this noise are wing_up_left and fore_cross; y_pose
  # overlaps recall, so teaching it must be refused.
  foreach(_pose wing_up_left fore_cross y_pose)
    set(TC_TEACH_LOG "${TC_TAUGHT_DIR}/teach_${_pose}.jsonl")
    set(TC_TEACH_VIDEO "${TC_TAUGHT_DIR}/teach_${_pose}.avi")
    configure_file(configs/teach_replay.yml.in "${TC_TAUGHT_DIR}/teach_${_pose}.yml" @ONLY)
    add_test(NAME taught.make_log_${_pose}
      COMMAND tc_make_taught_log teach ${_pose} "${TC_TEACH_LOG}" "${TC_TEACH_VIDEO}")
    set_tests_properties(taught.make_log_${_pose} PROPERTIES FIXTURES_SETUP taught_logs TIMEOUT 120)
  endforeach()
  configure_file(configs/taught_replay.yml.in "${TC_TAUGHT_DIR}/taught_replay.yml" @ONLY)
  add_test(NAME taught.make_score_log
    COMMAND tc_make_taught_log score "${TC_SCORE_LOG}" "${TC_SCORE_VIDEO}" "${TC_SCORE_TRUTH}")
  set_tests_properties(taught.make_score_log PROPERTIES FIXTURES_SETUP taught_logs TIMEOUT 120)

  # No file, report or store left over from an earlier run
  add_test(NAME taught.clean
    COMMAND "${CMAKE_COMMAND}" -E rm -rf "${TC_TAUGHT_DIR}/store" "${TC_TAUGHT_DIR}/store_other"
            "${TC_TAUGHT_DIR}/store_three" "${TC_TAUGHT_DIR}/store_report" "${TC_SCORE_REPORT}"
            "${TC_TAUGHT_DIR}/store_window" "${TC_TAUGHT_DIR}/store_window_keys" "${TC_WINDOW_REPORT}"
            "${TC_WINDOW_KEYS_REPORT}" "${TC_TAUGHT_DIR}/store_window_discard" "${TC_WINDOW_DISCARD_REPORT}"
            "${TC_WINDOW_ESC_REPORT}")
  set_tests_properties(taught.clean PROPERTIES FIXTURES_SETUP taught_clean)

  # Teaching: wing_up_left into a new file, fore_cross added to it, wing_up_left taught again
  # with --teach-replace. Each step needs the one before, which is what the fixtures say.
  tc_add_exit_test(taught.teach_wing_up_left
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_FILE}"
    EXIT 0 MATCH "verdict[^a-z]+ok" FORBID "refused"
    FIXTURES_REQUIRED "taught_logs;taught_clean" FIXTURES_SETUP taught_file_1)
  tc_add_exit_test(taught.teach_fore_cross
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_fore_cross.yml"
            --teach fore_cross --taught-file "${TC_TAUGHT_FILE}"
    EXIT 0 MATCH "verdict[^a-z]+ok" FORBID "refused"
    FIXTURES_REQUIRED "taught_logs;taught_file_1" FIXTURES_SETUP taught_file_2)
  tc_add_exit_test(taught.teach_replace
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --teach-replace --taught-file "${TC_TAUGHT_FILE}"
    EXIT 0 MATCH "verdict[^a-z]+ok" FORBID "refused"
    FIXTURES_REQUIRED "taught_logs;taught_file_2" FIXTURES_SETUP taught_file_3)

  # Three demonstrations are enough and end the run sooner (23 s of frame time)
  tc_add_exit_test(taught.teach_three_demonstrations
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --teach-demos 3 --taught-file "${TC_TAUGHT_DIR}/store_three/t.json"
    EXIT 0 MATCH "demonstrations_wanted[^0-9]+3[^0-9]+demonstrations_kept[^0-9]+3"
    FIXTURES_REQUIRED "taught_logs;taught_clean")

  # Refusals. A name that is in the file already is refused without --teach-replace, and the file
  # stays as it was (the Catch test below reads it afterwards).
  tc_add_exit_test(taught.teach_name_taken
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_FILE}"
    EXIT 1 MATCH "already in.*--teach-replace" FORBID "verdict"
    FIXTURES_REQUIRED "taught_logs;taught_file_3")
  # A pose that overlaps recall is refused as a gesture: exit 3, the verdict says why, no file
  tc_add_exit_test(taught.teach_refused_gesture
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_y_pose.yml"
            --teach y_pose --taught-file "${TC_TAUGHT_DIR}/store_other/refused.json"
    EXIT 3 MATCH "verdict[^a-z]+refused" FORBID "saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/refused.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.teach_bad_name
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach Wing-Up --taught-file "${TC_TAUGHT_DIR}/store_other/bad.json"
    EXIT 1 MATCH "is not allowed" FORBID "verdict"
    ABSENT "${TC_TAUGHT_DIR}/store_other/bad.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.teach_reserved_name
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach recall --taught-file "${TC_TAUGHT_DIR}/store_other/reserved.json"
    EXIT 1 MATCH "built-in gesture" FORBID "verdict"
    ABSENT "${TC_TAUGHT_DIR}/store_other/reserved.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.teach_refuses_controller
    COMMAND ${_track} --headless --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/teach_with_controller.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/controller.json"
    EXIT 1 MATCH "cannot run with a controller" ABSENT "${TC_TAUGHT_DIR}/store_other/controller.json"
    FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.teach_refuses_without_owner
    COMMAND ${_track} --headless --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/teach_no_owner.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/no_owner.json"
    EXIT 1 MATCH "needs an owner source" ABSENT "${TC_TAUGHT_DIR}/store_other/no_owner.json"
    FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.teach_refuses_without_keypoints
    COMMAND ${_track} --headless --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/teach_no_keypoints.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/no_keypoints.json"
    EXIT 1 MATCH "needs a source of keypoints" ABSENT "${TC_TAUGHT_DIR}/store_other/no_keypoints.json"
    FIXTURES_REQUIRED taught_clean)

  # A file that cannot be written is found before the first frame, not after the whole schedule:
  # its folder would have to be inside a regular file (a file the build made, which fails the same
  # way for every user and system). No report is printed, so no frame was read.
  tc_add_exit_test(taught.teach_target_cannot_be_written
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/teach_wing_up_left.yml/taught.json"
    EXIT 1 MATCH "cannot be written" FORBID "verdict"
    FIXTURES_REQUIRED "taught_logs;taught_clean")

  # A run cut short keeps fewer demonstrations than were asked for and is refused, not saved. At 30
  # frames per second 900 frames are 30 s: four captures are over, the fifth is not. The note
  # says the frame limit was the reason, not that the source ended.
  tc_add_exit_test(taught.teach_cut_by_max_frames
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --max-frames 900 --taught-file "${TC_TAUGHT_DIR}/store_other/cut.json"
    EXIT 3 MATCH "only 4 of 5 demonstrations were kept" FORBID "source ended"
    ABSENT "${TC_TAUGHT_DIR}/store_other/cut.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # 1080 frames are 36 s: all five captures are over (the last ends at 35 s) but the schedule
  # ends at 37 s. A run that stops before its schedule is refused, whatever it had kept.
  tc_add_exit_test(taught.teach_cut_in_final_rest
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --max-frames 1080 --taught-file "${TC_TAUGHT_DIR}/store_other/rest.json"
    EXIT 3 MATCH "the schedule did not finish"
    ABSENT "${TC_TAUGHT_DIR}/store_other/rest.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # The log is 40 s long: six demonstrations do not fit, the sixth is never captured. The note
  # says the source ended, not that a frame limit was reached.
  tc_add_exit_test(taught.teach_cut_by_end_of_log
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --teach-demos 6 --taught-file "${TC_TAUGHT_DIR}/store_other/short.json"
    EXIT 3 MATCH "only 5 of 6 demonstrations were kept" FORBID "max-frames was reached"
    ABSENT "${TC_TAUGHT_DIR}/store_other/short.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")

  # When the report cannot be written (its folder is inside a regular file) after the gesture was
  # saved, the exit code is 1 as in a tracking run, and the message says the gesture was saved
  tc_add_exit_test(taught.teach_report_cannot_be_written
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --teach-demos 3 --taught-file "${TC_TAUGHT_DIR}/store_report/t.json"
            --report "${TC_TAUGHT_DIR}/teach_wing_up_left.yml/report.json"
    EXIT 1 MATCH "was saved to.*the report could not be written"
    FIXTURES_REQUIRED "taught_logs;taught_clean" FIXTURES_SETUP taught_report_failed)
  add_test(NAME taught.report_failure_kept_the_gesture
    COMMAND "${CMAKE_COMMAND}" -E cat "${TC_TAUGHT_DIR}/store_report/t.json")
  set_tests_properties(taught.report_failure_kept_the_gesture PROPERTIES
    FIXTURES_REQUIRED taught_report_failed PASS_REGULAR_EXPRESSION "wing_up_left" TIMEOUT 30)

  # Usage errors, all before anything is opened
  # An empty name is not "no --teach". The empty argument has to be written as it is here: the
  # exit-code helper cannot pass one, so this checks the message and that nothing ran.
  add_test(NAME taught.usage_empty_name
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach "")
  set_tests_properties(taught.usage_empty_name PROPERTIES
    FIXTURES_REQUIRED "taught_logs;taught_clean"
    PASS_REGULAR_EXPRESSION "--teach needs a gesture name"
    FAIL_REGULAR_EXPRESSION "\"frames\"" TIMEOUT 60)
  # An empty path is not "no --taught-file": it must not fall back to the default place
  add_test(NAME taught.usage_empty_file
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "")
  set_tests_properties(taught.usage_empty_file PROPERTIES
    FIXTURES_REQUIRED "taught_logs;taught_clean"
    PASS_REGULAR_EXPRESSION "--taught-file needs a path"
    FAIL_REGULAR_EXPRESSION "\"frames\"" TIMEOUT 60)
  # An empty key script can only end unsaved: it is a usage error, like the empty path above
  add_test(NAME taught.usage_empty_keys
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/empty_keys.json"
            --teach-keys "")
  set_tests_properties(taught.usage_empty_keys PROPERTIES
    FIXTURES_REQUIRED "taught_logs;taught_clean"
    PASS_REGULAR_EXPRESSION "--teach-keys needs at least one key"
    FAIL_REGULAR_EXPRESSION "\"frames\"" TIMEOUT 60)
  tc_add_exit_test(taught.usage_file_needs_teach
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --taught-file "${TC_TAUGHT_DIR}/store_other/x.json"
    EXIT 1 MATCH "need --teach" FIXTURES_REQUIRED taught_clean)
  # Scripted keys run the window's logic and must never open a window: without --headless they are
  # refused before anything is opened (a test that did open one would hang here)
  tc_add_exit_test(taught.usage_keys_need_headless
    COMMAND ${_track} --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --teach-keys 2:T
    EXIT 1 MATCH "--teach-keys needs --headless" FORBID "verdict" FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.usage_keys_need_teach
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach-keys 2:T
    EXIT 1 MATCH "need --teach" FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.usage_keys_bad_script
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --teach-keys 2:T,1:T
    EXIT 1 MATCH "--teach-keys: .*goes back in time" FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.usage_keys_unknown_key
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --teach-keys 2:Z
    EXIT 1 MATCH "--teach-keys: .*not T, Backspace, Enter or Esc"
    FIXTURES_REQUIRED taught_clean)

  # Teaching in the window (no --headless) has every refusal of the headless mode, and they all
  # come before anything is opened: these run with no display. (The window itself has not been
  # tried by any test: it needs a display and a person, see the README.)
  tc_add_exit_test(taught.window_refuses_controller
    COMMAND ${_track} --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/teach_with_controller.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_controller.json"
    EXIT 1 MATCH "cannot run with a controller" ABSENT "${TC_TAUGHT_DIR}/store_other/window_controller.json"
    FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.window_refuses_without_owner
    COMMAND ${_track} --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/teach_no_owner.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_no_owner.json"
    EXIT 1 MATCH "needs an owner source" ABSENT "${TC_TAUGHT_DIR}/store_other/window_no_owner.json"
    FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.window_refuses_without_keypoints
    COMMAND ${_track} --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/teach_no_keypoints.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_no_keypoints.json"
    EXIT 1 MATCH "needs a source of keypoints"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_no_keypoints.json"
    FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.window_refuses_reserved_name
    COMMAND ${_track} --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach recall
            --taught-file "${TC_TAUGHT_DIR}/store_other/window_reserved.json"
    EXIT 1 MATCH "built-in gesture" ABSENT "${TC_TAUGHT_DIR}/store_other/window_reserved.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.window_refuses_unwritable_target
    COMMAND ${_track} --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --taught-file "${TC_TAUGHT_DIR}/teach_wing_up_left.yml/taught.json"
    EXIT 1 MATCH "cannot be written" FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.window_refuses_scoring
    COMMAND ${_track} --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --eval-gestures "${TC_SCORE_TRUTH}"
    EXIT 1 MATCH "--teach cannot be combined with" FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.window_refuses_replay_events
    COMMAND ${_track} --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --replay-events
    EXIT 1 MATCH "--teach cannot be combined with" FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.usage_demos_range
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --teach-demos 2
    EXIT 1 MATCH "--teach-demos must be a whole number from 3 to 20" FIXTURES_REQUIRED taught_clean)
  tc_add_exit_test(taught.usage_no_scoring_while_teaching
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml" --teach wing_up_left
            --eval-gestures "${TC_SCORE_TRUTH}"
    EXIT 1 MATCH "--teach cannot be combined with" FIXTURES_REQUIRED taught_clean)

  # The shipped configs, with the real models, on a clip with nobody in it. Needs the model files
  # (cmake -P tools/fetch_models.cmake; CI fetches them first) and the repository root as the
  # working directory, like smoke.people_chain_runs. Teaching finds no owner and refuses; the
  # people config with taught gestures cannot start without its file, and says which one.
  tc_add_exit_test(taught.shipped_teach_config_runs
    COMMAND ${_track} --headless --config configs/teach_gesture.yml
            --input "${TC_TAUGHT_DIR}/teach_wing_up_left.avi" --teach wing_up_left
            --taught-file "${TC_TAUGHT_DIR}/store_other/shipped.json" --max-frames 20
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    EXIT 3 MATCH "keypoints were not seen on any frame" ABSENT "${TC_TAUGHT_DIR}/store_other/shipped.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.shipped_taught_config_needs_its_file
    COMMAND ${_track} --headless --config configs/track_people_taught.yml
            --input "${TC_TAUGHT_DIR}/teach_wing_up_left.avi" --max-frames 5
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    EXIT 1 MATCH "taught_gestures.json" FIXTURES_REQUIRED taught_logs)

  # gesture_taught needs gesture_arm before it: the order rule, through the application
  tc_add_exit_test(taught.module_needs_gesture_arm
    COMMAND ${_track} --headless --config "${CMAKE_CURRENT_SOURCE_DIR}/configs/taught_without_arm.yml"
            --input "${TC_FIXTURE_VIDEO}"
    EXIT 1 MATCH "must be listed after gesture_arm" FIXTURES_REQUIRED tc_video)

  # A run with the file made above, scored on the generated windows. The gates are on the
  # evaluator's taught measures: a share of the six taught poses recognised under their own name,
  # and nothing taught issued where it should not be (bystander, recall, other gestures).
  # false_recall is 1 and not gated: the owner's overhead stretch in the everyday segment
  # (hands over the head on frames 2757 to 2790) issues a recall at frame 2778. That is the
  # accepted "stretching triggers recall" behaviour (plans/stage-b-perception.md, decision 2), the
  # safe way to be wrong; a gate on it would only pin the stretch generator.
  tc_add_exit_test(taught.run_scored
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/taught_replay.yml"
            --eval-gestures "${TC_SCORE_TRUTH}" --report "${TC_SCORE_REPORT}"
            --gate taught_recall>=0.66 --gate false_taught<=0 --gate taught_during_recall<=0
            --gate taught_confusions<=0
    EXIT 0 MATCH "evaluation_gestures" FORBID "gate failed"
    FIXTURES_REQUIRED "taught_logs;taught_file_3" FIXTURES_SETUP taught_scored)
  # The gates must be able to fail
  tc_add_exit_test(taught.score_gate_can_fail
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/taught_replay.yml"
            --eval-gestures "${TC_SCORE_TRUTH}" --gate false_taught>=1
    EXIT 3 MATCH "gate failed: false_taught = 0, required >= 1"
    FIXTURES_REQUIRED "taught_logs;taught_file_3")

  # ── Teaching with keys, without a window (B9.7) ──
  # The keys of a person at the window written down (--teach-keys, a test aid: it never opens a
  # window). The log holds the pose in the captures of the fixed schedule, which start 5 + 7k s
  # after the first frame; a T pressed at 2 + 7k s starts a capture at the same time, so the keys
  # below make the same demonstrations as the headless runs above, and the Catch test checks that
  # the file they write is the same.
  tc_add_exit_test(taught.window_scripted_teaches
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_WINDOW_FILE}"
            --teach-keys 2:T,9:T,16:T,23:T,30:T,36:Enter --report "${TC_WINDOW_REPORT}"
    EXIT 0 MATCH "verdict[^a-z]+ok" FORBID "refused"
    FIXTURES_REQUIRED "taught_logs;taught_clean" FIXTURES_SETUP taught_window)
  # A T pressed while a demonstration runs does nothing, Backspace in the countdown stops that
  # demonstration and touches no other, and three demonstrations are enough when three are asked for
  tc_add_exit_test(taught.window_scripted_keys
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --teach-demos 3 --taught-file "${TC_WINDOW_KEYS_FILE}"
            --teach-keys 2:T,3:T,9:T,10:Backspace,16:T,23:T,30:Enter --report "${TC_WINDOW_KEYS_REPORT}"
    EXIT 0 MATCH "already running" FORBID "refused"
    FIXTURES_REQUIRED "taught_logs;taught_clean" FIXTURES_SETUP taught_window_keys)
  # Backspace while a demonstration is being held stops it. It is still in the report, flagged
  # discarded, with the frames it had, and it counts for nothing: the next three make the gesture
  tc_add_exit_test(taught.window_scripted_discard
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --teach-demos 3 --taught-file "${TC_WINDOW_DISCARD_FILE}"
            --teach-keys 2:T,6:Backspace,9:T,16:T,23:T,30:Enter --report "${TC_WINDOW_DISCARD_REPORT}"
    EXIT 0 MATCH "verdict[^a-z]+ok" FORBID "refused"
    FIXTURES_REQUIRED "taught_logs;taught_clean" FIXTURES_SETUP taught_window_discard)
  # Enter before every demonstration is kept is refused with its reason, and nothing is written
  tc_add_exit_test(taught.window_enter_too_early
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_early.json"
            --teach-keys 2:T,9:Enter
    EXIT 3 MATCH "Enter saves only when all 5 demonstrations are kept" FORBID "saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_early.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # ... and so is Enter when every demonstration is kept but the verdict is refused (y_pose
  # overlaps recall)
  tc_add_exit_test(taught.window_enter_refused_verdict
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_y_pose.yml"
            --teach y_pose --taught-file "${TC_TAUGHT_DIR}/store_other/window_y.json"
            --teach-keys 2:T,9:T,16:T,23:T,30:T,36:Enter
    EXIT 3 MATCH "The gesture is refused" FORBID "saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_y.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # Esc writes nothing, whatever the state: nothing started, in the countdown, in the capture, and
  # with every demonstration kept and the verdict ok
  tc_add_exit_test(taught.window_esc_idle
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_esc_1.json"
            --teach-keys 1:Esc
    EXIT 3 MATCH "quit with Esc" FORBID "saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_esc_1.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.window_esc_in_countdown
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_esc_2.json"
            --teach-keys 2:T,3:Esc
    EXIT 3 MATCH "quit with Esc" FORBID "saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_esc_2.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.window_esc_in_capture
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_esc_3.json"
            --teach-keys 2:T,6:Esc
    EXIT 3 MATCH "quit with Esc" FORBID "saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_esc_3.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  tc_add_exit_test(taught.window_esc_when_ready_to_save
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_esc_4.json"
            --teach-keys 2:T,9:T,16:T,23:T,30:T,36:Esc
    EXIT 3 MATCH "accepted but not saved" FORBID "saved[^a-z]+true|was refused"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_esc_4.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # Quitting is not a refusal: the run says it was quit before saving, whatever the verdict was
  # (the semicolon of the message cannot be in a pattern, see tc_add_exit_test)
  tc_add_exit_test(taught.window_esc_is_a_quit_not_a_refusal
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_esc_5.json"
            --teach-keys 2:T,6:Esc
    EXIT 3 MATCH "was quit before saving" FORBID "was refused|saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_esc_5.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # ... and the frames running out before Enter is an end, not a refusal either
  tc_add_exit_test(taught.window_source_ends_before_enter
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_end.json"
            --teach-keys 2:T
    EXIT 3 MATCH "ended before saving" FORBID "was refused|saved[^a-z]+true"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_end.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # The report of a run that was quit with every demonstration kept: its note says so (the Catch
  # test in test_taught_headless.cpp reads it)
  tc_add_exit_test(taught.window_esc_report
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_esc_6.json"
            --teach-keys 2:T,9:T,16:T,23:T,30:T,36:Esc --report "${TC_WINDOW_ESC_REPORT}"
    EXIT 3 ABSENT "${TC_TAUGHT_DIR}/store_other/window_esc_6.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean" FIXTURES_SETUP taught_window_esc)
  # Keys that are never reached (the log is 40 s long) are said, and nothing is written
  tc_add_exit_test(taught.window_keys_never_reached
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --taught-file "${TC_TAUGHT_DIR}/store_other/window_late.json"
            --teach-keys 2:T,200:Enter
    EXIT 3 MATCH "1 of 2 scripted keys were never pressed"
    ABSENT "${TC_TAUGHT_DIR}/store_other/window_late.json"
    FIXTURES_REQUIRED "taught_logs;taught_clean")
  # Teaching with the fixed schedule also reports what it measured
  tc_add_exit_test(taught.teach_report_has_measurements
    COMMAND ${_track} --headless --config "${TC_TAUGHT_DIR}/teach_wing_up_left.yml"
            --teach wing_up_left --teach-demos 3 --taught-file "${TC_TAUGHT_DIR}/store_other/measured.json"
    EXIT 0 MATCH "frames_usable.*frames_expected.*raw_tolerance" FORBID "refused"
    FIXTURES_REQUIRED "taught_logs;taught_clean")

  target_compile_definitions(test_taught_headless PRIVATE
    TC_TAUGHT_FILE="${TC_TAUGHT_FILE}"
    TC_TEACH_LOG_WING="${TC_TAUGHT_DIR}/teach_wing_up_left.jsonl"
    TC_TEACH_LOG_CROSS="${TC_TAUGHT_DIR}/teach_fore_cross.jsonl"
    TC_SCORE_REPORT="${TC_SCORE_REPORT}"
    TC_WINDOW_FILE="${TC_WINDOW_FILE}"
    TC_WINDOW_REPORT="${TC_WINDOW_REPORT}"
    TC_WINDOW_KEYS_FILE="${TC_WINDOW_KEYS_FILE}"
    TC_WINDOW_KEYS_REPORT="${TC_WINDOW_KEYS_REPORT}"
    TC_WINDOW_ESC_REPORT="${TC_WINDOW_ESC_REPORT}"
    TC_WINDOW_DISCARD_FILE="${TC_WINDOW_DISCARD_FILE}"
    TC_WINDOW_DISCARD_REPORT="${TC_WINDOW_DISCARD_REPORT}")
  # catch_discover_tests cannot take a list of fixtures (it splits the list), so one fixture stands
  # for all the runs whose files the Catch tests read
  add_test(NAME taught.files_ready COMMAND "${CMAKE_COMMAND}" -E true)
  set_tests_properties(taught.files_ready PROPERTIES
    FIXTURES_REQUIRED "taught_scored;taught_window;taught_window_keys;taught_window_esc;taught_window_discard"
    FIXTURES_SETUP taught_files)
  catch_discover_tests(test_taught_headless PROPERTIES FIXTURES_REQUIRED taught_files)
endif()
