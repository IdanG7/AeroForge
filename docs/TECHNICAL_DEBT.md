# Technical debt and remediation backlog

Updated 2026-11-30 (items 2.24 to 2.36 added for stage B; 1.21, 2.21 and 3.5 revised). Earlier: 2026-11-29 (items 1.19 to 1.21 and 2.16 to 2.23 added from a security review and a code review). Priorities: **P0** blocks building, running or reliable testing.
**P1** functional correctness and critical architecture. **P2** performance, reliability,
maintainability. **P3** enhancements.

"Fixed" items stay listed for one release so the history is visible; their evidence is in
`IMPLEMENTATION_STATUS.md`.

## P0

| # | Item | State |
|---|------|-------|
| 0.1 | Working tree did not compile: unused variable in `pytracking_iface.cpp` under warnings-as-errors | Fixed |
| 0.2 | No tracking without a PyTorch/PyTracking install; C++ fallback unreachable; config `type` ignored | Fixed (ADR 0001) |
| 0.3 | Only webcam input; no replay, no headless mode, so nothing could be tested automatically | Fixed (`file` input, `--headless`) |
| 0.4 | Library module classes had no headers or factories and were duplicated inside the application | Fixed (`modules.hpp`, duplicates removed) |
| 0.5 | README and BUILD_INSTRUCTIONS tell you to run `vcpkg/bootstrap-vcpkg`, but `vcpkg/` is git-ignored and is not a submodule: a clean clone has no such directory | Docs fixed (clone step added). Decide: submodule, or `VCPKG_ROOT` |
| 0.6 | `ci.yml` never ran (wrong branch names, Ninja without an MSVC environment) | Fixed. Rewritten and green on Windows, macOS and Linux |
| 0.7 | A reconfigure made vcpkg rebuild every dependency (44 minutes): vcpkg uses the newest installed Visual Studio (2022) while the build directory was generated for 2019, and the mix does not link | Fixed: build directory regenerated for 2022, `builtin-baseline` in `vcpkg.json` pins the dependency versions, and the OpenCV trim (2.1) cut the rebuild to about 5 minutes. Still open: pin the toolset in a triplet if both Visual Studio versions must keep working |

## P1

| # | Item | State |
|---|------|-------|
| 1.1 | Controller mixed camera and body frames; fixed `dt = 0.033`; PID divided by unchecked `dt` | Fixed (ADR 0002) |
| 1.2 | Safety config parsed but never enforced; F key toggled every frame while held | Fixed (`SafetyGate`) |
| 1.3 | Ground-plane estimator ignored tilt, accepted rays above the horizon, returned Y = 0 | Fixed |
| 1.4 | ArUco detector used an API removed in OpenCV 4.7 and was commented out of the build; example config had the wrong dictionary id | Fixed (uses `objdetect`), tested on a generated marker only |
| 1.5 | `now_seconds()` used `high_resolution_clock` (wall clock on some standard libraries); frame sequence number was reset every second by the FPS counter | Fixed |
| 1.6 | Integer-valued YAML lists (`kp: [1, 1, 1]`) were silently replaced by defaults | Fixed (`get_number(s)`) |
| 1.7 | **PyTracking POSIX path is broken**: `popen(..., "w")` gives a write-only pipe and replies are read from it. Never worked on macOS or Linux | Open. Rewrite with `fork`/`pipe`/`poll`, or state Windows-only in the build |
| 1.8 | PyTracking is synchronous: up to 1 s stall per frame on a hung child, 60 s on first selection. No protocol version, no request id. Frames go as base64 JPEG inside JSON, read back one byte at a time | Partly mitigated (bounded waits, restart). Open: move to a worker thread with a latest-frame slot and timestamped results; add `version` and `id` fields; length-prefixed binary frames |
| 1.9 | PyTracking shutdown closes the stderr handle while the drain thread may be reading it; startup always sleeps 1 s instead of waiting for a ready message | Open |
| 1.10 | Range from size trusts `object_diameter_m` for whatever the user selects | Mitigated (no default, documented). Open: per-selection size entry in the UI, or disable range for interactive targets |
| 1.11 | No gimbal or mount model: `camera_to_body` assumes a level forward camera, `body_to_ned` uses yaw only | Open. Needed before any comparison with aircraft telemetry |
| 1.12 | No camera calibration or lens distortion handling; intrinsics are hand-typed in configs | Open. Add an OpenCV calibration tool and a calibration file |
| 1.13 | `build.yml` published a GitHub release automatically when the version in `CMakeLists.txt` changed on `master` | Fixed (owner decision, 2026-11-26): manual trigger only. Run "Build and Release" from the Actions tab on `master` after bumping the version |
| 1.14 | `python/venv/` (thousands of files) was untracked and not ignored: one `git add .` away from being committed | Fixed (`.gitignore`) |
| 1.15 | **Norfair link is POSIX only.** `SocketClient` uses Unix domain sockets, which CPython does not offer on Windows, so on Windows `type: norfair` only ever passes detections through | Open. Add a loopback TCP transport on both sides (service and client), keep the same length-prefixed MessagePack framing |
| 1.16 | Norfair is synchronous on the frame loop: each update waits up to `timeout_ms` (500 ms default) and a reconnect attempt up to 5 s. No request id, so a late reply to a timed-out request would be read as the answer to the next one (today the client disconnects on timeout, which avoids it) | Open. Same worker-thread design as 1.8 |
| 1.17 | Norfair tracker skips the service when a frame has no detections, so the service's tracks do not age during gaps; while in pass-through, ids are the detector's, and they change meaning when the service reconnects. Results carry no `Validity` (always `Fresh`) | Open |
| 1.18 | The Norfair path has never been run end to end in this architecture: POSIX socket code not compiled here, Python service not started here | Open. Run on the Mac: service + `configs/track_norfair.yml`, then add a CTest that starts the service |
| 1.19 | PyTracking bridge starts Python through a shell (`popen`) and searches the current directory for the wrapper script, so a script placed in the working directory would be run. The `perf_csv` path is truncated and not validated. Found by the security review. Pre-existing | Open. Start the child without a shell (`CreateProcess` argument vector / `posix_spawn`), resolve the script relative to the executable, validate or drop `perf_csv` |
| 1.20 | Norfair client, found by the security review, pre-existing: (a) a write to a closed socket can raise SIGPIPE on POSIX and end the process (needs `MSG_NOSIGNAL` or `SIGPIPE` ignored); (b) the default socket is in `/tmp`, where another local user could create it first; (c) MessagePack replies are unpacked with no limits beyond the 1 MB message cap, and non-finite numbers (NaN, infinity) in boxes are not rejected | Open. Use a per-user directory (`XDG_RUNTIME_DIR`) and check the socket owner; set msgpack unpack limits; reject non-finite values when parsing |
| 1.21 | The ONNX model for `type: vit` is loaded without checking its SHA-256, and `model_path` is relative to the working directory, not to the executable. A different file at that path is loaded as is. The stage B detector and pose modules do check their model when a `sha256` parameter is given (a mismatch refuses to load); `vit` does not | Open for `vit` only. Compare the hash with the one in `models/README.md` (or `models/vittrack.json`) before loading; resolve the default path next to the executable. For the stage B modules the check is optional: a config that leaves `sha256` out loads any file |

## P2

| # | Item |
|---|------|
| 2.1 | OpenCV features: fixed. `vcpkg.json` asks only for what the code uses (`calib3d`, `fs`, `intrinsics`, `jpeg`, `png`, `thread`, plus `msmf` and `dshow` on Windows). `contrib`, `nonfree` and the default GTK/highgui features are gone, which cut the Linux dependency set from 72 packages to about 23. `dnn` was removed then and has been added back (2026-11-29) for the `vit` tracker; the Linux dependency count has not been re-measured |
| 2.2 | `SpscRingBuffer` and `FramePool` are tested but unused. Either use them for an async capture stage (see 1.8) and run the two-thread test under TSan on Linux/macOS, or delete them |
| 2.3 | Kalman process noise is `q·I` per step, not scaled by `dt`; smoothing strength changes with frame rate. Position and velocity noise share one value |
| 2.4 | `KalmanTracker` follows only the first detection; the native tracker can report five |
| 2.5 | The GUI draws the video 1:1. Sources larger than the screen do not fit; mouse selection assumes no scaling |
| 2.6 | `HUD::is_key_pressed` returns key level, same as `is_key_down`. The application does its own edge detection. Fix the HUD API or remove the duplicate |
| 2.7 | Template tracker constants (search window, thresholds, 45-frame loss) are hard-coded; its motion model works in pixels per frame, so behaviour changes with frame rate |
| 2.8 | Sanitizers: the Linux ASan + UBSan job is green in CI. Still open: MSVC `/fsanitize=address` is not wired up, and the two-thread ring buffer test has not run under TSan |
| 2.9 | Workflows: `build.yml` no longer runs on pull requests (it duplicated `ci.yml`). Still open: it clones vcpkg at HEAD instead of the pinned commit, and its cache step caches directories that manifest mode does not use |
| 2.10 | `clang-format`: fixed, all sources formatted with clang-format 18.1.8 (the version CI pins) |
| 2.11 | Recording and replay: implemented 2026-11-29, verified on Windows only (see `IMPLEMENTATION_STATUS.md`, stage A). Not yet built on macOS and Linux. Remaining gaps are 2.18 to 2.23 |
| 2.12 | Root directory clutter (`PROGRESS.md`, `SESSION_SUMMARY.md`, `NEXT_STEPS.md`, `FILE_TREE.txt`): fixed, deleted on `master` |
| 2.13 | Placeholder contact e-mail in `SECURITY.md`, `CONTRIBUTING.md`, `CODE_OF_CONDUCT.md`: closed, the files were deleted on `master`. The repository now has no security contact or contribution guide |
| 2.14 | `stream` input (`rtsp://`, `udp://`) is wired but untested, and the vcpkg OpenCV build has no FFmpeg backend, so most URLs will not open |
| 2.15 | `demo_viewer` duplicates what `aeroforge-track` does without a pipeline |
| 2.16 | Log messages print text taken from files and configs (paths, source descriptions, error text) without removing terminal escape sequences. Found by the security review. Pre-existing | Open. Strip control characters in one logging helper |
| 2.17 | Pipeline configs are trusted input: a config can name any file path or stream (`input.path`, `model_path`, `socket_path`, `perf_csv`). Found by the security review. Pre-existing | Open. Document it; do not run configs from untrusted sources. Restrict paths if configs are ever shared |
| 2.18 | **New.** Recording: a password containing `/` in a stream URL is not fully redacted in `meta.json` | Open. Redact by parsing the URL authority instead of a pattern |
| 2.19 | **New.** Recording: a failed `RecordingWriter::open` can leave empty `frames.jsonl` / `events.jsonl` behind; `video.avi` may be unreadable after a crash (it is only finished on `close()`) | Open. Clean up on failure; decide whether a crash-safe video container is worth it |
| 2.20 | **New.** `aeroforge-annotate` shows the image 1:1 only: no zoom or scaling, so frames larger than the screen do not fit. A person has not used it interactively yet. Same limit as 2.5 | Open |
| 2.21 | `--eval` is single-target only (it refuses a multi-person tracker; use `--eval-people`). Success AUC tops out at 0.952 by construction (21 thresholds from 0 to 1), so a perfect tracker does not score 1; `--eval-min-auc` limits must account for that | Multi-target scoring added in stage B (`--eval-people`, `--eval-gestures`). The AUC ceiling is open |
| 2.22 | **New.** No regression test was seen failing before the recording hardening fixes: the tests for them were written after the fixes | Open. Revert each fix locally once and confirm its test fails, or accept the gap |
| 2.23 | **New.** Stage A (recording, evaluation, `vit`, annotate tool) has not been built or tested on macOS and Linux; CI has not run on this branch | Open. Push the branch and read the CI result |
| 2.24 | **New (stage B).** Owner lock goes to the smallest tracked box that contains the tag's centre. If a smaller person stands in front of the owner, the lock goes to the wrong person | Open. Prefer the box whose torso region holds the tag, or require the tag inside a chest-height part of the box |
| 2.25 | **New (stage B).** Pose runs on at most `max_people` tracks per frame (owner first, the others in rotation). With more people than that, each other person's keypoints arrive less often and their gesture holds take longer | Open. Raise `max_people` where speed allows, or measure how long a hold takes with N people |
| 2.26 | **New (stage B).** Confirm and point are less robust to dropped keypoints than recall: held 1.2 s they are recognised about 84 to 90% of the time on synthetic figures with 5% dropped keypoints, against 99.5% for recall | Open. Measured on synthetic data only; nothing known about real keypoints |
| 2.27 | **New (stage B).** The people count is a range and the range is wide: mean width 3.5 people on the synthetic scenarios, and in 3 of 200 the true count was outside it | Open. Narrowing it needs more than boxes and times (appearance), which the design avoids |
| 2.28 | **New (stage B).** ByteTrack is not told about frame gaps of 1 s or more: the pipeline skips the tracker then and emits detections with id -1, so the tracker never learns that time passed. This skews identity metrics after such a gap | Open. Pass the gap to the tracker, or reset it |
| 2.29 | **New (stage B).** The CMake checks that keep perception separate from control (no link to `af_control` or `af_pipeline`, no include of `safety.hpp`, `dji_iface.hpp`, `pipeline.hpp` under `src/perception`) are tripwires, not proof: all libraries are static and share one include directory | Open. The real guarantee is that perception is never given a drone, a gate or a pipeline; keep a review step for that |
| 2.30 | **New (stage B).** `"intents_to_control": 0` in the headless report is a constant written by the application, not a measurement | Open. Either measure it (count what reaches the gate) or drop the field |
| 2.31 | **New (stage B).** RTMPose: the weights are published only inside a zip and carry no licence statement. Decided 2026-11-30: the default is `model: mediapipe_pose`; RTMPose stays available as `model: rtmpose`. The config type is still named `pose_rtmpose` although its default model is MediaPipe | Open (naming only). Rename the type, keeping the old name accepted, when configs are next touched |
| 2.32 | **New (stage B).** Test stills are few and easy: 7 CC0 images with 11 people for the detector, 7 with 42 arm keypoints for pose. Accuracy figures from them mean little for real use | Open. Record and annotate real clips (B8) |
| 2.33 | **New (stage B).** `tools/fetch_models.cmake` removes its own partial `.part` file when a download or size check fails; that cleanup path has not been tested | Open |
| 2.34 | **New (stage B).** No regression test was seen failing first for the app-level smoke tests added after the code. The author broke the logic on purpose to confirm they catch it, which is not the same | Open. Accept, or revert each piece once and watch its test fail |
| 2.35 | **Decided 2026-11-30.** The four owner decisions: coast limit in seconds (done, `max_coast_s`); stretching triggers recall (accepted for now, still 1.27 false recalls per simulated minute against the 0.1 target, test tagged `[!mayfail]`); default pose model MediaPipe (done); detector on one frame in N (done as `detect_every`, default 1) | Closed, except the recall rate, which stays above target until a different recall pose or a stillness check is tried |
| 2.39 | **New (stage B).** `detect_every` raises the frame rate but not everything with it: the detector runs on the pipeline thread, so a detection frame still blocks for about 195 ms; the pose model runs only on measured tracks, so pose and gestures get no more frames than the detector; `--eval-people` counts only measured (`Fresh`) boxes for precision and recall, so its recall falls to about 1/N by construction; predictions drift off people who turn or stop (77 to 154 false outputs on the synthetic scenes against 14). Speed was measured on a file with no people in it, not on a camera | Open. Measure on real clips (B8); then choose between running the detector on its own thread, running pose on predicted boxes, and a smaller detector input |
| 2.36 | **New (stage B).** Stage B has not been built or run on macOS and Linux; CI has not run on this branch. Nothing in stage B has run on real footage of people. `aeroforge-annotate --people` and `--gestures` were started but not used | Open. Push the branch and read the CI result; do B8 |
| 2.37 | **New (stage B), cause unknown.** In Debug builds on Windows `aeroforge-track --headless` sometimes ended with exit code 0 and an empty stdout: the JSON report, left in the output buffer, was lost at process shutdown. Measured 8 of 60 runs (and 2 of 25 without any stage B flag, so it predates the scoring work); 0 of 40 in Release. The report is now flushed as soon as it is printed (0 of 60 afterwards), which hides the symptom. Why buffered output is lost at exit, which means the process is not shutting down normally in Debug, is not known | Open. Find what ends the process before the C runtime flushes (a library's exit handler or a thread still running at shutdown) |
| 2.38 | **New (stage B).** `--record-consent` is required to record a run that looks for people, but the consent is not noted in the recording's `meta.json` as the design says | Open. Add an optional field to `meta.json` (no format version change needed) |

## P3

| # | Item |
|---|------|
| 3.1 | iOS bridge app and telemetry schema (blocked on the hardware feasibility test) |
| 3.2 | Compressed video ingest from the bridge (H.264 over RTP or a simple framed TCP stream; needs an FFmpeg or platform decoder) |
| 3.3 | Benchmarks directory with a repeatable latency run and `docs/PERFORMANCE.md` |
| 3.4 | Dockable panels, log panel, config editor in the GUI |
| 3.5 | Learned detector through ONNX Runtime once the CPU pipeline has benchmarks to compare against. A person detector (YOLOX-s) now runs through `cv::dnn` without it; ONNX Runtime stays a fallback if a model will not run under `cv::dnn` |
| 3.6 | PX4 SITL / Gazebo through MAVSDK if the kinematic simulator stops being enough |

## Correction (2026-11-26)

An earlier version of this file said Norfair, MessagePack IPC and Unix-socket communication
were not in the repository. That was wrong: the audit was done on a local `master` that
was two commits behind `origin/master`, where that work had already landed. It has since
been merged; see 1.15 to 1.18.
