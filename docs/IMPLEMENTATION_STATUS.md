# Implementation status

Last updated 2026-11-30 (stage B section added; stage A as of 2026-11-29; the rest is as of 2026-11-26). Everything on this page was checked against the source and, where
it says "verified", against a run on the machine described below. Nothing is claimed from
the older README or progress notes.

## Environment the evidence comes from

| | |
|-|-|
| Machine | Windows 11 Pro (10.0.26300) x64, Intel Core i5-11600K, 32 GB, GTX 1080 (unused) |
| Compiler | Visual Studio 2022, MSVC 14.44.35207. Visual Studio 2019 (14.29) is also installed |
| Tools | CMake 4.1.2, vcpkg at commit `adf54cf2` |
| Key libraries | msgpack-cxx (no Boost), OpenCV 4.11.0, Eigen 3.4.1, Catch2 3.11.0, Dear ImGui 1.91.9, GLFW 3.4, yaml-cpp 0.8.0, spdlog 1.15.3, fmt 12.0.0 |
| Camera | one USB webcam, 1280x720 at 30 FPS |

**This is not the MacBook named in the project brief.** There is no macOS, Xcode or iPhone
on this machine, so no Apple-side work (macOS build, DJI SDK sample, iOS app) was or could
be run. Those items are listed as blocked or unverified below.

## Build and test

| Check | Result |
|-------|--------|
| Baseline before changes | **Did not compile.** `pytracking_iface.cpp(492)`: unused variable under `/WX`. After that one-line fix: built, 5/5 tests passed, one of them a placeholder |
| Configure (`cmake --fresh --preset win-rel -G "Visual Studio 17 2022"`) | Passed |
| Dependency build from source | Passed, **44 minutes** |
| Project build (`cmake --build --preset win-rel`), `/W4 /WX` | Passed, no warnings |
| Tests (`ctest --preset win-tests`) | **47 of 47 passed**, 9 s |
| Debug configuration in a new build directory (`win-debug` preset): configure, build, `ctest --preset win-debug-tests` | Passed, 47 of 47. Dependencies came from vcpkg's binary cache in 3.5 s, so only the first build on a machine pays the 44 minutes |
| Visual Studio 2019 generator | **Fails at link time** on this machine: vcpkg builds the dependencies with the newest installed Visual Studio (2022), and its static libraries (Catch2) need the 2022 runtime. The libraries themselves compiled. Use the 2022 generator, or pin vcpkg to the v142 toolset |
| GCC 13.3 `-std=c++20 -Wall -Wextra -Werror -pedantic -fsyntax-only` under WSL, against the vcpkg headers | Passed for every library, application and test source except `src/ui/hud.cpp` and `demo_viewer.cpp` (not included in the run). Repeated after the merge for the three Norfair sources only, including the POSIX socket code. Diagnostics only: nothing was linked or executed on Linux |
| CI: Windows x64, macOS arm64, Linux x64 Release (GCC 15.2, no GUI), Linux x64 Debug with ASan + UBSan, clang-format | **All passed**, CI run on 2026-11-26 (pull request 1, commit `302c87a`). Build and the full test suite on each platform |

Test inventory: 39 Catch2 cases (Norfair serializer, tracker fallback and pipeline wiring 7, ring buffer and frame pool 3, PID 2, Kalman 2, estimators and frames 5,
controller and simulator 3, safety gate 3, config and pipeline construction 5, detectors 4,
tracking / replay / pipeline 5) and 6 application smoke tests.

## Application checks

All with `build/win-rel/bin/RelWithDebInfo/tiercel-track.exe`, config
`configs/track_interactive.yml`.

| Check | Result |
|-------|--------|
| Headless replay of the generated 90-frame clip (640x480), target given by `--roi` | 90/90 frames tracked as fresh. Pipeline time per frame: p50 2.1 ms, p95 2.7 ms, max 3.2 ms. Worst centroid error against ground truth in the tracker test: 0.73 px |
| Headless, live webcam, 150 frames, 200x200 px region | 150/150 frames, no failed reads. Camera open 0.6 s. Pipeline p50 9.2 ms, p95 12.0 ms, max 22.6 ms. 27 FPS including startup |
| Headless, live webcam, 900 frames (30 s), same region | 900/900 frames, no failed reads, **29.5 FPS** sustained. Pipeline p50 8.1 ms, p95 10.6 ms, p99 12.3 ms, max 26.7 ms. Process memory 78.4 MB at 8 s and 78.5 MB at 26 s |
| GUI window, replaying the clip for 60 frames (`--max-frames 60`) | Window created (1050x710), target selected, clean shutdown, exit code 0 |
| Missing config, missing video, unknown argument | Error message and non-zero exit, no crash |
| GUI looked at by a person; mouse selection; F / SPACE / R keys; webcam in the GUI | **Not checked.** See the checklist at the end |

These timings are single runs on one machine, good for "is it in the right range", not a
benchmark. There is no benchmark suite yet.

Found while checking the webcam: OpenCV's Media Foundation backend took about **50 s** to
deliver the first frame. Disabling its hardware-transform probe (done automatically in
`src/io/webcam_capture.cpp`, unless the environment already sets it) brings that to under
2 s at the same 30 FPS. DirectShow was measured too: it works at 30 FPS only if MJPEG is
requested after the frame size, otherwise 10 FPS.

## Stage A: recording, replay, scoring and a learned tracker (2026-11-29)

What was added: recording of a run to a directory and replay of it (`--record`, a recording
directory as `--input`, `--replay-events`), scoring against ground-truth boxes (`--eval`,
`--eval-min-auc`), the `tiercel-annotate` tool, and a second tracker (`type: vit`, OpenCV
TrackerVit, `configs/track_vit.yml`, model in `models/`). `vcpkg.json` now builds OpenCV with
the `dnn` feature. Design: `plans/v0.2.0-recording-and-evaluation.md`.

Environment: Windows 11 x64, Visual Studio 2022, preset `win-rel`, RelWithDebInfo / Release.

| Check | Result |
|-------|--------|
| Test suite | **64 of 64 passed** in both Release (`win-tests`) and Debug (`win-debug-tests`) on Windows, including `smoke.replay_and_score_vit`. New and changed sources also compile with GCC 13 `-Wall -Wextra -Werror -pedantic` (syntax check only, not linked or run; `tiercel-annotate` could not be checked that way) |
| Synthetic 90-frame fixture (a 64 px textured square moving on a plain background), recorded, replayed from the Motion-JPEG recording and scored with `--eval`; identical on repeated runs: template tracker (`configs/track_interactive.yml`) | tracked fraction 1.000, mean IoU 0.890, success AUC 0.868 (maximum possible 0.952), precision at 20 px 1.000, mean centre error 2.26 px, 95th percentile 5.86 px, 0 losses, detect time p50 about 1.7 ms |
| Same clip, `vit` tracker (`configs/track_vit.yml`) | tracked fraction 1.000, mean IoU 0.801, success AUC 0.784, precision at 20 px 1.000, mean centre error 4.56 px, 95th percentile 8.38 px, 0 losses, detect time p50 about 4.7 ms on the CPU |

**These numbers are from one easy, synthetic clip. They say nothing about which tracker is
better on real camera footage.** No real clip has been recorded and annotated yet, so there
is no measurement on real footage. The earlier observation from the webcam (the template
tracker loses a finger after 2 to 10 s) is still unmeasured and still open.

Not verified:

- The new code on macOS and Linux: not built there, and CI has not run on this branch.
- `tiercel-annotate` in use: it was compiled, but a person has not used it.
- TrackerVit on any OpenCV version other than 4.11. The workaround for the 4.11 input
  normalisation bug (opencv issue 30164) is compiled in only for 4.11; other versions log a
  warning.
- The recording hardening fixes (see `TECHNICAL_DEBT.md` 2.18 to 2.22): their tests were written after
  the fixes and were not seen failing first.

## Stage B: people perception on a webcam (2026-11-30)

What was added (milestones B0 to B7 of `plans/stage-b-perception.md`, in the working tree of
branch `feat/stage-b0-scaffolding`, not merged): the perception runner, the config list
`pipeline.perception:` and the module order check; a person detector (`person_yolox`); a
native multi-person tracker (`bytetrack`); owner lock by a worn ArUco tag; body pose (MediaPipe
pose or RTMPose through `cv::dnn`); a people count as a range; arm gestures that produce
intents only; keypoint replay; a perception log; scoring for several people and for gestures
(`--eval-people`, `--eval-gestures`, `--gate`, and `tiercel-annotate --people` /
`--gestures`); `tools/fetch_models.cmake` with the manifests in `models/`; SHA-256 and
Hungarian assignment in `include/tiercel/`. Design: `plans/stage-b-perception.md`.
Architecture: `ARCHITECTURE.md`, "Perception layer".

Environment: Windows 11 x64, Visual Studio 2022, Intel Core i5-11600K (CPU only), preset
`win-rel` (Release), 2026-11-30.

| Check | Result |
|-------|--------|
| Test suite on the integrated tree | **513 tests, 0 failed, 3 skipped** (Windows, Release and Debug, with taught gestures B9.1 to B9.5 on branch `feat/stage-b9-taught`). Skipped: the RTMPose accuracy test, whose model needs a manual download and was not installed, and two symbolic-link tests of the taught-gestures file, because this machine does not permit creating symbolic links. New and changed sources also compile under GCC 13 `-Wall -Wextra -Werror -pedantic` (compile check only, not linked or run; `tiercel-annotate` could not be checked that way) |
| Debug run of the final tree | same result: 0 failed, 1 skipped (`win-debug-tests`, Windows x64, 2026-11-30) |
| Person detector, YOLOX-s from OpenCV Zoo through `cv::dnn` (OpenCV 4.11): **7 CC0 still images, 11 hand-annotated people** | loads and runs with no extra dependency. 11 of 11 found, 0 false detections, at IoU 0.5. Median detect time **196 ms per frame** at 640 input in the application (about 5 frames per second). Feeds RGB as the Zoo demos do; RGB against BGR could not be told apart on this set |
| Multi-person tracker (native ByteTrack-style): **20 seeded synthetic scenes, 27,000 true boxes** | recall 0.990, 10 identity switches, 14 false outputs, about 7 microseconds per update, with the coast limit of 1.5 seconds (`max_coast_s`). All 10 switches are swaps while two boxes overlap. With the earlier limit of 30 frames: recall 0.988, 20 switches, 13 false outputs |
| Detector on one frame in N (`detect_every`), tracker on the same 20 synthetic scenes, a predicted box counted when it overlaps the true one at IoU 0.5 | every 2: recall 0.980, 14 switches, 77 false outputs. Every 3: 0.967, 8, 154. Every 5: 0.942, 22, 113 |
| `detect_every` and speed: `configs/track_people.yml` on the **synthetic clip, which contains no people** (so the pose model never runs), 90 frames from a file, i5-11600K | every frame: 4.8 frames per second. Every 3: 13.4. Every 5: 20.3. A frame with a detection still takes about 195 ms. From a file, not a camera: live, the frames that arrive during those 195 ms are not processed |
| People counter: **200 seeded synthetic scenarios** with deliberately broken tracks | the true count is inside the reported range in 197 (98.5%). Mean range width 3.5 people (wide). The 3 misses all had the low end above the truth. Memory is bounded: at most 31 tracks held over a 100,000-frame synthetic run |
| Owner lock by ArUco tag: **synthetic frames** | locks on the first frame. 0 wrong-lock frames over 150 frames in which two people cross (37 overlapping frames). Holds through a 1 s tag occlusion |
| Pose through `cv::dnn`, MediaPipe pose (Apache-2.0, fetched automatically): **7 public-domain / CC0 still images, 42 hand-annotated arm keypoints** | 42 of 42 within 0.2 x box size and 42 of 42 within 0.1. About 13 ms per person |
| Pose, RTMPose-t: same 7 stills | measured 42 of 42 at about 10 ms per person on one machine during development. It is published only inside a zip, has no licence statement for its weights, and is a manual install; its test skips when the model is absent, and was skipped in the run above |
| Gestures: **synthetic stick figures** at 30 fps with jitter and 5% dropped keypoints | recall missed 0 of 200, mean latency 0.64 s. Confirm and point take about 1 s. In 25.1 simulated minutes of distractors (walking, waving, head scratching, hands on hips, idle, stretching): 0 false confirms, 0 false points, **32 false recalls**, every one from stretching (1.27 per minute against a target of 0.1). The 0.1 target test is marked as an allowed failure and still fails. Confirm and point held 1.2 s are recognised about 84 to 90% of the time, against 99.5% for recall |
| Full chain: `configs/track_people.yml` (person_yolox, bytetrack, owner_aruco, pose_rtmpose with `model: mediapipe_pose`, people_count, gesture_arm) on the **synthetic clip, which contains no people** | constructs and runs headless (`smoke.people_chain_runs`). This proves it runs, not that it finds anyone |

A false recall is a stop request, the safe direction to be wrong. The owner accepted this for
now on 2026-11-30 (`plans/stage-b-perception.md`, "Decisions after B1 to B7").

Not verified:

- Anything on real camera footage of people. The detector and pose results are on seven easy
  still images; everything else is synthetic.
- The full chain on a clip with people in it.
- macOS and Linux builds: CI has not run on this branch.
- `tiercel-annotate --people` and `--gestures` beyond starting up: no key or mouse
  interaction was exercised.
- Gesture recognition on real keypoints, and gesture range in metres.
- Detector accuracy on small or distant people, or from above.
- Regression tests seen failing first, for the app-level smoke tests added after the code (the
  author broke the logic on purpose to confirm they catch it). See `TECHNICAL_DEBT.md` 2.34.

## Inventory

States: **Verified** (implemented and exercised by a test or run recorded above),
**Unverified** (implemented, not exercised), **Partial**, **Stub**, **Broken**, **Missing**,
**Obsolete**.

### Core and runtime

| Subsystem | State | Notes |
|-----------|-------|-------|
| `Frame`, `Detection`, `Validity` | Verified | Validity carried through detector, estimator, controller and gate |
| Monotonic time (`now_seconds`) | Verified by use | Was `high_resolution_clock` |
| YAML config, validation, error messages | Verified | `test_config.cpp` |
| Frame source: video file replay, deterministic timestamps, looping | Verified | Motion-JPEG AVI; other codecs depend on the platform backend |
| Frame source: webcam | Verified headless on Windows | Reopen-after-failure path exists, **not exercised** (needs a camera unplugged mid-run) |
| Frame source: network stream (`type: stream`) | Unverified | Wired through OpenCV; this OpenCV build has no FFmpeg, most URLs will not open |
| `Pipeline` (config to module chain, per-stage timing) | Verified | |
| `SpscRingBuffer` | Verified functionally | Two-thread test: 200,000 items through a 16-slot buffer, in order, none lost. Not run under a thread sanitizer. Not used by anything |
| `FramePool` | Verified | Could not be instantiated outside its own source file (missing destructor definition); fixed and tested. Not used by anything |
| Threads, queues, back-pressure, dropped-frame accounting | Missing | Deliberately single-threaded for now, see ARCHITECTURE |
| Recording of frames / observations, replay of a recording | Verified on Windows | See "Stage A" below. Motion-JPEG video, JSON Lines per frame. macOS and Linux not built yet |

### Perception

| Subsystem | State | Notes |
|-----------|-------|-------|
| Native interactive tracker | Verified on synthetic data | Follows a textured target, reports loss as predicted then gone, reset and reselect work. **Not evaluated on real footage** beyond the 150-frame webcam run |
| Colour-blob detector | Verified on synthetic data | |
| ArUco detector | Verified on a generated marker | Was disabled and written against a removed API. No pose (`rvec`/`tvec`) output |
| Kalman tracker (centroid smoothing) | Verified through the pipeline test | First detection only; noise not scaled by `dt` |
| PyTracking bridge, Windows | Unverified | Compiles. Bounded waits and restart added. Not run here: needs PyTorch, a pytracking checkout and model files |
| PyTracking bridge, macOS / Linux | Broken | Write-only pipe, cannot read replies |
| Norfair tracker (`type: norfair`), MessagePack serializer | Partly verified | Merged from `master` on 2026-11-26 and wired into the module factory and pipeline. Verified on Windows by unit tests: request encoding, response parsing including malformed payloads, parameter validation, pass-through when the service is unreachable. **Never run against the Python service here** |
| Norfair socket client (Unix domain socket) | Unverified on macOS / Linux, unavailable on Windows | POSIX code is as merged and has not been compiled or run on this machine. On Windows `connect()` always fails, so the tracker stays in pass-through |
| Norfair Python service (`services/norfair`) | Unverified | Not run here |
| Camera calibration, lens distortion | Missing | Intrinsics are typed into the config |
| Learned single-target tracker (`type: vit`, OpenCV TrackerVit) | Verified on one synthetic clip, Windows only | See "Stage A" below. Not measured on real footage. Checked with OpenCV 4.11 only; contains a workaround for an OpenCV 4.11 bug |
| Person detector (`person_yolox`, YOLOX-s) | Verified on 7 still images, Windows only | See "Stage B". About 5 frames per second on the CPU. Not tested on real video, small or distant people, or aerial views |
| Other learned detectors (YOLO etc.) | Missing | Mentioned in old docs only |
| Multi-person tracker (`bytetrack`) | Verified on synthetic scenes, Windows only | See "Stage B". Not run with the real detector on real video |
| Perception modules: owner lock, pose, people count, arm gestures, keypoint replay, perception log | Verified on stills and synthetic data, Windows only | See "Stage B". Gestures produce logged intents only; nothing consumes them. Not run on real footage |
| Multi-person and gesture scoring (`--eval-people`, `--eval-gestures`, `--gate`) | Verified by unit tests and hand-computed cases | See "Stage B" |

### Estimation, control, simulation, safety

| Subsystem | State | Notes |
|-----------|-------|-------|
| Size-based range | Verified against synthetic ground truth | Requires the true object size |
| Ground-plane range | Verified against synthetic ground truth | Level ground, fixed tilt, no roll |
| PID controller | Verified | Invalid `dt` and non-finite input handled |
| Follow controller (body frame, real `dt`) | Verified closed-loop in simulation | Converges to 3 m behind a static target within 5 cm |
| Kinematic simulator (`MockDrone`) | Verified | First-order velocity lag; no attitude, wind or battery |
| `SafetyGate` state machine and checks | Verified | Every refusal reason has a test |
| Simulation-only actuation | Verified | Non-simulated backend is refused |
| Gimbal / mount model, attitude compensation | Missing | |
| Kalman 3-D filter (`KalmanFilter3D`) | Unverified | Three basic tests; not used by anything |

### Application and UI

| Subsystem | State | Notes |
|-----------|-------|-------|
| `tiercel-track` headless mode and JSON report | Verified | |
| `tiercel-track` GUI | Partial | Starts, renders, exits cleanly. Interaction not checked by a person. Video drawn 1:1, no scaling |
| `tiercel-annotate` (ground-truth box tool) | Partial | Compiles. Interactive use not tested by a person. Shows the image 1:1, no scaling. The `--people` and `--gestures` modes were started; no key or mouse interaction was exercised |
| `demo_viewer` | Unverified | Builds; not run in this pass |
| Panels for logs, configuration editing, recording | Missing | Recording is by command-line flag `--record` only |

### Hardware

| Subsystem | State | Notes |
|-----------|-------|-------|
| DJI desktop backend (`TIERCEL_WITH_DJI`) | Obsolete | Pointed at a file that never existed; the option now stops the configure with an explanation |
| DJI Mini 2 compatibility | Researched only | `HARDWARE_COMPATIBILITY.md`; nothing tested |
| iOS SDK feasibility prototype | **Blocked** | Needs the MacBook, Xcode, the iPhone, a DJI developer account and the aircraft |
| iOS bridge app, drone video and telemetry ingest | Missing | Not started, by design, until the feasibility test passes |

### Build, CI, documentation

| Subsystem | State | Notes |
|-----------|-------|-------|
| Windows build with VS 2022 | Verified | |
| macOS build (arm64) | Verified in CI | Builds and passes the tests. Not run by a person; GUI and camera untested there |
| Linux build (x64) | Verified in CI | Release without the GUI, and Debug with the GUI library linked. GUI and camera untested there |
| Sanitizer builds | Verified in CI on Linux | ASan + UBSan, whole test suite. No TSan, no MSVC sanitizer |
| `ci.yml` | Verified | CI run on 2026-11-26 (pull request 1, commit `302c87a`), all jobs green |
| `build.yml` (release packaging) | Unverified | Manual trigger only since 2026-11-26. Has not been run since; its last automatic run on `master` failed |
| clang-format | Passed locally | clang-format 18.1.8, `--dry-run --Werror` over `include src apps tests` |
| clang-tidy | Not run | Not installed locally |
| README, BUILD_INSTRUCTIONS | Rewritten to match the code | |
| `PROGRESS.md`, `SESSION_SUMMARY.md`, `NEXT_STEPS.md`, `FILE_TREE.txt`, `SECURITY.md`, `CONTRIBUTING.md`, `CODE_OF_CONDUCT.md` | Removed | Deleted on `master` by the owner; the merge keeps that |

## Defects found in the audit

Fixed in this pass, each with a test unless noted:

1. Working tree did not compile.
2. Only the Python tracker was reachable; without PyTorch nothing could be tracked.
3. Config module `type` was ignored; `track_colorball.yml` did not run the colour detector.
4. Controller mixed camera and body axes, so "3 m behind" was applied sideways.
5. Controller assumed 30 Hz; PID divided by an unchecked time step.
6. `require_hold_to_enable`, speed limit, follow range and geofence were never enforced.
7. Holding F flipped the enable state every frame (no test: GUI key path).
8. Frame sequence number was reset every second by the FPS counter.
9. Ground-plane estimator ignored tilt and accepted points above the horizon.
10. ArUco detector did not build against OpenCV 4.7+; example config named the wrong dictionary.
11. Integer YAML lists were silently replaced by defaults.
12. `size_based` silently assumed a 0.20 m object.
13. Overlays were drawn into the frame before it could be reused; they are now drawn on a copy.
14. Webcam took about 50 s to open (measured, no automated test).
15. GUI window was created at video size while panels were placed outside it.
16. `python/venv/` was one `git add .` away from being committed.
17. `FramePool` could not be constructed from any other translation unit.

Open defects are in `TECHNICAL_DEBT.md`.

## Independent review

A separate reviewer read the change set on 2026-11-26 without building it. It confirmed
the frame conversions, the validity gating, the `SafetyGate` state machine, the single
command path and the clock pairing, and reported no blockers on the default path. Its
findings and what happened to them:

| Finding | Action |
|---------|--------|
| PyTracking POSIX: write-only pipe | Already known (TECHNICAL_DEBT 1.7), still open |
| PyTracking POSIX: stream closed twice on shutdown | Fixed |
| PyTracking Windows: script path not quoted | Fixed |
| PyTracking: fixed 1 s sleep at startup | Recorded (TECHNICAL_DEBT 1.9) |
| CI format job used an unpinned clang-format | Pinned to 18 |
| Template update blends 8-bit images | Not changed: OpenCV rounds to nearest there, so there is no systematic drift. Pre-existing tracker behaviour |
| Simulator telemetry uses simulation time | Not changed: documented in `telemetry.hpp` |

Not covered by that review: the CMake files, the two detectors and the Python wrapper.

## Open checks

- macOS and Linux are covered by CI only: nobody has run the GUI or a camera there. Stage A (recording, scoring, `vit`, annotate tool) has not been built there at all.
- No real-footage clip has been recorded and annotated, so no tracker has a measured score on real footage.
- Stage B has not been built or run on macOS and Linux, and nothing in it has run on real footage of people (see "Stage B").
- The release workflow has not been run since it became manual.

## Checklist for a person at the machine (about ten minutes)

Run `.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --config configs\track_interactive.yml`
and note what happens:

1. Does the window fit the screen, with the video on the left and four panels on the right?
2. Drag a box around an object with visible texture. Does a green box follow it?
3. Cover the object. Does the box turn orange ("predicted") and then disappear?
4. Press R, select something else. Does tracking restart cleanly?
5. Hold F. Does the Safety panel show `CONTROL: ENABLED` only while held, and a simulated
   velocity command appear when the target is 2 to 10 m away by the range estimate?
6. While holding F, tap SPACE. Does it show `E-STOP` and stay there until F is released?
7. Unplug the webcam for a few seconds and plug it back in. Does the window say
   `NO FRAMES`, then recover?
8. Run again with `--input <some .mp4 you have>`. Does it play at normal speed and stop at
   the end with "End of recording"?
