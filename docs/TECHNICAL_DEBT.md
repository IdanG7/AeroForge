# Technical debt and remediation backlog

Updated 2026-11-29 (items 1.19 to 1.21 and 2.16 to 2.23 added from a security review and a code review). Priorities: **P0** blocks building, running or reliable testing.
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
| 1.21 | **New.** The ONNX model for `type: vit` is loaded without checking its SHA-256, and `model_path` is relative to the working directory, not to the executable. A different file at that path is loaded as is | Open. Compare the hash with the one in `models/README.md` before loading; resolve the default path next to the executable |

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
| 2.21 | **New.** Evaluation is single-target only. Success AUC tops out at 0.952 by construction (21 thresholds from 0 to 1), so a perfect tracker does not score 1; `--eval-min-auc` limits must account for that | Open. Multi-target scoring if multi-person tracking is built |
| 2.22 | **New.** No regression test was seen failing before the recording hardening fixes: the tests for them were written after the fixes | Open. Revert each fix locally once and confirm its test fails, or accept the gap |
| 2.23 | **New.** Stage A (recording, evaluation, `vit`, annotate tool) has not been built or tested on macOS and Linux; CI has not run on this branch | Open. Push the branch and read the CI result |

## P3

| # | Item |
|---|------|
| 3.1 | iOS bridge app and telemetry schema (blocked on the hardware feasibility test) |
| 3.2 | Compressed video ingest from the bridge (H.264 over RTP or a simple framed TCP stream; needs an FFmpeg or platform decoder) |
| 3.3 | Benchmarks directory with a repeatable latency run and `docs/PERFORMANCE.md` |
| 3.4 | Dockable panels, log panel, config editor in the GUI |
| 3.5 | Learned detector (ONNX Runtime) once the CPU pipeline has benchmarks to compare against |
| 3.6 | PX4 SITL / Gazebo through MAVSDK if the kinematic simulator stops being enough |

## Correction (2026-11-26)

An earlier version of this file said Norfair, MessagePack IPC and Unix-socket communication
were not in the repository. That was wrong: the audit was done on a local `master` that
was two commits behind `origin/master`, where that work had already landed. It has since
been merged; see 1.15 to 1.18.
