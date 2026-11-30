# Architecture

Describes the code as it is on 2026-11-30 (stage B scaffolding and modules are in the
working tree, not yet merged). For what works and what does not, see
`IMPLEMENTATION_STATUS.md`.

## One frame, start to finish

```
IFrameSource ──frame──▶ Pipeline ──────────────────────────────▶ SafetyGate ──▶ IDrone
 webcam                  detect ▶ track ▶ estimate ▶ control       allow /        MockDrone
 video file              (IDetector, ITracker,                     limit /        (simulator)
 stream URL               IEstimator, IController)                 refuse
                                   ▲                                               │
                                   └──────────── Telemetry ◀───────────────────────┘
```

`apps/track/aeroforge-track.cpp` owns this loop in a small `Engine` class and puts one of
two front ends on it: the ImGui window, or `--headless` which prints a JSON report.
Everything runs on one thread, one frame at a time.

Startup: parse arguments, `load_config`, build `Pipeline` (throws on a bad module), open the
frame source, connect the simulator. Shutdown: simulator `hold`, disconnect, close source.
Any exception during startup is printed and the process exits with code 1.

## Libraries

| Target | Sources | Role |
|--------|---------|------|
| `af_core` | `src/core`, `src/math`, `src/config`, `src/io`, `src/eval`, `src/dji/mock_drone.cpp` | types, time, PID and Kalman maths, frame helpers, config, frame sources, recording and replay, scoring against ground truth, simulator |
| `af_vision` | `src/vision` | colour-blob and ArUco detectors, person detector (`person_yolox`) |
| `af_tracking` | `src/tracking` | native template tracker, learned TrackerVit tracker, Kalman smoother, native multi-person tracker (`bytetrack`), optional PyTracking bridge and Norfair client |
| `af_perception` | `src/perception` | pose, owner lock, people count, arm gestures, keypoint replay, the module runner and the perception log |
| `af_estimate` | `src/estimate` | size-based and ground-plane range |
| `af_control` | `src/control`, `src/safety` | PID follow controller, `SafetyGate` |
| `af_pipeline` | `src/pipeline` | builds the chain from a config and runs it |
| `af_ui` | `src/ui` | GLFW + ImGui window (optional, `AEROFORGE_WITH_IMGUI`) |

Dependencies point one way: `af_pipeline` → vision / tracking / estimate / control →
`af_core`. `af_perception` links `af_core` and `af_vision` only; it is not part of
`af_pipeline`, and the application builds it beside the pipeline. `af_ui` is used only by
the applications. Concrete module classes are private
to their `.cpp` files; other code gets them through the factories in
`include/aeroforge/modules.hpp`.

## Public headers

| Header | Contents |
|--------|----------|
| `validity.hpp` | `Validity`: Fresh, Predicted, Stale, Invalid, Unavailable |
| `core.hpp` | `Frame`, `Detection`, `SpscRingBuffer`, `FramePool`, `now_seconds` |
| `plugin.hpp` | `IDetector`, `ITargetTracker`, `ITracker`, `IEstimator`, `IController`, `Pose3D` |
| `modules.hpp` | factories for every built-in module, `CameraIntrinsics` |
| `io.hpp` | `IFrameSource`, `make_frame_source` |
| `recording.hpp` | `RecordingWriter`, `Recording`, `load_recording`, `FrameRecord`, `RecordedEvent` |
| `evaluation.hpp` | `GroundTruth`, `load_ground_truth`, `TrackingEvaluator`, `TrackingScore`; for several people `MultiTrackEvaluator`, `MultiTrackScore`, `load_people_truth`; for gestures `GestureEvaluator`, `GestureScore`, `load_gesture_truth` |
| `perception.hpp` | `Keypoints`, `Intent`, `PeopleCount`, `PerceptionOutput`, `IPerceptionModule`, `Perception` (the runner), `PerceptionLog`, `require_intents_isolated`, `require_perception_order` |
| `sha256.hpp` | `Sha256`, `sha256_file` (used to check model files) |
| `assignment.hpp` | `solve_assignment`: minimum-cost matching (Hungarian), used by the multi-person tracker |
| `pipeline.hpp` | `Pipeline`, `PipelineOutput`, `StageTimings` |
| `safety.hpp` | `SafetyGate` |
| `dji_iface.hpp` | `IDrone`, `DroneCapabilities`, `make_mock_drone` |
| `telemetry.hpp` | `Telemetry` (carries `validity` and `simulated`) |
| `config.hpp` | config structs, `load_config`, `parse_config`, numeric accessors |
| `math.hpp` | `PIDController`, Kalman filters, `camera_to_body`, `body_to_ned` |

## Time

- `now_seconds()` is `std::chrono::steady_clock`. Only differences mean anything.
- Live sources stamp frames with `now_seconds()` when the read returns.
- Recorded sources stamp frames with media time, `seq / fps`, so a replay produces the same
  timestamps, the same `dt` and therefore the same filter and controller behaviour on
  every run and at any processing speed.
- A recording directory used as `--input` is stamped from `frames.jsonl`: the recorded
  spacing between frames is kept, and the first frame is rebased to 0 like any file source.
- `IFrameSource::now_s()` is "now" on the same clock as that source's frames. Frame age and
  target staleness are always computed against it.

## Coordinate frames

| Frame | Axes | Used by |
|-------|------|---------|
| image | u right, v down, pixels | detections |
| camera | X right, Y down, Z forward, metres | `Pose3D`, estimators |
| body (FRD) | X forward, Y right, Z down | controller output, `SafetyGate` |
| NED | X north, Y east, Z down, origin at home | `Telemetry`, `IDrone::send_velocity_cmd` |

`camera_to_body` assumes a level camera looking straight ahead. `body_to_ned` rotates by
yaw only. Gimbal pitch, roll and vehicle tilt are not modelled yet.

## Modules

**Detectors.** `interactive` (default): the native tracker, follows up to five
user-selected regions with a per-target Kalman prediction, multi-scale template matching
and ORB feature matching fused by confidence; during an occlusion it emits `Predicted`
boxes and drops the target after about 45 frames. `vit`: one target, OpenCV's `TrackerVit`
(VitTrack, a small ONNX transformer run through `cv::dnn` on the CPU) from
`src/tracking/vit_tracker.cpp`; the model file is `models/object_tracking_vittrack_2023sep.onnx`
and `model_path` is resolved against the working directory. A score below `score_threshold`
counts as "not seen": the last box is shown as `Predicted` for 15 frames, then nothing, and
after 45 frames the target is dropped. The class contains a workaround for an OpenCV 4.11
input-normalisation bug (opencv issue 30164), compiled in only for 4.11; other OpenCV
versions log a warning and are unverified. At selection the object is separated
from the background inside the box (GrabCut); background pixels then count for little in
the template match, and a match must also have the object's colours. Without this a thin
object (a finger, a pole) was lost to the background behind it. `colorball`: largest HSV blob.
`aruco`: marker ids and corners through OpenCV's `objdetect` module. `pytracking`:
optional, see below. `person_yolox`: people in every frame with YOLOX-s from OpenCV Zoo
through `cv::dnn` (`src/vision/detector_person_yolox.cpp`). The frame is letterboxed to a
square input (default 640), channels are swapped to RGB as the Zoo demos do, and only class
0 (person) is kept, score = objectness x class score, then non-maximum suppression. The
model file's SHA-256 is checked at start when the `sha256` parameter is given.

**Tracker.** `kalman`: constant-velocity smoothing of the first detection's centroid, two
independent 1-D filters, process noise `q·I` per step (not scaled by `dt`). `norfair`:
optional, hands all detections to the Norfair Python service for id association, see below.
`bytetrack`: native multi-person association after ByteTrack (`src/tracking/bytetrack_tracker.cpp`,
matching by `solve_assignment`): constant-velocity Kalman prediction per box, high-score
detections matched first, low-score ones only keep a track that was matched on the previous
frame alive, a track needs `min_hits` (default 3) before it is output, and an unmatched track
coasts as `Predicted` for up to `max_coast_s` (default 1.5 seconds; time, so the limit does not
change with the frame rate).
It returns every confirmed track, with ids that are not reused.

`person_yolox` takes `detect_every: N` (default 1, at most 30; needs a tracker). The pipeline
then runs the detector on one frame in N and calls `ITracker::advance(dt)` on the others:
tracks move on their prediction and are output as `Predicted`, nothing is confirmed or counted
as missed. `PipelineOutput::detector_ran` says which kind of frame it was. The detector still
runs on the pipeline thread, so a detection frame takes as long as before, and the pose model
runs only on measured (`Fresh`) tracks, so pose and gestures get no more frames than the
detector does.

**Estimators.** `size_based`: `Z = f·D / d`, needs the real object size.
`ground_plane`: intersects the pixel ray with a flat ground plane using telemetry altitude
and a fixed camera tilt. Both are documented with their assumptions at the top of their
source files and neither models lens distortion.

**Controller.** `pid_velocity`: PID on the body-frame position error, time step from
target timestamps.

**Simulator.** `MockDrone`: velocity follows the command through a 0.3 s first-order lag,
position integrates velocity in 10 ms sub-steps, commands expire after 0.5 s.

## Recording, replay and evaluation

`aeroforge-track --record <dir>` writes a recording through `af::RecordingWriter`
(`src/io/recording.cpp`), synchronously on the frame loop. A recording is a directory:

| File | Contents |
|------|----------|
| `meta.json` | format version, AeroForge version, source description, frame size, nominal fps, the pipeline YAML (URL passwords replaced by `***`) |
| `video.avi` | the frames as the pipeline received them, Motion-JPEG (lossy, so a replayed frame is close to, not identical with, the live one) |
| `frames.jsonl` | one line per frame: index, seq, timestamp, tracked detections, pose, telemetry, simulator command, safety state, timings |
| `events.jsonl` | target selections (with their region) and resets, keyed by frame index |

`open()` refuses, without touching anything, when any of the four file names already exists
in the directory. A write error stops the recording and is logged once; tracking goes on.
The two `.jsonl` files are flushed per frame; `video.avi` is only complete after `close()`.
`load_recording` throws with file and line on a missing, malformed or unknown-format
file and ignores a last line cut short by a crash.

Replay: `--input <dir>` makes `make_frame_source` (`src/io/webcam_capture.cpp`) read
`video.avi` with the recorded timestamps. `--replay-events` (headless only) re-applies the
recorded selections and resets at their frame indices.

Evaluation: `--eval <file>` loads ground truth with `af::load_ground_truth` (JSON Lines, one
box or `"absent": true` per frame index, keyed by frame index of the recording) and feeds
each frame's measured detection to `af::TrackingEvaluator`; the headless report gains an
`evaluation` block. A `Predicted` detection counts as "not measured". Scoring is
single-target. `apps/annotate/aeroforge-annotate.cpp` is a separate ImGui tool that writes
the ground-truth file; it needs `AEROFORGE_WITH_IMGUI`.

## Perception layer (stage B)

Things that need the frame and all tracks (pose, owner lock, count, gestures) do not fit the
single-target chain, so they live in `af_perception` and run beside it. `Engine` in
`apps/track/aeroforge-track.cpp` calls `perception_.update(frame, t.out.tracked)` after
`pipeline_.step()`. What `Perception` produces (`PerceptionOutput`) is written to the
perception log, scored when ground truth is given, and counted in the headless report. It is
never passed to `Pipeline`, `SafetyGate` or the simulator.

Modules are listed under `pipeline.perception:` in the config and run in that order. Each
reads the frame, the tracked detections (entries with id below 0 are ignored) and what
earlier modules wrote into `PerceptionOutput`:

| Type | Writes | Notes |
|------|--------|-------|
| `pose_rtmpose` | `keypoints` by track id | 17 COCO points, a top-down model on each tracked box. `model: mediapipe_pose` (the default, fetched) or `rtmpose` (manual download, weights licence not stated). At most `max_people` per frame, the owner first, the others in rotation |
| `owner_aruco` | `owner_id`, `owner_validity` | the track whose box contains the owner's tag (smallest such box); kept for `hold_s` (3 s) after the tag was last seen |
| `people_count` | `count` | a range `[low, high]` from track ids and boxes; never sees pixels |
| `gesture_arm` | `intents` | recall, confirm, point left, point right, from keypoints |
| `keypoint_replay` | `keypoints`, `owner_id` | reads them from a perception log instead of running a model |

Module order is checked when `Perception` is built (`require_perception_order`): the owner
lock must come before the pose model and before `keypoint_replay`; `gesture_arm` needs
`pose_rtmpose` or `keypoint_replay` before it, and `owner_aruco` before it unless
`require_owner: false`; `pose_rtmpose` and `keypoint_replay` cannot both be listed. A wrong
order is an error that names the module, because it would otherwise run and do nothing.

`gesture_arm` needs a pose held for `hold_s` (1 s; recall 0.7 s). Confirm and point are
accepted only from the owner, and only when the tag was seen on that track within 0.3 s
(`owner_fresh_grace_s`). A point also needs that person's confirm within `confirm_timeout_s`
(5 s). Recall is accepted from anyone tracked and is never delayed by the quiet time after
another intent.

**Isolation of intents from control.** Gestures produce `Intent` records and nothing consumes
them. This is enforced in four places, none of them proof on its own:

1. `require_intents_isolated()` throws when the config has an intent-producing perception
   module (`gesture_*`, `voice_*`, or marked in `perception_types()`) and the pipeline has a
   controller. `Perception`'s constructor calls it, so no caller can skip it.
2. Perception modules are never given a drone, a gate or a pipeline.
3. `CMakeLists.txt` fails the configure when `af_perception` links `af_control` or
   `af_pipeline`, or when a file in `src/perception` or `perception.hpp` includes
   `safety.hpp`, `dji_iface.hpp` or `pipeline.hpp`. These are tripwires: every library is
   static and shares one include directory, so they catch the obvious ways of undoing the
   rule and nothing more.
4. A smoke test (`smoke.intents_never_with_controller`) runs the real executable on a config
   that breaks rule 1 and expects the refusal.

The headless report's `"intents_to_control": 0` is a constant written by the application, not
a measurement.

**Perception log.** With `--record <dir>` and at least one perception module,
`<dir>/perception.jsonl` gets one line per frame: track ids and boxes, keypoints, owner, count
and intents. It holds no image data and is never overwritten (an existing file is an error).
`keypoint_replay` reads this format.

**Model files.** Models are not in the repository, except the 715 KB VitTrack file. Each has
a manifest `models/<id>.json` (file, url, SHA-256, size, licence, source). `cmake -P
tools/fetch_models.cmake` downloads the files it can, checks the SHA-256 and the size, and
never overwrites or deletes an existing file; `-DCHECK_ONLY=ON` only verifies. `person_yolox`
and `pose_rtmpose` check the file against their `sha256` parameter when it is given and refuse
to load on a mismatch. The `vit` tracker does not check yet (`TECHNICAL_DEBT.md` 1.21).
RTMPose is distributed only inside a zip and has no manifest: it is a manual install.

## Why there are no worker threads

Measured per-frame cost of the native pipeline is a few milliseconds (see
`IMPLEMENTATION_STATUS.md`), far below the 33 ms frame period. A capture thread and queue
would add a hand-off and one more place for frames to go stale without raising throughput.
`SpscRingBuffer` and `FramePool` exist and are unit-tested but nothing uses them. The case
that would justify a second thread is a slow or blocking stage, which today means the
PyTracking bridge; that is recorded in `TECHNICAL_DEBT.md`.

## Configuration

YAML, validated on load. Errors name the file, the key and the accepted values, for
example `Config 'x.yml': pipeline.input.type 'dji' is not supported (use webcam, file or
stream)`. Module parameters are checked when the pipeline is built; a required parameter
that is missing is an error, not a silent default. Integer and floating-point YAML numbers
are interchangeable. See `configs/track_interactive.yml` for a commented example.

## PyTracking bridge protocol (optional detector)

`src/tracking/pytracking_iface.cpp` starts `python/pytracking_wrapper.py` and exchanges
one line of JSON per request over the child's stdin and stdout. It is separate from the
Norfair service link described further down.

- Transport: child process pipes. Requests: one JSON object per line on stdin. Replies:
  one line on stdout starting with the literal prefix `AFJSON ` followed by a JSON
  object. Stdout lines without the prefix are logged and skipped. Stderr is logged.
- Strictly request/reply, one outstanding request at a time. There is no request id and
  **no protocol version field**.

| Request | Fields | Reply |
|---------|--------|-------|
| `{"type":"init"}` | `frame` (base64 JPEG), `bbox` `[x,y,w,h]`, `tracker_name` | `{"status":"ok","tracker":...}` or `{"status":"error","message":...}` |
| `{"type":"track"}` | `frame` (base64 JPEG) | `{"status":"ok","bbox":[x,y,w,h],"confidence":c}` or error |
| `{"type":"reset"}` | none | `{"status":"ok"}` |
| `{"type":"quit"}` | none | `{"status":"ok"}`, then the process exits |

- Timeouts (Windows): 60 s for `init` (model loading), 1 s for `track` and `reset`. After
  a timeout, a closed pipe or a malformed reply the bridge stops tracking, kills the child
  and starts a new one on the next target selection. A failed bridge never produces
  detections.
- Platform: implemented and previously run on Windows. The POSIX branch opens a write-only
  pipe and cannot receive replies; it fails on first use. See `TECHNICAL_DEBT.md`.

## Norfair service protocol (optional tracker)

`src/tracking/norfair_tracker.cpp` talks to `services/norfair/norfair_service.py` through
`af::ipc::SocketClient` and `af::ipc::MessagePackSerializer`.

- Transport: Unix domain socket (default `/tmp/aeroforge_norfair.sock`), one request and
  one reply per frame. Each message is a 4-byte big-endian length followed by a MessagePack
  map; messages over 1 MB are refused.
- Request: `{"version": 1, "cmd": "update", "dt": seconds, "detections": [{"id", "bbox":
  [x, y, w, h], "centroid": [cx, cy], "score"}]}`.
- Reply: `{"version": 1, "success": true, "detections": [...]}` in the same shape with
  Norfair's track ids, or `{"success": false, "error": "..."}`. A version mismatch is
  logged, not rejected.
- Timing: synchronous on the frame loop. Reads wait up to `timeout_ms` (default 500), a
  connection attempt up to 5 s.
- Failure: on a failed connect, a timeout, a closed socket or an unparsable reply the
  tracker switches to pass-through (detections returned unchanged) and, if
  `auto_reconnect` is set, retries after 1 s, doubling up to `reconnect_max_interval_s`.
- Platform: macOS and Linux. On Windows the client is a stub whose `connect()` fails, so
  the tracker is always in pass-through. Not yet run end to end; see `TECHNICAL_DEBT.md`
  1.15 to 1.18.

## Tests

`tests/unit` exercises one component each with synthetic ground truth (recording and
scoring have `test_recording.cpp` and `test_evaluation.cpp`). `tests/integration`
runs detectors, the tracker, video replay and the whole pipeline on generated images and a
generated Motion-JPEG clip (`tests/support/synthetic.hpp`). The `smoke.*` CTest entries run
the real `aeroforge-track` executable headless on that clip and on failure cases. No test
needs a camera, a window, a GPU, Python or a drone.

## Decisions

Recorded in `docs/adr/`.
