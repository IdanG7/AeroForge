# Tiercel

A C++20 framework for real-time visual tracking, range estimation and follow-control
research, with a built-in simulator. Version 0.1.0. Formerly named AeroForge; recordings made
under that name still load.

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**What it is today:** a desktop application that tracks a target you select in a webcam
feed or a recorded video, estimates where it is relative to the camera, and computes
follow commands for a *simulated* vehicle.

**What it is not:** it does not fly anything. There is no connection to a real aircraft
in this repository, and the command path refuses any vehicle that is not a simulator.
See [docs/SAFETY.md](docs/SAFETY.md).

The honest state of every subsystem, with the evidence, is in
[docs/IMPLEMENTATION_STATUS.md](docs/IMPLEMENTATION_STATUS.md).

## Features

- Click-and-drag target selection, tracked by a CPU tracker (Kalman prediction, template
  matching and ORB features). No GPU and no Python required.
- Colour-blob and ArUco marker detectors.
- Optional learned tracker (`type: vit`, OpenCV TrackerVit, CPU only, needs one model file
  from `models/`).
- Recording of a run to a directory, replay of it, scoring against ground-truth boxes, and a
  small tool to draw those boxes.
- People perception on the CPU: person detector, multi-person tracker, owner lock by an
  ArUco tag, body pose, people count range and arm gestures that produce logged intents
  only (see "People, owner lock and gestures").
- Webcam input and video file replay with deterministic timestamps.
- Range from apparent size or from a ground-plane intersection.
- PID follow controller, exercised closed-loop against a kinematic simulator.
- A single safety gate: hold-to-enable or toggle, latched e-stop, speed limit, geofence,
  stale-target rejection, simulation-only actuation.
- ImGui window with video, tracking state, per-stage timings, telemetry and safety state.
- Headless mode with a JSON report, used by the automated tests.
- YAML configuration with validation and readable error messages.
- Optional deep-learning tracker through a Python subprocess (PyTracking, Windows only).
- Optional multi-object association through the Norfair Python service (macOS and Linux
  only, not yet run against the current pipeline).

## Quick start

Full instructions, platform status and troubleshooting:
[BUILD_INSTRUCTIONS.md](BUILD_INSTRUCTIONS.md). The first build compiles all dependencies
and takes 30 to 60 minutes.

```powershell
git clone https://github.com/IdanG7/Tiercel.git
cd Tiercel
git clone https://github.com/microsoft/vcpkg.git vcpkg
git -C vcpkg checkout adf54cf279585302d29f6789b85f56a9c4b7c75b
.\vcpkg\bootstrap-vcpkg.bat -disableMetrics

cmake --preset win-rel
cmake --build --preset win-rel --parallel
ctest --preset win-tests
```

On macOS and Linux use `./vcpkg/bootstrap-vcpkg.sh` and the `mac-rel` / `linux-rel`
presets. Windows with Visual Studio 2022 is the only configuration verified for this
revision.

Run it:

```powershell
# Webcam
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --config configs\track_interactive.yml

# Recorded video
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --config configs\track_interactive.yml --input clip.mp4

# No window, JSON report on stdout
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --headless --config configs\track_interactive.yml --input clip.avi --roi 100,120,64,64
```

Controls in the window:

| Input | Action |
|-------|--------|
| Drag on the image | Select a target (up to five) |
| R | Drop all targets |
| F (hold) | Enable simulated control. Set `safety.require_hold_to_enable: false` to make F a toggle |
| SPACE | E-stop (latched) |
| ESC | Exit |

## Configuration

`configs/track_interactive.yml` is the commented reference. In short:

```yaml
pipeline:
  input:
    type: webcam            # webcam | file | stream
    device: 0
    size: { width: 1280, height: 720, fps: 30 }
  modules:
    - { name: detector, type: interactive }          # or vit, colorball, aruco, pytracking
    - { name: tracker, type: kalman, params: { q: 0.02, r: 0.20 } }   # or norfair
    - name: estimator
      type: size_based                               # or ground_plane
      params: { object_diameter_m: 0.20, fx: 920, fy: 920, cx: 640, cy: 360 }
    - name: controller
      type: pid_velocity
      params:
        desired_offset_m: [-3, 0, 0]                 # 3 m behind the target
        kp: [0.8, 0.8, 0.6]
        kd: [0.1, 0.1, 0.08]
        max_speed_mps: 3.0
safety:
  require_hold_to_enable: true
  stale_timeout_s: 0.5
  limits: { max_speed_mps: 6.0, min_follow_dist_m: 2.0, max_follow_dist_m: 10.0 }
  geofence: { min_alt_m: 3.0, max_alt_m: 60.0, max_radius_m: 120.0 }
```

`object_diameter_m` must be the real size of the object you track. Range from size is
only as good as that number.

## Recording, scoring and annotating

Record a run (the video as the pipeline saw it, per-frame results, target selections), then
replay it by giving the directory as `--input`:

```powershell
# Record. The directory must not already contain meta.json, video.avi, frames.jsonl or events.jsonl
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --config configs\track_interactive.yml --record recordings\desk1

# Replay it, repeating the recorded target selections, and score the result
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --headless --config configs\track_interactive.yml --input recordings\desk1 --replay-events --eval recordings\desk1\groundtruth.jsonl --eval-min-auc 0.5

# Draw the ground-truth boxes (writes <recording>\groundtruth.jsonl by default)
.\build\win-rel\bin\RelWithDebInfo\tiercel-annotate.exe recordings\desk1
```

A recording is `meta.json`, `video.avi` (Motion-JPEG), `frames.jsonl` and `events.jsonl`.
Replayed timestamps keep the recorded spacing and start at 0. `--eval` adds an `evaluation`
block to the report (mean IoU, success AUC, precision at 20 px, centre error, losses). With
`--eval-min-auc` the process exits with code 3 when the success AUC is below the limit or
when no frame was scored. A perfect tracker scores 0.952, not 1. Scoring is single-target.
Annotator keys are listed at the top of `apps/annotate/tiercel-annotate.cpp`; the tool
shows the image 1:1, and a person has not yet used it interactively.

The learned tracker is `configs/track_vit.yml` (`type: vit`). Run it from the repository
root so that `models/object_tracking_vittrack_2023sep.onnx` is found; source, licence and
checksum of the model are in [models/README.md](models/README.md). It was checked with
OpenCV 4.11 only. Results so far are on one synthetic clip and say nothing about real
footage, see [docs/IMPLEMENTATION_STATUS.md](docs/IMPLEMENTATION_STATUS.md).

## People, owner lock and gestures (webcam, no drone)

`configs/track_people.yml` chains a person detector (YOLOX-s), a multi-person tracker
(`bytetrack`, written natively), an owner lock by a worn ArUco tag, body pose, a people
count (a range, not one number) and arm gestures. It uses OpenCV `dnn` on the CPU; no GPU
and no Python. The models are not in the repository. Fetch them from the repository root,
then run from the repository root so the model paths resolve:

```powershell
cmake -P tools/fetch_models.cmake
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --config configs\track_people.yml
```

The fetch script downloads each file listed in `models/*.json` and checks its SHA-256. It
never overwrites an existing file. The YOLOX-s detector and the MediaPipe pose model
(both Apache-2.0) are fetched automatically. RTMPose is a manual install, see
[models/README.md](models/README.md); `configs/track_people.yml` uses MediaPipe pose
(`model: mediapipe_pose`). `configs/detect_people.yml` runs the detector alone.

What is connected and what is not: gestures (recall, confirm, point left, point right)
produce logged intents and nothing else. No intent reaches a controller, the safety gate or
the simulator. A config that has a gesture module and a controller is refused at startup.
With `--record <dir>` the boxes, keypoints, owner, count and intents are also written to
`<dir>/perception.jsonl` (no image data). With `--eval-people <file>` and `--eval-gestures
<file>` a headless run scores tracking and gestures against annotated files, and `--gate`
turns a metric into an exit code; `tiercel-annotate --people` and `--gestures` write those
files. Everything so far was measured on still images and synthetic data on Windows. Nothing
has been run on real camera footage of people. See
[docs/IMPLEMENTATION_STATUS.md](docs/IMPLEMENTATION_STATUS.md), "Stage B".

## Teaching a gesture

The owner can teach the system a new arm pose, such as one arm straight up, and later have it
logged as a "taught" intent with the name given to it. **Everything about this was built and
measured on synthetic stick figures only. Nothing has been tried on a live camera or with a
real person, and what the real pose model makes of a person holding still is not known.** Like
every gesture, a taught one produces a logged intent and nothing else: no intent reaches a
controller, and `--teach` refuses to run at all in a pipeline that has one.

```powershell
cmake -P tools/fetch_models.cmake
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --config configs\teach_gesture.yml --headless --teach wing_up_left
```

Stand in view with the owner tag on you. The schedule is fixed and counted in frame time, from
the first frame that has your keypoints: a lead of 2 s, then for each of 5 demonstrations 3 s to
get into the pose ("3 2 1"), 2 s to hold it ("HOLD") and 2 s to relax, about 37 s in all. The
prompts go to standard error and a JSON report to standard output. A demonstration that was not
usable (the tag was lost, you moved) is repeated after the others, up to 3 times. A recorded
keypoint log teaches in exactly the same way, which is how it is tested. Whether the file can be
written is checked before the first frame, so a path that cannot be used is refused at once and
not after the 37 s.

- `--taught-file <path>` is the file to add to (UTF-8; made when it is not there). Without it the
  file is `%LOCALAPPDATA%\Tiercel\taught_gestures.json` on Windows,
  `~/Library/Application Support/Tiercel/taught_gestures.json` on macOS and
  `${XDG_DATA_HOME:-~/.local/share}/tiercel/taught_gestures.json` on Linux. It holds numbers,
  the gesture's name and the time it was made, and no images.
- `--teach-demos <n>` (3 to 20, default 5) and `--teach-replace` (teach a name again; without it a
  name that is in the file is refused and the file is left alone). The gesture is saved only when
  as many demonstrations were kept as were asked for: a run that ends early (the recording runs
  out, `--max-frames` is reached) or that has too few usable demonstrations after the repeats is
  refused, and the report says how many were kept of how many were asked for.
- The name is 2 to 32 characters (`a-z`, `0-9`, `_`, starting with a letter) and not `recall`,
  `confirm`, `point_left`, `point_right`, `taught` or `unknown`.
- The file is written only when the report's verdict is `ok` (which needs every demonstration
  asked for to have been kept, see above). A pose that looks like recall,
  confirm or a point, or like arms at rest, or like another taught pose, is refused with the
  reason, and so is one that is not held the same way each time. With the synthetic noise only
  poses far from every fixed gesture were accepted (for example one arm straight up, or the
  forearms across the body).
- Teaching needs a keypoint source and an owner source in the config (`owner_aruco` with
  `pose_rtmpose`, or `keypoint_replay`, whose log carries the owner) and no controller.
- Exit codes: 0 the gesture was saved; 1 a usage or setup error (bad arguments, a refused config
  or name, a file that cannot be read or written), or the `--report` file could not be written (as
  in a tracking run; the gesture may have been saved all the same, and the message says whether it
  was); 2 no frame was processed; 3 the gesture was refused, or in the window it was not saved
  (Esc, the window closed, the recording ran out), and nothing was written. A run that was quit
  says "teaching was quit before saving; nothing was written", and when the gesture would have been
  accepted, that it was; it does not say the gesture was refused. The `note` of the report says the
  same.
- The report, in both modes, also has the numbers a real session has to bring back, whatever the
  verdict: under `demonstrations`, one entry for each demonstration tried (kept or not, and why not,
  how many frames arrived, how many were usable and how many were expected, and the median and the
  jitter of each of the six features, in degrees and shoulder widths). In the window, one thrown
  away with Backspace (finished, or stopped while it ran) is still there, with `"discarded": true`,
  `"kept": false` and the reason it was not used, if any; it is not in the gesture or in `measured`.
  Under `measured`, what the
  kept ones give together (centre, spread, typical jitter, the tolerance before the floor and the
  cap, and the tolerance). For an accepted gesture these are the numbers in the file.

### Teaching in the window

Without `--headless` the same command opens a window with the camera picture and large text on
it, and you give the keys yourself instead of following the fixed schedule:

```powershell
.\build\win-rel\bin\RelWithDebInfo\tiercel-track.exe --config configs\teach_gesture.yml --teach wing_up_left
```

| Key | What it does |
|---|---|
| `T` | Starts the next demonstration: 3 s to get into the pose (a big 3, 2, 1), then 2 s to hold it (HOLD and a bar), then it waits for `T` again. Ignored while a demonstration runs. Refused, with the reason on the screen, when the owner is not in view |
| `Backspace` | Stops the demonstration that is running (nothing before it is touched), or, when none is running, throws away the last one, kept or not |
| `Enter` | Saves. Only when every demonstration asked for is kept and the verdict is ok; otherwise the screen says what is missing. Nothing is written by any other key |
| `Esc` | Quits and writes nothing, in any state |

The picture shows, at a size meant to read from 2 to 3 m: what to do now, which gesture and "kept k
of K", whether the owner tag is seen, whether all six arm points (both shoulders, elbows and
wrists) are seen, and if not which are missing (or that an arm points at the camera), the measured
frame rate, a bar and the seconds left during a hold, what happened to the last demonstration and
why it was not used, the verdict with its reasons once three are kept, and what each key does. It
refuses what the headless mode refuses: a controller in the config, no owner source, no keypoint
source, a bad or taken name, a file that cannot be written, and `--eval*`, `--gate` or
`--replay-events`. It needs a display, so it cannot run in CI.

**The window has never been tried on a live camera, or with a real person, by anyone.** It was
opened once, on one Windows machine, with a replayed synthetic keypoint log and scripted key
presses. `Backspace` was not pressed in the window, and no camera or person was involved. What
the logic does is tested without a window (`tests/unit/test_taught_live.cpp`,
`test_taught_overlay.cpp`), and `--teach-keys "<time>:<key>,..."` (with `--headless`; a test aid
that never opens a window) runs it end to end from a replayed log, for example
`--headless --teach wing_up_left --teach-keys "2:T,9:T,16:T,23:T,30:T,36:Enter"`.

### First real session (for the owner)

Not done yet. A checklist for the first time at the camera, so that the numbers the project is
missing come back:

1. Fetch the models (`cmake -P tools/fetch_models.cmake`), wear the tag, and run the window command
   above from the repository root. Check the picture first: "Owner tag: seen" and "Arms: all six
   points seen" while you stand where you will teach. If they are not, move before anything else.
2. Teach 2 or 3 gestures, each into the same file (`--taught-file`), for example `wing_up_left` (left
   arm straight up, right arm down), `fore_cross` (upper arms down and a little out, forearms across
   the body) and a third of your own. Use `--report <path>` to keep each report. Also try a pose
   that should be refused (both arms in a Y) to see the reason on the screen.
3. Write down, for each, from the report: the frame rate shown on the picture; for every
   demonstration `frames_usable` against `frames_expected`; the `jitter` of the six features of
   every demonstration; `measured.tolerance` and `measured.raw_tolerance` (are they at the floors,
   12 degrees and 0.20 shoulder widths, or near the caps, 30 degrees and 0.60?); the agreement
   between demonstrations; and every refusal and warning. Put them in
   `docs/IMPLEMENTATION_STATUS.md`. These decide the open questions of
   [plans/stage-b9-taught-gestures.md](plans/stage-b9-taught-gestures.md) (the factor 3 on the
   jitter, the separation margin).
4. The mirror check, once: does the pose model swap left and right on the mirrored webcam picture?
   Raise your own left arm and teach it. In the report, `measured.centre` is in the order
   `upper_left_deg`, `fore_left_deg`, `upper_right_deg`, `fore_right_deg`, `reach_left_sw`,
   `reach_right_sw`. With your left arm up and your right arm down, `upper_left_deg` (the first)
   about 175 and `upper_right_deg` (the third) about 6 means the labels are yours; the other way
   round means they swap. Then set `mirror: false` under `pipeline.input` in a copy of the config and
   do the same, or run `configs/track_people.yml` with `mirror` on and off and point left (after a
   confirm) to see whether the logged intent says `point_left` or `point_right`. The taught file
   records the mirroring it was taught under, and a file taught with the other setting is refused.
5. Then run `configs/track_people_taught.yml` with the file you made and see whether each pose is
   recognised, and what everyday movement does (the intents go to the log only).

To use what was taught, set `file` in `configs/track_people_taught.yml` to the taught file. The
module refuses a file that is damaged or was taught under another pose model or camera mirroring.
By default a taught pose counts only within 5 s after the owner's confirm. Taught windows in a
ground-truth file for `--eval-gestures` are `{"start": 200, "end": 240, "gesture": "taught",
"name": "wing_up_left"}`, and the metrics `taught_recall`, `false_taught`, `taught_confusions` and
`taught_during_recall` can be used with `--gate`. The integration tests teach two poses from
generated logs, score a run on generated windows and gate on those metrics
(`tests/integration/CMakeLists.txt`). The design and what was measured are in
[plans/stage-b9-taught-gestures.md](plans/stage-b9-taught-gestures.md).

## Norfair tracking service (optional, macOS and Linux)

`type: norfair` sends each frame's detections to a separate Python process running
[Norfair](https://github.com/tryolabs/norfair), which assigns persistent track ids.

```bash
cd services/norfair
./run.sh        # creates a virtual environment, installs dependencies, listens on /tmp/tiercel_norfair.sock
```

```bash
./build/mac-rel/bin/tiercel-track --config configs/track_norfair.yml
```

```yaml
- name: tracker
  type: norfair
  params:
    socket_path: "/tmp/tiercel_norfair.sock"
    timeout_ms: 500
    auto_reconnect: true
    reconnect_max_interval_s: 10.0
```

If the service is not running, detections pass through unchanged and the tracker retries
with exponential backoff. The link is a Unix domain socket, so it does not work on
Windows: there the tracker stays in pass-through. Each update waits up to `timeout_ms`
for the service, on the frame loop. Tuning is described in
[services/norfair/README.md](services/norfair/README.md).

## Documentation

| Document | Contents |
|----------|----------|
| [docs/IMPLEMENTATION_STATUS.md](docs/IMPLEMENTATION_STATUS.md) | What is verified, unverified, broken or missing, with test evidence |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Data flow, libraries, frames, timestamps, IPC protocol |
| [docs/SAFETY.md](docs/SAFETY.md) | What the safety gate does and what is not covered |
| [docs/TECHNICAL_DEBT.md](docs/TECHNICAL_DEBT.md) | Prioritised backlog |
| [docs/ROADMAP.md](docs/ROADMAP.md) | Milestones and their exit checks |
| [docs/HARDWARE_COMPATIBILITY.md](docs/HARDWARE_COMPATIBILITY.md) | DJI Mini 2 / iOS SDK research and the bench test plan (nothing tested on hardware yet) |
| [docs/adr/](docs/adr/) | Design decisions |

## Hardware

No aircraft is supported. The first planned hardware target is read-only video and
telemetry from an original DJI Mini 2 through an iPhone; that work is at the research
stage. If you fly anything near this software, a human pilot flies it, within your local
rules, and Tiercel only watches.

## License

MIT, see [LICENSE](LICENSE).

Built on [OpenCV](https://opencv.org/), [Eigen](https://eigen.tuxfamily.org/),
[Dear ImGui](https://github.com/ocornut/imgui), [GLFW](https://www.glfw.org/),
[yaml-cpp](https://github.com/jbeder/yaml-cpp), [spdlog](https://github.com/gabime/spdlog),
[fmt](https://github.com/fmtlib/fmt), [nlohmann/json](https://github.com/nlohmann/json) and
[Catch2](https://github.com/catchorg/Catch2).
