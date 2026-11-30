# Stage B: perception on a webcam (design)

Status (2026-11-30): **B0 to B7 are implemented and measured on still images and synthetic
data, on Windows only. B8 (real clips), B9 (taught gestures) and B10 (voice) are not started.**
The code is in the working tree of branch `feat/stage-b0-scaffolding`, uncommitted and not
merged; CI has not run on it, so macOS and Linux are
unverified. Nothing has been run on real camera footage of people. Results and the list of what is not
verified: `docs/IMPLEMENTATION_STATUS.md`, "Stage B". The sections below are the original design
(written 2026-11-29) and are kept as written; where the work found them wrong, the next
section says so. Facts in the design are marked **[verified]** (read from a primary source) or
**[unverified]**. Parent plan: `plans/tracker-and-product-roadmap.md`, section 3, stage B.

## Corrections found during the work

- The Zoo YOLOX demo feeds the detector **RGB**, not BGR (`demo.py` converts; `demo.cpp` swaps
  channels). `person_yolox` does the same. On the 7 test stills RGB against BGR could not be told
  apart, so this follows the demo and is not a measured improvement.
- **Both pose candidates run under `cv::dnn`** (OpenCV 4.11). Section 4 listed this as the
  largest unknown for both. MediaPipe pose: 42 of 42 arm keypoints on 7 stills, about 13 ms per
  person. RTMPose-t: 42 of 42 at about 10 ms per person on one machine during development. No
  ONNX Runtime was needed.
- Module order is now **checked** when `Perception` is built (`require_perception_order`): the
  owner lock before the pose model, gestures after keypoints and (unless `require_owner: false`)
  after the owner, and a pose model and `keypoint_replay` never together. The design did not
  have this; a wrong order ran without error and did nothing.
- Confirm and point need the owner's tag **seen within 0.3 s** (`owner_fresh_grace_s`) on that
  track, with the owner on that track on every frame since. Section 3 said only "owner only".
- The pose module is capped at `max_people` (default 3) per frame, the owner first and the
  others in rotation, as the risk section expected; it is not a design change but it does slow
  holds for other people (`docs/TECHNICAL_DEBT.md` 2.25).
- The `--record-consent` flag of section 6 was missed by every milestone and added at
  integration: `--record` with a config that has a person detector or any perception module is
  refused without it, before anything is opened or written. Still missing from section 6: the
  consent is not noted in the recording's `meta.json`. With consent given, `perception.jsonl`
  is written beside the recording and holds no image data.

## Decisions after B1 to B7

Taken by the owner on 2026-11-30, all four as recommended. Results are from synthetic data and
a clip with no people in it; none is confirmed on real footage.

1. **Tracker coast limit: in seconds.** `max_coast_s`, default 1.5, replaces `max_coast_frames`
   (a config that still sets the old key is refused with the new name). The limit was a frame
   count, so its length changed with the frame rate. On the 20 synthetic scenes identity
   switches went from 20 to 10 and recall from 0.988 to 0.990; the 10 left are swaps while two
   boxes overlap.
2. **Stretching triggers recall: accepted for now.** All 32 false recalls in 25.1 simulated
   minutes (1.27 per minute against the 0.1 target) came from stretching with arms overhead. A
   false recall is a stop request, the safe direction. Nothing was changed; the target is still
   missed and the test stays tagged `[!mayfail]`. To revisit with real footage: require the
   person to be still, or choose a different recall pose.
3. **Default pose model: MediaPipe pose** (Apache-2.0, fetched and hash-checked by the script).
   RTMPose (manual install from a zip, weights licence not stated) stays available with
   `model: rtmpose`. The config type is still called `pose_rtmpose`.
4. **Detector speed: detect on one frame in N.** `detect_every` on `person_yolox` (default 1, so
   nothing changes unless it is set). On the other frames the tracker moves its tracks on
   prediction (`ITracker::advance`) and outputs them as `Predicted`. Measured:

   | `detect_every` | frames per second (file, no people, i5-11600K) | tracker recall | identity switches | false outputs |
   |---|---|---|---|---|
   | 1 | 4.8 | 0.990 | 10 | 14 |
   | 2 | not measured | 0.980 | 14 | 77 |
   | 3 | 13.4 | 0.967 | 8 | 154 |
   | 5 | 20.3 | 0.942 | 22 | 113 |

   Tracker columns: 20 synthetic scenes at about 30 frames per second, a predicted box counted
   when it overlaps the true one at IoU 0.5. What this does not fix: a frame with a detection
   still blocks for about 195 ms (the detector is on the pipeline thread); the pose model runs
   only on measured tracks, so pose and gestures get no more frames than the detector; and
   `--eval-people` counts only measured boxes, so its recall drops to about 1/N by construction
   (`docs/TECHNICAL_DEBT.md` 2.39). Left at 1 in `configs/track_people.yml` until it is
   measured on real clips (B8).

## 1. Scope

On a webcam, with no drone: detect people, track several at once, count them, lock onto the
owner, read whole-arm gestures. Later in the stage: taught gestures and voice.

Not in scope, and enforced in code (section 6): nothing in stage B is connected to a control
output. Gestures and voice produce *intents* that are logged and scored, nothing more.
Physical actuation stays disabled.

## 2. What fits the current code and what does not

Fits as is:
- A person detector is an ordinary `IDetector`.
- A multi-person tracker is an `ITracker` (`update(dt, detections)` returns tracks with ids).
- The ArUco detector is reused unchanged for the owner tag.

Does not fit:
- Pose, owner lock, counting and gestures need the frame plus *all* tracks, and feed no
  estimator or controller. `Pipeline` passes only `tracked.front()` onward.
- `--eval` scores one target.

Smallest additions:
- New header `include/aeroforge/perception.hpp`: `Keypoints` (17 COCO points with
  confidence and a `Validity`), `Intent`, `PerceptionOutput`, `IPerceptionModule`, and a
  `Perception` runner built from a new config list `pipeline.perception:`.
- New library `af_perception`, depending on `af_core` and `af_vision` only.
- The app's `Engine` runs `Perception` after `pipeline_.step()`. Intents never enter
  `Pipeline`.

Untouched: `core.hpp` (`Detection` unchanged; keypoints are keyed by track id),
`plugin.hpp`, `pipeline.hpp`, `safety.hpp`, `recording.hpp`, every existing module.

Things in the existing code this design has to work around:
- `CMakeLists.txt` does not list OpenCV `dnn`; the vit tracker gets it indirectly.
- The config loader silently ignores unknown keys, so `perception:` would be dropped
  without an error until B0 adds it.
- `Pipeline::step` skips the tracker on the first frame and after a gap of 1 s or more, and
  then emits detections with id -1. Perception modules ignore ids below 0.
- With a multi-person tracker configured, single-target `--eval` must refuse or warn.

## 3. Modules

| Module | File | `type:` | Validity |
|---|---|---|---|
| Person detector | `src/vision/detector_person_yolox.cpp` | `person_yolox` | Fresh; nothing below the score threshold |
| Multi-person tracker | `src/tracking/bytetrack_tracker.cpp`, `src/math/assignment.cpp` | `bytetrack` | matched: Fresh; coasting: Predicted; tentative tracks not output |
| Pose | `src/perception/pose_dnn.cpp` | `pose_rtmpose` | box too small or low confidence: Invalid; track only Predicted: Unavailable (pose not run) |
| Owner lock | `src/perception/owner_aruco.cpp` | `owner_aruco` | Fresh while the tag is seen inside the box; Predicted while the track holds without it; released when the track dies |
| People count | `src/perception/people_counter.cpp` | `people_count` | Stale if no tracker is configured |
| Arm gestures | `src/perception/gesture_arm.cpp` | `gesture_arm` | needs Fresh keypoints for the whole hold |
| Keypoint replay | `src/perception/keypoint_replay.cpp` | `keypoint_replay` | as recorded |

**Count as a range.** A track counts once its id has lived 0.5 s. `count_high` is the number
of counted tracks. A track born close in time and place to one that just ended is a possible
duplicate; `count_low` = max(most people seen at once, `count_high` minus possible
duplicates).

**Gesture vocabulary (first version).**
- Recall / stop: both wrists above the head. Shorter hold than the others, and it wins over
  anything pending.
- Confirm: both arms out level (T pose). Expires after 5 s.
- Point left / point right: one arm straight out, the other down; gives a bearing.

Angles are normalised by shoulder width. Hold about 1 s, then a 2 s pause before the next
gesture is accepted.

## 4. Models

| Use | Candidate | What is known |
|---|---|---|
| Person detector | YOLOX from OpenCV Zoo (`object_detection_yolox_2022nov.onnx`, YOLOX-s, 640 input) | Apache-2.0, COCO AP 0.405, has a C++ demo, stated for OpenCV 4.8 or later **[verified: opencv_zoo]**. Decode: grid and stride [8,16,32], score = objectness x class, person is class 0 **[verified: yolox.py]**. Letterboxing is ours to write. CPU speed on our machine: unknown |
| Smaller detector | YOLOX-Nano / Tiny (416 input) | Proposed by the design for speed. Not in OpenCV Zoo; source, licence of the weights and cv::dnn compatibility **[unverified]** |
| Pose, first choice | RTMPose-t or -s, 17 body keypoints, 256x192 input | MMPose code Apache-2.0 **[verified]**; weights are trained on mixed datasets whose terms were not checked **[unverified]**; no report found of it running under cv::dnn **[unverified]** |
| Pose, fallback | OpenCV Zoo MediaPipe pose (`pose_estimation_mediapipe_2023mar.onnx`) | Apache-2.0, runs under cv::dnn, 33 keypoints **[verified]**. Needs its own person detector and a rotated crop; one run per person |
| Association | ByteTrack, written natively from the paper | MIT **[verified]**; algorithm steps read from the reference code **[verified]**; default thresholds **[unverified]** |
| Last resort | ONNX Runtime (vcpkg `onnxruntime`, MIT **[verified]**) | only if cv::dnn cannot run a model. Build support on our three platforms **[unverified]** |

**The largest unknown:** no source confirms that these models load and run correctly in our
OpenCV 4.11 build. Stage A already hit one 4.11 bug. B2 and B6 start with a load-and-run
check before anything is built on top.

**Model files** are not committed (the 715 KB VitTrack file stays as the exception). Each
model gets a manifest `models/<id>.json` with url, SHA-256, size, licence and source;
`cmake -P tools/fetch_models.cmake` downloads and checks the hash; the loader checks the hash
again at load time. CI caches `models/` keyed on the manifests, and a missing model fails CI
rather than skipping silently.

## 5. Milestones

Each is one pull request and ends in a headless test that runs in CI.

| # | Content | Acceptance measurement |
|---|---|---|
| B0 | Scaffolding: `perception.hpp`, the runner, config `perception:` list, SHA-256, model fetch script, Hungarian assignment, stub factories for every module, app runs perception and reports it, the intents guard | SHA-256 against the standard test vectors; Hungarian against brute force; a config with a gesture module and a controller is refused; smoke run with an empty perception list |
| B1 | Multi-person and gesture scoring; `aeroforge-annotate --people` and `--gestures` | hand-computed cases: exact ID-switch count, count in range, false triggers per minute; a gate that must fail |
| B2 | Person detector | load-and-run check first. Then stills with annotated people: recall at IoU 0.5; a blank frame gives 0 detections; time per frame reported |
| B3 | Native ByteTrack | seeded synthetic boxes (crossings, 1 s occlusions, 10% misses, false positives, jitter): ID switches and recall |
| B4 | People counter | 200 seeded scenarios with deliberately broken tracks: the true count is inside the range in at least 95%; mean range width reported |
| B5 | Owner lock by ArUco tag | synthetic frames, tag drawn on one of two moving boxes: zero wrong-lock frames; lock within 5 frames; holds through a 30-frame tag occlusion |
| B6 | Pose | load-and-run check first. Then stills with annotated arm keypoints: PCK@0.2 on the arm keypoints |
| B7 | Arm gestures, keypoint replay | synthetic stick figures with distractors (waving, walking, stretching) plus real keypoint-only logs: zero missed recalls; false triggers at most 0.1 per minute; latency reported |
| B8 | Full chain on real annotated clips | run locally, numbers recorded in `docs/IMPLEMENTATION_STATUS.md` |
| B9 | Taught gestures (nearest neighbour on keypoint sequences with a rejection margin) | look-alike rejection rate |
| B10 | Voice as a second intent source | command accuracy and false accepts on recorded audio |

Order: B0 first. Then B1 to B7 in parallel, each in its own worktree with its own files (B0
creates every file as a stub so no two milestones create or edit the same one; the only
shared edits are append-only test registrations). Then B8. B9 and B10 after that.

Thresholds written as "recall" or "PCK" without a number are set after the first
measurement, with a margin, as in stage A.

## 6. Privacy and safety, in code

- The counter's core takes boxes and timestamps only. It never receives pixels and stores
  ids, times and the last box; its report is numbers.
- The perception log holds boxes and keypoints, never imagery.
- Recording video with people modules configured needs an explicit `--record-consent` flag,
  noted in `meta.json`.
- Intents cannot reach control: `af_perception` may not link `af_control` (configure-time
  check); the loader refuses a gesture or voice module together with a controller; a test
  checks that simulator commands are identical with and without gesture input.
- Stop / recall is accepted from anyone tracked. Every other gesture only from the owner and
  only after a confirm.
- CI gates on zero missed recalls and on the false-trigger rate.

## 7. Decisions for the owner

| # | Question | Recommendation |
|---|---|---|
| 1 | Pose model | try RTMPose under cv::dnn; if it does not run, MediaPipe pose from OpenCV Zoo; ONNX Runtime only if both fail |
| 2 | Detector size | start with the Zoo YOLOX-s because it is verified; measure speed; look for a smaller one only if it is too slow |
| 3 | Real clips in git | no video in the repository; keypoint logs and annotations only |
| 4 | Where model files live | downloaded from their original source, pinned by SHA-256; mirror as release assets later if a source disappears |
| 5 | Who can stop it | anyone who is tracked |
| 6 | Consent flag for recording people | yes |
| 7 | Owner lock by a worn tag first | yes (roadmap decision 3, still open) |
| 8 | Threads | none in stage B; measure dropped frames first |

## 8. Risks

- cv::dnn 4.11 may not run one of the models (section 4). Found out in the first hour of B2
  and B6, not later.
- Speed: detector plus pose per person on a CPU may not reach the camera's frame rate. Pose
  is capped at 3 people and skipped for small boxes.
- Test images of people need a licence that allows committing them (CC0) or the owner's own
  pictures.
- Gesture range in metres is unknown until measured on real clips (B8).
- Pull request 2 (stage A) has not yet passed CI on macOS and Linux; stage B branches from
  `master` after it merges.
