# Stage B9: taught gestures (design)

Status (2026-11-30): **approved by the owner on 2026-11-30, with all eleven recommendations of
section 8 accepted and B9.0 (gesture holds at low frame rates) to be done first. B9.0 and B9.S
(scaffolding) and B9.1 to B9.6 are merged into `master` (pull requests 4, 5 and 6). The code of
B9.7 (teaching in the window) is built on branch `feat/stage-b9-7-window` (see below); the
real session of B9.7 needs the owner at the camera and has not happened.**

B9.0 as built differs from section 2.5 in one place: the owner grace follows the frame rate
only when three frame intervals exceed `max_gap_s` (about 20 frames per second and below),
so that a grace set to 0 still means 0 at 30 frames per second. Measured at 5 frames per
second on synthetic figures: 6 of 200 recalls held 2 s missed with `max_missing_frames` 2,
0 with 4 (target was 0); see `docs/TECHNICAL_DEBT.md` 2.40.

After B9.0 the owner chose `max_missing_frames` 4 and half a frame of jitter tolerance, and a
security audit of the gesture rules found ways for a non-owner to get a confirm or point
issued (`docs/TECHNICAL_DEBT.md` 2.41). The rules of section 2.5 that B9.4 must follow are
therefore the ones now in `src/perception/gesture_arm.hpp`, not the ones written below:
- an owner-only intent is issued only when the tag was seen on the track on the issuing frame
  or the one before; the grace lets a hold continue, never complete;
- for owner-only gestures a judged frame out of the pose breaks the hold (one in a row
  tolerated; the pose on at least 80% of judged frames); only unjudgeable frames are bridged;
- grace and gap stay below the hold time minus one frame; the gap is capped at 1.5 s; owner-only
  gestures are refused below 3 frames per second;
- the frame-rate allowance fades in between 30 and 20 frames per second, so behaviour at 30
  is unchanged.
From the scaffolding review, for later milestones: the module factory needs the setup
description of section 4.1 as an extra argument (B9.4); saving needs an explicit replace flag
and loading needs the expected setup (B9.3); file paths should be UTF-8 with
`std::filesystem` inside, for Windows user folders with non-ASCII names (B9.3).

**B9.1 (features, distance, canonical figure, separation) is built on branch
`feat/stage-b9-taught`, not yet committed.** What it measured on synthetic figures, and where
that differs from this design:
- Angle jitter per frame: 5.09° upper arm, 5.83° forearm. Matches the 5 to 6° estimate of
  section 2.4.
- Reach jitter per frame: 0.10 to 0.16 sw, not the 0.07 sw estimated in section 2.4 (the
  shoulder width that reach is divided by is itself noisy). With the reach cap at 0.45 sw the
  "moved during the hold" limit is 0.15 sw, so clean synthetic demonstrations would often be
  refused, and 3·w (0.30 to 0.48 sw) would not sit at the floor. **The reach floor and cap must
  be raised before B9.2.** Done on the owner's decision of 2026-11-30: floor 0.20 sw, cap 0.60 sw.
- The test pose `low_v` (50/50) of section 6 is refused, correctly: at the 12° floor its box
  inflated by 1.5 reaches `point_left`. `shallow_v` (40/40) takes its place in
  `accepted_test_poses()`; `test_poses()` still holds the design's list.
- `y_pose` and `cactus` overlap recall, as the design expects.
- The canonical figure is built from the four angles only; the reach features do not move it.

**B9.2 (the teaching session) is built on the same branch, not yet committed.** Measured on
noisy synthetic demonstrations, 5 demonstrations per session, 100 sessions per pose:

| Pose | Accepted at 30 fps | Accepted at 5 fps |
|---|---|---|
| `wing_up_left` | 100 | 94 |
| `fore_cross` | 100 | 95 |
| `out_and_up` | 9 | 51 |
| `shallow_v` | 0 | 17 |

- With the synthetic noise the tolerances come out at 15 to 17° and 0.26 to 0.38 sw, not at
  the floors (3·w with w near 5 to 6°). Inflated by 1.5 for the separation checks that is
  about 25°, which reaches recall from `out_and_up` and `point_left` from `shallow_v`. So on
  synthetic figures only poses far from every fixed gesture can be taught. **Open.** Whether
  this matters depends on the jitter of the real pose model on a person holding still, which
  is not measured; the synthetic 0.05 sw per point may be pessimistic. To settle before B9.6:
  measure real jitter, then choose between a smaller factor than 3·w, matching on a value
  smoothed over a few frames, or a smaller inflation.
- At 5 fps about one demonstration in five is dropped, mostly as "moved during the hold":
  the jitter estimate from about 7 frames is itself noisy. At 30 fps it is 0 to 4%. Open.
- At 5 fps the agreement warning (a demonstration below 80%) shows in about 80% of
  `wing_up_left` sessions. Open.
- As built: a demonstration is discarded when the owner is absent, not freshly seen or on
  another track on any frame; a session keeps at most 20 demonstrations and 60 attempts; a
  bad, reserved or duplicate name and a full file (8 gestures) are refused when the session
  is created; the separation checks run only when no tolerance exceeded its cap.

**B9.7, code only (teaching in the window), is built on branch `feat/stage-b9-7-window`.**
`tiercel-track --config <cfg> --teach <name>` without `--headless` opens the window. Keys: T
starts the next demonstration (prepare 3 s, capture 2 s), Backspace stops a running one or
throws away the last one, Enter saves only when every demonstration asked for is kept and the
verdict is ok, Esc quits and writes nothing. The overlay shows the state and countdown, kept k
of K, whether the owner's tag is seen, the arms (all six points, which are missing, an arm
toward the camera), the measured frame rate, the last demonstration's problem and the verdict
with its reasons. The logic (`LiveTeach`) and the drawing are separate from the window and
unit-tested without one; `--teach-keys "<time>:<key>,..."` is a test aid that scripts the keys
by frame time in a headless run. As built, where it differs from section 3.3:
- T after K demonstrations are kept is refused, so a run always has exactly K;
- a demonstration that loses the owner is flagged at once but runs to its end;
- Esc, a closed window or the source ending before Enter exits with code 3 (nothing saved);
  Esc asks for no confirmation, as section 3.3 says. Open: whether it should;
- the teach report (both modes) lists every attempt with frames usable and expected, the
  median and jitter of each feature, and the raw and clamped tolerances, also for a refused
  gesture. These numbers are computed beside the session (`taught_measure`), which gives none
  back when it refuses; a test checks they agree for accepted gestures.
Exercised: the window was opened once on a Windows machine with a replayed synthetic log and
scripted key presses (T, Enter, Esc). **Never exercised: a live camera, a person, the real
pose model, a real tag, Backspace in the window, Linux and macOS, readability at 2 to 3 m.**
For the real session, the checklist is in the README ("First real session"). The numbers to
bring back: frame rate, frames usable against expected, the six jitters per demonstration, raw
and clamped tolerances, agreement, every refusal, and the mirror check. They settle the open
items of `docs/TECHNICAL_DEBT.md` 2.42 (a), (b) and (e).

**B9.6 (headless teaching in `tiercel-track`) is merged (pull request 6).** After review, an
empty `--taught-file` is a usage error and a run that stops before its schedule finishes is
refused even when every demonstration was kept.
`tiercel-track --headless --config <cfg> --teach <name> [--taught-file <path>] [--teach-demos N]
[--teach-replace]` runs the schedule of section 3.2 on frame times, prints the report as JSON
and writes the file only when the gesture is accepted. As built, where it differs from
section 3.2:
- any unusable demonstration is repeated after the planned ones (up to 3 extra), not only one
  lost to the owner lock;
- teaching stops as refused when no owner is seen for 60 s of frame time;
- a run that ends with fewer demonstrations kept than asked for is refused and writes nothing
  (the session alone would accept 3);
- the target file is checked for writing before the first frame;
- `--teach` (in B9.6 only with `--headless`) cannot be combined with `--eval*`, `--gate` or
  `--replay-events`; it is refused with a controller in the config and again if the built
  pipeline reports one;
- exit codes: 0 saved; 1 usage or setup error; 2 no frame processed; 3 gesture refused.
Measured in the integration tests, on synthetic logs: teaching from a replayed log writes the
same file as a `TeachSession` given the same frames; a scored run with `wing_up_left` and
`fore_cross` detected 6 of 6 taught windows with 0 false taught intents, 0 confusions and 0
taught intents during a recall. The gate in the test is `taught_recall >= 0.66`, set below
the measured value so that a last-bit difference between platforms does not fail the build.
The same run shows one recall outside any window during the everyday-movement segment, from
the fixed gestures; not investigated. The shipped `configs/track_people_taught.yml` has a
placeholder path for the taught file.

**B9.3 (file load and save), B9.4 (the `gesture_taught` module) and B9.5 (scoring and
annotation) are built on the same branch, not yet committed.**

B9.3 as built: `load_taught_file(path, expected_setup)` and `save_taught_file(path, file,
replace)`. A file taught under another pose model or mirroring is refused (section 3.7 only
warned); the frame interval is not compared; `nullopt` stands for `setup_check: false`. The
hands-on-hips warning is not run on load. Saving validates with the same rules as loading and
creates its temporary file exclusively. The largest legal file is about 40 kB of a 64 kB limit.

B9.5 as built: a taught window in a truth file is
`{"start":200,"end":240,"gesture":"taught","name":"wing_up_left"}`; an intent matches only
when kind and name both match; results per name are in `by_taught_name`. The overall
`events`, `gesture_recall` and `false_triggers` now include taught windows and intents. The
annotation tool takes `--taught-name <name>` (up to 5) instead of `--taught-file`, so a name is
not checked against a taught file. Its keys and saving were not exercised by hand.

B9.4 as built, where it differs from sections 2.5 and 4: `max_missing_frames` defaults to 4;
a `min_keypoint_confidence` of 0 is refused; a frame the fixed classifier reads with the strict
or any loosened threshold breaks a taught hold; `hold_s` must be at least gesture_arm's
`recall_hold_s`; the timing rules are shared with the fixed gestures through
`gesture::FrameTiming`. With replayed keypoints the pose model is named `keypoint_replay`, so
a file taught on a live camera needs `setup_check: false` to run on a recorded clip. Measured
on synthetic figures, 200 performances per pose, 2 s hold, before the review fixes:

| | 30 fps | 5 fps |
|---|---|---|
| Recognised, `wing_up_left` / `fore_cross` | 192 / 193 | 167 / 169 |
| After a real confirm | 176 / 176 | 122 / 123 |
| Bystander doing the pose | 0 | 0 |
| Owner idle or walking, 26 min | 0 | 0 |
| Fixed gestures read as taught, of 200 each | 0 | 0 |

5 fps is below the 90% target; reach causes most out-of-pose frames. Not measured: rejection
of look-alike poses at 2 and 3 times the tolerance.

From the security audit of B9.2, B9.3 and B9.5 (no critical or high finding; the lower ones
are fixed):
- Section 5 says recomputation "catches edits". It does not: a crafted file whose stored
  demonstrations are consistent with its centre and tolerance loads. What a crafted file can
  do is define any box the floors, caps and separation checks allow, without the checks that
  need frames (agreement between demonstrations, frame counts). It is no worse than a sloppy
  real session. The boundary is trust in the local machine. **Open, the owner's decision
  before intents can command anything:** sign the file with a key from the OS key store, or
  accept this.
- Two gestures with the same angles that differ only in reach are accepted as separate.
  Reach is noisy (0.10 to 0.16 sw per frame). **Open:** require a difference in angle.
- A demonstration now has to fill its capture window (`end_demonstration(t_end)`).
- A symlink at the target path is replaced when `replace` is true. Open, low.

From the safety review of B9.4, fixed with tests: a tag dropout let a held
pose fire twice; an arm pointed at the camera was bridged instead of breaking the hold;
`max_gap_s` could be set above the 1.5 s cap; one confirm could allow a point and a taught
gesture. Left open:
- A recording folder read with `mirror: true` in the config passes the mirroring check
  although recordings are read unmirrored (not confirmed by running).
- The setup records the pose model's name only; another model file under the same name
  passes.
- A relative taught-file path resolves against the working directory, not the config file.
- In the fixed gestures: a repeated timestamp cleared recall holds, so a camera that repeats
  timestamps often could stop recalls. Changed after measurement (`docs/TECHNICAL_DEBT.md`
  2.43): a repeated timestamp is now a frame that is ignored, in the fixed and the taught
  recogniser. A step back in time still clears holds.

From the independent review of B9.1. Fixed: a confidence limit outside (0, 1] now makes a frame
unjudgeable; the "too close to another taught gesture" message names the feature that sets the
separation; the fixed-gesture check also samples the 24 face centres of the box (49 fixed
points, then 2000 random). Left open, to settle with B9.4's measurements and real clips:
- The fixed-gesture check samples the box; it does not prove the box is clear.
- The arms-at-rest range covers arms hanging straight, with a margin taken from the synthetic
  figure. Idle poses with the forearms across the body ("hands clasped in front") are not
  covered, and `fore_cross` is close to one. Real idle poses need real clips (B8).
- The canonical figure has one head height. A person whose head sits lower recalls at a
  smaller wrist rise than the figure does; a second figure with a lower head would cover it.
- No absolute pixel floor on segment length: at the smallest accepted figure (6 px shoulder
  width) a segment can be 1.5 px long and its angle is pixel noise.
- The "same on every platform" test rebuilds the recipe with the same code; a pinned literal
  would be a stronger check.

Parent plans: `plans/stage-b-perception.md` (milestone B9) and
`plans/tracker-and-product-roadmap.md`, section 7. Facts are marked **[verified]** when read in
the code or the plans on 2026-11-30, and **[unverified]** otherwise. Every number in section 6
is a **target** unless it says it was measured. None was measured.

## 0. Things found in the code that B9 depends on

1. **At about 5 frames per second, `gesture_arm` never completes a hold [verified by reading,
   not run].** In `gesture_arm.cpp` a hold continues only if `t - last_pose_s <= max_gap_s`,
   and `max_gap_s` is 0.15 s and is not a module parameter. Live webcam frames are stamped with
   `now_seconds()` when they are read (`webcam_capture.cpp`), and the people chain processes
   about 4.8 frames per second, so frames arrive about 0.2 s apart. Every frame then starts a
   new hold and no recall, confirm or point is ever issued. Every gesture test runs at 30
   frames per second, and file sources are stamped `seq / fps`, so no test and no file-based
   run could have shown this. A taught-gesture module built on the same rule would fail the
   same way. **B9.0 below fixes this first.**
2. **`owner_fresh_grace_s` (0.3 s) is shorter than two frames at 5 frames per second
   [verified by reading].** One frame without the tag breaks a confirm or point hold. Taught
   gestures use the same owner rule, so they would inherit this.
3. `produces_intents("gesture_taught")` already returns true through the `gesture_*` prefix
   rule, and `test_perception.cpp` already expects it [verified]. The isolation check
   therefore covers the new module with no change.
4. Adding an `IntentKind` value breaks the build in every `switch` on it (`to_string`,
   `GestureEvaluator::add`, `color_for_gesture` in the annotation tool) under warnings as
   errors [verified that these switches have no `default`].

## 1. Scope and non-goals

**In scope.** The owner teaches a new **static** arm pose by holding it 3 to 20 times
(default 5) in front of the webcam and gives it a name. The system stores numbers derived from
the keypoints, recognises the pose afterwards, and issues an intent `kind: taught, name:
<name>`. The intent is logged and scored like the fixed gestures, and nothing else.

**Not in scope:**
- Anything reaching control. Intents stay isolated exactly as today.
- Moving gestures (sequences). Discussed in 2.7 and deferred.
- Hand, finger or face poses. Only shoulders, elbows and wrists are used, because they are the
  only keypoints checked for accuracy, on 7 stills.
- Taught gestures from anyone but the owner.
- Replacing or retuning recall, confirm or point.
- Cloud, network, new dependencies, GPU, or models trained at teaching time.
- Any accuracy claim before real clips exist (B8).

## 2. The recogniser

### 2.1 What is measured from the keypoints

**Keypoints used.** Left and right shoulder, elbow and wrist (COCO 5 to 10). The hips (11, 12)
are used only as in `gesture_arm`, to detect a person turned sideways and to give the scale
then. Head, legs and hands are not used.

**The body frame (reused from `gesture_arm`).** The scale is the shoulder width, or the
hip-predicted span when the person is turned. "Outward" for each arm comes from which side its
shoulder is on. This logic lives in an anonymous function in `gesture_arm.cpp` [verified];
B9.0 exposes it as `gesture::body_frame()` so that fixed and taught gestures agree on what
"outward" means.

**Feature vector (6 numbers, "arm_angles_v1"):**

```
x = [ θ_upper_L, θ_fore_L, θ_upper_R, θ_fore_R, reach_L, reach_R ]

for a segment a→b on an arm whose outward sign is o (+1 or -1):
  dx = (b.x - a.x) * o     (positive = away from the body)
  dy = (b.y - a.y)         (positive = down; image y grows downward)
  θ  = atan2(dx, dy) in degrees, in (-180, 180]
       0 = hanging down, 90 = straight out, 180 = straight up, negative = across the body
reach = |wrist - shoulder| / scale     (shoulder widths, "sw")
```

The angle convention is the one `tests/support/synthetic_pose.hpp` already uses [verified], so
a synthetic posture maps directly to its expected features.

**Normalisation:**
- *Position:* angles and ratios do not depend on where the person stands.
- *Scale:* angles do not depend on size; reach is divided by the scale.
- *Image mirroring and seen from behind:* "outward" comes from shoulder geometry, so the angles
  are unchanged.
- *Handedness:* the left/right labels are the pose model's. Whether the pose models swap left
  and right on a mirrored webcam image is **[unverified]**. The webcam is mirrored by default
  [verified]. The file therefore records the setup it was taught under (pose model,
  mirroring), and B9.7 includes a one-minute check at the camera that settles the question.
- *Body lean and camera roll:* **not compensated in version 1.** Angles are measured against
  the image vertical, as the fixed gestures are. Lean is absorbed by the tolerance. If real
  clips show lean causes misses, a torso-axis frame comes in as `arm_angles_v2`, and the
  version string makes old files refuse to load rather than be misread.

**Missing keypoints.** A frame is *unjudgeable* for taught gestures, and never matches, when
any of the following holds:
- any of the six arm points is non-finite or below `min_keypoint_confidence` (0.3);
- the scale cannot be found;
- "outward" is unknown (person turned);
- any segment is shorter than 0.25 shoulder widths (an arm pointing at the camera, whose angle
  is noise);
- the keypoints are not `Fresh`.

Partial matching on the features that are present is **not** done: it is simpler, and it errs
toward missing rather than false triggering. A short run of unjudgeable frames does not break
a hold (2.5).

Cost of this rule, from arithmetic on the synthetic noise model (not a measurement): with 5%
of points lost independently, all six arm points are usable on 0.95^6, about 74%, of frames.

### 2.2 Options

| Option | How it works | For | Against |
|---|---|---|---|
| A. Single template, one global threshold | Mean feature vector; match when the distance is under a fixed radius | Simplest | One radius for all features: forearms jitter more than upper arms. Ignores what the demonstrations say about spread |
| B1. Nearest neighbour over demonstrations | Keep every demonstration; match when the nearest one is within a per-feature tolerance | Uses the spread; can represent a pose done two ways | One bad demonstration creates its own region that triggers falsely. Separation checks become pairwise over examples. Harder to explain a rejection |
| B2. Median template with per-feature tolerance learned from the spread (a box) | Median of per-demonstration medians; per-feature tolerance from the spread between demonstrations and the jitter within them, with a floor and a cap; match when every feature is inside its tolerance | Robust to one bad demonstration. One box per gesture, so separation from other gestures is exact arithmetic. Every rejection can name the feature and the degrees. Tiny file, no training | A pose done in two different ways needs two names. One jittery feature rejects a frame (mitigated by hysteresis and gap tolerance) |
| C. Small learned classifier | Train on demonstration frames against negatives | Can learn correlations between features | Needs negatives, and only synthetic ones exist. 5 demonstrations overfit. Must add rejection of unknown poses anyway. Retraining whenever a gesture is added. Weights in a file are hard to validate against a hostile edit |

### 2.3 Recommendation: B2, the median box with learned per-feature tolerance

- It is the only option where "too close to recall" and "too close to an existing gesture" can
  be checked exactly at teaching time and again at load.
- Its thresholds come from the owner's own demonstrations, with floors and caps that a bad
  session cannot get around.
- Every decision can be explained in degrees.
- It is a few hundred lines with no dependency.

### 2.4 Teaching maths

For demonstration j (j = 1..K), take the frames f in its capture window that are judgeable and
come from the owner. Call them x_{j,f}.

```
n_j      = number of usable frames;  expected_j = capture_s / median frame interval
           demonstration refused if n_j < max(3, 0.5 * expected_j)
m_j,i    = median over f of x_{j,f,i}           (angles: circular; see below)
w_j,i    = 1.4826 * median_f |wrap(x_{j,f,i} - m_j,i)|     (robust jitter within the demonstration)
           demonstration refused if any w_j,i > cap_i / 3  ("you moved during the hold")

μ_i      = median over j of m_j,i                (the template)
s_i      = max over j of |wrap(m_j,i - μ_i)|     (spread between demonstrations)
w_i      = median over j of w_j,i                (typical jitter)

raw_i    = max(1.5 * s_i, 3 * w_i)
tol_i    = clamp(raw_i, floor_i, cap_i)
           gesture refused if raw_i > cap_i  ("your left forearm varied by 41° between demonstrations")

wrap(a)  = a folded into (-180, 180]; identity for reach features
circular median: c = atan2(Σ sin, Σ cos); median = c + median(wrap(x - c))
```

Starting constants (to be revisited after B9.4's measurements):

| | floor | cap |
|---|---|---|
| angles | 12° | 30° |
| reach | 0.20 sw | 0.60 sw |

Why these numbers: the synthetic noise model (0.05 sw jitter per point) predicts per-frame
angle noise of about 5° on the upper arm and 6° on the forearm, and reach noise of about
0.07 sw. So 3·w lands near 15 to 18° on clean demonstrations. Real jitter is **[unverified]**.

**Leave-one-out agreement (honest feedback at teaching time).** For each j, rebuild μ and tol
from the other demonstrations and count how many of demonstration j's frames match.
- Any demonstration below 50%: the gesture is refused.
- Any below 80%: a warning.

The report calls this "agreement between your demonstrations", never accuracy.

### 2.5 Matching at run time

```
d_g(x) = max over i of |wrap(x_i - μ_g,i)| / tol_g,i      (in tolerance units)
match g on this frame  if  d_g(x) ≤ 1.0, or ≤ 1.0 + hysteresis (0.25) if g matched on the last judged frame
if two gestures match (cannot happen for a file that passed 2.6), the smaller d wins
```

Per person, in this order:
1. Keypoints not `Fresh`, or the frame unjudgeable: no information. The hold survives if the
   gap rule allows it.
2. **Fixed gestures first.** The fixed classifier is run with strict thresholds. If it returns
   *any* fixed pose, the frame is "not a taught pose" and breaks any taught hold. A frame that
   is a recall can never feed a taught gesture.
3. Otherwise the best-matching taught gesture, or none.

**Gap rule (frame-rate aware; the same rule B9.0 gives `gesture_arm`).**

```
allowed_gap = max(max_gap_s, (max_missing_frames + 1) * median of the last 15 frame intervals)
```

Defaults: `max_gap_s` 0.15 and `max_missing_frames` 2. At 30 frames per second this gives
0.15 s, so today's behaviour and measured numbers are unchanged. At 5 frames per second it
gives 0.6 s, so up to two lost frames are bridged.

**Hold, release and refractory** follow `gesture_arm` (hold 1.0 s; release 0.3 s; refractory
2.0 s, per person and shared by all taught gestures). Additions:
- A person who issued *any* intent this frame gets the refractory.
- **A recall from anyone** on this frame clears every taught hold and every pending confirm
  the taught module recorded, and starts `after_recall_quiet_s` (2.0) for all people.

**Owner rule.** The same as confirm and point [verified in `gesture_arm.hpp`]: the track must
be the owner's, with the tag seen on it within `owner_fresh_grace_s`, and the owner on that
track every frame since. A frame that fails this breaks the hold. The grace gets the same
frame-rate rule as the gap, capped below 1 s.

**Confirm (owner option, section 8, question 2).** With `require_confirm: true`, a taught
intent is issued only within `confirm_timeout_s` (5 s) of that person's Confirm intent. A
taught intent uses the confirm up. Known gap: `gesture_arm` keeps its own confirm state, so a
confirm used by a taught gesture could still be used by a point. Both modules only log, so
this goes into the debt list.

**The intent.** `kind = Taught`, `name`, `track_id`, `timestamp_s`; `confidence` is the mean
arm keypoint confidence over the hold (same meaning as for fixed gestures); `validity = Fresh`;
`match_distance` is the mean d over the hold (for tuning on real clips).

### 2.6 Separation checks (at teaching time, and again at every load)

All three use the box inflated by **1.5** (μ ± 1.5·tol), so every gesture keeps a margin of
half its tolerance from anything it could be confused with.

1. **Against recall, confirm and point: use the real classifier, not a copy of its
   thresholds.** Render a canonical stick figure for the 16 corners of the inflated box over
   the 4 angle features, the 8 axis extremes, and 2,000 samples drawn inside it with a
   fixed-seed generator used through its raw output (the same on every platform). Run the
   fixed classifier with its *loosened* thresholds for each fixed pose. Any hit refuses the
   gesture and names the fixed gesture. Expected refusals, worked by hand (to be confirmed by
   tests): a "Y" (both arms at 135°) and a "cactus" (upper arms out, forearms up) both read as
   recall. This check follows the fixed classifier automatically if its thresholds change.
2. **Against arms at rest:** refused if the inflated box overlaps arms hanging down on both
   sides; otherwise standing still would trigger the gesture. **Against hands on hips:** a
   warning only. The ranges are the synthetic ones widened by 5°. Real ranges are [unverified].
3. **Against every existing taught gesture A, for a new gesture B:**

   ```
   sep(A, B) = max over i of |wrap(μA_i - μB_i)| / (tolA_i + tolB_i)
   refuse if sep < 1.5    (that is: the inflated boxes overlap)
   ```

### 2.7 Static pose or sequence

**Static only in B9.** At about 5 frames per second, a 1.5 s movement is 7 or 8 frames with
about a quarter of them unjudgeable. Matching a movement on that much data, with 5 examples
and no real negatives, would mostly measure noise, and moving gestures overlap with waving
and walking.

The cheap extension, if wanted later as B9.8, is a **key-pose chain**: 2 or 3 taught static
poses in order, each held at least 0.4 s, each following the last within 1.5 s. It reuses the
matcher and the separation checks unchanged, and should wait for real frame rates and dropout.

## 3. Teaching flow, storage and file format

### 3.1 The core

`tc::taught::TeachSession` lives in the perception library, with no user interface and no
clock: `start_demonstration(t)`, `add(t, const PerceptionOutput&)`, `end_demonstration()`,
`discard_last()`, `report()`. It reads only the owner's keypoints, and only while the owner
rule holds. It never sees a frame. Both front ends drive it, and the tests drive it directly.

### 3.2 Headless and console (first, because it is testable)

```
tiercel-track --config configs/teach_gesture.yml --headless --teach wing_up_left
              [--taught-file <path>] [--teach-demos 5] [--teach-replace]
```

- **Fixed schedule, from the first frame with the owner's keypoints:** lead 2 s, then per
  demonstration: prepare 3 s (frames ignored), capture 2 s, rest 2 s. Five demonstrations take
  about 37 s.
- **Console prompts:** "Demonstration 2 of 5: get into the pose 3 2 1, HOLD, relax".
- If the owner lock is lost during a capture, that demonstration is discarded and repeated at
  the end, up to 3 extra.
- At the end, the teach report is printed as JSON. The file is written only when the verdict
  is OK.
- The same schedule works with replayed keypoints, which is how the integration test runs it.

**Refused:** `--teach` with a controller in the pipeline; without an owner source; without a
keypoint source; a name already in the file without `--teach-replace`.

### 3.3 Window (B9.7)

The same schedule, with large on-screen text readable at 2 to 3 m: state, countdown, k of K,
"owner tag: seen / not seen", "arms: all six points seen / missing". Keys: T starts the next
demonstration, Backspace discards the last one, Enter saves (only when the verdict is OK), Esc
quits without saving. T, Backspace and Enter are not used by `tiercel-track` today [verified].

### 3.4 What is stored

Only numbers: the per-demonstration medians and jitters, the template, the tolerance, the
setup and a creation time. No user name, machine name or images. The teaching run writes no
perception log and no video unless `--record --record-consent` is given, exactly as today.

### 3.5 Where the file lives

Outside the repository by default:
- Windows: `%LOCALAPPDATA%\Tiercel\taught_gestures.json`
- macOS: `~/Library/Application Support/Tiercel/taught_gestures.json`
- Linux: `${XDG_DATA_HOME:-~/.local/share}/tiercel/taught_gestures.json`

The `gesture_taught` config must name the file explicitly, so that a scored run says what it
used. `.gitignore` gains `taught_gestures*.json` and `*.taught.json` as a backstop.

### 3.6 Format (JSON, human-readable)

```json
{
  "format": "tiercel-taught-gestures",
  "version": 1,
  "features": "arm_angles_v1",
  "feature_names": ["upper_left_deg","fore_left_deg","upper_right_deg","fore_right_deg","reach_left_sw","reach_right_sw"],
  "gestures": [
    {
      "name": "wing_up_left",
      "created_utc": "2026-12-02T14:03:11Z",
      "setup": {"pose_model": "mediapipe_pose", "input_mirrored": true, "frame_interval_s": 0.205},
      "demonstrations": [
        {"frames": 9, "median": [171.2, 173.0, 6.1, 9.4, 1.48, 1.45], "jitter": [4.1, 5.0, 3.2, 4.4, 0.05, 0.06]}
      ],
      "centre":    [171.0, 172.6, 6.3, 9.0, 1.47, 1.46],
      "tolerance": [14.2, 16.8, 12.0, 13.3, 0.18, 0.18]
    }
  ]
}
```

### 3.7 Validation on load (the whole file is refused on any failure)

- **Size and structure:** at most 64 KiB; nesting depth at most 6 (checked before parsing);
  every string at most 64 bytes; unknown keys refused at every level.
- **Header:** `format`, `version == 1` (a newer version is refused with "written by a newer
  Tiercel"), `features == "arm_angles_v1"`, and `feature_names` exactly as above.
- **Gestures:** 1 to 8 per file; names match `^[a-z][a-z0-9_]{1,31}$`, are unique, and are not
  `recall`, `confirm`, `point_left`, `point_right`, `taught` or `unknown`; 3 to 20
  demonstrations; every number finite and in range.
- **Recomputation:** `centre` and `tolerance` are recomputed from `demonstrations` and must
  agree within 0.01, otherwise the file is refused as edited by hand or written by another
  version. Tolerances must lie within the floors and caps.
- **Separation:** every check of 2.6 is run again. A file that would overlap recall is refused
  even if hand-written.
- **Setup:** a different pose model from the running config is refused unless
  `setup_check: false`. Different mirroring gives a warning only, until B9.7 settles whether
  labels swap.
- **Writing:** to a temporary file in the same folder, then renamed.

## 4. How it fits the code

### 4.1 New module `gesture_taught`

Listed in the perception type table as an intent source. Its factory receives a small
description of the setup (pose model name, input mirroring, whether the keypoints are
replayed), which the `Perception` constructor computes from the whole config.

### 4.2 Parameters (unknown keys refused)

| key | default | valid |
|---|---|---|
| `file` | (required) | non-empty path |
| `hold_s` | 1.0 | (0, 60]; and at least `gesture_arm`'s recall hold |
| `refractory_s` | 2.0 | [0, 600] |
| `require_confirm` | true | true or false |
| `confirm_timeout_s` | 5.0 | (0, 600] |
| `min_keypoint_confidence` | 0.3 | [0, 1] |
| `max_gap_s` | 0.15 | [0, 10] |
| `max_missing_frames` | 2 | whole number 0 to 5 |
| `owner_fresh_grace_s` | 0.3 | [0, 1) |
| `after_recall_quiet_s` | 2.0 | [0, 600] |
| `hysteresis` | 0.25 | [0, 0.5] |
| `setup_check` | true | true or false |

There is no `require_owner`: taught gestures are always owner-only.

### 4.3 Intent changes (`perception.hpp`)

- `IntentKind::Taught` is **appended last**, so existing integer values are unchanged.
- `Intent` gains `std::string name` (empty except for Taught) and an optional
  `match_distance`.
- **Log:** a taught intent is written with `"kind":"taught"`, `"name"` and `"distance"`. Lines
  for the fixed gestures are unchanged, so old logs and replay stay valid.

### 4.4 Order rules

`gesture_taught` must come after `gesture_arm` (recall must exist and run first on the same
frame), needs a keypoint source and an owner source before it, may appear at most once, and
must have a `hold_s` of at least the recall hold. The isolation check is unchanged; it already
covers the module.

### 4.5 Evaluator

- **Ground truth:** a taught window is written `{"start":…,"end":…,"gesture":"taught",
  "name":"wing_up_left"}`. `name` is required for `taught` and refused for the other kinds, so
  old files load unchanged.
- **Matching:** an intent detects a window when the kinds are equal and, for Taught, the names
  are equal.
- **New measures:** `false_taught` (also added into `false_triggers`; 0 when no taught module
  runs, so existing gates read the same), `taught_recall`, `taught_confusions`,
  `taught_during_recall`.
- Per-name results appear in the JSON but are left out of the gate metric list, so that list
  stays fixed.

### 4.6 Annotation tool

`tiercel-annotate --gestures <clip> --taught-file <path>` loads and validates the file. Keys 5
to 9 pick the first five taught names.

### 4.7 Files

| Action | File |
|---|---|
| change | `include/tiercel/perception.hpp`, `src/perception/perception.cpp`, `src/perception/perception_log.cpp` |
| change (B9.0) | `src/perception/gesture_arm.hpp`, `src/perception/gesture_arm.cpp`, `tests/unit/test_gesture_arm.cpp` |
| add | `include/tiercel/taught_gestures.hpp` |
| add | `src/perception/taught_features.cpp`, `taught_teach.cpp`, `taught_store.cpp`, `gesture_taught.hpp`, `gesture_taught.cpp` |
| add | `tests/unit/test_taught_features.cpp`, `test_taught_teach.cpp`, `test_taught_store.cpp`, `test_gesture_taught.cpp`; `tests/support/synthetic_taught.hpp`; `tests/tools/make_taught_log.cpp`; `tests/data/taught/example_v1.json` |
| change | `include/tiercel/evaluation.hpp`, `src/eval/evaluation_multi.cpp`, `tests/unit/test_evaluation_multi.cpp`, `apps/annotate/tiercel-annotate.cpp`, `apps/track/tiercel-track.cpp` |
| change | `CMakeLists.txt`, `tests/unit/CMakeLists.txt`, `tests/integration/CMakeLists.txt`, `tests/unit/test_perception.cpp` |
| add | `configs/teach_gesture.yml`, `configs/track_people_taught.yml` |
| change | `.gitignore`, `docs/ARCHITECTURE.md`, `docs/IMPLEMENTATION_STATUS.md`, `docs/TECHNICAL_DEBT.md`, `README.md` |

## 5. Safety and misuse

| Risk | What prevents it | How it is checked |
|---|---|---|
| A taught intent reaches control | Same isolation as today; the module type is an intent source by table and by prefix; link and include tripwires | Existing tests, plus a new case: `gesture_taught` beside a controller is refused |
| A taught gesture delays or masks a recall | Separate module after `gesture_arm`: it cannot change that module's state or remove intents, only append. Recall frames never feed a taught hold. A recall clears all taught holds and starts a quiet period. The separation check keeps every taught box clear of the recall classifier | 200 recall performances (30 and 5 frames per second) run with and without the taught module and the legal taught gesture closest to recall: **recall intents identical frame for frame** (a requirement, not a target) |
| A taught gesture impersonates a fixed one | A separate intent kind; reserved names; recall-like poses refused | Store and teach tests |
| False triggers from everyday movement | 1 s hold, owner only, optional confirm, fixed-pose precedence, rest refused, at most 8 gestures, refractory | Synthetic distractor minutes (section 6). Limit: the distractor set has only 6 activities, so it cannot speak for real life |
| A bystander teaches | Teaching reads only the owner's track under the freshness rule | Teach test: demonstrations by a non-owner track contribute no frames |
| A bystander triggers | Owner-only at run time | Tests copied from `gesture_arm`'s owner tests. A copied or held-up tag is outside what a worn-tag lock can stop |
| Someone at the keyboard teaches something harmful | Local machine trust. Even then a taught gesture cannot overlap recall, rest or another gesture, and it only logs | Separation tests |
| Malformed or hostile file | Limits and checks in 3.7. Recomputation catches edits. Names are restricted, so log lines cannot be injected. Data only, nothing executed | One test per refusal in 3.7, plus deep nesting, a huge number, NaN or Infinity text, duplicate keys, a byte-order mark |
| Setup drift (another camera, mirroring, model) | Setup recorded and checked; mirroring warns | Unit tests; the B9.7 measurement |
| Low frame rate | B9.0 for `gesture_arm`; the same rule in the taught module | 5 frames per second versions of every measurement |

## 6. Test plan and acceptance

Every measurement is on synthetic stick figures (30 and 5 frames per second, jitter 0.05 sw,
5% dropped points, random size, position and mirroring) unless it says otherwise. **All
figures below are targets, not results.**

**Taught poses used by the tests** (upper arm / forearm angle per arm): `wing_up_left`
(L 175/175, R 6/8), `out_and_up` (L 175/175, R 90/90), `low_v` (50/50 both), `fore_cross`
(20 upper, -60 fore, both). **Must be refused:** `y_pose` (135/135 both), `cactus` (90/180
both), arms at rest, a duplicate of `low_v` shifted by 10°.

| Step | Measurable acceptance |
|---|---|
| B9.0 | Every existing gesture test passes unchanged at 30 frames per second. New: at 5 frames per second, 200 recall performances held 2 s give 0 missed (target); confirm and point recognised at least as often as at 30 (report); stretching false-recall rate at 5 frames per second reported |
| B9.1 | Features equal within 0.5° and 0.01 sw across sizes, positions and mirroring; correct wrap at ±180; unjudgeable for each missing point, non-finite value, turned person, short segment and non-`Fresh` input. Measured per-feature jitter reported against the 5 to 6° estimate. `y_pose` and `cactus` overlap recall; the four test poses do not |
| B9.2 | Deterministic report. Clean demonstrations give tolerances at the floors. Refusals with the right reason for: too few frames, movement during a hold, inconsistent demonstrations, `y_pose`, `cactus`, rest, the duplicate. Owner lost mid-capture discards that demonstration |
| B9.3 | Round trip is exact. One refusal test per rule in 3.7 with a message naming the field. Atomic write. No overwrite without replace |
| B9.4 | Rule tests (hold, release, refractory, owner, confirm, recall same frame, quiet after recall, fixed precedence, track drop, time backwards). **Targets:** each test pose recognised in at least 95% of 200 performances held 1.5 s at 30 frames per second and at least 90% at 5. Look-alike rejection: one segment offset by 2× its tolerance, no intent in at least 95%; by 3×, in at least 99%. Other taught poses and the fixed gestures performed 200 times each: 0 taught confusions. 25 simulated minutes of distractors per pose: at most 0.1 false taught per minute. A non-owner performing a taught pose: 0 intents. Recall identity check (section 5): exact |
| B9.5 | Hand-computed scoring cases for taught windows, name matching and the new measures. Old gesture files and logs load unchanged |
| B9.6 | Headless teaching from a replayed synthetic log writes the same file as `TeachSession` given the same frames. A run with that file scores against generated windows with gates on `taught_during_recall` and `false_taught`. Refusals: teach with a controller; `gesture_taught` without `gesture_arm`; teaching without an owner |
| B9.7 (owner) | Teach 2 or 3 gestures on the webcam; numbers recorded in `IMPLEMENTATION_STATUS.md`. Mirror check: point left with mirroring on and off to see whether the labels swap. No pass or fail until measured |

## 7. Milestones

| # | Content | Files owned | Depends on | Owner at camera |
|---|---|---|---|---|
| B9.0 | Frame-rate-aware gap and owner grace in `gesture_arm`; expose `body_frame()`; 5 frames per second tests | `gesture_arm.hpp/.cpp`, `test_gesture_arm.cpp` | owner decision 1 | no |
| B9.S | Scaffolding: the new intent kind and fields, every `switch` updated, type table, order rule, log field, the public header, stub sources, build and test registrations | `perception.hpp/.cpp`, `perception_log.cpp`, `taught_gestures.hpp`, stubs, CMake files, `test_perception.cpp` | none (parallel with B9.0) | no |
| B9.1 | Features, distance, canonical figure, separation | `taught_features.cpp`, its test, `synthetic_taught.hpp` | B9.0, B9.S | no |
| B9.2 | `TeachSession` and report | `taught_teach.cpp`, its test | B9.1 | no |
| B9.3 | File load and save | `taught_store.cpp`, its test, `tests/data/taught/` | B9.1 | no |
| B9.4 | `gesture_taught` module and measurements | `gesture_taught.hpp/.cpp`, its test | B9.1, B9.3 | no |
| B9.5 | Scoring and annotation | evaluation files, `tiercel-annotate.cpp` | B9.S | no |
| B9.6 | Headless teaching in the app, configs, integration tests, docs | `tiercel-track.cpp`, `make_taught_log.cpp`, integration CMake, configs, docs | B9.2 to B9.5 | no |
| B9.7 | Teaching overlay in the window; real session | `tiercel-track.cpp` | B9.6; B8 recommended | **yes** |
| B9.8 | (Optional, later) key-pose chains | new files | B9.7 numbers | yes |

**Parallelism.** B9.0 and B9.S run together. Then B9.1. Then B9.2, B9.3, B9.4 and B9.5 in
parallel, with B9.4's measurements last. Then B9.6, then B9.7.

## 8. Open questions for the owner

| # | Question | Recommendation |
|---|---|---|
| 1 | Fix `gesture_arm` at low frame rates (B9.0) before B9? It changes nothing at 30 frames per second and makes gestures work at about 5 | **Yes, first.** As written, the gestures cannot be issued live (section 0) |
| 2 | Must a taught gesture follow a confirm? | **Yes by default** (`require_confirm: true`); can be turned off per config |
| 3 | Static poses only in B9? | **Yes.** Key-pose chains later, after real clips |
| 4 | Left-arm and right-arm versions as different gestures, or "either arm"? | **Different by default** |
| 5 | Maximum number of taught gestures | **8 in the file;** start with 2 or 3 |
| 6 | File location | **User data folder,** named explicitly in the config |
| 7 | A keypoint-only log (no video) for evaluation: should it need `--record-consent`? | **Yes:** it holds bystanders' body keypoints |
| 8 | Prompted sessions (the app tells the owner what to do and when, and writes the windows itself) as ground truth without video? | **Yes,** labelled "prompted" because the windows are what was asked, not what was done |
| 9 | Poses close to hands on hips: refuse or warn? | **Warn** |
| 10 | A recall silences taught gestures from everyone for 2 s? | **Yes** |
| 11 | Different pose model at run time than at teaching: refuse? | **Refuse** (override with `setup_check: false`) |

## 9. Confidence and what was not checked

- High that the design fits the code as read: module order, intent isolation, log and
  evaluator formats, the owner rule.
- High on finding 0.1, which was read, not run. It should be confirmed by a 5 frames per
  second test in B9.0 before anything else.
- Medium on the starting floors, caps and factors: they come from the synthetic noise model.
- Low on anything about real keypoints. Only 42 arm keypoints on 7 stills have been checked.

Not checked: whether the pose models swap left and right on mirrored images; real jitter and
dropout; whether hips are usable; how the config loader resolves relative paths; the legal
status of keypoint logs in Canada. Nothing was built or run.
