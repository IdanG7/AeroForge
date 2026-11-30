# Tracker upgrade and product roadmap ("trained bird")

Status: **proposal; stage A implemented 2026-11-29 and stage B (B0 to B7) implemented 2026-11-30, both verified on Windows only (section 3); everything else not built**. Written 2026-11-29 from two web research passes and a
check of the local OpenCV build. Claims are marked **[verified]** (read from a primary
source or checked locally), **[secondary]** (news, forum or search snippet) or
**[unverified]** (recalled, not confirmed). Do not act on an unverified item without
checking it.

## 1. What the product is

The drone behaves like a trained bird: it finds its owner, takes hand signals, and carries
out small missions, for example:

- fly a loop around the owner's area and report how many people it saw
- lead the owner along a route
- land on the nearest building

## 2. Tracker: what to do

### Why the current tracker fails

The hand-written tracker (Kalman + template matching + ORB) matches pixels of a rectangle.
On a real camera on 2026-11-26 it first stuck to the background, and after the
object/background fix it lost real targets within 2 to 10 seconds. Tuning thresholds
further is not the way forward: learned trackers solve exactly this problem and two of them
are already in the OpenCV we build.

### Options

| Option | Accuracy (LaSOT AUC) | CPU cost | Integration | Licence |
|---|---|---|---|---|
| Current native tracker | not measured | 1 to 5 ms | in place | ours |
| OpenCV `TrackerVit` (VitTrack) | 48.6 **[verified, OpenCV Zoo]** | 3.8 ms/frame on an i3-10105, one thread, measured with ONNX Runtime **[verified]** | class is already in our `video` module **[verified locally]**; needs the `dnn` feature back and one ONNX file | Apache-2.0 **[verified]** |
| OpenCV `TrackerNano` (NanoTrack v2) | 46.8 **[verified]** | 3.2 ms/frame, same CPU **[verified]** | same as above, two small ONNX files | weights licence **[unverified]** |
| OSTrack-256 | 69.1 **[verified, repo]** | CPU speed not found | own ONNX export + ONNX Runtime + own pre/post-processing | MIT **[verified]** |
| MixFormerV2-S | about 70 (README gives 70.6 without naming the variant) | "real-time on CPU" per README, no figure | as OSTrack | MIT **[verified]** |
| HiT-Tiny/Small | Base is 64.6; small variants not found | 72 to 76 fps on an unnamed CPU **[secondary]** | as OSTrack | **[unverified]** |
| SAM 2 / SAMURAI | 66.7 to 69.3 (tiny) | GPU only; no CPU figure | no ONNX path found | Apache-2.0 **[verified]** |

Speeds come from different machines and are not comparable row to row. OpenCV's own model
zoo measured VitTrack with ONNX Runtime "because OpenCV has limited support for transformer
architectures", so speed and correctness through `cv::dnn` on our machine must be measured,
not assumed.

### Recommendation

1. **Measure before choosing.** Build recording and the evaluation tool first
   (`plans/v0.2.0-recording-and-evaluation.md`), record five to ten real clips (finger,
   hand, face, a person walking, a moving object on a cluttered desk), annotate them. Every
   option below is then judged on the same clips.
2. **Add `TrackerVit` as a second target tracker** (`type: vit`) behind the existing
   `ITargetTracker` interface. Cost: re-enable OpenCV's `dnn` feature (brings protobuf back,
   one OpenCV rebuild), ship or download a sub-megabyte ONNX file, map its confidence score
   to `Validity` (below a threshold: `Predicted`, then lost). This is days, not weeks, and
   is the cheapest way to find out how far a learned tracker gets us.
3. **Keep the native tracker** as the no-model fallback, with the object/background fix,
   until the numbers say it can go.
4. **If VitTrack is not good enough** on our clips, move to OSTrack or MixFormerV2-S through
   ONNX Runtime. That adds a dependency and export work, so only do it with evidence.
5. **For people, do not use a single-object tracker at all.** Following a person is done
   with detection every frame plus association (see 3.2). It recovers from occlusion and
   from the target leaving the frame, which no template or Siamese tracker does well.

Remedies for the classic failure modes, to build around whichever tracker wins:

- confidence gate: a low score means "not seen", never a guessed box (we now have `Validity`
  for this)
- no template update while confidence is low
- a re-detector for when the target is lost: for people, the person detector plus the
  owner cue; for arbitrary objects, a wider-area search with the same model

## 3. Features, in the order they can be built and proven

Each stage ends with something measurable. Nothing moves to the next stage on "it should
work".

### Stage A: measurement (no new capability)

| Feature | Notes |
|---|---|
| Recording and replay | already planned |
| Evaluation tool with ground truth | already planned |
| `TrackerVit` behind the tracker interface | section 2 |

**Stage A status (2026-11-29): implemented, verified on Windows only.** Recording and
replay, scoring against ground truth (`--eval`), the annotation tool and `type: vit` exist.
On one synthetic 90-frame clip (a moving textured square on a plain background) both
trackers followed the target for all 90 frames with no loss: the template tracker scored
success AUC 0.868 (maximum possible 0.952), the vit tracker 0.784. That clip is easy and
synthetic and says nothing about which tracker is better on real footage. Details are in
`docs/IMPLEMENTATION_STATUS.md`. What remains of stage A:

- record and annotate real clips (the five to ten in section 2, step 1); none exist yet
- compare the trackers on them, including the finger case that the template tracker lost
  after 2 to 10 s (still unmeasured)
- build and run everything on macOS and Linux (CI has not run on this branch)
- check `TrackerVit` on OpenCV versions other than 4.11; 4.11 needed a workaround for an input
  normalisation bug (opencv issue 30164)

### Stage B: perception on a webcam, no drone

**Stage B status (2026-11-30): B0 to B7 implemented and measured on still images and synthetic
data, Windows only; not merged, CI has not run on the branch.** Person detector (YOLOX-s through
`cv::dnn`), native ByteTrack-style tracker, people count range, owner lock by ArUco tag, pose
(MediaPipe and RTMPose through `cv::dnn`) and arm gestures exist; gestures produce logged intents
and nothing consumes them. B8 (full chain on real annotated clips), B9 (taught gestures) and B10
(voice) are **not started**. Nothing has been run on real footage of people. Measurements, the
not-verified list and four open owner decisions are in `docs/IMPLEMENTATION_STATUS.md` ("Stage
B") and `plans/stage-b-perception.md`. The table below is the original design.

| Feature | Approach | Open points |
|---|---|---|
| Person detection | YOLOX (Apache-2.0, ONNX export **[verified via listing]**). **Not** Ultralytics YOLO: AGPL-3.0 **[unverified, but widely stated]**, incompatible with our MIT licence | CPU speed on our machine; accuracy on small, distant people |
| Multi-person tracking | detection + association. We already have the Norfair link and a Kalman filter; a native ByteTrack-style associator removes the Python dependency | ByteTrack/OC-SORT licences **[unverified]** |
| People count | tracks crossing into a zone, counted once per track id. Report a range, not a single number, and never store faces | double counting when a track breaks |
| Owner lock ("find me") | start with something worn: an ArUco tag (detector already in the code) or a distinctively coloured vest. Appearance re-identification (OSNet, MIT **[unverified]**) as a later addition, not the foundation: it degrades with distance and clothing | phone GPS as a coarse beacon needs the iOS bridge |
| Body-pose gestures | whole-arm poses, not finger shapes: hand keypoints are unusable beyond a few metres on a small camera **[unverified, consistent with the papers found]**. RTMPose through ONNX Runtime (Apache-2.0 **[verified]**). Published work: Pose2Drone (arXiv 2105.13204), ICINCO 2024 (arXiv 2408.09232) | usable range in metres was not found in any source; must be measured |
| Gesture vocabulary and safeguards | few, large, distinct poses; hold for about a second; a confirm pose before any mission starts; one pose that always means stop | false-trigger rate measured on recorded clips |

### Stage C: behaviours in simulation

| Feature | Notes |
|---|---|
| Synthetic camera in the simulator | project simulated people and the owner into an image so the whole loop runs closed |
| Mission state machine | idle, search for owner, follow, lead, orbit and count, return, land. Every state has a timeout and a defined exit on target loss |
| Search pattern for "find me" | climb, rotate, expanding square; stop when the owner cue is seen |
| Orbit and count | fixed-radius loop around the owner, count as in stage B, return and report |
| Lead ("guide my way") | drone flies ahead on a route the owner gave beforehand (waypoints on a map), slows or waits when the owner falls behind. It cannot choose a safe route by sight |
| Supervisor limits | geofence, altitude band, speed limit, battery reserve, link loss, all already shaped by `SafetyGate` |

### Stage D: the real aircraft, read-only

Already on the roadmap as v0.4.0. A person flies; Tiercel only watches. This is where the
stage B models are tested on real aerial footage, where people are small and seen from
above. Expect to fine-tune the detector on aerial data (VisDrone is the usual set; its
licence is non-commercial **[unverified]**).

### Stage E: the real aircraft, commanded

**This stage contradicts a rule the project has had from the start: no physical aircraft
actuation, automated control only in simulation.** It needs an explicit owner decision to
lift that rule, not a quiet change. Facts that shape it:

- The Mini 2 has **no waypoint missions** in the SDK; virtual stick is the only programmatic
  control **[verified: DJI staff answer, 2024-04-07, Mobile-SDK-Android issue 1282]**. Every
  path is flown by streaming stick commands from the phone.
- Mobile SDK V4 added Mini 2 support in 4.16 **[secondary]** and is reported as no longer
  updated **[secondary]**. The Mini 2 does not appear in the V5 release notes **[secondary]**.
  We would be building on a frozen SDK.
- The Mini 2 has no obstacle avoidance; it has a downward sensor only **[unverified]**.
  Nothing on board stops it flying into a wall, a wire or a tree.
- Virtual stick command rate, GPS requirements and remote-controller mode: **not found**;
  to be read from DJI's documentation before any design.
- A human pilot with the controller in hand, able to take over instantly, stays mandatory.

## 4. The three example missions, honestly

| Mission | Verdict | Why |
|---|---|---|
| Loop and count people | Feasible with caveats | Standard detection + tracking + zone counting. Undercounts small or hidden people. Flying over uninvolved people is restricted (EU: avoid, never over crowds **[secondary, EASA FAQ]**; US: Part 107.39 with limited sub-250 g relief **[verified, eCFR 107.110]**) |
| Guide my way | Feasible with caveats | Works as "fly ahead along a route I gave you and wait for me". Cannot pick a safe path itself: no obstacle sensing. Visual line of sight limits the distance |
| Land on the nearest building | **Do not build** | No depth sensor. Monocular landing-zone research loses a third of its accuracy outside its training scenes (76.6% to 52.4% mIoU, arXiv 2506.14525 **[verified abstract]**). A wrong guess is a fall from a roof edge or a lost aircraft, and landing on someone else's building needs their permission. Alternatives that keep the idea: land on a pad or marker the owner placed, land beside the owner on a signal, or "perch" by hovering at a chosen point |

## 5. Law and privacy (Canada)

The owner flies in Canada. Checked on 2026-11-29:

- A drone under 250 g (a "microdrone") needs **no registration and no pilot certificate**
  **[verified: Transport Canada microdrones page, modified 2025-11-04]**.
- CAR 900.06 applies to every drone including microdrones: no operating "in such a reckless
  or negligent manner as to endanger or be likely to endanger aviation safety or the safety
  of any person" **[verified: laws-lois.justice.gc.ca, current to 2026-11-12]**. This is the
  rule an autonomous flight that goes wrong would be judged under.
- Flying a microdrone at an advertised event needs a special flight operations certificate
  **[verified: Transport Canada]**. Stay away from aerodromes, restricted airspace and
  emergency sites **[verified: Transport Canada]**.
- Transport Canada tells microdrone pilots to keep the drone in sight and a safe distance
  from people. Whether those are binding rules or guidance for microdrones, and whether
  software may send the control commands while a pilot supervises, **was not confirmed**:
  the Part IX microdrone sections could not be read. Check the regulation text before
  stage E.
- Recreational flying in national parks is reported as prohibited **[secondary]**.
- "Privacy laws apply to photos, videos or other information collected by your drone"
  **[verified: Transport Canada privacy guidance, 2021]**. Which law applies to personal use
  was not confirmed. The defensible design is unchanged: count on the fly, store no
  identifiable imagery, report numbers only.
- Landing on a roof you do not own: no aviation rule found; trespass law not researched.

## 6. Not verified, to check before relying on it

OpenCV DNN's ability to run the VitTrack model correctly and fast on real footage and on OpenCV versions other than 4.11 (on 4.11 it runs, after a workaround, at about 4.7 ms per frame on the CPU on one synthetic clip); licences of NanoTrack,
HiT, ByteTrack, OC-SORT, OSNet, RTMDet and the VisDrone data; Ultralytics' licence terms;
the Mini 2's virtual stick limits and landing API; the Mini 2 and Mobile SDK V5; the Part IX
microdrone sections (line of sight, people, automated flight); gesture recognition range
in metres.

## 7. Features the owner chose (2026-11-29)

| Feature | What it is | Earliest stage | Main dependency or risk |
|---|---|---|---|
| Perch and watch | climb to a point above the owner, keep them centred, wait | C | owner lock |
| Recall | one arm pose (or the word) brings it back to hover in front of the owner; also the stop command | B (recognition), C (behaviour) | must never be missed: tested hardest |
| Point and go | straight-arm point sets a bearing; fly out a set distance, look, return | B, C | arm direction from pose; bearing error grows with distance |
| Scout report | loop, count people, return a number range and a small top-down map | B, C | detector accuracy on small people |
| Attention cues | nod = understood, slow yaw = cannot see you, wobble = refused | C | none; cheap |
| Shadow mode | hold a chosen offset from the walking owner; gesture to change side; in front = lead | C | owner lock through occlusion |
| Look at that | owner points at something; fly to a vantage point and frame it | C | turning a pointing direction into a target is the hard part; start with "the nearest object along the bearing" |
| Taught gestures | owner performs a new signal a few times; it is added to the vocabulary | B | few-shot matching on pose keypoints; needs a clear rejection of look-alikes |
| Voice plus gesture | spoken command says what, gesture says where or confirms | B | see below |
| Land on the hand | descend to an open raised palm and stop the motors | E only | see below |

**Voice.** The microphone is the phone's (or the desktop's during webcam stages), never the
drone's: propeller noise makes an on-board microphone useless. Recognition runs on the
device, offline, with a small fixed command set (candidates: whisper.cpp, MIT; Vosk,
Apache-2.0; both **[unverified]** licences, to check). Design rule: voice alone may start
harmless things (report, perch); anything that moves the aircraft away from the owner needs
voice plus a confirming gesture, and "stop" / recall works by either one alone. Wind and
distance from the phone are the practical limits and have to be measured.

**Ordinary spoken language (owner's stated end goal, 2026-11-30).** The owner wants to finish
with an autonomous drone that listens to ordinary human language and follows orders, which is
more than the small fixed command set above. Nothing for it is designed yet. What it adds, to
be designed in stage B10 and after:
- a step that turns a free sentence into one of the known intents with its parameters ("go
  look behind the shed", "follow me on my left"), or into "not understood". A small language
  model running offline on the phone or desktop is the candidate; which one, and whether it
  is fast and reliable enough, is **[unverified]**;
- the rule that a sentence can only ever select from behaviours that exist and have been
  tested, with their limits; it never produces motion commands directly;
- read-back before acting (the attention cues, or speech) and the same confirm rule as above
  for anything that moves the aircraft away from the owner; recall and stop always work alone;
- scoring: a set of spoken sentences with the intent each should give, including sentences
  that must be refused.

It does not change the order of the stages or the safety rules: intents reach nothing in
stage B, behaviours fly only in simulation in stage C, and commanding a real aircraft stays
off until the owner decides otherwise (section 8) and the hardware question is settled.

**Hand landing.** Wanted, and the most bird-like behaviour here, so it stays on the list.
It is also the only feature that deliberately brings spinning propellers to a hand. Conditions
before it is attempted on a real aircraft: propeller guards fitted; the simpler landings
(on a marker, beside the owner) already reliable; a measured hover accuracy of a few
centimetres at arm's length; a hard abort if the hand moves or a face enters the area
below the aircraft; and a first version where the drone only hovers low over the palm and
the owner takes it, which is how people already hand-catch small drones. In simulation it
can be built at any time.

## 8. Decisions needed from the owner

(Stage B's own open decisions are in `plans/stage-b-perception.md`.)

1. Agree the order: A (measure, TrackerVit) then B (people, owner lock, gestures on the
   webcam), then C (simulation)?
2. Re-enable OpenCV `dnn` (one rebuild, protobuf returns) and accept ONNX Runtime as a
   dependency when stage B needs it?
3. Owner lock: is wearing a tag or vest acceptable as the first version?
4. Stage E: is the no-actuation rule to be lifted, and under what conditions? Not needed
   until stages A to D are done.
5. Drop "land on a building" in favour of landing on a marker, beside the owner, or (later) on the hand?
