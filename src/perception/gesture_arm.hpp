#pragma once

// Core of the `gesture_arm` module, kept in a header of its own so the tests can drive the
// classifier and the state machine directly. Nothing outside src/perception includes it.
//
// This file produces Intent records and nothing else. It must not include or call anything
// from the control, drone or pipeline headers (the build checks the includes).
//
// Conventions
// - Keypoints are COCO order (see perception.hpp). x and y are image pixels, y grows
//   downward, z is the confidence of the point.
// - "Left" and "right" are the person's own arms: COCO left is keypoints 5, 7, 9 (shoulder,
//   elbow, wrist), whichever way the person faces. Whether an arm points "outward" is
//   judged from where the two shoulders are, so a mirrored image or a person seen from the
//   back classifies the same as a person facing the camera.
// - Every distance is divided by the shoulder width, so the result does not depend on how
//   far away the person is. When the shoulders overlap (a person turned sideways) and both
//   hips are confident, the hips give the scale instead.
// - bearing_deg is the angle of the pointing arm (shoulder to wrist) in the image plane,
//   measured from the image's rightward x axis, counter-clockwise positive with y up. So an
//   arm out to the right of the image is 0, straight up is +90, out to the left is 180 and
//   straight down is -90. It is NOT a compass bearing and says nothing about the world.

// Stretching (measured on synthetic figures in tests/unit/test_gesture_arm.cpp)
// - Arms swung up through the T position are level and straight for about 0.3 s per pass.
//   That is far short of the 1 s confirm hold, so a pass-through cannot confirm or point, at
//   any frame rate: a frame on which the arms are seen and are not in the pose breaks a
//   confirm or point hold (see "Arms down" below).
// - Arms that go on up to overhead are, geometrically, a recall: both hands above the head.
//   On the synthetic stretches (up in 0.9 to 1.6 s, up to 0.3 s overhead, down in 0.9 to
//   1.6 s) the hands spend 0.8 to 1.5 s in the recall pose, longer than the 0.7 s recall
//   hold, so a stretch DOES issue a recall. Only the hold time separates the two, and a hold
//   long enough to ignore every stretch (about 1.6 s here) costs missed recalls on lost
//   keypoints. A false recall is a stop request, the safe way to be wrong. See the B7 report.

#include "tiercel/perception.hpp"

#include <map>
#include <memory>
#include <optional>
#include <vector>

namespace tc::gesture
{

enum class Pose
{
  Recall,    // both hands raised above the head
  Confirm,   // T pose: both arms straight and level
  PointLeft, // person's left arm straight and level, the other arm down
  PointRight,
};

const char* to_string(Pose pose);
IntentKind to_intent_kind(Pose pose);

struct PoseParams
{
  // Below this a keypoint is not used, and every pose that needs it cannot be classified.
  float min_keypoint_confidence{0.3f};
  // Shoulders closer than this (pixels) and no usable hips: the scale is unknown.
  double min_shoulder_px{6.0};
  // A shoulder span below this fraction of the span the hips predict means the person is
  // turned sideways; the predicted span is used and straight and level arms are refused,
  // because "outward" is then undefined.
  double turned_fraction{0.6};
  double hip_to_shoulder_span{0.75}; // shoulder width = this x shoulder-to-hip distance

  // Recall: wrists this far above their shoulders (shoulder widths), above the eyes and
  // nose when those are confident, and each elbow above its shoulder or the arm within
  // `recall_vertical_deg` of straight up.
  double recall_wrist_rise{0.5};
  double recall_vertical_deg{30.0};

  // A straight, level arm (Confirm, and the pointing arm): elbow angle at least this,
  // shoulder-to-wrist line within `level_deg` of horizontal and pointing outward, and at
  // least `min_reach` shoulder widths long (rejects an arm pointing at the camera).
  double straight_elbow_deg{150.0};
  double level_deg{25.0};
  double min_reach{0.9};
  double min_segment{0.25}; // shortest upper arm or forearm, in shoulder widths

  // A lowered arm: wrist below elbow below shoulder, both segments within these angles of
  // straight down, and the wrist at least `down_min_drop` shoulder widths below the shoulder.
  double down_vertical_deg{30.0};
  double down_segment_vertical_deg{40.0};
  double down_min_drop{0.8};

  // How much looser each threshold gets for a pose that was already held on the previous
  // frame. Without this a point sitting on a threshold flickers in and out.
  double hysteresis_angle_deg{5.0};
  double hysteresis_elbow_deg{10.0};
  double hysteresis_distance{0.1}; // shoulder widths
};

// What every arm judgement starts from: how big the person is in the image and which way
// "outward" points for each arm. The classifier uses it, and so can any other module that
// judges the arms, so that all of them agree on what "outward" means.
//
// - scale: the shoulder width in pixels. When the shoulders overlap (the person is turned
//   sideways) and both hips are confident, the width the hips predict (turned_fraction,
//   hip_to_shoulder_span) instead.
// - outward_known: the shoulders are clearly apart sideways (at least half the scale) and the
//   person is not turned. When false, left_outward and right_outward say nothing and no
//   judgement that needs "outward" can be made.
// - left_outward: +1 when the person's left arm goes outward toward +x in the image (a person
//   facing the camera: the left shoulder is on the image's right), -1 otherwise. right_outward
//   is the opposite. An arm's outward reach is (wrist.x - shoulder.x) * its outward sign.
//
// Nothing when either shoulder is not confident (min_keypoint_confidence), a coordinate is not
// finite, or the scale is unknown (below min_shoulder_px). The keypoints' validity is NOT
// looked at here: a caller that must refuse stale keypoints checks `validity` itself, as
// classify_pose does.
struct BodyFrame
{
  double scale{0.0};
  bool outward_known{false};
  double left_outward{1.0};
  double right_outward{-1.0};
};

std::optional<BodyFrame> body_frame(const Keypoints& keypoints, const PoseParams& params = {});

// The pose in the keypoints, or nothing. Keypoints whose validity is not Fresh are never
// classified. `previous` is the pose held on the last frame: it widens that pose's
// thresholds (hysteresis) and changes nothing else.
std::optional<Pose> classify_pose(const Keypoints& keypoints, const PoseParams& params = {},
                                  std::optional<Pose> previous = std::nullopt);

// Image-plane angle of the pointing arm, see the convention above. Nothing for poses that
// do not point or when the arm's keypoints are not usable.
std::optional<double> pointing_bearing_deg(const Keypoints& keypoints, Pose pose,
                                           const PoseParams& params = {});

// Mean confidence of the six arm keypoints (shoulders, elbows, wrists), 0 to 1.
float arm_confidence(const Keypoints& keypoints);

struct GestureParams
{
  double hold_s{1.0};            // confirm and point must be held this long
  double recall_hold_s{0.7};     // recall must be held this long
  double confirm_timeout_s{5.0}; // a point is accepted this long after the same person's confirm
  double refractory_s{2.0};      // quiet time for a person after one of their intents
  bool require_owner{true};      // confirm and point only from the owner
  PoseParams pose;
  // How many frames in a row may be lost (unclassifiable, or without the owner's tag) without
  // breaking a hold, on a slow stream (20 fps and below; see the gap rule below). Whole number,
  // 0 to 5.
  int max_missing_frames{4};

  // Not exposed as module parameters:
  // Confirm and point only: how many frames in a row on which the arms are seen and judged and
  // are not in the pose a hold tolerates (keypoint jitter), and the share of the judged frames
  // since the hold began that must show the pose when it is issued. See "Arms down" below.
  int max_not_in_pose_frames{1};
  double min_pose_share{0.8};
  // Unclassifiable time that does not break a hold. This is the floor, and the whole rule at
  // 30 fps and faster; slower streams are allowed more, see the gap rule below.
  double max_gap_s{0.15};
  double release_s{0.3};    // time out of a pose that counts as having released it
  double track_drop_s{1.0}; // a track id unseen for this long loses its state
  // How long after the owner's tag was last seen on a track (owner_validity Fresh) that
  // track may still confirm and point, provided owner_id stayed on it every frame since.
  // Covers a short tag dropout. Must be below 1 s. This too is a floor, and the whole rule at
  // 30 fps and faster; slower streams are allowed more, see the owner rule below. It stays below
  // 1 s at any frame rate.
  double owner_fresh_grace_s{0.3};
  // Classifiable frames out of the recall pose, in seconds, that count as having released
  // it. Frames on which the recall pose cannot be judged do not count.
  double recall_release_s{0.3};
};

// Throws std::runtime_error naming the parameter when a value is not usable.
void validate(const GestureParams& params);

// Confirm and point (and any gesture that follows their rules) are not issued when the frames
// arrive more slowly than this, nor before the rate is known.
inline constexpr double kMinHoldPoseFps = 3.0;

// The frame-rate-aware limits of the gap rule and the owner rule below, kept in one place so that
// every module that holds a pose like confirm and point (gesture_taught) applies exactly the
// same ones. Feed it the interval between frames; it measures the median itself.
//
//   FrameTiming timing(params.max_gap_s, params.max_missing_frames, params.hold_s,
//                      params.owner_fresh_grace_s);
//   timing.note_interval(t - previous_t);   // on every frame after the first
//   timing.gap_hold_s(), timing.owner_grace_s(), timing.allows_hold_poses()
//
// `hold_s` is the hold the gap and the grace must stay below (see the gap rule and the owner
// rule). The values are what GestureStateMachine uses, which is the only description of them.
class FrameTiming
{
public:
  FrameTiming(double max_gap_s, int max_missing_frames, double hold_s, double owner_fresh_grace_s);
  FrameTiming(); // gesture_arm's defaults

  // An interval that is not finite or not positive is ignored.
  void note_interval(double interval_s);
  // Forgets the frame rate: after a machine reset, the gap is max_gap_s again.
  void clear();

  bool rate_known() const { return rate_known_; }
  double median_s() const { return median_s_; } // 0 when the rate is not known
  // Unjudgeable time that does not break a recall hold, and one of a confirm or point hold
  double gap_recall_s() const { return gap_recall_s_; }
  double gap_hold_s() const { return gap_hold_s_; }
  // Time after the owner's tag was last seen that a hold may still go on
  double owner_grace_s() const { return owner_grace_s_; }
  // The rate is known and at least kMinHoldPoseFps
  bool allows_hold_poses() const;

private:
  void refresh();

  double max_gap_s_;
  int max_missing_frames_;
  double hold_s_;
  double owner_fresh_grace_s_;
  std::vector<double> intervals_; // the last frame intervals
  bool rate_known_{false};        // at least three intervals
  double median_s_{0.0};
  double gap_recall_s_;
  double gap_hold_s_;
  double owner_grace_s_;
};

// One state machine for all tracked people. Reads out.keypoints, out.owner_id and
// out.owner_validity, and appends the Intents issued on this frame to out.intents.
//
// Rules, in the order they are applied on each frame:
// - A time equal to the previous frame's is a frame with no new time: it is ignored (no hold
//   advances or resets, nothing counts toward a hold, the pose share or the owner's tag, and
//   nothing is issued). Time that is not finite, or earlier than the previous frame, resets
//   every hold and every pending confirm and issues nothing on that frame. The frame rate
//   estimate survives a clock step back (it is dropped by reset() only).
// - A person's pose must be held continuously for its hold time. Frames that cannot be
//   judged (a keypoint the pose needs is not seen, or the person is not in the frame) for at
//   most the allowed gap (measured from the last frame that showed the pose to the next one
//   that does) do not break the hold; a different pose does.
// - Arms down (confirm and point only, not recall): a frame on which all six arm keypoints are
//   seen and the person is not turned sideways, so the arms CAN be judged, and the pose is not
//   shown, breaks the hold, except for max_not_in_pose_frames of them in a row (keypoint
//   jitter). When the hold is due, the pose must have been shown on at least min_pose_share of
//   the judged frames since it began. A recall is not held to this: it errs toward firing.
// - Gap rule, frame-rate aware. m is the median of the last 15 frame intervals, which the
//   module measures itself from the timestamps it is given, once for all people (intervals
//   that are not finite or not positive are ignored; fewer than 3 intervals, at the start and
//   after the clock jumped or the machine was reset, mean m is unknown and the gap is
//   max_gap_s). With N = max_missing_frames:
//       w = clamp((m - 1/30 s) / (1/20 s - 1/30 s), 0, 1)    0 at 30 fps and faster, 1 at 20 fps and slower
//       gap(m) = max_gap_s + w x max(0, (N + 1.5) x m - max_gap_s), at most 1.5 s
//   N lost frames in a row take (N + 1) intervals from the last frame that showed the pose to
//   the next one; the half interval is room for frame times that are not even. At 30 fps and
//   faster w is 0 and the gap is max_gap_s, exactly as before the rule; between 30 and 20 fps it
//   rises smoothly; at 20 fps and slower it is (N + 1.5) x m (or max_gap_s if that is more).
//   Confirm and point use gap(median of the intervals), held below hold_s less one median
//   interval, so a hold cannot be made of two frames a hold apart. A recall uses gap(75th
//   percentile of the intervals), so that frames that arrive in bursts do not defeat it, and
//   never less than 1.5 x that interval, so that consecutive frames always continue a hold.
//   With the default N = 4 and the median: 0.150 s at 30 fps, 0.178 at 25, 0.275 at 20, 0.367
//   at 15, 0.550 at 10, 1.100 at 5 fps (0.8 s for confirm and point), 1.5 s at 3.6 fps and
//   slower. Confirm and point are not issued at all when the median interval is longer than
//   1/3 s (below 3 fps) or not yet known (fewer than 3 intervals); the log says so once.
// - After a confirm or point that person issues no confirm or point until the pose has
//   been released (out of it for release_s) and refractory_s has passed since the last
//   intent. A different pose may accumulate its hold meanwhile and issue as soon as the
//   refractory ends.
// - Recall: from any tracked person, always, and never delayed by refractory_s. One recall
//   per continuous hold; the same person recalls again only after releasing the pose (out
//   of it for recall_release_s, counting only frames on which both shoulders and both
//   wrists are seen) and then holding it for recall_hold_s again. If a recall and any other
//   gesture would issue on the same frame only the recall is issued, the other holds
//   restart, and every pending confirm is cleared.
// - Owner, when require_owner: a track may confirm and point only if owner_id is that track
//   with owner_validity Fresh on the issuing frame or the frame before it. Between the frames
//   on which the tag is seen the HOLD continues, as long as the owner grace allows, with
//   owner_id on that track on every frame since; the grace lets a hold continue, never
//   complete. The grace follows the frame rate like the gap does, with the same w and one
//   interval less: the check is made on every frame, so N frames without the tag are the last
//   one N intervals after the tag, and the half interval is the same room:
//       owner grace = owner_fresh_grace_s
//                     + w x max(0, min((N + 0.5) x m, 0.99 s) - owner_fresh_grace_s)
//   held below hold_s less one median interval. So N frames without the tag in a row are
//   bridged and the next one is not, the same count as the gap, and the grace stays below the
//   hold. At 30 fps and faster it is owner_fresh_grace_s, even if that is 0. A frame where the
//   check fails breaks a confirm or point hold and clears the track's pending confirm; a new
//   confirm is then needed.
// - Confirm: only from the owner when require_owner.
// - PointLeft and PointRight: only from the owner when require_owner, and only within
//   confirm_timeout_s after that same person's confirm; a point uses the confirm up.
// - A track id absent for more than track_drop_s loses its state.
class GestureStateMachine
{
public:
  explicit GestureStateMachine(const GestureParams& params = {});
  ~GestureStateMachine();

  GestureStateMachine(const GestureStateMachine&) = delete;
  GestureStateMachine& operator=(const GestureStateMachine&) = delete;

  void update(double timestamp_s, PerceptionOutput& out);
  void reset();

  size_t tracked_people() const;
  const GestureParams& params() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace tc::gesture
