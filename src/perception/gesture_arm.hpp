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
//   That is far short of the 1 s confirm hold, so a pass-through cannot confirm or point.
// - Arms that go on up to overhead are, geometrically, a recall: both hands above the head.
//   On the synthetic stretches (up in 0.9 to 1.6 s, up to 0.3 s overhead, down in 0.9 to
//   1.6 s) the hands spend 0.8 to 1.5 s in the recall pose, longer than the 0.7 s recall
//   hold, so a stretch DOES issue a recall. Only the hold time separates the two, and a hold
//   long enough to ignore every stretch (about 1.6 s here) costs missed recalls on lost
//   keypoints. A false recall is a stop request, the safe way to be wrong. See the B7 report.

#include "aeroforge/perception.hpp"

#include <map>
#include <optional>

namespace af::gesture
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

  // Not exposed as module parameters:
  double max_gap_s{0.15};   // unclassifiable time that does not break a hold
  double release_s{0.3};    // time out of a pose that counts as having released it
  double track_drop_s{1.0}; // a track id unseen for this long loses its state
  // How long after the owner's tag was last seen on a track (owner_validity Fresh) that
  // track may still confirm and point, provided owner_id stayed on it every frame since.
  // Covers a short tag dropout. Must be below 1 s.
  double owner_fresh_grace_s{0.3};
  // Classifiable frames out of the recall pose, in seconds, that count as having released
  // it. Frames on which the recall pose cannot be judged do not count.
  double recall_release_s{0.3};
};

// Throws std::runtime_error naming the parameter when a value is not usable.
void validate(const GestureParams& params);

// One state machine for all tracked people. Reads out.keypoints, out.owner_id and
// out.owner_validity, and appends the Intents issued on this frame to out.intents.
//
// Rules, in the order they are applied on each frame:
// - Time that is not finite, or not later than the previous frame, resets every hold and
//   every pending confirm and issues nothing on that frame.
// - A person's pose must be held continuously for its hold time. Frames that cannot be
//   classified for at most max_gap_s (measured from the last frame that showed the pose to
//   the next one that does) do not break the hold; a different pose does.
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
// - Owner, when require_owner: a track may confirm and point on a frame only if owner_id is
//   that track and owner_validity was Fresh on it within owner_fresh_grace_s, with owner_id
//   on that track on every frame since. A frame where that fails breaks a confirm or point
//   hold and clears the track's pending confirm; a new confirm is then needed.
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

} // namespace af::gesture
