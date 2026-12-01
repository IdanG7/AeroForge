#pragma once

// The `gesture_taught` perception module (B9.4): recognises the owner's taught poses and
// issues Intents of kind Taught. Internal header, so that the unit tests can drive the state
// machine directly. The public entry point is make_gesture_taught_module() in perception.hpp.
//
// This file produces Intent records and nothing else. It must not include or call anything from
// the control, drone or pipeline headers (the build checks the includes).
//
// The hold, gap, owner-grace and frame-rate rules are the ones gesture_arm applies to confirm and
// point (see gesture_arm.hpp, where FrameTiming holds them), not the ones of section 2.5 of
// plans/stage-b9-taught-gestures.md, which the status block of that plan overrides:
// - the owner only: the track must be the owner's, with the tag seen on it on the issuing frame
//   or the one before, and the owner on that track every frame since; the grace lets a hold
//   continue, never complete;
// - a frame on which the arms are judged and are not in the pose breaks the hold (one in a row is
//   tolerated, and the pose must show on at least 80% of the judged frames); only frames that
//   cannot be judged are bridged, for at most the allowed gap;
// - no taught intent below 3 frames per second;
// - a frame on which the fixed classifier reads recall, confirm or point is never a taught pose,
//   and breaks any hold; a recall from anyone clears every hold and every pending confirm and
//   silences the module for `after_recall_quiet_s`.
//
// What it logs: a warning once when the frame rate is too low. Nothing else.

#include "gesture_arm.hpp"
#include "tiercel/perception.hpp"
#include "tiercel/taught_gestures.hpp"

#include <memory>
#include <string>

namespace tc::taught
{

struct ModuleParams
{
  std::string file; // required: the taught-gestures file
  // A taught pose must be held this long. At least gesture_arm's recall hold (checked with both
  // modules' parameters in tc::require_perception_order).
  double hold_s{1.0};
  double refractory_s{2.0}; // quiet time for a person after one of their intents (any module's)
  // true: a taught intent is issued only within confirm_timeout_s after that same person's
  // Confirm intent, and uses it up. Taught gestures always need the owner.
  bool require_confirm{true};
  double confirm_timeout_s{5.0};
  float min_keypoint_confidence{static_cast<float>(kDefaultMinKeypointConfidence)};
  // As in gesture_arm: the floor of the unjudgeable time that does not break a hold, and how many
  // frames in a row may be lost on a slow stream. Same defaults as gesture_arm's. max_gap_s is at
  // most half of hold_s and at most 1.5 s.
  double max_gap_s{0.15};
  int max_missing_frames{gesture::GestureParams{}.max_missing_frames};
  double owner_fresh_grace_s{0.3};
  double after_recall_quiet_s{2.0}; // no taught intent from anyone this long after a recall
  double hysteresis{0.25};          // the pose held on the last frame matches up to 1 + this
  bool setup_check{true};           // refuse a file taught under another pose model or mirroring

  // Not exposed as module parameters (the same as gesture_arm's)
  int max_not_in_pose_frames{1};
  double min_pose_share{0.8};
  double release_s{0.3};    // time out of the fired pose that counts as having released it
  double track_drop_s{1.0}; // a track id unseen for this long loses its state
};

// Throws std::runtime_error naming the parameter when a value is not usable. `file` is not
// looked at (the machine is given the gestures themselves).
void validate(const ModuleParams& params);

// Reads and validates a module's parameters. Unknown keys, wrong types and values out of range
// throw std::runtime_error naming the parameter.
ModuleParams read_params(const ModuleConfig& config);

// One state machine for all tracked people. Reads out.keypoints, out.owner_id, out.owner_validity
// and the Recall and Confirm intents already in out.intents (gesture_arm runs first), and appends
// the Taught intents issued on this frame to out.intents.
//
// Rules, on each frame:
// - A time equal to the previous frame's is ignored, as in gesture_arm: nothing advances, resets,
//   counts or is issued. Time that is not finite, or earlier than the previous frame, resets
//   every hold and every pending confirm and issues nothing on that frame. The frame rate
//   estimate and the quiet time left after a recall survive it (reset() drops them).
// - Only the owner's track is looked at: a track whose owner check fails (see the owner rule in
//   the header comment) holds nothing, and its pending confirm is cleared. That is all, as in
//   gesture_arm: the pose it fired still has to be released before it can fire again.
// - A person's pending confirm is used up by any intent issued for them but a confirm (a point).
// - A frame is one of: not judged (keypoints not Fresh, any of the six arm points missing, the
//   scale unknown, the person turned: see taught::features); a fixed pose (the fixed classifier,
//   with its strict or its loosened thresholds, reads recall, confirm or point); judged and out of
//   every taught pose, which includes a frame on which an arm points at the camera and a segment
//   is too short to give an angle (taught::arms_seen_but_too_short; gesture_arm counts such a
//   frame as seen); or in the pose of the gesture nearest to the arms, whose distance
//   (taught::distance) is at most 1, or at most 1 + hysteresis for the gesture held on the last
//   frame.
// - The hold, the gap, the owner grace and the frame-rate limit follow gesture_arm's confirm and
//   point (gesture::FrameTiming).
// - After a taught intent the same gesture is issued again only after the pose has been released
//   (out of it for release_s) and refractory_s has passed since the person's last intent of any
//   kind; a different gesture may accumulate its hold meanwhile.
class TaughtMachine
{
public:
  // Throws std::runtime_error when the parameters are not usable or the file has no gestures, more
  // than kMaxGestures, a repeated or empty name, or a centre or tolerance that is not a finite
  // number (a tolerance must be positive). It does not run the separation checks: the loader does.
  TaughtMachine(const ModuleParams& params, TaughtFile file);
  ~TaughtMachine();

  TaughtMachine(const TaughtMachine&) = delete;
  TaughtMachine& operator=(const TaughtMachine&) = delete;

  void update(double timestamp_s, PerceptionOutput& out);
  void reset();

  size_t tracked_people() const;
  const ModuleParams& params() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace tc::taught
