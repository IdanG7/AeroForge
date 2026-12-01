// Whole-arm gestures from body keypoints. Produces intents; connects to nothing.
//
// The conventions, the rules and the thresholds are documented in gesture_arm.hpp and in
// plans/stage-b-perception.md, section 3.

#include "gesture_arm.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace tc::gesture
{
namespace
{

constexpr double kEps = 1e-6; // slack for times and durations built from 1/30 s steps

constexpr size_t kNose = 0;
constexpr size_t kLeftEye = 1;
constexpr size_t kRightEye = 2;
constexpr size_t kLeftShoulder = 5;
constexpr size_t kRightShoulder = 6;
constexpr size_t kLeftElbow = 7;
constexpr size_t kRightElbow = 8;
constexpr size_t kLeftWrist = 9;
constexpr size_t kRightWrist = 10;
constexpr size_t kLeftHip = 11;
constexpr size_t kRightHip = 12;

double to_degrees(double radians)
{
  return radians * 180.0 / 3.14159265358979323846;
}

// A keypoint as the geometry sees it: usable only when finite and confident enough
struct Pt
{
  double x{0.0};
  double y{0.0};
  bool ok{false};
};

Pt read_point(const Keypoints& kp, size_t index, float min_confidence)
{
  const cv::Point3f& p = kp.points[index];
  Pt out;
  out.x = static_cast<double>(p.x);
  out.y = static_cast<double>(p.y);
  out.ok = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && p.z >= min_confidence;
  return out;
}

struct ArmPoints
{
  Pt shoulder;
  Pt elbow;
  Pt wrist;
};

struct Scene
{
  ArmPoints left;
  ArmPoints right;
  Pt head[3]; // nose, left eye, right eye
  double scale{1.0};
  bool outward_known{false}; // shoulders far enough apart sideways to say which way is out
  double left_outward{1.0};  // +1: the left arm goes outward toward +x
};

// Thresholds for one evaluation: strict, or widened for the pose already held
struct Limits
{
  double wrist_rise;
  double vertical_deg;
  double elbow_deg;
  double level_deg;
  double reach;
  double down_vertical_deg;
  double down_segment_vertical_deg;
  double slack; // shoulder widths of give on "above" and "below" comparisons
};

Limits limits_for(const PoseParams& p, bool held)
{
  const double angle = held ? p.hysteresis_angle_deg : 0.0;
  const double elbow = held ? p.hysteresis_elbow_deg : 0.0;
  const double distance = held ? p.hysteresis_distance : 0.0;
  return Limits{p.recall_wrist_rise - distance,
                p.recall_vertical_deg + angle,
                p.straight_elbow_deg - elbow,
                p.level_deg + angle,
                p.min_reach - distance,
                p.down_vertical_deg + angle,
                p.down_segment_vertical_deg + angle,
                distance};
}

std::optional<Scene> read_scene(const Keypoints& kp, const PoseParams& params)
{
  const float min_conf = params.min_keypoint_confidence;
  Scene s;
  s.left = {read_point(kp, kLeftShoulder, min_conf), read_point(kp, kLeftElbow, min_conf),
            read_point(kp, kLeftWrist, min_conf)};
  s.right = {read_point(kp, kRightShoulder, min_conf), read_point(kp, kRightElbow, min_conf),
             read_point(kp, kRightWrist, min_conf)};
  s.head[0] = read_point(kp, kNose, min_conf);
  s.head[1] = read_point(kp, kLeftEye, min_conf);
  s.head[2] = read_point(kp, kRightEye, min_conf);
  const auto frame = body_frame(kp, params);
  if (!frame)
  {
    return std::nullopt;
  }
  s.scale = frame->scale;
  s.outward_known = frame->outward_known;
  s.left_outward = frame->left_outward;
  return s;
}

double hypot_pts(const Pt& a, const Pt& b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

// Recall: both wrists high, above the head, the arms up
bool recall_arm(const Scene& s, const ArmPoints& arm, const Limits& lim)
{
  if (!arm.shoulder.ok || !arm.wrist.ok)
  {
    return false;
  }
  if ((arm.shoulder.y - arm.wrist.y) / s.scale < lim.wrist_rise)
  {
    return false;
  }
  for (const Pt& head : s.head)
  {
    if (head.ok && arm.wrist.y >= head.y + lim.slack * s.scale)
    {
      return false;
    }
  }
  if (arm.elbow.ok)
  {
    const bool elbow_above = arm.elbow.y < arm.shoulder.y + lim.slack * s.scale;
    const double rise = arm.shoulder.y - arm.wrist.y;
    const double off_vertical = to_degrees(std::atan2(std::fabs(arm.wrist.x - arm.shoulder.x), rise));
    if (!elbow_above && off_vertical > lim.vertical_deg)
    {
      return false;
    }
  }
  return true;
}

bool is_recall(const Scene& s, const Limits& lim)
{
  return recall_arm(s, s.left, lim) && recall_arm(s, s.right, lim);
}

// Straight and level, pointing outward. `outward` is +1 when outward is toward +x.
bool straight_level_arm(const Scene& s, const ArmPoints& arm, double outward, const Limits& lim)
{
  if (!s.outward_known || !arm.shoulder.ok || !arm.elbow.ok || !arm.wrist.ok)
  {
    return false;
  }
  const double upper = hypot_pts(arm.shoulder, arm.elbow);
  const double fore = hypot_pts(arm.elbow, arm.wrist);
  const double min_segment = 0.25 * s.scale;
  if (upper < min_segment || fore < min_segment)
  {
    return false;
  }
  // Angle at the elbow between the two segments: 180 is a straight arm
  const double dot = (arm.shoulder.x - arm.elbow.x) * (arm.wrist.x - arm.elbow.x) +
                     (arm.shoulder.y - arm.elbow.y) * (arm.wrist.y - arm.elbow.y);
  const double cosine = std::clamp(dot / (upper * fore), -1.0, 1.0);
  if (to_degrees(std::acos(cosine)) < lim.elbow_deg)
  {
    return false;
  }
  if (hypot_pts(arm.shoulder, arm.wrist) / s.scale < lim.reach)
  {
    return false;
  }
  const double out = (arm.wrist.x - arm.shoulder.x) * outward;
  if (!(out > 0.0))
  {
    return false;
  }
  return to_degrees(std::atan2(std::fabs(arm.wrist.y - arm.shoulder.y), out)) <= lim.level_deg;
}

// Lowered: wrist below elbow below shoulder, both segments near vertical
bool down_arm(const Scene& s, const ArmPoints& arm, const Limits& lim, double min_drop)
{
  if (!arm.shoulder.ok || !arm.wrist.ok)
  {
    return false;
  }
  const double drop = arm.wrist.y - arm.shoulder.y;
  if (drop / s.scale < min_drop - lim.slack)
  {
    return false;
  }
  if (to_degrees(std::atan2(std::fabs(arm.wrist.x - arm.shoulder.x), drop)) > lim.down_vertical_deg)
  {
    return false;
  }
  if (arm.elbow.ok)
  {
    const double upper_drop = arm.elbow.y - arm.shoulder.y;
    if (upper_drop < -lim.slack * s.scale || arm.wrist.y < arm.elbow.y - lim.slack * s.scale)
    {
      return false;
    }
    if (to_degrees(std::atan2(std::fabs(arm.elbow.x - arm.shoulder.x), upper_drop)) >
        lim.down_segment_vertical_deg)
    {
      return false;
    }
  }
  return true;
}

bool is_pose(const Scene& s, Pose pose, const PoseParams& params, bool held)
{
  const Limits lim = limits_for(params, held);
  const double left_out = s.left_outward;
  const double right_out = -s.left_outward;
  switch (pose)
  {
    case Pose::Recall:
      return is_recall(s, lim);
    case Pose::Confirm:
      return straight_level_arm(s, s.left, left_out, lim) && straight_level_arm(s, s.right, right_out, lim);
    case Pose::PointLeft:
      return straight_level_arm(s, s.left, left_out, lim) && down_arm(s, s.right, lim, params.down_min_drop);
    case Pose::PointRight:
      return straight_level_arm(s, s.right, right_out, lim) && down_arm(s, s.left, lim, params.down_min_drop);
  }
  return false;
}

// Whether the recall pose can be judged on these keypoints at all: what is_recall needs
// (both shoulders for the scale, both wrists) is seen
bool recall_judgeable(const Keypoints& kp, const PoseParams& params)
{
  if (kp.validity != Validity::Fresh)
  {
    return false;
  }
  const auto scene = read_scene(kp, params);
  return scene && scene->left.wrist.ok && scene->right.wrist.ok;
}

// Whether the arms can be judged at all for confirm and point: fresh keypoints, all six arm
// points seen and the person facing the camera or away from it, so that "outward" is known
bool arms_judgeable(const Keypoints& kp, const PoseParams& params)
{
  if (kp.validity != Validity::Fresh)
  {
    return false;
  }
  const auto frame = body_frame(kp, params);
  if (!frame || !frame->outward_known)
  {
    return false;
  }
  for (size_t index : {kLeftShoulder, kRightShoulder, kLeftElbow, kRightElbow, kLeftWrist, kRightWrist})
  {
    if (!read_point(kp, index, params.min_keypoint_confidence).ok)
    {
      return false;
    }
  }
  return true;
}

} // namespace

std::optional<BodyFrame> body_frame(const Keypoints& kp, const PoseParams& params)
{
  const float min_conf = params.min_keypoint_confidence;
  const Pt left_shoulder = read_point(kp, kLeftShoulder, min_conf);
  const Pt right_shoulder = read_point(kp, kRightShoulder, min_conf);
  if (!left_shoulder.ok || !right_shoulder.ok)
  {
    return std::nullopt;
  }

  const double dx = left_shoulder.x - right_shoulder.x;
  const double dy = left_shoulder.y - right_shoulder.y;
  const double shoulder_width = std::hypot(dx, dy);

  // The hips say how wide the shoulders should look; much narrower means a turned person
  const Pt left_hip = read_point(kp, kLeftHip, min_conf);
  const Pt right_hip = read_point(kp, kRightHip, min_conf);
  bool turned = false;
  BodyFrame frame;
  frame.scale = shoulder_width;
  if (left_hip.ok && right_hip.ok)
  {
    const double torso = std::hypot((left_hip.x + right_hip.x - left_shoulder.x - right_shoulder.x) / 2.0,
                                    (left_hip.y + right_hip.y - left_shoulder.y - right_shoulder.y) / 2.0);
    const double expected = params.hip_to_shoulder_span * torso;
    if (shoulder_width < params.turned_fraction * expected)
    {
      turned = true;
      frame.scale = expected;
    }
  }
  if (!(frame.scale >= params.min_shoulder_px))
  {
    return std::nullopt;
  }

  // "Outward" needs the shoulders to be clearly apart sideways
  frame.outward_known = !turned && std::fabs(dx) >= 0.5 * frame.scale;
  frame.left_outward = dx >= 0.0 ? 1.0 : -1.0;
  frame.right_outward = -frame.left_outward;
  return frame;
}

const char* to_string(Pose pose)
{
  switch (pose)
  {
    case Pose::Recall:
      return "recall";
    case Pose::Confirm:
      return "confirm";
    case Pose::PointLeft:
      return "point_left";
    case Pose::PointRight:
      return "point_right";
  }
  return "unknown";
}

IntentKind to_intent_kind(Pose pose)
{
  switch (pose)
  {
    case Pose::Recall:
      return IntentKind::Recall;
    case Pose::Confirm:
      return IntentKind::Confirm;
    case Pose::PointLeft:
      return IntentKind::PointLeft;
    case Pose::PointRight:
      return IntentKind::PointRight;
  }
  return IntentKind::Recall;
}

std::optional<Pose> classify_pose(const Keypoints& keypoints, const PoseParams& params,
                                  std::optional<Pose> previous)
{
  if (keypoints.validity != Validity::Fresh)
  {
    return std::nullopt;
  }
  const auto scene = read_scene(keypoints, params);
  if (!scene)
  {
    return std::nullopt;
  }
  // Recall first: if anything is both, the safe reading wins
  for (Pose pose : {Pose::Recall, Pose::Confirm, Pose::PointLeft, Pose::PointRight})
  {
    if (is_pose(*scene, pose, params, previous == pose))
    {
      return pose;
    }
  }
  return std::nullopt;
}

std::optional<double> pointing_bearing_deg(const Keypoints& keypoints, Pose pose, const PoseParams& params)
{
  if (pose != Pose::PointLeft && pose != Pose::PointRight)
  {
    return std::nullopt;
  }
  const bool left = pose == Pose::PointLeft;
  const Pt shoulder =
      read_point(keypoints, left ? kLeftShoulder : kRightShoulder, params.min_keypoint_confidence);
  const Pt wrist = read_point(keypoints, left ? kLeftWrist : kRightWrist, params.min_keypoint_confidence);
  if (!shoulder.ok || !wrist.ok || (wrist.x == shoulder.x && wrist.y == shoulder.y))
  {
    return std::nullopt;
  }
  // y grows downward in the image, so up is -dy
  return to_degrees(std::atan2(shoulder.y - wrist.y, wrist.x - shoulder.x));
}

float arm_confidence(const Keypoints& keypoints)
{
  double sum = 0.0;
  for (size_t index : {kLeftShoulder, kRightShoulder, kLeftElbow, kRightElbow, kLeftWrist, kRightWrist})
  {
    const float z = keypoints.points[index].z;
    sum += std::isfinite(z) ? std::clamp(static_cast<double>(z), 0.0, 1.0) : 0.0;
  }
  return static_cast<float>(sum / 6.0);
}

namespace
{

void require_seconds(const char* name, double value, double lowest, double highest, bool lowest_allowed)
{
  const bool in_range =
      std::isfinite(value) && value <= highest && (lowest_allowed ? value >= lowest : value > lowest);
  if (!in_range)
  {
    throw std::runtime_error(std::string("parameter '") + name + "' must be " +
                             (lowest_allowed ? "at least " : "more than ") + std::to_string(lowest) +
                             " and at most " + std::to_string(highest) + " seconds, got " +
                             std::to_string(value));
  }
}

} // namespace

void validate(const GestureParams& p)
{
  require_seconds("hold_s", p.hold_s, 0.0, 60.0, false);
  require_seconds("recall_hold_s", p.recall_hold_s, 0.0, 60.0, false);
  require_seconds("confirm_timeout_s", p.confirm_timeout_s, 0.0, 600.0, false);
  require_seconds("refractory_s", p.refractory_s, 0.0, 600.0, true);
  require_seconds("max_gap_s", p.max_gap_s, 0.0, 10.0, true);
  require_seconds("release_s", p.release_s, 0.0, 10.0, true);
  require_seconds("track_drop_s", p.track_drop_s, 0.0, 600.0, false);
  require_seconds("recall_release_s", p.recall_release_s, 0.0, 10.0, true);
  if (!std::isfinite(p.owner_fresh_grace_s) || p.owner_fresh_grace_s < 0.0 || p.owner_fresh_grace_s >= 1.0)
  {
    throw std::runtime_error(
        "parameter 'owner_fresh_grace_s' must be at least 0 and less than 1 second, got " +
        std::to_string(p.owner_fresh_grace_s));
  }
  if (p.recall_hold_s > p.hold_s)
  {
    throw std::runtime_error("parameter 'recall_hold_s' (" + std::to_string(p.recall_hold_s) +
                             ") must not be longer than 'hold_s' (" + std::to_string(p.hold_s) +
                             "): a recall is the quickest gesture");
  }
  if (p.max_missing_frames < 0 || p.max_missing_frames > 5)
  {
    throw std::runtime_error("parameter 'max_missing_frames' must be a whole number from 0 to 5, got " +
                             std::to_string(p.max_missing_frames));
  }
  // The grace and the gap bridge a hold, so they must be well short of the hold itself
  if (p.owner_fresh_grace_s > 0.5 * p.hold_s)
  {
    throw std::runtime_error("parameter 'owner_fresh_grace_s' (" + std::to_string(p.owner_fresh_grace_s) +
                             ") must be at most half of 'hold_s' (" + std::to_string(p.hold_s) + ")");
  }
  if (p.max_gap_s >= p.recall_hold_s)
  {
    throw std::runtime_error("parameter 'max_gap_s' (" + std::to_string(p.max_gap_s) +
                             ") must be shorter than 'recall_hold_s' (" + std::to_string(p.recall_hold_s) +
                             ")");
  }
  if (p.max_not_in_pose_frames < 0 || !(p.min_pose_share >= 0.0 && p.min_pose_share <= 1.0))
  {
    throw std::runtime_error("parameters 'max_not_in_pose_frames' and 'min_pose_share' are out of range");
  }
  const float c = p.pose.min_keypoint_confidence;
  // 0 would accept every keypoint, however unsure
  if (!std::isfinite(c) || !(c > 0.0f) || c > 1.0f)
  {
    throw std::runtime_error("parameter 'min_keypoint_confidence' must be more than 0 and at most 1, got " +
                             std::to_string(static_cast<double>(c)));
  }
}

// ── The state machine ─────────────────────────────────────────────────────

namespace
{

struct Person
{
  double last_track_s{0.0}; // last frame this id was present

  // The pose being held, and since when
  std::optional<Pose> held;
  double hold_start_s{0.0};
  double last_pose_s{0.0}; // last frame that showed `held`
  double confidence_sum{0.0};
  int confidence_frames{0};
  double bearing_sin{0.0};
  double bearing_cos{0.0};
  // Confirm and point: the frames since the hold began on which the arms were judged, how many
  // of them showed the pose, and the run of judged frames in a row that did not
  int judged_frames{0};
  int pose_frames{0};
  int not_in_pose_run{0};

  // After an intent
  std::optional<Pose> fired;
  bool needs_release{false};
  std::optional<double> away_since; // out of the fired pose since
  double quiet_until_s{0.0};        // no confirm or point before this (a recall is exempt)

  // After a recall: no other recall until the pose has been released
  bool recall_latched{false};
  double recall_away_s{0.0}; // classifiable time out of the recall pose since it was last seen

  // The last frame on which owner_id was this track with owner_validity Fresh, kept only
  // while owner_id has stayed on this track on every frame since
  std::optional<double> owner_fresh_s;
  std::optional<uint64_t> owner_fresh_frame; // the frame count at that time
  bool owner_ok{false};                      // this frame: may continue a confirm or point hold

  std::optional<double> confirm_s; // when this person's confirm was issued, until used or expired
};

} // namespace

namespace
{

constexpr size_t kIntervalWindow = 15;   // frame intervals the median is taken over
constexpr size_t kMinIntervals = 3;      // fewer than this: the frame rate is not known yet
constexpr double kMaxOwnerGraceS = 0.99; // the scaled owner grace stays strictly below 1 s
// The frame-rate-aware rules do not apply at 30 fps and faster, apply in full at 20 fps and
// slower, and rise linearly in the frame interval in between (no jump at either end)
constexpr double kUnscaledIntervalS = 1.0 / 30.0;
constexpr double kFullyScaledIntervalS = 1.0 / 20.0;
constexpr double kMaxGapS = 1.5; // no gap is ever longer than this
constexpr double kRecallGapPercentile = 0.75;

double slow_stream_weight(double median_interval_s)
{
  return std::clamp((median_interval_s - kUnscaledIntervalS) / (kFullyScaledIntervalS - kUnscaledIntervalS),
                    0.0, 1.0);
}

double median_of(std::vector<double> values)
{
  std::sort(values.begin(), values.end());
  const size_t n = values.size();
  return n % 2 == 1 ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
}

double percentile_of(std::vector<double> values, double q)
{
  std::sort(values.begin(), values.end());
  return values[static_cast<size_t>(std::ceil(q * static_cast<double>(values.size() - 1)))];
}

} // namespace

FrameTiming::FrameTiming(double max_gap_s, int max_missing_frames, double hold_s, double owner_fresh_grace_s)
    : max_gap_s_(max_gap_s), max_missing_frames_(max_missing_frames), hold_s_(hold_s),
      owner_fresh_grace_s_(owner_fresh_grace_s), gap_recall_s_(max_gap_s), gap_hold_s_(max_gap_s),
      owner_grace_s_(owner_fresh_grace_s)
{
  refresh();
}

FrameTiming::FrameTiming()
    : FrameTiming(GestureParams{}.max_gap_s, GestureParams{}.max_missing_frames, GestureParams{}.hold_s,
                  GestureParams{}.owner_fresh_grace_s)
{
}

bool FrameTiming::allows_hold_poses() const
{
  return rate_known_ && median_s_ <= 1.0 / kMinHoldPoseFps + kEps;
}

void FrameTiming::refresh()
{
  gap_recall_s_ = gap_hold_s_ = max_gap_s_;
  owner_grace_s_ = owner_fresh_grace_s_;
  rate_known_ = intervals_.size() >= kMinIntervals;
  median_s_ = 0.0;
  if (!rate_known_)
  {
    return; // the frame rate is not known yet
  }
  // N lost frames in a row are N + 1 intervals from the last frame that showed the pose to the
  // next, and N frames without the owner's tag put the last one N intervals after the tag;
  // half an interval more in each case is room for frame times that are not even
  median_s_ = median_of(intervals_);
  const double missing = static_cast<double>(max_missing_frames_);
  const auto gap_at = [&](double interval_s)
  {
    const double widened = max_gap_s_ + slow_stream_weight(interval_s) *
                                            std::max(0.0, (missing + 1.5) * interval_s - max_gap_s_);
    return std::max(max_gap_s_, std::min(widened, kMaxGapS));
  };
  gap_hold_s_ = gap_at(median_s_);
  // a recall errs toward firing: the slow intervals count, and consecutive frames always continue a hold
  const double upper_s = percentile_of(intervals_, kRecallGapPercentile);
  gap_recall_s_ = std::max(gap_at(upper_s), 1.5 * upper_s);
  const double weight = slow_stream_weight(median_s_);
  owner_grace_s_ +=
      weight * std::max(0.0, std::min((missing + 0.5) * median_s_, kMaxOwnerGraceS) - owner_fresh_grace_s_);
  // for confirm and point both stay below the hold time less one frame: they cannot make a hold
  const double limit_s = std::max(0.0, hold_s_ - median_s_ - 2.0 * kEps);
  gap_hold_s_ = std::min(gap_hold_s_, limit_s);
  owner_grace_s_ = std::min(owner_grace_s_, limit_s);
}

void FrameTiming::note_interval(double interval_s)
{
  if (!std::isfinite(interval_s) || !(interval_s > 0.0))
  {
    return;
  }
  intervals_.push_back(interval_s);
  if (intervals_.size() > kIntervalWindow)
  {
    intervals_.erase(intervals_.begin());
  }
  refresh();
}

void FrameTiming::clear()
{
  intervals_.clear();
  refresh();
}

struct GestureStateMachine::Impl
{
  GestureParams params;
  std::map<int, Person> people;
  bool has_time{false};
  double last_time_s{0.0};

  // The frame rate as this machine sees it, for all people, and the limits derived from it (see
  // the gap rule in gesture_arm.hpp)
  FrameTiming timing;
  uint64_t frame_count{0}; // frames seen since the machine was made or reset
  bool slow_logged{false}; // the log has said that confirm and point are refused

  double gap_for(Pose pose) const
  {
    return pose == Pose::Recall ? timing.gap_recall_s() : timing.gap_hold_s();
  }

  // Said once each time the rate is found too slow while someone shows a confirm or point pose
  void warn_if_too_slow()
  {
    if (!timing.rate_known())
    {
      return;
    }
    if (timing.allows_hold_poses())
    {
      slow_logged = false;
    }
    else if (!slow_logged)
    {
      slow_logged = true;
      spdlog::warn("gesture_arm: the frame rate is about {:.1f} frames per second, below {:.0f}: "
                   "confirm and point are not issued (a recall still is)",
                   1.0 / timing.median_s(), kMinHoldPoseFps);
    }
  }

  // A clock step back or a time that is not finite: every hold and waiting confirm goes, the
  // frame rate estimate stays (reset() drops it)
  void clear() { people.clear(); }

  void forget_everything()
  {
    people.clear();
    timing.clear();
    frame_count = 0;
    slow_logged = false;
  }

  void start_hold(Person& p, Pose pose, double t)
  {
    p.held = pose;
    p.hold_start_s = t;
    p.confidence_sum = 0.0;
    p.confidence_frames = 0;
    p.bearing_sin = 0.0;
    p.bearing_cos = 0.0;
    p.judged_frames = 0;
    p.pose_frames = 0;
    p.not_in_pose_run = 0;
  }

  // `judged`: the arms were seen well enough to say whether they are in a pose (see arms_judgeable)
  void see(Person& p, const std::optional<Pose>& pose, const Keypoints* kp, bool judged, double t)
  {
    if (p.needs_release)
    {
      if (pose == p.fired)
      {
        p.away_since.reset();
      }
      else
      {
        if (!p.away_since)
        {
          p.away_since = t;
        }
        if (t - *p.away_since + kEps >= params.release_s)
        {
          p.needs_release = false;
        }
      }
    }

    if (!pose || kp == nullptr)
    {
      if (p.held)
      {
        // Confirm and point: arms that are seen and not in the pose are not "lost", they are down
        if (judged && *p.held != Pose::Recall)
        {
          ++p.judged_frames;
          if (++p.not_in_pose_run > params.max_not_in_pose_frames)
          {
            p.held.reset();
            return;
          }
        }
        if (t - p.last_pose_s > gap_for(*p.held) + kEps)
        {
          p.held.reset();
        }
      }
      return;
    }

    const bool continuing = p.held == pose && t - p.last_pose_s <= gap_for(*pose) + kEps;
    if (!continuing)
    {
      start_hold(p, *pose, t);
    }
    p.not_in_pose_run = 0;
    ++p.judged_frames;
    ++p.pose_frames;
    p.last_pose_s = t;
    p.confidence_sum += static_cast<double>(arm_confidence(*kp));
    ++p.confidence_frames;
    if (const auto bearing = pointing_bearing_deg(*kp, *pose, params.pose))
    {
      const double radians = *bearing * 3.14159265358979323846 / 180.0;
      p.bearing_sin += std::sin(radians);
      p.bearing_cos += std::cos(radians);
    }
  }

  Intent fire(int id, Person& p, Pose pose, double t) const
  {
    Intent intent;
    intent.kind = to_intent_kind(pose);
    intent.track_id = id;
    intent.timestamp_s = t;
    intent.validity = Validity::Fresh;
    intent.confidence = p.confidence_frames > 0
                            ? static_cast<float>(std::clamp(p.confidence_sum / p.confidence_frames, 0.0, 1.0))
                            : 0.0f;
    if ((pose == Pose::PointLeft || pose == Pose::PointRight) &&
        (p.bearing_sin != 0.0 || p.bearing_cos != 0.0))
    {
      intent.bearing_deg = to_degrees(std::atan2(p.bearing_sin, p.bearing_cos));
    }
    p.fired = pose;
    p.needs_release = true;
    p.away_since.reset();
    p.quiet_until_s = t + params.refractory_s;
    if (pose == Pose::Recall)
    {
      p.recall_latched = true;
      p.recall_away_s = 0.0;
    }
    return intent;
  }

  void update(double t, PerceptionOutput& out)
  {
    if (has_time && t == last_time_s)
    {
      // A repeated time carries no new time: nothing advances, nothing resets, nothing counts
      // (no hold, no pose share, no frame for the owner's tag), nothing is issued
      return;
    }
    if (!std::isfinite(t) || (has_time && t < last_time_s))
    {
      clear();
      if (std::isfinite(t))
      {
        last_time_s = t;
        has_time = true;
      }
      return;
    }
    const double frame_s = has_time ? t - last_time_s : 0.0;
    if (has_time)
    {
      timing.note_interval(frame_s);
    }
    last_time_s = t;
    has_time = true;
    ++frame_count;

    // Who is here
    for (const auto& [id, kp] : out.keypoints)
    {
      (void)kp;
      if (id >= 0)
      {
        people[id].last_track_s = t;
      }
    }
    for (auto it = people.begin(); it != people.end();)
    {
      it = t - it->second.last_track_s > params.track_drop_s + kEps ? people.erase(it) : std::next(it);
    }

    // What each person is doing
    for (auto& [id, person] : people)
    {
      if (person.confirm_s && t - *person.confirm_s > params.confirm_timeout_s + kEps)
      {
        person.confirm_s.reset();
      }

      // Confirm and point only from the track the owner's tag was seen on, recently, with
      // the lock on it every frame since. Otherwise the tracker could hand the owner's id to
      // a bystander while the lock is only being held.
      if (out.owner_id && *out.owner_id == id)
      {
        if (out.owner_validity == Validity::Fresh)
        {
          person.owner_fresh_s = t;
          person.owner_fresh_frame = frame_count;
        }
      }
      else
      {
        person.owner_fresh_s.reset();
        person.owner_fresh_frame.reset();
      }
      person.owner_ok = !params.require_owner ||
                        (person.owner_fresh_s && t - *person.owner_fresh_s <= timing.owner_grace_s() + kEps);
      if (!person.owner_ok)
      {
        person.confirm_s.reset(); // a later point needs a new confirm
      }

      const auto found = out.keypoints.find(id);
      const Keypoints* kp = found == out.keypoints.end() ? nullptr : &found->second;
      std::optional<Pose> pose;
      if (kp != nullptr && kp->validity == Validity::Fresh)
      {
        const bool recent = person.held && t - person.last_pose_s <= gap_for(*person.held) + kEps;
        pose = classify_pose(*kp, params.pose, recent ? person.held : std::nullopt);
      }
      const bool judged = kp != nullptr && arms_judgeable(*kp, params.pose);
      if (pose && *pose != Pose::Recall)
      {
        warn_if_too_slow();
      }
      see(person, pose, pose ? kp : nullptr, judged, t);
      if (!person.owner_ok && person.held && *person.held != Pose::Recall)
      {
        person.held.reset(); // broken, not paused
      }

      // A recall is released by enough time out of the pose on frames where it can be judged
      if (person.recall_latched)
      {
        if (pose == Pose::Recall)
        {
          person.recall_away_s = 0.0;
        }
        else if (kp != nullptr && recall_judgeable(*kp, params.pose))
        {
          person.recall_away_s += frame_s;
          if (person.recall_away_s + kEps >= params.recall_release_s)
          {
            person.recall_latched = false;
            if (person.held == Pose::Recall)
            {
              person.held.reset(); // the next recall needs a full hold of its own
            }
          }
        }
      }
    }

    // Who has held a pose long enough, and is allowed to
    struct Ready
    {
      int id;
      Person* person;
      Pose pose;
    };
    std::vector<Ready> ready;
    bool any_recall = false;
    for (auto& [id, person] : people)
    {
      if (!person.held || person.last_pose_s != t)
      {
        continue;
      }
      const Pose pose = *person.held;
      const double needed = pose == Pose::Recall ? params.recall_hold_s : params.hold_s;
      if (t - person.hold_start_s + kEps < needed)
      {
        continue;
      }
      if (pose == Pose::Recall)
      {
        // Never held back by the refractory: only by a recall not yet released
        if (person.recall_latched)
        {
          continue;
        }
      }
      else
      {
        if (person.needs_release && person.fired == pose)
        {
          continue;
        }
        if (t + kEps < person.quiet_until_s)
        {
          continue;
        }
        if (!person.owner_ok)
        {
          continue;
        }
        if (pose != Pose::Confirm &&
            !(person.confirm_s && t - *person.confirm_s <= params.confirm_timeout_s + kEps))
        {
          continue;
        }
        // The tag must have been seen on this track on this frame or the one before: the grace
        // lets a hold go on, it never completes one for someone the tag was not seen on
        if (params.require_owner &&
            !(person.owner_fresh_frame && frame_count - *person.owner_fresh_frame <= 1))
        {
          continue;
        }
        // The pose must have been shown on enough of the frames on which the arms could be judged
        if (static_cast<double>(person.pose_frames) + kEps <
            params.min_pose_share * static_cast<double>(person.judged_frames))
        {
          continue;
        }
        if (!timing.allows_hold_poses())
        {
          continue; // too slow, or not yet known: see warn_if_too_slow
        }
      }
      any_recall = any_recall || pose == Pose::Recall;
      ready.push_back({id, &person, pose});
    }

    if (any_recall)
    {
      // A recall wins: only recalls are issued, the others start their hold again, and
      // nothing that was waiting for a point survives
      for (const Ready& r : ready)
      {
        if (r.pose == Pose::Recall)
        {
          out.intents.push_back(fire(r.id, *r.person, r.pose, t));
        }
        else
        {
          r.person->held.reset();
        }
      }
      for (auto& [id, person] : people)
      {
        (void)id;
        person.confirm_s.reset();
      }
      return;
    }

    for (const Ready& r : ready)
    {
      out.intents.push_back(fire(r.id, *r.person, r.pose, t));
      if (r.pose == Pose::Confirm)
      {
        r.person->confirm_s = t;
      }
      else
      {
        r.person->confirm_s.reset(); // a point uses the confirm up
      }
    }
  }
};

GestureStateMachine::GestureStateMachine(const GestureParams& params) : impl_(std::make_unique<Impl>())
{
  validate(params);
  impl_->params = params;
  impl_->timing =
      FrameTiming(params.max_gap_s, params.max_missing_frames, params.hold_s, params.owner_fresh_grace_s);
}

GestureStateMachine::~GestureStateMachine() = default;

void GestureStateMachine::update(double timestamp_s, PerceptionOutput& out)
{
  impl_->update(timestamp_s, out);
}

void GestureStateMachine::reset()
{
  impl_->forget_everything();
  impl_->has_time = false;
}

size_t GestureStateMachine::tracked_people() const
{
  return impl_->people.size();
}

const GestureParams& GestureStateMachine::params() const
{
  return impl_->params;
}

// ── The module ────────────────────────────────────────────────────────────

namespace
{

GestureParams read_params(const ModuleConfig& config)
{
  static const std::set<std::string> kKnown = {"hold_s",
                                               "recall_hold_s",
                                               "confirm_timeout_s",
                                               "refractory_s",
                                               "min_keypoint_confidence",
                                               "require_owner",
                                               "owner_fresh_grace_s",
                                               "recall_release_s",
                                               "max_missing_frames"};
  for (const auto& entry : config.params)
  {
    if (kKnown.count(entry.first) == 0)
    {
      throw std::runtime_error("unknown parameter '" + entry.first +
                               "' (known: hold_s, recall_hold_s, confirm_timeout_s, refractory_s, "
                               "min_keypoint_confidence, require_owner, owner_fresh_grace_s, "
                               "recall_release_s, max_missing_frames)");
    }
  }

  GestureParams p;
  const auto number = [&config](const char* key, double& target)
  {
    if (const auto value = get_number(config.params, key))
    {
      target = *value;
    }
  };
  number("hold_s", p.hold_s);
  number("recall_hold_s", p.recall_hold_s);
  number("confirm_timeout_s", p.confirm_timeout_s);
  number("refractory_s", p.refractory_s);
  number("owner_fresh_grace_s", p.owner_fresh_grace_s);
  number("recall_release_s", p.recall_release_s);
  if (const auto missing = get_number(config.params, "max_missing_frames"))
  {
    // checked before the conversion: a value outside the range of int must not reach the cast
    if (!std::isfinite(*missing) || *missing != std::floor(*missing) || *missing < 0.0 || *missing > 5.0)
    {
      throw std::runtime_error("parameter 'max_missing_frames' must be a whole number from 0 to 5, got " +
                               std::to_string(*missing));
    }
    p.max_missing_frames = static_cast<int>(*missing);
  }
  double min_confidence = static_cast<double>(p.pose.min_keypoint_confidence);
  number("min_keypoint_confidence", min_confidence);
  if (!std::isfinite(min_confidence) || !(min_confidence > 0.0) || min_confidence > 1.0)
  {
    throw std::runtime_error("parameter 'min_keypoint_confidence' must be more than 0 and at most 1");
  }
  p.pose.min_keypoint_confidence = static_cast<float>(min_confidence);

  const auto owner = config.params.find("require_owner");
  if (owner != config.params.end())
  {
    const bool* flag = std::get_if<bool>(&owner->second);
    if (flag == nullptr)
    {
      throw std::runtime_error("parameter 'require_owner' must be true or false");
    }
    p.require_owner = *flag;
  }
  validate(p);
  return p;
}

class GestureArmModule : public IPerceptionModule
{
public:
  explicit GestureArmModule(const GestureParams& params) : machine_(params) {}

  void update(const Frame& frame, const std::vector<Detection>& /*tracked*/, PerceptionOutput& out) override
  {
    machine_.update(frame.timestamp_s, out);
  }

  void reset() override { machine_.reset(); }

  const char* name() const override { return "gesture_arm"; }

private:
  GestureStateMachine machine_;
};

} // namespace

} // namespace tc::gesture

namespace tc
{

std::unique_ptr<IPerceptionModule> make_gesture_arm_module(const ModuleConfig& config)
{
  return std::make_unique<gesture::GestureArmModule>(gesture::read_params(config));
}

} // namespace tc
