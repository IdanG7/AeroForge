#pragma once

// Taught gestures: the owner holds a new static arm pose a few times, the system stores
// numbers derived from the keypoints and recognises the pose afterwards as an Intent of kind
// Taught. Design: plans/stage-b9-taught-gestures.md (section numbers below refer to it).
//
// Like the rest of perception this reads keypoints and nothing else: no frames, no clock, no
// control.

#include "perception.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tc::taught
{

// ── Features (section 2.1) ────────────────────────────────────────────────

inline constexpr size_t kFeatureCount = 6;

// Version string of the feature vector. A file with another value is refused, so a change of
// features can never be misread as the old ones.
inline constexpr const char* kFeaturesVersion = "arm_angles_v1";

// Upper arm and forearm angle in degrees for the left and right arm, then the reach of each
// wrist from its shoulder in shoulder widths (section 2.1).
inline constexpr std::array<const char*, kFeatureCount> kFeatureNames = {"upper_left_deg",  "fore_left_deg",
                                                                         "upper_right_deg", "fore_right_deg",
                                                                         "reach_left_sw",   "reach_right_sw"};

using FeatureVector = std::array<double, kFeatureCount>;

// ── Limits (sections 2.4, 3.7) ────────────────────────────────────────────

// Starting values for the tolerance of each feature: clamp(raw, floor, cap). A gesture whose
// raw tolerance exceeds the cap is refused.
inline constexpr double kAngleToleranceFloorDeg = 12.0;
inline constexpr double kAngleToleranceCapDeg = 30.0;
inline constexpr double kReachToleranceFloorSw = 0.20;
inline constexpr double kReachToleranceCapSw = 0.60;

// A segment shorter than this many shoulder widths has no usable angle (section 2.1).
inline constexpr double kMinSegmentSw = 0.25;
inline constexpr double kDefaultMinKeypointConfidence = 0.3;

// Separation checks use the box inflated by this factor (section 2.6).
inline constexpr double kSeparationInflation = 1.5;

// Leave-one-out agreement between demonstrations (section 2.4): below the refusal level the
// gesture is refused, below the warning level a warning is reported.
inline constexpr double kAgreementRefuseBelow = 0.5;
inline constexpr double kAgreementWarnBelow = 0.8;

inline constexpr int kMinDemonstrations = 3;
inline constexpr int kDefaultDemonstrations = 5;
inline constexpr int kMaxDemonstrations = 20;
inline constexpr size_t kMaxGestures = 8;

// A taught name matches ^[a-z][a-z0-9_]{1,31}$ and is not one of kReservedNames.
inline constexpr size_t kMaxNameLength = 32;
inline constexpr std::array<const char*, 6> kReservedNames = {"recall",      "confirm", "point_left",
                                                              "point_right", "taught",  "unknown"};

// File limits (section 3.7).
inline constexpr size_t kMaxFileBytes = 64 * 1024;
inline constexpr int kMaxNestingDepth = 6;
inline constexpr size_t kMaxStringBytes = 64;
inline constexpr int kFileVersion = 1;

// ── Data (sections 3.4, 3.6) ──────────────────────────────────────────────

// What one demonstration contributed: its usable frame count, the median of each feature and
// the robust jitter of each feature within it.
struct Demonstration
{
  int frames{0};
  std::array<double, kFeatureCount> median{};
  std::array<double, kFeatureCount> jitter{};
};

// The setup a gesture was taught under. A different pose model or input mirroring at run time is
// refused (unless setup_check is false).
struct Setup
{
  std::string pose_model;
  bool input_mirrored{false};
  double frame_interval_s{0.0};
};

struct TaughtGesture
{
  std::string name;
  std::string created_utc; // "2026-12-02T14:03:11Z"
  Setup setup;
  std::vector<Demonstration> demonstrations;
  std::array<double, kFeatureCount> centre{};    // the template (mu)
  std::array<double, kFeatureCount> tolerance{}; // per feature, within the floors and caps
};

struct TaughtFile
{
  std::vector<TaughtGesture> gestures;
};

// ── Matching (sections 2.1, 2.5) ──────────────────────────────────────────

// The first four features are angles in degrees and wrap around at +-180; the last two are
// reach in shoulder widths and do not wrap. Everything that compares features (distance,
// separation, teaching) folds the differences of exactly the features for which this is true.
inline constexpr size_t kAngleFeatureCount = 4;
constexpr bool is_angle_feature(size_t index)
{
  return index < kAngleFeatureCount;
}

// `degrees` folded into (-180, 180]: 180 stays 180 and -180 becomes 180. Not finite in, not
// finite out.
double wrap_degrees(double degrees);

// The feature vector of one person, or nullopt when the frame is unjudgeable: keypoints not
// Fresh, any of the six arm points non-finite or below `min_keypoint_confidence`, scale not
// found, turned person (outward unknown), or a segment shorter than kMinSegmentSw shoulder
// widths. Never a partial vector. The scale and the outward direction of each arm come from
// gesture::body_frame, the same as for the fixed gestures; angles are in (-180, 180].
std::optional<std::array<double, kFeatureCount>> features(const Keypoints& keypoints,
                                                          double min_keypoint_confidence);

// True exactly when features() gives nothing only because a segment is shorter than kMinSegmentSw
// shoulder widths: the keypoints are Fresh, the scale is known, the person is not turned, all six
// arm points are confident, and an arm points at the camera. Such a frame is a frame on which the
// arms are seen and are not in any pose (the fixed gestures count it that way), unlike one on which
// they cannot be seen. False in every other case, including when features() has a value.
bool arms_seen_but_too_short(const Keypoints& keypoints, double min_keypoint_confidence);

// The distance of a feature vector from a gesture, in tolerance units: the largest over the
// features of |wrap(x - centre)| / tolerance, where the wrap applies to the angle features
// (indices 0 to 3, see is_angle_feature) and not to the two reach features (indices 4 and 5).
// A match is a distance of at most 1.0 (plus hysteresis once matched). A vector with a
// non-finite entry is infinitely far away. Throws std::invalid_argument when a tolerance of
// the gesture is not a positive finite number.
double distance(const TaughtGesture& gesture, const std::array<double, kFeatureCount>& x);

// ── Separation checks (section 2.6) ───────────────────────────────────────

// A stick figure for a feature vector, used to ask the real fixed-gesture classifier what a
// taught pose looks like to it. Facing the camera, not mirrored, confidence 1, Fresh; shoulder
// width 100 px, upper arm 0.8 and forearm 0.7 shoulder widths, head, hips and legs placed as in
// tests/support/synthetic_pose.hpp. Only the four angle features are used: with those fixed
// segment lengths the reach follows from the angles, so entries 4 and 5 of `x` are ignored
// (for angles of a real pose these checks are therefore on the conservative side: a taught
// pose whose reach is far from what 0.8 + 0.7 gives would never be inside the box in reach).
// A vector with a non-finite angle gives keypoints that are not Fresh and empty.
Keypoints canonical_keypoints(const std::array<double, kFeatureCount>& x);

// What a separation check hit. `with` names it: "recall", "confirm", "point_left" or
// "point_right" for the fixed gestures, "arms_at_rest", "hands_on_hips", or the name of the
// other taught gesture. `at` is a feature vector that hit (for a fixed gesture, a sample
// inside the inflated box; for the other checks, the centre of the other region or gesture).
struct Overlap
{
  std::string with;
  std::string message; // for the teach report, e.g. "overlaps the fixed gesture 'recall' ..."
  std::array<double, kFeatureCount> at{};
};

inline constexpr int kFixedGestureRandomSamples = 2000;
inline constexpr std::size_t kFirstRandomSample = 1 + 16 + 8 + 24;    // index of the first random point
inline constexpr std::uint64_t kSeparationSeed = 0x7469657263656cULL; // "tiercel" in ASCII

// The points sampled for the fixed-gesture check, in this order: the centre, the 16 corners of
// the box inflated by kSeparationInflation over the four angle features, the 8 axis extremes
// (one angle feature at either end, the others at the centre), the 24 face centres (two angle
// features at an end, the others at the centre), and kFixedGestureRandomSamples
// points inside the box drawn with a fixed-seed std::mt19937_64 used through its raw output
// only, so the same points come out on every platform. Entries 4 and 5 are the centre's.
std::vector<std::array<double, kFeatureCount>> inflated_box_samples(const TaughtGesture& gesture);

// 1. Against recall, confirm and point: renders canonical_keypoints for every sample and runs
// the real gesture::classify_pose with the thresholds loosened for each fixed pose in turn. The
// first hit is returned (the gesture is refused).
std::optional<Overlap> overlap_with_fixed_gestures(const TaughtGesture& gesture);

// 2. Against arms hanging down on both sides: the inflated box overlaps the range of the
// synthetic resting arms widened by 5 degrees (refuse).
std::optional<Overlap> overlap_with_arms_at_rest(const TaughtGesture& gesture);

// 2. Against both hands on the hips: the same against the synthetic range (warn only).
std::optional<Overlap> overlap_with_hands_on_hips(const TaughtGesture& gesture);

// 3. Between two taught gestures: max over features of |wrap(muA - muB)| / (tolA + tolB).
// The inflated boxes overlap when this is below kMinTaughtSeparation.
inline constexpr double kMinTaughtSeparation = 1.5;
double separation(const TaughtGesture& a, const TaughtGesture& b);
std::optional<Overlap> overlap_with_taught(const TaughtGesture& candidate, const TaughtGesture& other);

// ── File (sections 3.5 to 3.7) ────────────────────────────────────────────

// Paths are UTF-8 strings (a Windows user folder may have a non-ASCII name); std::filesystem
// is used inside.

// Reads and validates the whole file; throws std::runtime_error naming the field on any
// failure (the whole file is refused), std::invalid_argument for an empty path. The file is
// untrusted input: size, nesting, counts, types, ranges, names, duplicate and unknown keys,
// version, feature set, the recomputed centre and tolerance, and every separation check of
// section 2.6 are checked. Every gesture must have been taught under `expected_setup`: the pose
// model and the input mirroring must be equal (the frame interval is not compared). Pass
// nullopt only for `setup_check: false`.
TaughtFile load_taught_file(const std::string& path, const std::optional<Setup>& expected_setup);

// Validates `file` the same way, then writes to a temporary file in the same folder and
// renames it over the target. An existing file is refused unless `replace` is true. Throws
// std::runtime_error on failure, std::invalid_argument for an empty path or a file that would
// be refused on load.
void save_taught_file(const std::string& path, const TaughtFile& file, bool replace);

// What is wrong with one gesture, as save_taught_file would refuse it for that gesture alone:
// the name, the creation time, the setup, every demonstration, the centre and the tolerance (which
// must be what the demonstrations give). Empty when there is nothing wrong. The checks that need
// the other gestures (duplicate names, separation) are not part of it. A teaching session runs it
// on the gesture it reports, so a report that says ok describes a gesture that can be saved.
std::string gesture_problem(const TaughtGesture& gesture);

// The per-user default location, outside the repository (section 3.5). Throws
// std::runtime_error when the folder it depends on is not set.
std::string default_taught_path();

// ── Teaching (sections 2.4, 3.1) ──────────────────────────────────────────

// What a teaching session found. `ok` is the verdict: the gesture may be saved only when it
// is true. "agreement" is the leave-one-out agreement between demonstrations, never accuracy.
struct TeachReport
{
  bool ok{false};
  std::vector<std::string> refusals; // why the gesture is refused, naming feature and degrees
  std::vector<std::string> warnings;
  std::vector<double> agreement;        // per demonstration, 0 to 1
  std::optional<TaughtGesture> gesture; // set when ok
};

// Collects demonstrations of one gesture. No user interface, and no clock for the frames: the
// caller gives the times (the only clock read is the wall clock for `created_utc`, when the
// report is made), and both the console and the window front ends drive it. It reads only the
// owner's keypoints, and only while the owner is locked and fresh.
class TeachSession
{
public:
  // `existing` holds the gestures already taught, for the separation checks of section 2.6.
  TeachSession(std::string name, Setup setup, TaughtFile existing = {});
  ~TeachSession();

  TeachSession(const TeachSession&) = delete;
  TeachSession& operator=(const TeachSession&) = delete;

  void start_demonstration(double t_s);
  // One frame's perception output at time `t_s`; frames of a non-owner contribute nothing.
  void add(double t_s, const PerceptionOutput& out);
  // `t_end_s` is when the capture window closed. The frames expected are the window (from the
  // start to `t_end_s`) divided by the median time between the frames that arrived, so a few
  // frames at the end of a long window are not a whole demonstration. Throws
  // std::invalid_argument when `t_end_s` is not finite or not after the start (the demonstration
  // is then still running), std::logic_error when none is running.
  void end_demonstration(double t_end_s);
  // Drops the last finished demonstration.
  void discard_last();

  // How many demonstrations have been kept, and, for the last one finished, why it was not used
  // (empty when it was kept, or when none has finished). Lets a front end ask for a bad
  // demonstration to be repeated at once.
  int kept_demonstrations() const;
  std::string last_demonstration_problem() const;

  TeachReport report() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace tc::taught
