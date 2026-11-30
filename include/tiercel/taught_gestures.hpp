#pragma once

// Taught gestures: the owner holds a new static arm pose a few times, the system stores
// numbers derived from the keypoints and recognises the pose afterwards as an Intent of kind
// Taught. Design: plans/stage-b9-taught-gestures.md (section numbers below refer to it).
//
// This header is the contract the later milestones implement (B9.1 features, B9.2 teaching,
// B9.3 file, B9.4 module). Until then the functions throw std::logic_error.
//
// Like the rest of perception this reads keypoints and nothing else: no frames, no clock, no
// control.

#include "perception.hpp"

#include <array>
#include <cstddef>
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
inline constexpr double kReachToleranceFloorSw = 0.15;
inline constexpr double kReachToleranceCapSw = 0.45;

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

// The setup a gesture was taught under. A different pose model at run time is refused
// (unless setup_check is false); different mirroring only warns.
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

// The feature vector of one person, or nullopt when the frame is unjudgeable: keypoints not
// Fresh, any of the six arm points non-finite or below `min_keypoint_confidence`, scale not
// found, turned person, or a segment shorter than kMinSegmentSw. Never a partial vector.
// Throws std::logic_error until B9.1.
std::optional<std::array<double, kFeatureCount>> features(const Keypoints& keypoints,
                                                          double min_keypoint_confidence);

// The distance of a feature vector from a gesture, in tolerance units: the largest over the
// features of |wrap(x - centre)| / tolerance. A match is a distance of at most 1.0 (plus
// hysteresis once matched). Throws std::logic_error until B9.1.
double distance(const TaughtGesture& gesture, const std::array<double, kFeatureCount>& x);

// ── File (sections 3.5 to 3.7) ────────────────────────────────────────────

// Reads and validates the whole file; throws std::runtime_error naming the field on any
// failure (the whole file is refused). Throws std::logic_error until B9.3.
TaughtFile load_taught_file(const std::string& path);

// Writes to a temporary file in the same folder, then renames. Throws std::runtime_error on
// failure. Throws std::logic_error until B9.3.
void save_taught_file(const std::string& path, const TaughtFile& file);

// The per-user default location, outside the repository (section 3.5). Throws
// std::logic_error until B9.3.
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

// Collects demonstrations of one gesture. No user interface and no clock: the caller gives
// the times, and both the console and the window front ends drive it. It reads only the
// owner's keypoints, and only while the owner is locked and fresh.
// Every method throws std::logic_error until B9.2.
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
  void end_demonstration();
  // Drops the last finished demonstration.
  void discard_last();

  TeachReport report() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace tc::taught
