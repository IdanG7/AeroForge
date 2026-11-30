// Taught gestures, B9.1: the feature vector, the distance, the canonical stick figure and the
// separation checks. Reads keypoints and nothing else. Design: plans/stage-b9-taught-gestures.md,
// sections 2.1, 2.5 and 2.6.

#include "gesture_arm.hpp"
#include "taught_internal.hpp"
#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>

namespace tc::taught
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

// COCO keypoint indices
constexpr size_t kNose = 0;
constexpr size_t kLeftEye = 1;
constexpr size_t kRightEye = 2;
constexpr size_t kLeftEar = 3;
constexpr size_t kRightEar = 4;
constexpr size_t kLeftShoulder = 5;
constexpr size_t kRightShoulder = 6;
constexpr size_t kLeftElbow = 7;
constexpr size_t kRightElbow = 8;
constexpr size_t kLeftWrist = 9;
constexpr size_t kRightWrist = 10;
constexpr size_t kLeftHip = 11;
constexpr size_t kRightHip = 12;
constexpr size_t kLeftKnee = 13;
constexpr size_t kRightKnee = 14;
constexpr size_t kLeftAnkle = 15;
constexpr size_t kRightAnkle = 16;

// Feature positions
constexpr size_t kUpperLeft = 0;
constexpr size_t kForeLeft = 1;
constexpr size_t kUpperRight = 2;
constexpr size_t kForeRight = 3;
constexpr size_t kReachLeft = 4;
constexpr size_t kReachRight = 5;

double to_degrees(double radians)
{
  return radians * 180.0 / kPi;
}

double to_radians(double degrees)
{
  return degrees * kPi / 180.0;
}

// A keypoint as the geometry sees it: usable only when finite and confident enough (the same
// test as the fixed gestures use)
struct Pt
{
  double x{0.0};
  double y{0.0};
  bool ok{false};
};

Pt read_point(const Keypoints& kp, size_t index, float min_confidence)
{
  const cv::Point3f& p = kp.points[index];
  return Pt{static_cast<double>(p.x), static_cast<double>(p.y),
            std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && p.z >= min_confidence};
}

double length(const Pt& a, const Pt& b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

// Angle of the segment a to b: 0 hanging down, 90 straight out, 180 straight up, negative across
// the body. `outward` is +1 when outward is toward +x in the image, -1 otherwise.
double segment_angle_deg(const Pt& a, const Pt& b, double outward)
{
  const double dx = (b.x - a.x) * outward;
  const double dy = b.y - a.y;
  return wrap_degrees(to_degrees(std::atan2(dx, dy)));
}

void require_usable(const TaughtGesture& g, const char* what)
{
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    if (!(std::isfinite(g.tolerance[i]) && g.tolerance[i] > 0.0))
    {
      throw std::invalid_argument(std::string(what) + ": tolerance of " + kFeatureNames[i] +
                                  " is not a positive finite number");
    }
    if (!std::isfinite(g.centre[i]))
    {
      throw std::invalid_argument(std::string(what) + ": centre of " + kFeatureNames[i] + " is not finite");
    }
  }
}

using detail::feature_difference;

std::string angles_text(const std::array<double, kFeatureCount>& x)
{
  std::ostringstream s;
  s << std::fixed << std::setprecision(0) << "left arm " << x[kUpperLeft] << "/" << x[kForeLeft]
    << ", right arm " << x[kUpperRight] << "/" << x[kForeRight] << " degrees (upper arm/forearm)";
  return s.str();
}

// ── Random numbers: the raw output of std::mt19937_64 only ────────────────

// Uniform in [0, 1) from the top 53 bits of one raw output. The standard fixes the engine's
// sequence; the distributions of <random> differ between standard libraries and are not used.
class UnitSource
{
public:
  explicit UnitSource(std::uint64_t seed) : engine_(seed) {}
  double next() { return static_cast<double>(engine_() >> 11) * (1.0 / 9007199254740992.0); }

private:
  std::mt19937_64 engine_;
};

// ── Regions of everyday poses (section 2.6, check 2) ──────────────────────

struct Range
{
  double lo;
  double hi;
};

// Both arms in the same range: upper arm and forearm angle
struct EverydayPose
{
  const char* name;
  Range upper;
  Range fore;
};

constexpr double kEverydayMarginDeg = 5.0;

// The ranges of tests/support/synthetic_pose.hpp (hanging_arm: 3 to 12 and 3 to 14; hands on
// hips: 45 to 65 and -12 to 8), each widened by 5 degrees. Real ranges are unverified.
constexpr EverydayPose kArmsAtRest{"arms_at_rest",
                                   {3.0 - kEverydayMarginDeg, 12.0 + kEverydayMarginDeg},
                                   {3.0 - kEverydayMarginDeg, 14.0 + kEverydayMarginDeg}};
constexpr EverydayPose kHandsOnHips{"hands_on_hips",
                                    {45.0 - kEverydayMarginDeg, 65.0 + kEverydayMarginDeg},
                                    {-12.0 - kEverydayMarginDeg, 8.0 + kEverydayMarginDeg}};

// Whether the interval centre +- half_width meets the range, on the circle
bool meets(double centre, double half_width, const Range& range)
{
  const double middle = (range.lo + range.hi) / 2.0;
  const double half_range = (range.hi - range.lo) / 2.0;
  return std::fabs(wrap_degrees(centre - middle)) <= half_width + half_range;
}

// The box inflated by kSeparationInflation overlaps the pose on both arms: every one of the four
// angle features has an interval that meets the range of its kind
bool box_meets(const TaughtGesture& g, const EverydayPose& pose)
{
  const auto half = [&](size_t i) { return kSeparationInflation * g.tolerance[i]; };
  return meets(g.centre[kUpperLeft], half(kUpperLeft), pose.upper) &&
         meets(g.centre[kUpperRight], half(kUpperRight), pose.upper) &&
         meets(g.centre[kForeLeft], half(kForeLeft), pose.fore) &&
         meets(g.centre[kForeRight], half(kForeRight), pose.fore);
}

std::array<double, kFeatureCount> middle_of(const EverydayPose& pose,
                                            const std::array<double, kFeatureCount>& like)
{
  std::array<double, kFeatureCount> x = like;
  const double upper = (pose.upper.lo + pose.upper.hi) / 2.0;
  const double fore = (pose.fore.lo + pose.fore.hi) / 2.0;
  x[kUpperLeft] = x[kUpperRight] = upper;
  x[kForeLeft] = x[kForeRight] = fore;
  return x;
}

} // namespace

double wrap_degrees(double degrees)
{
  double r = std::fmod(degrees, 360.0);
  if (r <= -180.0)
  {
    r += 360.0;
  }
  else if (r > 180.0)
  {
    r -= 360.0;
  }
  return r;
}

// ── Features ──────────────────────────────────────────────────────────────

namespace
{

enum class ArmReading
{
  Unjudgeable,     // not Fresh, a point missing, the scale unknown, or the person turned
  SegmentTooShort, // everything seen and the person facing the camera, but an arm is too foreshortened
  Features,        // `x` is set
};

ArmReading read_arms(const Keypoints& keypoints, double min_keypoint_confidence,
                     std::array<double, kFeatureCount>& x)
{
  if (keypoints.validity != Validity::Fresh)
  {
    return ArmReading::Unjudgeable;
  }

  // The same range the fixed gestures accept. A limit of 0 would let through points the pose
  // model did not find, and one far outside the range does not fit a float.
  if (!(min_keypoint_confidence > 0.0 && min_keypoint_confidence <= 1.0))
  {
    return ArmReading::Unjudgeable;
  }

  // The scale and the direction of "outward" come from the fixed gestures' own body frame, so the
  // two kinds of gesture agree about them
  gesture::PoseParams params;
  params.min_keypoint_confidence = static_cast<float>(min_keypoint_confidence);
  const auto frame = gesture::body_frame(keypoints, params);
  if (!frame || !frame->outward_known)
  {
    return ArmReading::Unjudgeable;
  }

  const float min_conf = params.min_keypoint_confidence;
  const Pt left_shoulder = read_point(keypoints, kLeftShoulder, min_conf);
  const Pt left_elbow = read_point(keypoints, kLeftElbow, min_conf);
  const Pt left_wrist = read_point(keypoints, kLeftWrist, min_conf);
  const Pt right_shoulder = read_point(keypoints, kRightShoulder, min_conf);
  const Pt right_elbow = read_point(keypoints, kRightElbow, min_conf);
  const Pt right_wrist = read_point(keypoints, kRightWrist, min_conf);
  for (const Pt* p : {&left_shoulder, &left_elbow, &left_wrist, &right_shoulder, &right_elbow, &right_wrist})
  {
    if (!p->ok)
    {
      return ArmReading::Unjudgeable;
    }
  }

  // An arm pointing at the camera has segments too short for their angle to mean anything
  const double shortest = kMinSegmentSw * frame->scale;
  for (const double segment : {length(left_shoulder, left_elbow), length(left_elbow, left_wrist),
                               length(right_shoulder, right_elbow), length(right_elbow, right_wrist)})
  {
    if (!(segment >= shortest))
    {
      return ArmReading::SegmentTooShort;
    }
  }

  x[kUpperLeft] = segment_angle_deg(left_shoulder, left_elbow, frame->left_outward);
  x[kForeLeft] = segment_angle_deg(left_elbow, left_wrist, frame->left_outward);
  x[kUpperRight] = segment_angle_deg(right_shoulder, right_elbow, frame->right_outward);
  x[kForeRight] = segment_angle_deg(right_elbow, right_wrist, frame->right_outward);
  x[kReachLeft] = length(left_shoulder, left_wrist) / frame->scale;
  x[kReachRight] = length(right_shoulder, right_wrist) / frame->scale;
  return ArmReading::Features;
}

} // namespace

std::optional<std::array<double, kFeatureCount>> features(const Keypoints& keypoints,
                                                          double min_keypoint_confidence)
{
  std::array<double, kFeatureCount> x{};
  if (read_arms(keypoints, min_keypoint_confidence, x) != ArmReading::Features)
  {
    return std::nullopt;
  }
  return x;
}

bool arms_seen_but_too_short(const Keypoints& keypoints, double min_keypoint_confidence)
{
  std::array<double, kFeatureCount> x{};
  return read_arms(keypoints, min_keypoint_confidence, x) == ArmReading::SegmentTooShort;
}

// ── Distance ──────────────────────────────────────────────────────────────

double distance(const TaughtGesture& gesture, const std::array<double, kFeatureCount>& x)
{
  require_usable(gesture, "taught::distance");
  double worst = 0.0;
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    if (!std::isfinite(x[i]))
    {
      return std::numeric_limits<double>::infinity();
    }
    worst = std::max(worst, std::fabs(feature_difference(i, x[i], gesture.centre[i])) / gesture.tolerance[i]);
  }
  return worst;
}

// ── The canonical figure ──────────────────────────────────────────────────

Keypoints canonical_keypoints(const std::array<double, kFeatureCount>& x)
{
  Keypoints kp;
  for (size_t i = 0; i < kAngleFeatureCount; ++i)
  {
    if (!std::isfinite(x[i]))
    {
      return kp; // validity Unavailable, every point empty: nothing to judge
    }
  }
  kp.validity = Validity::Fresh;

  // A person facing the camera in the middle of a 640 by 400 image, 100 px between the
  // shoulders. Positions in shoulder widths from the neck, as tests/support/synthetic_pose.hpp
  // places them (the person's left is toward +x).
  constexpr double kCx = 320.0;
  constexpr double kCy = 200.0;
  constexpr double kSw = 100.0;
  constexpr double kUpperArm = 0.8;
  constexpr double kForearm = 0.7;
  const auto put = [&](size_t index, double sx, double sy)
  {
    kp.points[index] =
        cv::Point3f(static_cast<float>(kCx + sx * kSw), static_cast<float>(kCy + sy * kSw), 1.0f);
  };
  put(kNose, 0.0, -0.55);
  put(kLeftEye, 0.12, -0.65);
  put(kRightEye, -0.12, -0.65);
  put(kLeftEar, 0.25, -0.6);
  put(kRightEar, -0.25, -0.6);
  put(kLeftShoulder, 0.5, 0.0);
  put(kRightShoulder, -0.5, 0.0);
  put(kLeftHip, 0.4, 1.35);
  put(kRightHip, -0.4, 1.35);
  put(kLeftKnee, 0.4, 2.45);
  put(kRightKnee, -0.4, 2.45);
  put(kLeftAnkle, 0.4, 3.5);
  put(kRightAnkle, -0.4, 3.5);

  const auto arm = [&](double upper_deg, double fore_deg, double outward, size_t elbow, size_t wrist)
  {
    const double ex = outward * 0.5 + outward * kUpperArm * std::sin(to_radians(upper_deg));
    const double ey = kUpperArm * std::cos(to_radians(upper_deg));
    put(elbow, ex, ey);
    put(wrist, ex + outward * kForearm * std::sin(to_radians(fore_deg)),
        ey + kForearm * std::cos(to_radians(fore_deg)));
  };
  arm(x[kUpperLeft], x[kForeLeft], 1.0, kLeftElbow, kLeftWrist);
  arm(x[kUpperRight], x[kForeRight], -1.0, kRightElbow, kRightWrist);
  return kp;
}

// ── Separation ────────────────────────────────────────────────────────────

std::vector<std::array<double, kFeatureCount>> inflated_box_samples(const TaughtGesture& gesture)
{
  require_usable(gesture, "taught::inflated_box_samples");
  std::vector<std::array<double, kFeatureCount>> samples;
  samples.reserve(kFirstRandomSample + static_cast<size_t>(kFixedGestureRandomSamples));

  const auto half = [&](size_t i) { return kSeparationInflation * gesture.tolerance[i]; };

  samples.push_back(gesture.centre);

  // The 16 corners over the four angle features
  for (unsigned mask = 0; mask < 16; ++mask)
  {
    auto x = gesture.centre;
    for (size_t i = 0; i < kAngleFeatureCount; ++i)
    {
      x[i] += (((mask >> i) & 1u) != 0u ? 1.0 : -1.0) * half(i);
    }
    samples.push_back(x);
  }

  // The 8 axis extremes: one angle feature at either end
  for (size_t i = 0; i < kAngleFeatureCount; ++i)
  {
    for (const double sign : {-1.0, 1.0})
    {
      auto x = gesture.centre;
      x[i] += sign * half(i);
      samples.push_back(x);
    }
  }

  // The 24 face centres: two angle features at an end, the other two at the centre. A fixed
  // gesture that only clips the box between a corner and an axis extreme is met here.
  for (size_t i = 0; i < kAngleFeatureCount; ++i)
  {
    for (size_t j = i + 1; j < kAngleFeatureCount; ++j)
    {
      for (const double sign_i : {-1.0, 1.0})
      {
        for (const double sign_j : {-1.0, 1.0})
        {
          auto x = gesture.centre;
          x[i] += sign_i * half(i);
          x[j] += sign_j * half(j);
          samples.push_back(x);
        }
      }
    }
  }

  // Points inside: each angle feature uniform over its inflated interval. The four numbers of a
  // point are drawn one after the other, in the order of the features.
  UnitSource source(kSeparationSeed);
  for (int s = 0; s < kFixedGestureRandomSamples; ++s)
  {
    auto x = gesture.centre;
    for (size_t i = 0; i < kAngleFeatureCount; ++i)
    {
      const double u = source.next();
      x[i] = gesture.centre[i] + half(i) * (2.0 * u - 1.0);
    }
    samples.push_back(x);
  }
  return samples;
}

std::optional<Overlap> overlap_with_fixed_gestures(const TaughtGesture& gesture)
{
  const gesture::PoseParams params;
  for (const auto& sample : inflated_box_samples(gesture))
  {
    const Keypoints kp = canonical_keypoints(sample);
    // The classifier loosens the thresholds of the pose it is told was held on the last frame, so
    // asking with each pose in turn covers the loosened thresholds of every fixed gesture (and
    // the strict ones, which the loosened ones contain)
    for (const gesture::Pose previous :
         {gesture::Pose::Recall, gesture::Pose::Confirm, gesture::Pose::PointLeft, gesture::Pose::PointRight})
    {
      const auto pose = gesture::classify_pose(kp, params, previous);
      if (pose)
      {
        Overlap hit;
        hit.with = gesture::to_string(*pose);
        hit.at = sample;
        std::ostringstream message;
        message << "overlaps the fixed gesture '" << hit.with << "': a pose within " << std::setprecision(2)
                << kSeparationInflation << " times the tolerances of this gesture (" << angles_text(sample)
                << ") is read as " << hit.with;
        hit.message = message.str();
        return hit;
      }
    }
  }
  return std::nullopt;
}

std::optional<Overlap> overlap_with_arms_at_rest(const TaughtGesture& gesture)
{
  require_usable(gesture, "taught::overlap_with_arms_at_rest");
  if (!box_meets(gesture, kArmsAtRest))
  {
    return std::nullopt;
  }
  Overlap hit;
  hit.with = kArmsAtRest.name;
  hit.at = middle_of(kArmsAtRest, gesture.centre);
  hit.message = "overlaps arms at rest (both arms hanging down): standing still would trigger it";
  return hit;
}

std::optional<Overlap> overlap_with_hands_on_hips(const TaughtGesture& gesture)
{
  require_usable(gesture, "taught::overlap_with_hands_on_hips");
  if (!box_meets(gesture, kHandsOnHips))
  {
    return std::nullopt;
  }
  Overlap hit;
  hit.with = kHandsOnHips.name;
  hit.at = middle_of(kHandsOnHips, gesture.centre);
  hit.message = "is close to both hands on the hips: it may trigger when the owner stands that way";
  return hit;
}

double separation(const TaughtGesture& a, const TaughtGesture& b)
{
  require_usable(a, "taught::separation");
  require_usable(b, "taught::separation");
  double best = 0.0;
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    best = std::max(best, std::fabs(feature_difference(i, a.centre[i], b.centre[i])) /
                              (a.tolerance[i] + b.tolerance[i]));
  }
  return best;
}

std::optional<Overlap> overlap_with_taught(const TaughtGesture& candidate, const TaughtGesture& other)
{
  const double sep = separation(candidate, other);
  if (sep >= kMinTaughtSeparation)
  {
    return std::nullopt;
  }
  // The feature that sets the separation, for the message: the largest gap counted in summed
  // tolerances, since degrees and shoulder widths cannot be compared directly
  size_t widest = 0;
  double widest_gap = 0.0;
  double widest_ratio = -1.0;
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    const double gap = std::fabs(feature_difference(i, candidate.centre[i], other.centre[i]));
    const double ratio = gap / (candidate.tolerance[i] + other.tolerance[i]);
    if (ratio > widest_ratio)
    {
      widest_ratio = ratio;
      widest_gap = gap;
      widest = i;
    }
  }
  std::ostringstream s;
  s << std::fixed << std::setprecision(2) << "is too close to the taught gesture '" << other.name
    << "' (separation " << sep << ", at least " << kMinTaughtSeparation << " needed; they differ most in "
    << kFeatureNames[widest] << ", by " << widest_gap
    << (is_angle_feature(widest) ? " degrees)" : " shoulder widths)");
  Overlap hit;
  hit.with = other.name;
  hit.at = other.centre;
  hit.message = s.str();
  return hit;
}

} // namespace tc::taught
