// Taught gestures, B9.2: the teaching session. It collects demonstrations of one pose, works out
// the template and the per-feature tolerances from them, and reports whether the pose may be
// saved. Reads the owner's keypoints and nothing else: no frames, no files, and no clock but the
// wall clock for the creation time of the gesture it reports.
// Design: plans/stage-b9-taught-gestures.md, sections 2.4, 2.6 and 3.1.

#include "taught_internal.hpp"
#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace tc::taught
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

using detail::feature_difference;
using detail::kJitterFactor;
using detail::kSpreadFactor;
using detail::median_of;

// Section 2.4: tol = clamp(max(1.5 * spread between demonstrations, 3 * jitter), floor, cap), and
// the jitter of one demonstration is 1.4826 times the median distance from its median
constexpr double kRobustSigma = 1.4826;

// A demonstration needs at least this many usable frames, and at least this share of the frames
// that were expected in its window
constexpr int kMinUsableFrames = 3;
constexpr double kMinUsableShare = 0.5;

// Bounds on what one session keeps, so that a front end that never stops cannot grow it forever
constexpr size_t kMaxFramesPerDemonstration = 3000;
constexpr size_t kMaxAttempts = 3 * static_cast<size_t>(kMaxDemonstrations);

double floor_of(size_t i)
{
  return is_angle_feature(i) ? kAngleToleranceFloorDeg : kReachToleranceFloorSw;
}

double cap_of(size_t i)
{
  return is_angle_feature(i) ? kAngleToleranceCapDeg : kReachToleranceCapSw;
}

// A feature in the words a person uses, for messages
const char* arm_part(size_t i)
{
  switch (i)
  {
    case 0:
      return "left upper arm";
    case 1:
      return "left forearm";
    case 2:
      return "right upper arm";
    case 3:
      return "right forearm";
    case 4:
      return "left arm reach";
    case 5:
      return "right arm reach";
    default:
      return "arm";
  }
}

// A number with a fixed count of decimals, plus its unit: degrees for angles, shoulder widths
// for reach
std::string amount(size_t feature, double value)
{
  std::ostringstream s;
  if (is_angle_feature(feature))
  {
    s << std::fixed << std::setprecision(0) << value << " degrees";
  }
  else
  {
    s << std::fixed << std::setprecision(2) << value << " shoulder widths";
  }
  return s.str();
}

double to_deg(double radians)
{
  return radians * 180.0 / kPi;
}

double to_rad(double degrees)
{
  return degrees * kPi / 180.0;
}

// The median of feature `i` over `values`. An angle is a point on a circle: take the mean
// direction c as the reference and the median of the folded distances from it, so that a pose at
// 178 degrees with noise crossing 180 is not split in two.
double centre_of(size_t i, const std::vector<double>& values)
{
  if (!is_angle_feature(i))
  {
    return median_of(values);
  }
  double sum_sin = 0.0;
  double sum_cos = 0.0;
  for (const double x : values)
  {
    sum_sin += std::sin(to_rad(x));
    sum_cos += std::cos(to_rad(x));
  }
  const double reference = to_deg(std::atan2(sum_sin, sum_cos));
  std::vector<double> offsets;
  offsets.reserve(values.size());
  for (const double x : values)
  {
    offsets.push_back(wrap_degrees(x - reference));
  }
  return wrap_degrees(reference + median_of(std::move(offsets)));
}

// The median and the robust jitter of every feature over the usable frames of one demonstration
Demonstration summarise(const std::vector<FeatureVector>& frames)
{
  Demonstration d;
  d.frames = static_cast<int>(frames.size());
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    std::vector<double> values;
    values.reserve(frames.size());
    for (const FeatureVector& x : frames)
    {
      values.push_back(x[i]);
    }
    const double m = centre_of(i, values);
    std::vector<double> distances;
    distances.reserve(frames.size());
    for (const double v : values)
    {
      distances.push_back(std::fabs(feature_difference(i, v, m)));
    }
    d.median[i] = m;
    d.jitter[i] = kRobustSigma * median_of(std::move(distances));
  }
  return d;
}

// What the demonstrations say together (section 2.4)
struct Template
{
  std::array<double, kFeatureCount> centre{};
  std::array<double, kFeatureCount> spread{}; // largest distance of a demonstration's median from the centre
  std::array<double, kFeatureCount> jitter{}; // typical jitter within a demonstration
  std::array<double, kFeatureCount> raw{};    // before the floor and the cap
  std::array<double, kFeatureCount> tolerance{}; // within the floor and the cap
};

Template build_template(const std::vector<const Demonstration*>& demos)
{
  Template t;
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    std::vector<double> medians;
    std::vector<double> jitters;
    for (const Demonstration* d : demos)
    {
      medians.push_back(d->median[i]);
      jitters.push_back(d->jitter[i]);
    }
    t.centre[i] = centre_of(i, medians);
    double spread = 0.0;
    for (const double m : medians)
    {
      spread = std::max(spread, std::fabs(feature_difference(i, m, t.centre[i])));
    }
    t.spread[i] = spread;
    t.jitter[i] = median_of(std::move(jitters));
    t.raw[i] = std::max(kSpreadFactor * t.spread[i], kJitterFactor * t.jitter[i]);
    t.tolerance[i] = std::clamp(t.raw[i], floor_of(i), cap_of(i));
  }
  return t;
}

// One demonstration finished: kept with its numbers, or not used with the reason
struct Attempt
{
  bool kept{false};
  std::string problem;               // when not kept: a clause that follows "was not used: "
  Demonstration demo;                // when kept
  std::vector<FeatureVector> frames; // when kept: every usable frame, for the leave-one-out agreement
  double interval_s{0.0};            // median time between the frames that arrived
};

// One demonstration being recorded
struct Active
{
  double start_s{0.0};
  std::vector<double> times;         // every frame that arrived inside it
  std::vector<FeatureVector> frames; // the usable ones
  std::optional<int> owner_track;    // the track the owner was on
  bool owner_lost{false};
};

bool valid_name(const std::string& name)
{
  if (name.size() < 2 || name.size() > kMaxNameLength)
  {
    return false;
  }
  if (name[0] < 'a' || name[0] > 'z')
  {
    return false;
  }
  for (const char c : name)
  {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
    if (!ok)
    {
      return false;
    }
  }
  return true;
}

std::string percent(double share)
{
  std::ostringstream s;
  s << std::fixed << std::setprecision(0) << 100.0 * share << "%";
  return s.str();
}

// The wall clock now, as the file wants a creation time: "2026-12-02T14:03:11Z", in UTC
std::string utc_now()
{
  const std::time_t now = std::time(nullptr);
  std::tm parts{};
#ifdef _WIN32
  if (gmtime_s(&parts, &now) != 0)
  {
    return {};
  }
#else
  if (gmtime_r(&now, &parts) == nullptr)
  {
    return {};
  }
#endif
  std::array<char, 32> text{};
  if (std::strftime(text.data(), text.size(), "%Y-%m-%dT%H:%M:%SZ", &parts) == 0)
  {
    return {};
  }
  return text.data();
}

} // namespace

struct TeachSession::Impl
{
  std::string name;
  Setup setup;
  TaughtFile existing;
  std::vector<Attempt> attempts;
  std::optional<Active> active;
  std::string last_problem;

  int kept() const
  {
    return static_cast<int>(
        std::count_if(attempts.begin(), attempts.end(), [](const Attempt& a) { return a.kept; }));
  }

  // Judge the demonstration that ended at `t_end_s`
  Attempt finish(const Active& a, double t_end_s) const
  {
    Attempt attempt;

    // The median time between the frames that arrived, and how many were expected in the whole
    // capture window, from its start to its end: a few frames at the end of a long window are
    // not a demonstration
    std::vector<double> gaps;
    for (size_t k = 1; k < a.times.size(); ++k)
    {
      gaps.push_back(a.times[k] - a.times[k - 1]);
    }
    double expected = static_cast<double>(a.times.size());
    if (!gaps.empty())
    {
      attempt.interval_s = median_of(gaps);
      expected = std::round((t_end_s - a.start_s) / attempt.interval_s);
    }

    if (a.owner_lost)
    {
      attempt.problem = "the camera lost track of you as the owner while you held the pose. Stay in view, "
                        "facing the camera, and repeat it";
      return attempt;
    }

    const size_t usable = a.frames.size();
    const double needed = std::max(static_cast<double>(kMinUsableFrames), kMinUsableShare * expected);
    if (static_cast<double>(usable) < needed)
    {
      std::ostringstream s;
      s << "only " << usable << " of about " << std::llround(expected)
        << " frames showed all your arm points clearly (at least " << std::llround(std::ceil(needed))
        << " are needed). Keep both arms in view and repeat it";
      attempt.problem = s.str();
      return attempt;
    }

    Demonstration d = summarise(a.frames);

    // "You moved during the hold": the jitter within the demonstration must stay under a third
    // of the cap, so that three times it can still fit under the cap
    size_t worst = kFeatureCount;
    double worst_ratio = 1.0;
    for (size_t i = 0; i < kFeatureCount; ++i)
    {
      const double allowed = cap_of(i) / kJitterFactor;
      if (d.jitter[i] > allowed && d.jitter[i] / allowed > worst_ratio)
      {
        worst_ratio = d.jitter[i] / allowed;
        worst = i;
      }
    }
    if (worst < kFeatureCount)
    {
      const double allowed = cap_of(worst) / kJitterFactor;
      std::ostringstream s;
      s << "your " << arm_part(worst) << " moved during the hold (by about " << amount(worst, d.jitter[worst])
        << "; at most " << amount(worst, allowed) << " is allowed). Hold the pose still and repeat it";
      attempt.problem = s.str();
      return attempt;
    }

    attempt.kept = true;
    attempt.demo = std::move(d);
    attempt.frames = a.frames;
    return attempt;
  }

  TeachReport make_report() const
  {
    TeachReport report;
    const auto number = [](size_t index) { return "Demonstration " + std::to_string(index + 1); };

    std::vector<std::string> not_used;
    std::vector<const Demonstration*> demos;
    std::vector<const Attempt*> kept_attempts;
    std::vector<size_t> kept_index; // the position among all attempts, for the numbering in messages
    for (size_t k = 0; k < attempts.size(); ++k)
    {
      if (attempts[k].kept)
      {
        demos.push_back(&attempts[k].demo);
        kept_attempts.push_back(&attempts[k]);
        kept_index.push_back(k);
      }
      else
      {
        not_used.push_back(number(k) + " was not used: " + attempts[k].problem + ".");
      }
    }

    if (active)
    {
      report.refusals.push_back("A demonstration is still being recorded; finish it first.");
    }

    if (static_cast<int>(demos.size()) < kMinDemonstrations)
    {
      std::ostringstream s;
      s << "Only " << demos.size() << " usable demonstration" << (demos.size() == 1 ? "" : "s")
        << " so far; at least " << kMinDemonstrations << " are needed.";
      report.refusals.push_back(s.str());
      for (const std::string& line : not_used)
      {
        report.refusals.push_back(line);
      }
      return report;
    }
    for (const std::string& line : not_used)
    {
      report.warnings.push_back(line);
    }

    // The template and the tolerances
    const Template t = build_template(demos);
    bool tolerances_ok = true;
    for (size_t i = 0; i < kFeatureCount; ++i)
    {
      if (!(t.raw[i] > cap_of(i)))
      {
        continue;
      }
      tolerances_ok = false;
      std::ostringstream s;
      if (kSpreadFactor * t.spread[i] > cap_of(i))
      {
        s << "Your " << arm_part(i) << " varied by " << amount(i, t.spread[i])
          << " between demonstrations (more than " << amount(i, cap_of(i) / kSpreadFactor)
          << " is too much). Repeat the pose more consistently.";
      }
      else
      {
        s << "Your " << arm_part(i) << " wobbled by about " << amount(i, t.jitter[i])
          << " within the demonstrations (more than " << amount(i, cap_of(i) / kJitterFactor)
          << " is too much). Hold the pose still.";
      }
      report.refusals.push_back(s.str());
    }

    // Leave-one-out agreement: each demonstration against a template made from the others
    for (size_t j = 0; j < demos.size(); ++j)
    {
      std::vector<const Demonstration*> others;
      for (size_t k = 0; k < demos.size(); ++k)
      {
        if (k != j)
        {
          others.push_back(demos[k]);
        }
      }
      const Template without = build_template(others);
      TaughtGesture held_out;
      held_out.centre = without.centre;
      held_out.tolerance = without.tolerance;
      size_t matching = 0;
      for (const FeatureVector& x : kept_attempts[j]->frames)
      {
        if (distance(held_out, x) <= 1.0)
        {
          ++matching;
        }
      }
      const double agreement =
          static_cast<double>(matching) / static_cast<double>(kept_attempts[j]->frames.size());
      report.agreement.push_back(agreement);
      if (agreement < kAgreementRefuseBelow)
      {
        report.refusals.push_back(
            number(kept_index[j]) + " agrees with the others on only " + percent(agreement) +
            " of its frames (at least " + percent(kAgreementRefuseBelow) +
            " is needed). It may be a different pose, or you moved. Repeat it or discard it.");
      }
      else if (agreement < kAgreementWarnBelow)
      {
        report.warnings.push_back(number(kept_index[j]) + " agrees with the others on only " +
                                  percent(agreement) + " of its frames (" + percent(kAgreementWarnBelow) +
                                  " or more is expected).");
      }
    }

    // The gesture, when the tolerances can be trusted, and the checks of section 2.6
    if (tolerances_ok)
    {
      TaughtGesture g;
      g.name = name;
      g.setup = setup;
      if (!(g.setup.frame_interval_s > 0.0))
      {
        std::vector<double> intervals;
        for (const Attempt* a : kept_attempts)
        {
          if (a->interval_s > 0.0)
          {
            intervals.push_back(a->interval_s);
          }
        }
        g.setup.frame_interval_s = intervals.empty() ? 0.0 : median_of(std::move(intervals));
      }
      for (const Demonstration* d : demos)
      {
        g.demonstrations.push_back(*d);
      }
      g.centre = t.centre;
      g.tolerance = t.tolerance;
      g.created_utc = utc_now();

      if (const std::string problem = gesture_problem(g); !problem.empty())
      {
        // What save_taught_file would refuse, said now instead of when the owner presses save
        report.refusals.push_back("This pose cannot be saved: " + problem + ".");
      }
      if (const auto hit = overlap_with_fixed_gestures(g))
      {
        report.refusals.push_back("This pose " + hit->message + ".");
      }
      if (const auto hit = overlap_with_arms_at_rest(g))
      {
        report.refusals.push_back("This pose " + hit->message + ".");
      }
      if (const auto hit = overlap_with_hands_on_hips(g))
      {
        report.warnings.push_back("This pose " + hit->message + ".");
      }
      for (const TaughtGesture& other : existing.gestures)
      {
        if (const auto hit = overlap_with_taught(g, other))
        {
          report.refusals.push_back("This pose " + hit->message + ".");
        }
      }

      report.ok = report.refusals.empty();
      if (report.ok)
      {
        report.gesture = std::move(g);
      }
    }
    return report;
  }
};

TeachSession::TeachSession(std::string name, Setup setup, TaughtFile existing)
    : impl_(std::make_unique<Impl>())
{
  if (!valid_name(name))
  {
    throw std::invalid_argument("The gesture name " + detail::quoted(name) +
                                " is not allowed: use 2 to 32 characters, lower-case letters, digits and "
                                "underscores, starting with a letter.");
  }
  for (const char* reserved : kReservedNames)
  {
    if (name == reserved)
    {
      throw std::invalid_argument("The gesture name '" + name + "' is already used for a built-in gesture.");
    }
  }
  for (const TaughtGesture& g : existing.gestures)
  {
    if (g.name == name)
    {
      throw std::invalid_argument("A gesture named '" + name + "' is already taught.");
    }
  }
  if (existing.gestures.size() >= kMaxGestures)
  {
    throw std::invalid_argument("The file already holds " + std::to_string(kMaxGestures) +
                                " gestures, the most allowed.");
  }
  impl_->name = std::move(name);
  impl_->setup = std::move(setup);
  impl_->existing = std::move(existing);
}

TeachSession::~TeachSession() = default;

void TeachSession::start_demonstration(double t_s)
{
  if (!std::isfinite(t_s))
  {
    throw std::invalid_argument("tc::taught::TeachSession::start_demonstration: the time is not a number");
  }
  if (impl_->active)
  {
    throw std::logic_error(
        "tc::taught::TeachSession::start_demonstration: a demonstration is already running");
  }
  if (impl_->kept() >= kMaxDemonstrations)
  {
    throw std::logic_error("tc::taught::TeachSession::start_demonstration: " +
                           std::to_string(kMaxDemonstrations) + " demonstrations are already kept");
  }
  if (impl_->attempts.size() >= kMaxAttempts)
  {
    throw std::logic_error("tc::taught::TeachSession::start_demonstration: too many attempts; discard some");
  }
  Active a;
  a.start_s = t_s;
  impl_->active = std::move(a);
}

void TeachSession::add(double t_s, const PerceptionOutput& out)
{
  if (!impl_->active || !std::isfinite(t_s))
  {
    return;
  }
  Active& a = *impl_->active;
  // Before the start, or not later than the last frame: ignored. A camera that repeats or
  // reorders a time stamp gives no second look at the pose.
  if (t_s < a.start_s || (!a.times.empty() && t_s <= a.times.back()) ||
      a.times.size() >= kMaxFramesPerDemonstration)
  {
    return;
  }
  a.times.push_back(t_s);
  if (a.owner_lost)
  {
    return;
  }

  // Only the owner, only while the lock is fresh, and only on one track
  if (!out.owner_id || out.owner_validity != Validity::Fresh ||
      (a.owner_track && *a.owner_track != *out.owner_id))
  {
    a.owner_lost = true;
    return;
  }
  a.owner_track = *out.owner_id;

  const auto it = out.keypoints.find(*out.owner_id);
  if (it == out.keypoints.end())
  {
    return;
  }
  if (const auto x = features(it->second, kDefaultMinKeypointConfidence))
  {
    a.frames.push_back(*x);
  }
}

void TeachSession::end_demonstration(double t_end_s)
{
  if (!impl_->active)
  {
    throw std::logic_error("tc::taught::TeachSession::end_demonstration: no demonstration is running");
  }
  if (!std::isfinite(t_end_s) || !(t_end_s > impl_->active->start_s))
  {
    throw std::invalid_argument("tc::taught::TeachSession::end_demonstration: the end time is not a number "
                                "after the start of the demonstration");
  }
  Attempt attempt = impl_->finish(*impl_->active, t_end_s);
  impl_->active.reset();
  impl_->last_problem = attempt.problem;
  impl_->attempts.push_back(std::move(attempt));
}

void TeachSession::discard_last()
{
  if (impl_->active)
  {
    throw std::logic_error("tc::taught::TeachSession::discard_last: a demonstration is still running");
  }
  if (!impl_->attempts.empty())
  {
    impl_->attempts.pop_back();
  }
  impl_->last_problem.clear();
}

int TeachSession::kept_demonstrations() const
{
  return impl_->kept();
}

std::string TeachSession::last_demonstration_problem() const
{
  return impl_->last_problem;
}

TeachReport TeachSession::report() const
{
  return impl_->make_report();
}

} // namespace tc::taught
