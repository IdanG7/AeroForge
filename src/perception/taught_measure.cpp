// What a teaching run measured, demonstration by demonstration (B9.7). The formulas are those of
// section 2.4 of plans/stage-b9-taught-gestures.md and of src/perception/taught_teach.cpp, which
// keeps its own copy of these numbers to itself. The constants and the helpers they share (the
// median on the circle, the floors, the caps, the bound on the frames of a demonstration) live in
// taught_internal.hpp; the tests check that the two agree, bit for bit, on an accepted gesture,
// and that for a refused one the counts the session puts in its words are the meter's.
// What is still written twice (the median and the jitter of a demonstration, in `finish` here and
// in `summarise` there, and the median of the gaps and the expected count): the expressions are
// the same ones, but they sit in loops that differ in what they walk over.

#include "tiercel/taught_measure.hpp"

#include "taught_internal.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace tc::taught
{
namespace
{

// Everything the meter has in common with the session is the session's own (taught_internal.hpp):
// the constants, the median of a feature on the circle, the floors and the caps
using detail::cap_of;
using detail::centre_of;
using detail::feature_difference;
using detail::floor_of;
using detail::kJitterFactor;
using detail::kMaxFramesPerDemonstration;
using detail::kRobustSigma;
using detail::kSpreadFactor;
using detail::median_of;

} // namespace

void DemonstrationMeter::start(double t_s)
{
  if (!std::isfinite(t_s))
  {
    throw std::invalid_argument("tc::taught::DemonstrationMeter::start: the time is not a number");
  }
  running_ = true;
  start_s_ = t_s;
  times_.clear();
  frames_.clear();
  owner_track_.reset();
  owner_lost_ = false;
}

void DemonstrationMeter::add(double t_s, const PerceptionOutput& out)
{
  // The same rules as TeachSession::add, so that the frames counted here are the frames used there
  if (!running_ || !std::isfinite(t_s))
  {
    return;
  }
  // ... including the cap on the frames of one demonstration: the session looks at no more
  if (t_s < start_s_ || (!times_.empty() && t_s <= times_.back()) ||
      times_.size() >= kMaxFramesPerDemonstration)
  {
    return;
  }
  times_.push_back(t_s);
  if (owner_lost_)
  {
    return;
  }
  if (!out.owner_id || out.owner_validity != Validity::Fresh ||
      (owner_track_ && *owner_track_ != *out.owner_id))
  {
    owner_lost_ = true;
    return;
  }
  owner_track_ = *out.owner_id;

  const auto it = out.keypoints.find(*out.owner_id);
  if (it == out.keypoints.end())
  {
    return;
  }
  if (const auto x = features(it->second, kDefaultMinKeypointConfidence))
  {
    frames_.push_back(*x);
  }
}

DemonstrationStats DemonstrationMeter::finish(double t_end_s)
{
  if (!running_)
  {
    throw std::logic_error("tc::taught::DemonstrationMeter::finish: no window is open");
  }
  if (!std::isfinite(t_end_s) || !(t_end_s > start_s_))
  {
    throw std::invalid_argument(
        "tc::taught::DemonstrationMeter::finish: the end time is not a number after the start");
  }

  DemonstrationStats s;
  s.frames_arrived = static_cast<int>(times_.size());
  s.frames_usable = static_cast<int>(frames_.size());

  // As in the session: the window divided by the median time between the frames that came
  s.frames_expected = static_cast<double>(times_.size());
  if (times_.size() >= 2)
  {
    std::vector<double> gaps;
    for (size_t k = 1; k < times_.size(); ++k)
    {
      gaps.push_back(times_[k] - times_[k - 1]);
    }
    s.interval_s = median_of(std::move(gaps));
    s.frames_expected = std::round((t_end_s - start_s_) / s.interval_s);
  }

  if (!frames_.empty())
  {
    s.measured = true;
    for (size_t i = 0; i < kFeatureCount; ++i)
    {
      std::vector<double> values;
      values.reserve(frames_.size());
      for (const FeatureVector& x : frames_)
      {
        values.push_back(x[i]);
      }
      const double m = centre_of(i, values);
      std::vector<double> distances;
      distances.reserve(values.size());
      for (const double v : values)
      {
        distances.push_back(std::fabs(feature_difference(i, v, m)));
      }
      s.median[i] = m;
      s.jitter[i] = kRobustSigma * median_of(std::move(distances));
    }
  }

  running_ = false;
  times_.clear();
  frames_.clear();
  return s;
}

void DemonstrationMeter::cancel()
{
  running_ = false;
  times_.clear();
  frames_.clear();
  owner_track_.reset();
  owner_lost_ = false;
}

std::optional<TemplateMeasure> measure_template(const std::vector<DemonstrationStats>& all)
{
  std::vector<const DemonstrationStats*> demos;
  for (const DemonstrationStats& d : all)
  {
    if (d.kept && d.measured && !d.discarded)
    {
      demos.push_back(&d);
    }
  }
  if (demos.empty())
  {
    return std::nullopt;
  }

  TemplateMeasure t;
  t.demonstrations = static_cast<int>(demos.size());
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    std::vector<double> medians;
    std::vector<double> jitters;
    for (const DemonstrationStats* d : demos)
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
    t.raw_tolerance[i] = std::max(kSpreadFactor * t.spread[i], kJitterFactor * t.jitter[i]);
    t.tolerance[i] = std::clamp(t.raw_tolerance[i], floor_of(i), cap_of(i));
  }
  return t;
}

} // namespace tc::taught
