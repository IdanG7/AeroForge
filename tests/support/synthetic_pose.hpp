#pragma once

// Deterministic stick-figure keypoints for the gesture tests: a person of a given position
// and size performing a pose or an everyday movement, with seeded noise. Nothing here
// depends on the clock or on unseeded randomness, and the random numbers are built from the
// raw output of std::mt19937_64 (whose sequence the standard fixes), not from the library's
// distributions (whose output differs between compilers), so a seed gives the same figure
// on every platform.
//
// Angles of an arm are in degrees, measured from "hanging straight down" going outward and
// then up: 0 hangs down, 90 is out to the side (T pose), 180 is straight up. Negative
// angles cross the body. The upper arm and the forearm each have their own angle, so the
// elbow angle is 180 minus the difference between the two.
//
// Proportions are in shoulder widths (sw): upper arm 0.8, forearm with hand 0.7, nose
// 0.55 above the shoulder line, hips 1.35 below it.

#include "aeroforge/perception.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace synthpose
{

// COCO keypoint indices
enum Kp : size_t
{
  Nose = 0,
  LEye,
  REye,
  LEar,
  REar,
  LShoulder,
  RShoulder,
  LElbow,
  RElbow,
  LWrist,
  RWrist,
  LHip,
  RHip,
  LKnee,
  RKnee,
  LAnkle,
  RAnkle,
};

inline constexpr double kPi = 3.14159265358979323846;

inline double rad(double deg)
{
  return deg * kPi / 180.0;
}

inline double smoothstep(double x)
{
  const double c = std::clamp(x, 0.0, 1.0);
  return c * c * (3.0 - 2.0 * c);
}

// ── Seeded random numbers ─────────────────────────────────────────────────

class Rng
{
public:
  explicit Rng(uint64_t seed) : engine_(seed) {}

  double uniform() // [0, 1)
  {
    return static_cast<double>(engine_() >> 11) * (1.0 / 9007199254740992.0);
  }
  double uniform(double lo, double hi) { return lo + (hi - lo) * uniform(); }
  double normal(double mean = 0.0, double sigma = 1.0) // Box-Muller
  {
    const double u1 = 1.0 - uniform(); // (0, 1]
    const double u2 = uniform();
    return mean + sigma * std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
  }
  bool chance(double probability) { return uniform() < probability; }
  int pick(const std::vector<double>& weights) // index, by weight
  {
    double total = 0.0;
    for (double w : weights)
    {
      total += w;
    }
    double x = uniform() * total;
    for (size_t i = 0; i < weights.size(); ++i)
    {
      x -= weights[i];
      if (x < 0.0)
      {
        return static_cast<int>(i);
      }
    }
    return static_cast<int>(weights.size()) - 1;
  }

private:
  std::mt19937_64 engine_;
};

// ── The figure ────────────────────────────────────────────────────────────

struct Arm
{
  double upper_deg{6.0};
  double fore_deg{6.0};
};

struct Posture
{
  Arm left;  // the person's own left arm (COCO keypoints 5, 7, 9)
  Arm right; // keypoints 6, 8, 10
};

struct Body
{
  double cx{320.0}; // pixel x of the neck
  double cy{200.0}; // pixel y of the shoulder line
  double sw{80.0};  // shoulder width in pixels: the size of the person
  // True when the person's left shoulder is on the left of the image: a person seen from
  // behind, or the whole image mirrored.
  bool mirrored{false};
  double upper_len{0.8}; // in shoulder widths
  double fore_len{0.7};
};

// A figure without noise: every point has confidence 1 and validity Fresh.
inline af::Keypoints figure(const Body& body, const Posture& posture)
{
  af::Keypoints kp;
  kp.validity = af::Validity::Fresh;
  const double side_left = body.mirrored ? -1.0 : 1.0; // image direction of the person's left
  const auto put = [&](size_t index, double sx, double sy)
  {
    kp.points[index] = cv::Point3f(static_cast<float>(body.cx + sx * body.sw),
                                   static_cast<float>(body.cy + sy * body.sw), 1.0f);
  };

  put(Nose, 0.0, -0.55);
  put(LEye, side_left * 0.12, -0.65);
  put(REye, -side_left * 0.12, -0.65);
  put(LEar, side_left * 0.25, -0.6);
  put(REar, -side_left * 0.25, -0.6);
  put(LShoulder, side_left * 0.5, 0.0);
  put(RShoulder, -side_left * 0.5, 0.0);
  put(LHip, side_left * 0.4, 1.35);
  put(RHip, -side_left * 0.4, 1.35);
  put(LKnee, side_left * 0.4, 2.45);
  put(RKnee, -side_left * 0.4, 2.45);
  put(LAnkle, side_left * 0.4, 3.5);
  put(RAnkle, -side_left * 0.4, 3.5);

  const auto arm = [&](const Arm& a, double outward, size_t elbow, size_t wrist)
  {
    const double ex = outward * 0.5 + outward * body.upper_len * std::sin(rad(a.upper_deg));
    const double ey = body.upper_len * std::cos(rad(a.upper_deg));
    const double wx = ex + outward * body.fore_len * std::sin(rad(a.fore_deg));
    const double wy = ey + body.fore_len * std::cos(rad(a.fore_deg));
    put(elbow, ex, ey);
    put(wrist, wx, wy);
  };
  arm(posture.left, side_left, LElbow, LWrist);
  arm(posture.right, -side_left, RElbow, RWrist);
  return kp;
}

// ── Noise ─────────────────────────────────────────────────────────────────

struct Noise
{
  double jitter_sigma{0.05}; // Gaussian, in shoulder widths, on x and y of every point
  double dropout{0.05};      // chance that a point is lost on a frame (low confidence)
  double conf_mean{0.85};    // confidence of a point that is not lost
  double conf_sigma{0.07};
};

inline af::Keypoints with_noise(const af::Keypoints& clean, double sw, const Noise& noise, Rng& rng)
{
  af::Keypoints kp = clean;
  for (auto& p : kp.points)
  {
    const bool lost = rng.chance(noise.dropout);
    // A lost point is wrong as well as unsure: the model's guess is far off
    const double sigma = (lost ? 0.5 : noise.jitter_sigma) * sw;
    p.x += static_cast<float>(rng.normal(0.0, sigma));
    p.y += static_cast<float>(rng.normal(0.0, sigma));
    p.z = lost ? static_cast<float>(rng.uniform(0.02, 0.25))
               : static_cast<float>(std::clamp(rng.normal(noise.conf_mean, noise.conf_sigma), 0.4, 1.0));
  }
  return kp;
}

// ── What a person does ────────────────────────────────────────────────────

enum class Activity
{
  Idle,
  Recall,
  Confirm,
  PointLeft,
  PointRight,
  Walk,
  Wave,
  Stretch,
  ScratchHead,
  HandsOnHips,
};

inline const char* name(Activity a)
{
  switch (a)
  {
    case Activity::Idle:
      return "idle";
    case Activity::Recall:
      return "recall";
    case Activity::Confirm:
      return "confirm";
    case Activity::PointLeft:
      return "point_left";
    case Activity::PointRight:
      return "point_right";
    case Activity::Walk:
      return "walk";
    case Activity::Wave:
      return "wave";
    case Activity::Stretch:
      return "stretch";
    case Activity::ScratchHead:
      return "scratch_head";
    case Activity::HandsOnHips:
      return "hands_on_hips";
  }
  return "?";
}

// Time to move from the previous activity into this one
inline constexpr double kTransitionS = 0.35;

// One activity with every random choice made. at(t) gives the arms t seconds after it
// started (t may exceed duration_s by a little; it is then held).
struct Performance
{
  Activity activity{Activity::Idle};
  double duration_s{1.0};

  Posture base; // the pose of the held activities, the resting arm of the others
  int side{0};  // 0 left, 1 right: the working arm of waving and scratching
  Arm work;     // the working arm of waving and scratching
  double freq_hz{2.0};
  double phase{0.0};
  double amp_deg{0.0};
  double rise_s{1.2};         // stretch: time to go up
  double top_s{0.1};          // stretch: pause overhead
  double fall_s{1.2};         // stretch: time to come down
  double drift_sw_per_s{0.0}; // walking: the body moves sideways

  Posture at(double t) const
  {
    const double w = 2.0 * kPi * freq_hz;
    Posture p = base;
    switch (activity)
    {
      case Activity::Idle:
      case Activity::Recall:
      case Activity::Confirm:
      case Activity::PointLeft:
      case Activity::PointRight:
      {
        // A person does not hold still: a slow sway of a degree or two
        const double sway = 1.5 * std::sin(2.0 * kPi * 0.4 * t + phase);
        p.left.upper_deg += sway;
        p.left.fore_deg += sway;
        p.right.upper_deg -= sway;
        p.right.fore_deg -= sway;
        break;
      }
      case Activity::Walk:
      {
        const double swing_left = amp_deg * std::sin(w * t + phase);
        p.left.upper_deg = 8.0 + swing_left;
        p.left.fore_deg = p.left.upper_deg + 10.0;
        p.right.upper_deg = 8.0 - swing_left;
        p.right.fore_deg = p.right.upper_deg + 10.0;
        break;
      }
      case Activity::Wave:
      {
        Arm& a = side == 0 ? p.left : p.right;
        a.upper_deg = work.upper_deg;
        a.fore_deg = work.fore_deg + amp_deg * std::sin(w * t + phase); // hand side to side
        break;
      }
      case Activity::Stretch:
      {
        // Both arms up through the T position to overhead, a pause, and back down
        double k = 0.0; // 0 down, 1 overhead
        if (t < rise_s)
        {
          k = smoothstep(t / rise_s);
        }
        else if (t < rise_s + top_s)
        {
          k = 1.0;
        }
        else
        {
          k = 1.0 - smoothstep((t - rise_s - top_s) / fall_s);
        }
        p.left.upper_deg = base.left.upper_deg + (work.upper_deg + amp_deg - base.left.upper_deg) * k;
        p.left.fore_deg = p.left.upper_deg + 4.0 * k;
        p.right.upper_deg = base.right.upper_deg + (work.upper_deg - amp_deg - base.right.upper_deg) * k;
        p.right.fore_deg = p.right.upper_deg - 3.0 * k;
        break;
      }
      case Activity::ScratchHead:
      {
        // The hand goes to the head, scratches, and comes back; the other arm hangs
        Arm& a = side == 0 ? p.left : p.right;
        const double k = std::min({1.0, smoothstep(t / 0.3), smoothstep((duration_s - t) / 0.3)});
        const Arm& rest = side == 0 ? base.left : base.right;
        a.upper_deg = rest.upper_deg + (work.upper_deg - rest.upper_deg) * k;
        a.fore_deg = rest.fore_deg + (work.fore_deg + amp_deg * std::sin(w * t + phase) - rest.fore_deg) * k;
        break;
      }
      case Activity::HandsOnHips:
        break;
    }
    return p;
  }
};

inline Arm hanging_arm(Rng& rng)
{
  return Arm{rng.uniform(3.0, 12.0), rng.uniform(3.0, 14.0)};
}

// An arm held out level and straight, within the natural scatter of a person doing it
inline Arm level_arm(Rng& rng)
{
  const double upper = rng.uniform(82.0, 98.0);
  return Arm{upper, upper + rng.uniform(-6.0, 6.0)};
}

// An arm raised overhead: mostly straight up, sometimes with the elbow bent and the hand up
inline Arm raised_arm(Rng& rng)
{
  if (rng.chance(0.25))
  {
    return Arm{rng.uniform(100.0, 130.0), rng.uniform(165.0, 185.0)};
  }
  const double upper = rng.uniform(145.0, 178.0);
  return Arm{upper, std::min(185.0, upper + rng.uniform(-8.0, 8.0))};
}

// `duration_s` is used by the activities that go on as long as asked. Stretching and
// scratching take as long as they take.
inline Performance make_performance(Activity activity, Rng& rng, double duration_s)
{
  Performance perf;
  perf.activity = activity;
  perf.duration_s = duration_s;
  perf.base = Posture{hanging_arm(rng), hanging_arm(rng)};
  perf.phase = rng.uniform(0.0, 2.0 * kPi);

  switch (activity)
  {
    case Activity::Idle:
    case Activity::HandsOnHips:
      if (activity == Activity::HandsOnHips)
      {
        perf.base.left = Arm{rng.uniform(45.0, 65.0), rng.uniform(-12.0, 8.0)};
        perf.base.right = Arm{rng.uniform(45.0, 65.0), rng.uniform(-12.0, 8.0)};
      }
      break;
    case Activity::Recall:
      perf.base = Posture{raised_arm(rng), raised_arm(rng)};
      break;
    case Activity::Confirm:
      perf.base = Posture{level_arm(rng), level_arm(rng)};
      break;
    case Activity::PointLeft:
      perf.base.left = level_arm(rng);
      break;
    case Activity::PointRight:
      perf.base.right = level_arm(rng);
      break;
    case Activity::Walk:
      perf.freq_hz = rng.uniform(1.5, 2.2);
      perf.amp_deg = rng.uniform(10.0, 18.0);
      perf.drift_sw_per_s = rng.uniform(-0.8, 0.8);
      break;
    case Activity::Wave:
      perf.side = rng.chance(0.5) ? 0 : 1;
      perf.work = Arm{rng.uniform(70.0, 110.0), 175.0};
      perf.freq_hz = rng.uniform(1.6, 2.6);
      perf.amp_deg = rng.uniform(20.0, 35.0);
      break;
    case Activity::Stretch:
      perf.rise_s = rng.uniform(0.9, 1.6);
      perf.top_s = rng.uniform(0.0, 0.3);
      perf.fall_s = rng.uniform(0.9, 1.6);
      perf.duration_s = perf.rise_s + perf.top_s + perf.fall_s;
      perf.work = Arm{rng.uniform(170.0, 180.0), 0.0}; // overhead
      perf.amp_deg = rng.uniform(-5.0, 5.0);           // the two arms do not match exactly
      break;
    case Activity::ScratchHead:
      perf.side = rng.chance(0.5) ? 0 : 1;
      perf.duration_s = rng.uniform(0.8, 2.0);
      perf.work = Arm{rng.uniform(55.0, 80.0), rng.uniform(150.0, 170.0)};
      perf.freq_hz = 3.0;
      perf.amp_deg = 10.0;
      break;
  }
  return perf;
}

inline Body random_body(Rng& rng)
{
  Body b;
  b.sw = rng.uniform(30.0, 160.0);
  b.cx = rng.uniform(2.0 * b.sw, 640.0 - 2.0 * b.sw + 1.0);
  b.cy = rng.uniform(60.0, 260.0);
  b.mirrored = rng.chance(0.5);
  b.upper_len = 0.8 * rng.uniform(0.9, 1.1);
  b.fore_len = 0.7 * rng.uniform(0.9, 1.1);
  return b;
}

// ── A person's whole timeline ─────────────────────────────────────────────

struct Segment
{
  Performance perf;
  double start_s{0.0};
};

struct Timeline
{
  std::vector<Segment> segments;

  double end_s() const
  {
    return segments.empty() ? 0.0 : segments.back().start_s + segments.back().perf.duration_s;
  }
  // Returns the time the activity starts. The pose is reached kTransitionS later.
  double add(const Performance& perf)
  {
    const double start = end_s();
    segments.push_back(Segment{perf, start});
    return start;
  }
};

// The segment that time `t` falls in
inline size_t segment_at(const Timeline& timeline, double t)
{
  size_t k = 0;
  while (k + 1 < timeline.segments.size() && t >= timeline.segments[k + 1].start_s)
  {
    ++k;
  }
  return k;
}

inline Posture blend(const Posture& a, const Posture& b, double w)
{
  const auto arm = [w](const Arm& x, const Arm& y)
  { return Arm{x.upper_deg + (y.upper_deg - x.upper_deg) * w, x.fore_deg + (y.fore_deg - x.fore_deg) * w}; };
  return Posture{arm(a.left, b.left), arm(a.right, b.right)};
}

inline Posture posture_at(const Timeline& timeline, double t)
{
  const size_t k = segment_at(timeline, t);
  const Segment& seg = timeline.segments[k];
  const double local = t - seg.start_s;
  const Posture now = seg.perf.at(local);
  if (k > 0 && local < kTransitionS)
  {
    const Segment& before = timeline.segments[k - 1];
    return blend(before.perf.at(before.perf.duration_s), now, smoothstep(local / kTransitionS));
  }
  return now;
}

// Sideways drift of the walking body, in shoulder widths, and its bobbing
inline void body_offset(const Timeline& timeline, double t, double& dx_sw, double& dy_sw)
{
  const size_t k = segment_at(timeline, t);
  dx_sw = 0.0;
  for (size_t j = 0; j < k; ++j)
  {
    dx_sw += timeline.segments[j].perf.drift_sw_per_s * timeline.segments[j].perf.duration_s;
  }
  const Performance& perf = timeline.segments[k].perf;
  const double local = t - timeline.segments[k].start_s;
  dx_sw += perf.drift_sw_per_s * local;
  dy_sw = perf.activity == Activity::Walk ? 0.04 * std::sin(2.0 * kPi * 2.0 * perf.freq_hz * local) : 0.0;
}

struct Sample
{
  double t_s{0.0};
  size_t segment{0}; // index into the timeline
  af::Keypoints keypoints;
};

// The timeline sampled at `fps`, with noise
inline std::vector<Sample> render(const Timeline& timeline, const Body& body, const Noise& noise, Rng& rng,
                                  double fps = 30.0, double t0 = 0.0)
{
  std::vector<Sample> out;
  if (timeline.segments.empty())
  {
    return out;
  }
  const double end = timeline.end_s();
  for (int i = 0; static_cast<double>(i) / fps < end; ++i)
  {
    const double local_t = static_cast<double>(i) / fps;
    Body b = body;
    double dx = 0.0;
    double dy = 0.0;
    body_offset(timeline, local_t, dx, dy);
    b.cx += dx * body.sw;
    b.cy += dy * body.sw;
    Sample s;
    s.t_s = t0 + local_t;
    s.segment = segment_at(timeline, local_t);
    s.keypoints = with_noise(figure(b, posture_at(timeline, local_t)), body.sw, noise, rng);
    out.push_back(std::move(s));
  }
  return out;
}

// idle, then `activity` for `hold_s`, then idle: the shape of one performance in a test.
// The activity starts at lead_s; its pose is reached at lead_s + kTransitionS.
inline Timeline performance_timeline(Activity activity, Rng& rng, double hold_s, double lead_s = 0.5,
                                     double tail_s = 1.0)
{
  Timeline tl;
  tl.add(make_performance(Activity::Idle, rng, lead_s));
  tl.add(make_performance(activity, rng, hold_s));
  tl.add(make_performance(Activity::Idle, rng, tail_s));
  return tl;
}

// A stretch of everyday movement with no gesture in it. The mix: idle 25%, walking 25%,
// waving 15%, hands on hips 15%, stretching 10%, scratching the head 10% (by number of
// episodes, not by time).
inline Timeline distractor_timeline(Rng& rng, double duration_s)
{
  static const std::vector<Activity> kinds = {Activity::Idle,    Activity::Walk,
                                              Activity::Wave,    Activity::HandsOnHips,
                                              Activity::Stretch, Activity::ScratchHead};
  static const std::vector<double> weights = {0.25, 0.25, 0.15, 0.15, 0.10, 0.10};
  Timeline tl;
  while (tl.end_s() < duration_s)
  {
    const Activity a = kinds[static_cast<size_t>(rng.pick(weights))];
    double length = 0.0;
    switch (a)
    {
      case Activity::Idle:
        length = rng.uniform(3.0, 10.0);
        break;
      case Activity::Walk:
        length = rng.uniform(4.0, 12.0);
        break;
      case Activity::Wave:
        length = rng.uniform(2.0, 6.0);
        break;
      case Activity::HandsOnHips:
        length = rng.uniform(3.0, 8.0);
        break;
      default:
        length = 0.0; // set by the activity
        break;
    }
    tl.add(make_performance(a, rng, length));
  }
  return tl;
}

} // namespace synthpose
