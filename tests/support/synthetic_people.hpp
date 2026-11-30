#pragma once

// Seeded synthetic multi-person scenes for tracker tests.
//
// Each scene has N people, drawn as boxes that move with constant velocity (reflecting at
// the image edges), seen by an imperfect detector: box jitter, score noise, random missed
// detections and random false positives with low and high scores. Scripted events:
//   - persons 0 and 1 walk towards each other and cross in the middle of the scene; while
//     their boxes overlap, person 1 (the one behind) is detected with a low score, and not
//     at all while the overlap is large;
//   - one person is fully occluded (no detection) for a fixed time.
// Every frame gives the true boxes with their true ids and the detections.
//
// The random numbers come from std::mt19937 only, with our own distributions: the std::
// distributions are implementation-defined, and the scenes must be the same on every
// compiler. Nothing depends on wall-clock time.

#include "aeroforge/core.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/core.hpp>
#include <random>
#include <vector>

namespace synth_people
{

class Rng
{
public:
  explicit Rng(uint32_t seed) : gen_(seed) {}

  // Uniform in (0, 1)
  double uniform() { return (static_cast<double>(gen_()) + 0.5) / 4294967296.0; }

  double uniform(double lo, double hi) { return lo + (hi - lo) * uniform(); }

  bool chance(double p) { return uniform() < p; }

  double normal(double mean, double sd)
  {
    // Box-Muller; one value per call keeps the stream simple to reason about
    const double u1 = uniform();
    const double u2 = uniform();
    return mean + sd * std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586 * u2);
  }

  // Knuth's method; fine for the small means used here
  int poisson(double mean)
  {
    const double limit = std::exp(-mean);
    int k = 0;
    double p = uniform();
    while (p > limit)
    {
      ++k;
      p *= uniform();
    }
    return k;
  }

private:
  std::mt19937 gen_;
};

struct Options
{
  uint32_t seed{1};
  int people{4}; // persons 0 and 1 cross; person `occluded_person` is occluded
  int frames{300};
  double fps{30.0};
  double dt_jitter{0.2}; // each frame interval is (1 + U(-dt_jitter, dt_jitter)) / fps
  int width{1280};
  int height{720};
  double speed_min{15.0}; // px/s, for the people that are not scripted
  double speed_max{60.0};
  double box_jitter{0.02}; // sd of the detection box noise, as a fraction of the box height
  double miss_rate{0.10};
  double score_mean{0.75};
  double score_sd{0.12};
  double low_fp_per_frame{0.5};   // mean count; scores in [0.1, 0.5)
  double high_fp_per_frame{0.05}; // mean count; scores in [0.5, 0.95)
  bool crossing{true};
  bool occlusion{true};
  int occluded_person{2};
  double occlusion_start_s{3.0};
  double occlusion_length_s{1.0};
};

struct TruthBox
{
  int id;
  cv::Rect box;
  bool detectable; // false while scripted occlusion hides the person
};

struct SceneFrame
{
  double t_s;  // time of this frame
  double dt_s; // time since the previous frame (nominal 1/fps for the first)
  std::vector<TruthBox> truth;
  std::vector<af::Detection> detections;
};

namespace detail
{

struct Person
{
  double cx, cy, w, h; // centre and size, px
  double vx, vy;       // px/s
};

inline cv::Rect to_rect(double cx, double cy, double w, double h)
{
  return {static_cast<int>(std::lround(cx - w / 2.0)), static_cast<int>(std::lround(cy - h / 2.0)),
          static_cast<int>(std::lround(w)), static_cast<int>(std::lround(h))};
}

inline double iou(const cv::Rect& a, const cv::Rect& b)
{
  const double inter = static_cast<double>((a & b).area());
  const double uni = static_cast<double>(a.area()) + static_cast<double>(b.area()) - inter;
  return uni > 0.0 ? inter / uni : 0.0;
}

inline af::Detection make_detection(const cv::Rect& box, double score)
{
  af::Detection d;
  d.bbox = box;
  d.centroid = {static_cast<float>(box.x + box.width / 2.0), static_cast<float>(box.y + box.height / 2.0)};
  d.score = static_cast<float>(score);
  d.validity = af::Validity::Fresh;
  return d;
}

} // namespace detail

inline std::vector<SceneFrame> make_scene(const Options& opt)
{
  Rng rng(opt.seed);
  const double W = opt.width;
  const double H = opt.height;
  const double duration = opt.frames / opt.fps;

  std::vector<detail::Person> people;
  for (int i = 0; i < opt.people; ++i)
  {
    detail::Person p{};
    p.h = rng.uniform(140.0, 240.0);
    p.w = p.h * rng.uniform(0.35, 0.45);
    if (opt.crossing && i < 2)
    {
      // Start a quarter of the width from each side, meet in the middle at half time
      const double speed = 0.5 * W / duration;
      p.cx = i == 0 ? 0.25 * W : 0.75 * W;
      p.cy = 0.5 * H + (i == 0 ? -8.0 : 8.0);
      p.vx = i == 0 ? speed : -speed;
      p.vy = 0.0;
    }
    else
    {
      p.cx = rng.uniform(p.w, W - p.w);
      p.cy = rng.uniform(p.h / 2.0 + 10.0, H - p.h / 2.0 - 10.0);
      const double speed = rng.uniform(opt.speed_min, opt.speed_max);
      const double angle = rng.uniform(0.0, 6.283185307179586);
      p.vx = speed * std::cos(angle);
      p.vy = speed * std::sin(angle);
    }
    people.push_back(p);
  }

  std::vector<SceneFrame> frames;
  frames.reserve(static_cast<size_t>(std::max(0, opt.frames)));
  double t = 0.0;
  for (int f = 0; f < opt.frames; ++f)
  {
    const double dt = (1.0 + rng.uniform(-opt.dt_jitter, opt.dt_jitter)) / opt.fps;
    if (f > 0)
    {
      t += dt;
      for (auto& p : people)
      {
        p.cx += p.vx * dt;
        p.cy += p.vy * dt;
        // Reflect at the image edges so everyone stays in view
        if (p.cx < p.w / 2.0 || p.cx > W - p.w / 2.0)
        {
          p.vx = -p.vx;
          p.cx = std::clamp(p.cx, p.w / 2.0, W - p.w / 2.0);
        }
        if (p.cy < p.h / 2.0 || p.cy > H - p.h / 2.0)
        {
          p.vy = -p.vy;
          p.cy = std::clamp(p.cy, p.h / 2.0, H - p.h / 2.0);
        }
      }
    }

    SceneFrame frame;
    frame.t_s = t;
    frame.dt_s = f > 0 ? dt : 1.0 / opt.fps;

    for (size_t i = 0; i < people.size(); ++i)
    {
      const auto& p = people[i];
      const cv::Rect truth = detail::to_rect(p.cx, p.cy, p.w, p.h);
      const bool occluded = opt.occlusion && static_cast<int>(i) == opt.occluded_person &&
                            t >= opt.occlusion_start_s && t < opt.occlusion_start_s + opt.occlusion_length_s;
      frame.truth.push_back({static_cast<int>(i), truth, !occluded});

      // Draw every random number every frame so that one event does not shift the others
      const bool missed = rng.chance(opt.miss_rate);
      const double jx = rng.normal(0.0, opt.box_jitter * p.h);
      const double jy = rng.normal(0.0, opt.box_jitter * p.h);
      const double jw = rng.normal(0.0, opt.box_jitter * p.h * 0.5);
      const double jh = rng.normal(0.0, opt.box_jitter * p.h);
      double score = std::clamp(rng.normal(opt.score_mean, opt.score_sd), 0.12, 0.99);
      const double partial_score = rng.uniform(0.15, 0.45);

      if (occluded || missed)
      {
        continue;
      }
      if (opt.crossing && i == 1 && people.size() > 1)
      {
        const double overlap =
            detail::iou(truth, detail::to_rect(people[0].cx, people[0].cy, people[0].w, people[0].h));
        if (overlap > 0.4)
        {
          continue; // hidden behind person 0
        }
        if (overlap > 0.1)
        {
          score = partial_score; // partly hidden: weak detection
        }
      }
      frame.detections.push_back(
          detail::make_detection(detail::to_rect(p.cx + jx, p.cy + jy, p.w + jw, p.h + jh), score));
    }

    const int low_fp = rng.poisson(opt.low_fp_per_frame);
    const int high_fp = rng.poisson(opt.high_fp_per_frame);
    for (int k = 0; k < low_fp + high_fp; ++k)
    {
      const double h = rng.uniform(60.0, 240.0);
      const double w = h * rng.uniform(0.3, 0.6);
      const double cx = rng.uniform(w / 2.0, W - w / 2.0);
      const double cy = rng.uniform(h / 2.0, H - h / 2.0);
      const double score = k < low_fp ? rng.uniform(0.1, 0.5) : rng.uniform(0.5, 0.95);
      frame.detections.push_back(detail::make_detection(detail::to_rect(cx, cy, w, h), score));
    }

    // Detector output order carries no meaning
    for (size_t k = frame.detections.size(); k > 1; --k)
    {
      const auto j = static_cast<size_t>(rng.uniform() * static_cast<double>(k));
      std::swap(frame.detections[k - 1], frame.detections[std::min(j, k - 1)]);
    }

    frames.push_back(std::move(frame));
  }
  return frames;
}

} // namespace synth_people
