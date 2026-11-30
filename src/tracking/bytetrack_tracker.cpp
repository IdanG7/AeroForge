// Multi-person tracking by detection and association, after ByteTrack (Zhang et al., 2022),
// written natively from the algorithm description in plans/stage-b-perception.md (B3).
//
// Each update:
//   1. predict every track's box with a constant-velocity Kalman filter;
//   2. split the detections into high (score >= high_thresh) and low
//      (low_thresh <= score < high_thresh); the rest are ignored;
//   3. match high detections to confirmed tracks, coasting ones included (IoU >= match_iou);
//   4. match low detections to the confirmed tracks still free that were matched on the
//      previous frame (IoU >= low_match_iou): a weak detection keeps a track alive but never
//      revives a lost one or starts a new one;
//   5. match tentative tracks to the high detections left over; an unmatched tentative track
//      is deleted;
//   6. unmatched confirmed tracks coast on the prediction for up to max_coast_s seconds
//      (time, not frames, so the limit does not change with the frame rate);
//   7. leftover high detections with score >= new_track_thresh start tentative tracks.
// Confirmed tracks are output: Fresh when matched this frame, Predicted while coasting.
//
// advance() is the update for a frame on which the detector was not run (detection every
// few frames): every track moves on its prediction and is output as Predicted. Nothing is
// confirmed or counted as missed, since nothing was looked for; only the time since the last
// match grows.

#include "tiercel/assignment.hpp"
#include "tiercel/config.hpp"
#include "tiercel/modules.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fmt/format.h>
#include <limits>
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <string>
#include <vector>

namespace tc
{
namespace
{

struct Params
{
  double high_thresh;
  double low_thresh;
  double match_iou;
  double low_match_iou;
  double new_track_thresh;
  int min_hits;
  double max_coast_s;
  int max_tracks;
};

// Time charged to a coasting track for a frame whose time step is unusable, so that a
// stream of bad timestamps cannot keep a lost track for ever
constexpr double kNominalDt = 1.0 / 30.0;

// Box in centre form, px
struct Box
{
  double cx, cy, w, h;
};

Box to_box(const cv::Rect& r)
{
  return {r.x + r.width / 2.0, r.y + r.height / 2.0, static_cast<double>(r.width),
          static_cast<double>(r.height)};
}

double iou(const Box& a, const Box& b)
{
  const double iw =
      std::min(a.cx + a.w / 2.0, b.cx + b.w / 2.0) - std::max(a.cx - a.w / 2.0, b.cx - b.w / 2.0);
  const double ih =
      std::min(a.cy + a.h / 2.0, b.cy + b.h / 2.0) - std::max(a.cy - a.h / 2.0, b.cy - b.h / 2.0);
  if (iw <= 0.0 || ih <= 0.0)
  {
    return 0.0;
  }
  const double inter = iw * ih;
  return inter / (a.w * a.h + b.w * b.h - inter);
}

// Constant-velocity Kalman filter on [cx, cy, w, h, vcx, vcy, vw, vh] (px and px/s).
//
// Every noise term scales with the box height, so a near and a far person are treated
// alike. Process noise is a random walk on position and velocity whose variance grows
// linearly with dt; at the reference 30 fps one frame adds a standard deviation of h/20 to
// the box and h/160 px per frame to its velocity. Measurement noise is h/20 on all four
// components. dt may change from frame to frame.
class BoxFilter
{
public:
  explicit BoxFilter(const Box& z)
  {
    x_ << z.cx, z.cy, z.w, z.h, 0, 0, 0, 0;
    P_.setZero();
    const double h = std::max(z.h, 1.0);
    P_.diagonal().head<4>().setConstant(square(2.0 * kPosStd * h));
    P_.diagonal().tail<4>().setConstant(square(kInitVelStd * h));
  }

  void predict(double dt)
  {
    Mat8 F = Mat8::Identity();
    F.block<4, 4>(0, 4) = dt * Eigen::Matrix4d::Identity();
    const double h = height_for_noise();
    const double scale = dt / kRefDt;
    Vec8 q;
    q.head<4>().setConstant(square(kPosStd * h) * scale);
    q.tail<4>().setConstant(square(kVelStd * h) * scale);
    x_ = F * x_;
    P_ = F * P_ * F.transpose();
    P_.diagonal() += q;
  }

  void update(const Box& z)
  {
    Eigen::Vector4d meas(z.cx, z.cy, z.w, z.h);
    const double r = square(kMeasStd * height_for_noise());
    Eigen::Matrix4d S = P_.block<4, 4>(0, 0);
    S.diagonal().array() += r;
    // K = P H' S^-1 with H = [I 0]
    const Eigen::Matrix<double, 8, 4> K = P_.block<8, 4>(0, 0) * S.inverse();
    x_ += K * (meas - x_.head<4>());
    P_ -= K * P_.block<4, 8>(0, 0);
    P_ = 0.5 * (P_ + P_.transpose()).eval();
  }

  // Forget the velocity (no usable time step): keep the box, start the motion estimate over
  void reset_velocity()
  {
    x_.tail<4>().setZero();
    P_.block<4, 4>(0, 4).setZero();
    P_.block<4, 4>(4, 0).setZero();
    P_.block<4, 4>(4, 4) = square(kInitVelStd * height_for_noise()) * Eigen::Matrix4d::Identity();
  }

  // While coasting, hold the size: a size trend extrapolated blindly soon becomes nonsense
  void hold_size()
  {
    x_(6) = 0.0;
    x_(7) = 0.0;
  }

  Box box() const { return {x_(0), x_(1), x_(2), x_(3)}; }

  // False once the prediction has left any range a person in an image can occupy
  bool plausible() const
  {
    if (!x_.allFinite() || !P_.allFinite())
    {
      return false;
    }
    return x_(2) >= 1.0 && x_(3) >= 1.0 && x_(2) <= kMaxSize && x_(3) <= kMaxSize &&
           std::abs(x_(0)) <= kMaxCoord && std::abs(x_(1)) <= kMaxCoord;
  }

private:
  using Vec8 = Eigen::Matrix<double, 8, 1>;
  using Mat8 = Eigen::Matrix<double, 8, 8>;

  static constexpr double kRefDt = 1.0 / 30.0;
  static constexpr double kPosStd = 1.0 / 20.0;             // box heights, per reference frame
  static constexpr double kVelStd = (1.0 / 160.0) / kRefDt; // box heights per second, per reference frame
  static constexpr double kInitVelStd = 10.0 * kVelStd;     // box heights per second
  static constexpr double kMeasStd = 1.0 / 20.0;            // box heights
  static constexpr double kMaxSize = 1.0e5;                 // px
  static constexpr double kMaxCoord = 1.0e6;                // px

  static double square(double v) { return v * v; }
  double height_for_noise() const { return std::isfinite(x_(3)) ? std::max(x_(3), 1.0) : 1.0; }

  Vec8 x_;
  Mat8 P_;
};

struct Track
{
  BoxFilter filter;
  int id{-1};        // assigned when the track is confirmed
  int hits{1};       // consecutive matched frames, the first detection included
  int coast{0};      // consecutive detection frames without a match
  double coast_s{0}; // time since the last match
  float score{0.0f}; // score of the last matched detection
  bool confirmed{false};
  bool matched{false}; // matched in the current update
};

class ByteTracker : public ITracker
{
public:
  explicit ByteTracker(const Params& p) : p_(p)
  {
    spdlog::info(
        "[bytetrack] high_thresh={}, low_thresh={}, match_iou={}, low_match_iou={}, new_track_thresh={}, "
        "min_hits={}, max_coast_s={}, max_tracks={}",
        p.high_thresh, p.low_thresh, p.match_iou, p.low_match_iou, p.new_track_thresh, p.min_hits,
        p.max_coast_s, p.max_tracks);
  }

  void process(Frame& frame) override { (void)frame; }

  std::vector<Detection> update(double dt, const std::vector<Detection>& detections) override
  {
    // 1. Predict
    const double elapsed_s = predict(dt);

    // 2. Split the detections by score
    std::vector<size_t> high;
    std::vector<size_t> low;
    for (size_t i = 0; i < detections.size(); ++i)
    {
      const Detection& d = detections[i];
      if (d.bbox.width <= 0 || d.bbox.height <= 0 || !std::isfinite(d.score))
      {
        continue;
      }
      if (d.score >= p_.high_thresh)
      {
        high.push_back(i);
      }
      else if (d.score >= p_.low_thresh)
      {
        low.push_back(i);
      }
    }

    // 3. High detections to confirmed tracks, coasting or not
    high = match(select([](const Track& t) { return t.confirmed; }), high, detections, p_.match_iou);

    // 4. Low detections to the confirmed tracks still free that were matched last frame
    match(select([](const Track& t) { return t.confirmed && !t.matched && t.coast == 0; }), low, detections,
          p_.low_match_iou);

    // 5. Tentative tracks to the high detections left over
    high = match(select([](const Track& t) { return !t.confirmed; }), high, detections, p_.match_iou);

    // 6. Book-keeping: confirm, coast, delete
    for (auto& t : tracks_)
    {
      if (t.matched)
      {
        t.coast = 0;
        t.coast_s = 0.0;
        if (!t.confirmed && t.hits >= p_.min_hits)
        {
          confirm(t);
        }
      }
      else
      {
        ++t.coast;
        t.coast_s += elapsed_s;
        t.hits = 0;
      }
    }
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                                 [this](const Track& t) {
                                   return (!t.confirmed && !t.matched) || coasted_too_long(t) ||
                                          !t.filter.plausible();
                                 }),
                  tracks_.end());

    // 7. New tentative tracks from the strongest leftover high detections
    std::stable_sort(high.begin(), high.end(),
                     [&detections](size_t a, size_t b) { return detections[a].score > detections[b].score; });
    for (size_t i : high)
    {
      if (tracks_.size() >= static_cast<size_t>(p_.max_tracks))
      {
        break;
      }
      const Detection& d = detections[i];
      if (d.score < p_.new_track_thresh)
      {
        continue;
      }
      Track t{BoxFilter(to_box(d.bbox))};
      t.score = d.score;
      t.matched = true;
      if (t.hits >= p_.min_hits)
      {
        confirm(t);
      }
      tracks_.push_back(t);
    }

    return output();
  }

  std::vector<Detection> advance(double dt) override
  {
    const double elapsed_s = predict(dt);
    for (auto& t : tracks_)
    {
      if (t.confirmed)
      {
        t.coast_s += elapsed_s;
      }
    }
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [this](const Track& t)
                                 { return coasted_too_long(t) || !t.filter.plausible(); }),
                  tracks_.end());
    return output();
  }

  // Ids keep increasing after a reset, so a consumer holding an old id (an owner lock, a
  // people count) can never mistake a new person for the one it knew.
  void reset() override { tracks_.clear(); }

  // A time step of zero is charged as a nominal frame time (see predict), so the first frame
  // after a reset counts as the first hit like any other
  bool accepts_unusable_dt() const override { return true; }

  const char* name() const override { return "bytetrack"; }

private:
  // Moves every track to this frame and clears its matched flag. Returns the time to charge
  // to a track that stays unmatched. Without a usable time step the motion estimate is not
  // trustworthy: the velocities are dropped and the boxes stay where they were.
  double predict(double dt)
  {
    const bool usable = std::isfinite(dt) && dt > 0.0;
    for (auto& t : tracks_)
    {
      if (!usable)
      {
        t.filter.reset_velocity();
      }
      if (t.coast > 0)
      {
        t.filter.hold_size();
      }
      t.filter.predict(usable ? dt : 0.0);
      t.matched = false;
    }
    return usable ? dt : kNominalDt;
  }

  bool coasted_too_long(const Track& t) const
  {
    constexpr double kEps = 1e-9; // a limit of N frame times keeps exactly N frames
    return t.coast_s > p_.max_coast_s + kEps;
  }

  template <typename Pred> std::vector<size_t> select(Pred pred) const
  {
    std::vector<size_t> out;
    for (size_t i = 0; i < tracks_.size(); ++i)
    {
      if (pred(tracks_[i]))
      {
        out.push_back(i);
      }
    }
    return out;
  }

  // Pairs tracks with detections by minimum total (1 - IoU), forbidding IoU < min_iou, and
  // updates the matched tracks. Returns the detections left unmatched.
  std::vector<size_t> match(const std::vector<size_t>& track_idx, const std::vector<size_t>& det_idx,
                            const std::vector<Detection>& detections, double min_iou)
  {
    if (track_idx.empty() || det_idx.empty())
    {
      return det_idx;
    }
    constexpr double kForbidden = std::numeric_limits<double>::infinity();
    std::vector<std::vector<double>> cost(track_idx.size(), std::vector<double>(det_idx.size(), kForbidden));
    for (size_t r = 0; r < track_idx.size(); ++r)
    {
      const Box predicted = tracks_[track_idx[r]].filter.box();
      for (size_t c = 0; c < det_idx.size(); ++c)
      {
        const double overlap = iou(predicted, to_box(detections[det_idx[c]].bbox));
        if (overlap >= min_iou)
        {
          cost[r][c] = 1.0 - overlap;
        }
      }
    }
    const std::vector<int> pairs = solve_assignment(cost, 1.0);

    std::vector<bool> used(det_idx.size(), false);
    for (size_t r = 0; r < track_idx.size(); ++r)
    {
      if (pairs[r] < 0)
      {
        continue;
      }
      const auto c = static_cast<size_t>(pairs[r]);
      const Detection& d = detections[det_idx[c]];
      Track& t = tracks_[track_idx[r]];
      t.filter.update(to_box(d.bbox));
      t.score = d.score;
      t.matched = true;
      ++t.hits;
      used[c] = true;
    }
    std::vector<size_t> left;
    for (size_t c = 0; c < det_idx.size(); ++c)
    {
      if (!used[c])
      {
        left.push_back(det_idx[c]);
      }
    }
    return left;
  }

  void confirm(Track& t)
  {
    t.confirmed = true;
    t.id = next_id_++;
  }

  std::vector<Detection> output() const
  {
    std::vector<Detection> out;
    for (const auto& t : tracks_)
    {
      if (!t.confirmed)
      {
        continue;
      }
      const Box b = t.filter.box();
      Detection d;
      d.id = t.id;
      const int w = std::max(1, static_cast<int>(std::lround(b.w)));
      const int h = std::max(1, static_cast<int>(std::lround(b.h)));
      d.bbox = {static_cast<int>(std::lround(b.cx - w / 2.0)), static_cast<int>(std::lround(b.cy - h / 2.0)),
                w, h};
      d.centroid = {static_cast<float>(b.cx), static_cast<float>(b.cy)};
      d.score = t.score;
      d.validity = t.matched ? Validity::Fresh : Validity::Predicted;
      out.push_back(d);
    }
    std::sort(out.begin(), out.end(), [](const Detection& a, const Detection& b) { return a.id < b.id; });
    return out;
  }

  Params p_;
  std::vector<Track> tracks_;
  int next_id_{0};
};

double number(const ModuleConfig& config, const char* key, double fallback)
{
  try
  {
    return get_number(config.params, key).value_or(fallback);
  }
  catch (const std::runtime_error& e)
  {
    throw std::invalid_argument(fmt::format("bytetrack: {} ({})", key, e.what()));
  }
}

double fraction(const ModuleConfig& config, const char* key, double fallback, bool zero_allowed)
{
  const double v = number(config, key, fallback);
  if (!std::isfinite(v) || v > 1.0 || v < 0.0 || (!zero_allowed && v == 0.0))
  {
    throw std::invalid_argument(fmt::format("bytetrack: {} must be {} 0 and at most 1 (got {})", key,
                                            zero_allowed ? "at least" : "above", v));
  }
  return v;
}

int whole(const ModuleConfig& config, const char* key, int fallback, int lowest)
{
  constexpr int kHighest = 100000;
  const double v = number(config, key, fallback);
  if (!(v >= lowest && v <= kHighest) || v != std::floor(v))
  {
    throw std::invalid_argument(
        fmt::format("bytetrack: {} must be a whole number from {} to {} (got {})", key, lowest, kHighest, v));
  }
  return static_cast<int>(v);
}

} // namespace

std::unique_ptr<ITracker> make_bytetrack_tracker(const ModuleConfig& config)
{
  Params p{};
  p.high_thresh = fraction(config, "high_thresh", 0.5, false);
  p.low_thresh = fraction(config, "low_thresh", 0.1, true);
  if (p.low_thresh >= p.high_thresh)
  {
    throw std::invalid_argument(
        fmt::format("bytetrack: low_thresh ({}) must be below high_thresh ({}); scores "
                    "between the two are the second-stage detections",
                    p.low_thresh, p.high_thresh));
  }
  p.match_iou = fraction(config, "match_iou", 0.3, false);
  p.low_match_iou = fraction(config, "low_match_iou", 0.5, false);
  p.new_track_thresh = fraction(config, "new_track_thresh", std::min(p.high_thresh + 0.1, 1.0), false);
  if (p.new_track_thresh < p.high_thresh)
  {
    throw std::invalid_argument(
        fmt::format("bytetrack: new_track_thresh ({}) must be at least high_thresh ({}); "
                    "only high-score detections can start a track",
                    p.new_track_thresh, p.high_thresh));
  }
  p.min_hits = whole(config, "min_hits", 3, 1);
  if (config.params.count("max_coast_frames") != 0)
  {
    throw std::invalid_argument("bytetrack: max_coast_frames was replaced by max_coast_s, the same limit "
                                "in seconds (default 1.5)");
  }
  p.max_coast_s = number(config, "max_coast_s", 1.5);
  if (!(p.max_coast_s >= 0.0 && p.max_coast_s <= 600.0))
  {
    throw std::invalid_argument(
        fmt::format("bytetrack: max_coast_s must be from 0 to 600 seconds (got {})", p.max_coast_s));
  }
  p.max_tracks = whole(config, "max_tracks", 64, 1);
  return std::make_unique<ByteTracker>(p);
}

} // namespace tc
