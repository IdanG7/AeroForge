// Owner lock: the tracked person wearing a known ArUco tag.
//
// The tag is the truth. The owner is the track whose box contains the owner's tag; once
// locked, the lock is kept for hold_s after the tag was last seen on that track, and is
// never handed to another track without seeing the tag on it. The hold timer runs on the
// frames' timestamps, so a frame whose timestamp is not finite or does not come after the
// previous frame's releases the lock (it is taken again on a later frame that shows the tag).
//
// Which box holds the tag, when the tag's centre is inside more than one tracked box (people
// overlapping). The safe direction is always "no sighting this frame" (the lock is kept and
// reported Predicted, or not taken), never a hand-off: a missing lock only blocks the gestures
// that need the owner, a wrong lock lets a bystander command. So:
//  - The held track's own box holds the tag and another box does too: the lock stays on the held
//    track however much better the other box fits, but it is Fresh only when the tag fits the
//    held box as a chest tag (`fit_of`) and beats every other box around it by `kClearMargin`.
//    Otherwise it is Predicted: the tag may be on the other person (a tracker that swaps ids in
//    a crossing looks exactly like this), and Fresh means "the tag is on this track and on no
//    other candidate". While that lasts the hold timer runs; when the boxes separate and the tag
//    is alone in another track's box (plausibly placed), the lock moves to it at once.
//  - No box of the held track holds the tag (or no lock is held) and two or more boxes do: the
//    lock is taken only when the best-fitting box fits plausibly and beats the next box, plausible
//    or not, by `kClearMargin`; otherwise the frame is ambiguous and gives no sighting. The
//    smallest box no longer wins: a nearer person's larger box can hold a distant person's tag.
//  - Exactly one box holds the tag: it is accepted as it always was. That includes a held lock
//    whose own box is the only one around an implausibly placed tag, which is still refreshed
//    Fresh. The one exception: a lone box with an implausibly placed tag does not take the lock
//    away from another track.
// Owner_validity is Fresh only when the tag's centre was inside the box of the track reported.
//
// Uses cv::aruco from the main OpenCV objdetect module directly rather than the
// ArUcoDetector from tc_vision: that one does not expose the marker corners, and the
// marker size in pixels is needed here.

#include "tiercel/perception.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace tc
{
namespace
{

int int_param(const ModuleConfig& config, const char* key, std::optional<int> default_value)
{
  const auto it = config.params.find(key);
  if (it == config.params.end())
  {
    if (!default_value)
    {
      throw std::invalid_argument(std::string("owner_aruco: parameter ") + key + " is required");
    }
    return *default_value;
  }
  if (const int* value = std::get_if<int>(&it->second))
  {
    return *value;
  }
  throw std::invalid_argument(std::string("owner_aruco: parameter ") + key + " must be an integer");
}

double number_param(const ModuleConfig& config, const char* key, double default_value)
{
  const auto it = config.params.find(key);
  if (it == config.params.end())
  {
    return default_value;
  }
  if (const double* value = std::get_if<double>(&it->second))
  {
    return *value;
  }
  if (const int* value = std::get_if<int>(&it->second))
  {
    return static_cast<double>(*value);
  }
  throw std::invalid_argument(std::string("owner_aruco: parameter ") + key + " must be a number");
}

bool can_be_owner(const Detection& d)
{
  return d.id >= 0 && (d.validity == Validity::Fresh || d.validity == Validity::Predicted);
}

// Where a tag worn on the chest sits in the person's box, and how big it is against the box.
// These numbers are chosen by reasoning about a person's proportions, NOT measured on real
// footage: a chest tag on a full-body box is about a fifth to a third of the way down (head and
// shoulders in the top fifth); on a box cropped at the waist it is lower, up to about a half; the
// tag is 7 to 40 cm on a person of about 1.7 m. The bands are wide on purpose: they only have to
// tell a tag worn by this person from a tag worn by someone else whose box overlaps. What they do
// not admit: a tag on the head or above the box (less than 0.10), a box cropped to the head and
// shoulders (tag below 0.60), a tag held far out to the side (more than a quarter of the box width
// from its centre line), and tags smaller than 4% or bigger than 25% of the box height. Revisit
// them once there is footage with a tag on it.
constexpr double kMaxOffCentre = 0.25;    // |tag x - box centre x| / box width (the box edge is 0.5)
constexpr double kTorsoTop = 0.10;        // tag y as a fraction of the box height from its top: highest
constexpr double kTorsoIdeal = 0.25;      // ... where a chest tag on a full-body box sits
constexpr double kTorsoBottom = 0.60;     // ... and lowest (a box cropped at the waist)
constexpr double kMinTagToBox = 0.04;     // tag side / box height: smallest
constexpr double kMaxTagToBox = 0.25;     // ... and largest (a bigger tag belongs to a nearer person)
constexpr double kTypicalTagToBox = 0.10; // the middle of the range, in the geometric sense (0.04 * 0.25)

// With two or more boxes around the tag and no held box among them, the best box is taken only
// when its score is lower than the next box's by at least this. The scores are sums of three
// terms that are each 1 at the edge of plausible, and the ideal places above are guesses, so a
// difference smaller than this is not evidence about who wears the tag.
constexpr double kClearMargin = 0.5;

// How well a tag fits a box as a chest tag. Each term is 0 at the ideal place or size and 1 at the
// edge of what is plausible; the score is their sum, lower is better, and the fit is plausible
// when no term is above 1.
struct Fit
{
  double score{0.0};
  bool plausible{false};
};

Fit fit_of(const cv::Rect& box, const cv::Point2f& tag_centre, double tag_side_px)
{
  const double across = std::abs(tag_centre.x - (box.x + box.width / 2.0)) / box.width / kMaxOffCentre;
  const double down = (tag_centre.y - box.y) / static_cast<double>(box.height);
  const double down_term = down < kTorsoIdeal ? (kTorsoIdeal - down) / (kTorsoIdeal - kTorsoTop)
                                              : (down - kTorsoIdeal) / (kTorsoBottom - kTorsoIdeal);
  const double size_term =
      std::abs(std::log(tag_side_px / box.height / kTypicalTagToBox)) /
      std::max(std::log(kMaxTagToBox / kTypicalTagToBox), std::log(kTypicalTagToBox / kMinTagToBox));
  return {across + down_term + size_term, std::max({across, down_term, size_term}) <= 1.0};
}

class OwnerAruco : public IPerceptionModule
{
public:
  OwnerAruco(int dict_id, int marker_id, double hold_s, int min_marker_px)
      : detector_(cv::aruco::getPredefinedDictionary(dict_id), cv::aruco::DetectorParameters()),
        marker_id_(marker_id), hold_s_(hold_s), min_marker_px_(min_marker_px)
  {
  }

  void update(const Frame& frame, const std::vector<Detection>& tracked, PerceptionOutput& out) override
  {
    const double now = frame.timestamp_s;
    if (!clock_advanced(now))
    {
      // The hold timer cannot be trusted: with a time that is not a number, or one that does not
      // move forward, "now - last_seen_s_ > hold_s_" never becomes true and the lock would be
      // kept for as long as the track exists. Let go; the next frame with a good time on which
      // the tag is seen locks again.
      locked_.reset();
      write(out, Validity::Unavailable);
      return;
    }

    const std::optional<int> seen_on = find_tag_owner(frame, tracked);

    if (seen_on)
    {
      locked_ = seen_on;
      last_seen_s_ = now;
      write(out, Validity::Fresh);
      return;
    }

    if (locked_)
    {
      const bool still_tracked = std::any_of(tracked.begin(), tracked.end(), [&](const Detection& d)
                                             { return can_be_owner(d) && d.id == *locked_; });
      if (!still_tracked || now - last_seen_s_ > hold_s_)
      {
        locked_.reset();
      }
    }
    write(out, Validity::Predicted);
  }

  void reset() override
  {
    locked_.reset();
    previous_s_.reset();
  }

  const char* name() const override { return "owner_aruco"; }

private:
  // True when `now` is a finite time later than the previous frame's. A time that is finite
  // but not later (the clock stepped back, or did not move) is remembered, so that the frames
  // after it are measured from the new time; a time that is not finite is not.
  bool clock_advanced(double now)
  {
    if (!std::isfinite(now))
    {
      return false;
    }
    const bool advanced = !previous_s_ || now > *previous_s_;
    previous_s_ = now;
    return advanced;
  }

  void write(PerceptionOutput& out, Validity when_locked) const
  {
    out.owner_id = locked_;
    out.owner_validity = locked_ ? when_locked : Validity::Unavailable;
  }

  // The track carrying the owner's tag on this frame; empty when the tag is not seen, or
  // is seen on more than one track (ambiguous).
  std::optional<int> find_tag_owner(const Frame& frame, const std::vector<Detection>& tracked) const
  {
    if (frame.img.empty() || frame.img.type() != CV_8UC3)
    {
      return std::nullopt;
    }

    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    detector_.detectMarkers(frame.img, corners, ids);

    std::set<int> owners;
    for (size_t i = 0; i < ids.size(); ++i)
    {
      if (ids[i] != marker_id_ || corners[i].size() != 4 || marker_side_px(corners[i]) < min_marker_px_)
      {
        continue;
      }
      const cv::Point2f centre = (corners[i][0] + corners[i][1] + corners[i][2] + corners[i][3]) * 0.25f;
      if (const std::optional<int> id = box_holding_tag(centre, marker_side_px(corners[i]), tracked))
      {
        owners.insert(*id);
      }
    }
    if (owners.size() != 1)
    {
      return std::nullopt;
    }
    return *owners.begin();
  }

  static double marker_side_px(const std::vector<cv::Point2f>& c)
  {
    double sum = 0.0;
    for (size_t k = 0; k < 4; ++k)
    {
      sum += cv::norm(c[k] - c[(k + 1) % 4]);
    }
    return sum / 4.0;
  }

  // The tracked box the tag is worn in, by the rule in the header comment. Boxes with an empty
  // size cannot contain a point, so the divisions in `fit_of` are safe.
  std::optional<int> box_holding_tag(const cv::Point2f& centre, double side_px,
                                     const std::vector<Detection>& tracked) const
  {
    struct Candidate
    {
      int id;
      Fit fit;
    };
    const cv::Point cell(static_cast<int>(std::floor(centre.x)), static_cast<int>(std::floor(centre.y)));
    std::vector<Candidate> around;
    for (const Detection& d : tracked)
    {
      if (can_be_owner(d) && d.bbox.contains(cell))
      {
        around.push_back({d.id, fit_of(d.bbox, centre, side_px)});
      }
    }
    if (around.empty())
    {
      return std::nullopt;
    }

    const bool lone = around.size() == 1;
    const auto held = locked_ ? std::find_if(around.begin(), around.end(),
                                             [&](const Candidate& c) { return c.id == *locked_; })
                              : around.end();
    if (held != around.end())
    {
      // The held track's own box holds the tag: the lock does not move. It is refreshed (Fresh)
      // when the box is the only one around the tag, or when the tag fits it plausibly and
      // clearly better than every other box around the tag. Otherwise the tag may be on someone
      // else (a tracker that swapped ids in a crossing looks exactly like this): no sighting.
      const bool clearly_best =
          held->fit.plausible &&
          std::all_of(around.begin(), around.end(), [&](const Candidate& c)
                      { return &c == &*held || c.fit.score - held->fit.score >= kClearMargin; });
      return (lone || clearly_best) ? std::optional<int>(held->id) : std::nullopt;
    }
    if (lone)
    {
      const bool takes_lock_from_another = locked_.has_value();
      return (around.front().fit.plausible || !takes_lock_from_another)
                 ? std::optional<int>(around.front().id)
                 : std::nullopt;
    }

    std::sort(around.begin(), around.end(),
              [](const Candidate& a, const Candidate& b) { return a.fit.score < b.fit.score; });
    const bool clear = around[1].fit.score - around[0].fit.score >= kClearMargin;
    return (around[0].fit.plausible && clear) ? std::optional<int>(around[0].id) : std::nullopt;
  }

  cv::aruco::ArucoDetector detector_;
  int marker_id_;
  double hold_s_;
  int min_marker_px_;

  std::optional<int> locked_;
  double last_seen_s_{0.0};
  std::optional<double> previous_s_; // the previous frame's time, when it was finite
};

} // namespace

std::unique_ptr<IPerceptionModule> make_owner_aruco_module(const ModuleConfig& config)
{
  const int dict_id = int_param(config, "dict_id", 0);
  if (dict_id < 0 || dict_id > cv::aruco::DICT_ARUCO_MIP_36h12)
  {
    throw std::invalid_argument(
        "owner_aruco: dict_id is not a predefined cv::aruco dictionary (0 = DICT_4X4_50)");
  }

  const int marker_id = int_param(config, "marker_id", std::nullopt);
  const int dictionary_size = cv::aruco::getPredefinedDictionary(dict_id).bytesList.rows;
  if (marker_id < 0 || marker_id >= dictionary_size)
  {
    throw std::invalid_argument("owner_aruco: marker_id must be from 0 to " +
                                std::to_string(dictionary_size - 1) + " for this dictionary");
  }

  const double hold_s = number_param(config, "hold_s", 3.0);
  if (!std::isfinite(hold_s) || hold_s <= 0.0)
  {
    throw std::invalid_argument("owner_aruco: hold_s must be a positive number of seconds");
  }

  const int min_marker_px = int_param(config, "min_marker_px", 12);
  if (min_marker_px < 1)
  {
    throw std::invalid_argument("owner_aruco: min_marker_px must be at least 1");
  }

  return std::make_unique<OwnerAruco>(dict_id, marker_id, hold_s, min_marker_px);
}

} // namespace tc
