// Owner lock: the tracked person wearing a known ArUco tag.
//
// The tag is the truth. The owner is the track whose box contains the owner's tag; once
// locked, the lock is kept for hold_s after the tag was last seen on that track, and is
// never handed to another track without seeing the tag on it. The hold timer runs on the
// frames' timestamps, so a frame whose timestamp is not finite or does not come after the
// previous frame's releases the lock (it is taken again on a later frame that shows the tag).
//
// Uses cv::aruco from the main OpenCV objdetect module directly rather than the
// ArUcoDetector from af_vision: that one does not expose the marker corners, and the
// marker size in pixels is needed here.

#include "aeroforge/perception.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace af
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
      if (const std::optional<int> id = smallest_box_around(centre, tracked))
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

  static std::optional<int> smallest_box_around(const cv::Point2f& point,
                                                const std::vector<Detection>& tracked)
  {
    std::optional<int> best;
    double best_area = 0.0;
    for (const Detection& d : tracked)
    {
      if (!can_be_owner(d) || !d.bbox.contains(cv::Point(static_cast<int>(std::floor(point.x)),
                                                         static_cast<int>(std::floor(point.y)))))
      {
        continue;
      }
      const double area = static_cast<double>(d.bbox.area());
      if (!best || area < best_area)
      {
        best = d.id;
        best_area = area;
      }
    }
    return best;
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

} // namespace af
