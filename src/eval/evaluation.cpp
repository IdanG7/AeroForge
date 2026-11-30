#include "aeroforge/evaluation.hpp"

#include <algorithm>
#include <cmath>
#include <fmt/format.h>
#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace af
{

std::map<uint64_t, GroundTruth> load_ground_truth(const std::string& path)
{
  std::ifstream in(path);
  if (!in)
  {
    throw std::runtime_error("ground truth: cannot open " + path);
  }

  std::map<uint64_t, GroundTruth> truth;
  size_t line_no = 0;
  for (std::string line; std::getline(in, line);)
  {
    ++line_no;
    if (line.empty())
    {
      continue;
    }
    try
    {
      const auto j = nlohmann::json::parse(line);
      GroundTruth gt;
      gt.absent = j.value("absent", false);
      if (!gt.absent)
      {
        const auto& b = j.at("box");
        gt.box = cv::Rect2f(b.at(0).get<float>(), b.at(1).get<float>(), b.at(2).get<float>(),
                            b.at(3).get<float>());
        if (!(gt.box.width > 0.0f) || !(gt.box.height > 0.0f))
        {
          throw std::runtime_error("box width and height must be > 0");
        }
      }
      truth[j.at("index").get<uint64_t>()] = gt;
    }
    catch (const std::exception& e)
    {
      throw std::runtime_error("ground truth: " + path + " line " + std::to_string(line_no) + ": " +
                               e.what());
    }
  }
  if (truth.empty())
  {
    throw std::runtime_error("ground truth: " + path + " contains no annotated frames");
  }
  return truth;
}

void TrackingEvaluator::add(const GroundTruth& truth, const Detection* measured)
{
  if (truth.absent)
  {
    ++frames_absent_;
    if (measured != nullptr)
    {
      ++false_when_absent_;
    }
    following_ = false; // losing a target that left is not a tracker failure
    return;
  }

  double iou = 0.0;
  double center_error = -1.0;
  if (measured != nullptr)
  {
    const cv::Rect2f box(static_cast<float>(measured->bbox.x), static_cast<float>(measured->bbox.y),
                         static_cast<float>(measured->bbox.width), static_cast<float>(measured->bbox.height));
    const float inter = (box & truth.box).area();
    const float uni = box.area() + truth.box.area() - inter;
    iou = uni > 0.0f ? inter / uni : 0.0;
    const cv::Point2f true_center(truth.box.x + truth.box.width / 2.0f,
                                  truth.box.y + truth.box.height / 2.0f);
    center_error = std::hypot(measured->centroid.x - true_center.x, measured->centroid.y - true_center.y);
  }

  const bool following_now = iou > 0.0;
  if (following_ && !following_now)
  {
    ++losses_;
  }
  following_ = following_now;

  ious_.push_back(iou);
  center_errors_.push_back(center_error);
}

TrackingScore TrackingEvaluator::score() const
{
  TrackingScore s;
  s.frames_present = ious_.size();
  s.frames_absent = frames_absent_;
  s.frames_scored = s.frames_present + s.frames_absent;
  s.losses = losses_;
  s.false_when_absent = false_when_absent_;
  if (ious_.empty())
  {
    return s;
  }

  const double n = static_cast<double>(ious_.size());
  double iou_sum = 0.0;
  uint64_t tracked = 0;
  uint64_t within_20 = 0;
  std::vector<double> errors;
  for (size_t i = 0; i < ious_.size(); ++i)
  {
    iou_sum += ious_[i];
    if (center_errors_[i] >= 0.0 && center_errors_[i] <= 20.0)
    {
      ++within_20;
    }
    if (ious_[i] > 0.0)
    {
      ++tracked;
      errors.push_back(center_errors_[i]);
    }
  }
  s.tracked_fraction = static_cast<double>(tracked) / n;
  s.mean_iou = iou_sum / n;
  s.precision_20px = static_cast<double>(within_20) / n;

  // Success plot: share of frames whose overlap exceeds each threshold, 0 to 1 in 21 steps
  const int kSteps = 21;
  double auc = 0.0;
  for (int k = 0; k < kSteps; ++k)
  {
    const double threshold = static_cast<double>(k) / (kSteps - 1);
    auc += static_cast<double>(
               std::count_if(ious_.begin(), ious_.end(), [threshold](double v) { return v > threshold; })) /
           n;
  }
  s.success_auc = auc / kSteps;

  if (!errors.empty())
  {
    double sum = 0.0;
    for (double e : errors)
    {
      sum += e;
    }
    s.mean_center_error_px = sum / static_cast<double>(errors.size());
    std::sort(errors.begin(), errors.end());
    const size_t rank = static_cast<size_t>(std::ceil(0.95 * static_cast<double>(errors.size())));
    s.p95_center_error_px = errors[std::min(errors.size() - 1, rank > 0 ? rank - 1 : 0)];
  }
  return s;
}

std::string TrackingScore::json() const
{
  return fmt::format("{{\"frames_scored\": {}, \"frames_present\": {}, \"frames_absent\": {}, "
                     "\"tracked_fraction\": {:.4f}, \"mean_iou\": {:.4f}, \"success_auc\": {:.4f}, "
                     "\"precision_20px\": {:.4f}, \"mean_center_error_px\": {:.2f}, "
                     "\"p95_center_error_px\": {:.2f}, \"losses\": {}, \"false_when_absent\": {}}}",
                     frames_scored, frames_present, frames_absent, tracked_fraction, mean_iou, success_auc,
                     precision_20px, mean_center_error_px, p95_center_error_px, losses, false_when_absent);
}

} // namespace af
