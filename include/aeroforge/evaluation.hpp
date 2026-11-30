#pragma once

// Scoring of a single-target tracker against per-frame ground truth.

#include "core.hpp"

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace af
{

// What is really in one frame: the target's box, or nothing (occluded / out of view).
struct GroundTruth
{
  bool absent{false};
  cv::Rect2f box;
};

// Reads a JSON Lines file, one object per annotated frame:
//   {"index": 12, "box": [x, y, w, h]}     target visible
//   {"index": 13, "absent": true}          target not visible
// `index` is the frame index within the recording. Frames without a line are not scored.
// Throws std::runtime_error naming the file and line on malformed input.
std::map<uint64_t, GroundTruth> load_ground_truth(const std::string& path);

struct TrackingScore
{
  uint64_t frames_scored{0};
  uint64_t frames_present{0}; // target visible in the ground truth
  uint64_t frames_absent{0};

  // Over frames where the target is visible. A frame without a measured ("fresh")
  // detection counts as overlap 0.
  double tracked_fraction{0.0}; // measured detection that overlaps the truth at all
  double mean_iou{0.0};
  // Area under the success plot: share of frames whose overlap exceeds each of 21 IoU
  // thresholds from 0 to 1, averaged. A perfect tracker scores 20/21 = 0.952, not 1.
  double success_auc{0.0};
  double precision_20px{0.0}; // measured centre within 20 px of the true centre

  // Over frames with a measured detection that overlaps the truth
  double mean_center_error_px{0.0};
  double p95_center_error_px{0.0};

  uint64_t losses{0};            // times the tracker went from following to not following a visible target
  uint64_t false_when_absent{0}; // measured detections reported while the target is not visible

  std::string json() const;
};

class TrackingEvaluator
{
public:
  // `measured` is the tracker's measured detection for this frame, or nullptr when it
  // reported nothing or only a prediction.
  void add(const GroundTruth& truth, const Detection* measured);

  TrackingScore score() const;

private:
  std::vector<double> ious_;          // one per frame with a visible target
  std::vector<double> center_errors_; // same frames; negative when nothing was measured
  uint64_t frames_absent_{0};
  uint64_t false_when_absent_{0};
  uint64_t losses_{0};
  bool following_{false};
};

} // namespace af
