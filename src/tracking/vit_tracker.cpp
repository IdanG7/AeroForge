// Learned single-target tracker: OpenCV's TrackerVit (VitTrack) behind ITargetTracker.
//
// The network compares a template cut at selection time with a search area around the last
// position and returns a box and a confidence score. Unlike the native template tracker it
// was trained to tell an object from its background, so it does not need the object to
// fill the selected box.
//
// Limits: one target; it searches near the last known position only, so a target that
// leaves the frame or is hidden for long is lost and must be selected again.

#include "aeroforge/modules.hpp"

#include <filesystem>
#include <opencv2/video/tracking.hpp>
#include <spdlog/spdlog.h>
#include <stdexcept>

namespace af
{
namespace
{

class VitTracker : public ITargetTracker
{
public:
  VitTracker(std::string model_path, float score_threshold)
      : model_path_(std::move(model_path)), score_threshold_(score_threshold)
  {
    spdlog::info("[VitTracker] model {}, score threshold {:.2f}", model_path_, score_threshold_);
  }

  void process(Frame& frame) override { (void)frame; }

  bool set_roi(const cv::Rect& roi, const cv::Mat& frame) override
  {
    // A failed selection always leaves nothing tracked: the caller has already cleared
    // its filters for the new target
    reset();
    if (frame.empty() || frame.type() != CV_8UC3)
    {
      spdlog::warn("[VitTracker] Cannot select a target: need an 8-bit colour frame");
      return false;
    }
    const cv::Rect safe_roi = roi & cv::Rect(0, 0, frame.cols, frame.rows);
    if (safe_roi.width < kMinSidePx || safe_roi.height < kMinSidePx)
    {
      spdlog::warn("[VitTracker] ROI too small");
      return false;
    }

    try
    {
      cv::TrackerVit::Params params;
      params.net = model_path_;
      // Below this score OpenCV neither reports a box nor moves its search area, so a
      // hidden target is looked for where it was last seen
      params.tracking_score_threshold = score_threshold_;
      apply_normalisation_workaround(params);
      tracker_ = cv::TrackerVit::create(params);
      tracker_->init(frame, safe_roi);
    }
    catch (const std::exception& e) // cv::Exception, or bad_alloc from a damaged model file
    {
      spdlog::error("[VitTracker] Cannot start tracking: {}", e.what());
      tracker_.release();
      return false;
    }

    last_box_ = safe_roi;
    lost_frames_ = 0;
    spdlog::info("[VitTracker] Target selected at ({}, {}) {}x{}", safe_roi.x, safe_roi.y, safe_roi.width,
                 safe_roi.height);
    return true;
  }

  void reset() override
  {
    tracker_.release();
    lost_frames_ = 0;
  }

  bool is_tracking() const override { return !tracker_.empty(); }

  std::vector<Detection> detect(const Frame& frame) override
  {
    if (tracker_.empty() || frame.img.empty() || frame.img.type() != CV_8UC3)
    {
      return {};
    }

    cv::Rect box = last_box_;
    float score = 0.0f;
    bool reported = false;
    try
    {
      reported = tracker_->update(frame.img, box);
      score = tracker_->getTrackingScore();
    }
    catch (const std::exception& e)
    {
      spdlog::error("[VitTracker] Tracking failed, target dropped: {}", e.what());
      reset();
      return {};
    }

    // OpenCV does not clip the box to the image and it can grow without bound once the
    // tracker has drifted (opencv/opencv#30350). A box that has left the image or outgrown
    // it is a lost target, and the tracker's internal state is beyond recovery.
    const cv::Rect image(0, 0, frame.img.cols, frame.img.rows);
    if (box.width > 2 * image.width || box.height > 2 * image.height || (box & image).empty())
    {
      spdlog::warn("[VitTracker] Target lost (box left the image)");
      reset();
      return {};
    }
    box &= image;

    Detection det;
    det.id = 0;
    det.score = score;
    const bool seen = reported && box.width > 0 && box.height > 0;
    if (seen)
    {
      lost_frames_ = 0;
      last_box_ = box;
      det.validity = Validity::Fresh;
    }
    else
    {
      ++lost_frames_;
      if (lost_frames_ > kMaxLostFrames)
      {
        spdlog::warn("[VitTracker] Target lost (last score {:.2f})", score);
        reset();
        return {};
      }
      if (lost_frames_ > kCoastFrames)
      {
        return {}; // still looking, nothing worth showing
      }
      // Not seen this frame: hold the last measured box, marked as a prediction
      det.validity = Validity::Predicted;
    }
    det.bbox = last_box_;
    det.centroid = cv::Point2f(last_box_.x + last_box_.width / 2.0f, last_box_.y + last_box_.height / 2.0f);
    return {det};
  }

  const char* name() const override { return "VitTracker"; }

private:
  // OpenCV 4.11's TrackerVit computes its input scale as `1.0 / stdvalue` on a cv::Scalar,
  // which is a quaternion inverse, not a per-channel one (opencv/opencv#30164, read in the
  // 4.11.0 source: tracker_vit.cpp line 54). Two channels come out negated and all three
  // mis-scaled. The scale it should use is d = 1 / std per channel; passing
  // std' = conj(d) / |d|^2 makes the faulty formula produce exactly d.
  // Applied only to the version whose source was checked; a fixed OpenCV must not get it.
  static void apply_normalisation_workaround(cv::TrackerVit::Params& params)
  {
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR == 11
    const cv::Scalar d(1.0 / params.stdvalue[0], 1.0 / params.stdvalue[1], 1.0 / params.stdvalue[2], 0.0);
    const double norm2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    params.stdvalue = cv::Scalar(d[0] / norm2, -d[1] / norm2, -d[2] / norm2, 0.0);
#else
    (void)params;
    spdlog::warn("[VitTracker] Input normalisation was only verified against OpenCV 4.11; this build uses {}",
                 CV_VERSION);
#endif
  }

  static constexpr int kMinSidePx = 8;
  static constexpr int kCoastFrames = 15;   // frames a missing target is shown as predicted
  static constexpr int kMaxLostFrames = 45; // frames without a sighting before giving up

  std::string model_path_;
  float score_threshold_;
  cv::Ptr<cv::TrackerVit> tracker_;
  cv::Rect last_box_;
  int lost_frames_{0};
};

} // namespace

std::unique_ptr<ITargetTracker> make_vit_tracker(const std::string& model_path, double score_threshold)
{
  if (!(score_threshold >= 0.0 && score_threshold <= 1.0))
  {
    throw std::invalid_argument("vit: score_threshold must be between 0 and 1");
  }
  std::error_code ec;
  if (model_path.empty() || !std::filesystem::is_regular_file(model_path, ec))
  {
    throw std::invalid_argument("vit: model file '" + model_path +
                                "' not found (model_path is relative to the working directory; the model "
                                "ships in models/, see models/README.md)");
  }
  return std::make_unique<VitTracker>(model_path, static_cast<float>(score_threshold));
}

} // namespace af
