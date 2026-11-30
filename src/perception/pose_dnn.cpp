// Body keypoints for tracked people: a top-down pose model run on each tracked person's box.
//
// For every track that the tracker measured in this frame (validity Fresh, id >= 0) the box is
// enlarged by 25 %, widened or heightened to the model's aspect ratio (padding, never
// stretching) and warped to the model's input size; parts of that area outside the frame are
// black. The model's keypoints are mapped back to frame pixels.
//
// Two models are supported, chosen with the `model` parameter (both 17 COCO keypoints out):
//   rtmpose         RTMPose-t or -s, body7, 256x192 (H x W), SimCC head. MMPose project.
//                   Distributed only inside a zip archive, with no licence statement for
//                   the weights: see models/README.md for the manual step.
//   mediapipe_pose  OpenCV Zoo pose_estimation_mediapipe_2023mar.onnx, 256x256, 33 landmarks of
//                   which the 17 that match COCO are used. Fetched by tools/fetch_models.cmake
//                   (Apache-2.0). This is the default.
//                   It was trained with crops rotated upright by its own detector; here the
//                   crop is the axis-aligned box, so it is meant for upright people.
//
// Validity per track id in PerceptionOutput::keypoints:
//   Fresh        model ran, all values finite, mean confidence >= min_mean_confidence
//   Invalid      box shorter than min_box_px (model not run), low mean confidence,
//                a non-finite value, or the model failed on this crop
//   Unavailable  the track was not measured in this frame (Predicted and others); the model
//                is not run
// A person who could be run but is left out on this frame because of max_people has NO entry
// at all (not an Invalid one): there is nothing to say about them on this frame.
// Detections with an id below 0 and frames that are empty or not 8-bit BGR produce nothing.
//
// Who is run when there are more people than max_people. A "candidate" is a track that was
// measured in this frame (Fresh) with a box of at least min_box_px.
//   1. The owner first. When PerceptionOutput::owner_id is already set on this frame (an owner
//      module listed earlier in the config has run) and that track is a candidate, it is run on
//      every frame and takes one of the max_people slots. The owner's stop / recall gesture
//      must be available however many people stand nearer.
//   2. The other slots rotate by waiting time, not by box size. Each candidate remembers the
//      frame on which it was last run (a track seen for the first time counts as run one frame
//      before it appeared). Every frame the candidates that have waited longest are run, ties
//      going to the lower track id. With a steady crowd that is a round robin by track id:
//      every candidate other than the owner is run at least once in any
//      ceil(others / (max_people - 1)) consecutive frames while an owner is locked, and
//      ceil(candidates / max_people) frames with no owner. A person who waited longer than a
//      newcomer goes before the newcomer, so people who come and go do not starve those who
//      stay. With max_people 1 and an owner locked, nobody else is run.
//   3. A warning is logged once per run (not per frame, and not again after reset()) the first
//      time anyone is left out.

#include "aeroforge/perception.hpp"
#include "aeroforge/sha256.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iterator>
#include <map>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace af
{

using PosePoints = std::array<cv::Point3f, kBodyKeypoints>;

// Pieces exposed for tests/unit/test_pose.cpp, which declares them again (no header: only that
// test uses them). Keep both sets of declarations identical.
namespace pose_detail
{

// A pose model seen from the module: takes the crop (input size, 8-bit BGR) and returns the
// 17 COCO keypoints in crop pixels, z = confidence 0..1.
using CropModel = std::function<PosePoints(const cv::Mat& crop)>;

cv::Matx23d frame_to_crop(const cv::Rect& box, cv::Size input_size);
PosePoints decode_simcc(const cv::Mat& simcc_x, const cv::Mat& simcc_y, double split_ratio);
std::unique_ptr<IPerceptionModule> make_pose_module_with_model(const ModuleConfig& config,
                                                               cv::Size input_size, CropModel model);

} // namespace pose_detail

namespace
{

constexpr const char* kName = "pose_rtmpose";

// Enlargement of the person box before the crop: MMPose's GetBBoxCenterScale padding (1.25),
// also the OpenCV Zoo MediaPipe demo's PERSON_BOX_ENLARGE_FACTOR.
constexpr double kBoxPadding = 1.25;

struct Settings
{
  int max_people{3};
  double min_box_px{64.0};
  double min_mean_confidence{0.3};
};

// ── Parameters ─────────────────────────────────────────────────────────────

const std::vector<std::string>& known_params()
{
  static const std::vector<std::string> keys = {"model",      "model_path", "sha256",
                                                "max_people", "min_box_px", "min_mean_confidence"};
  return keys;
}

void reject_unknown_params(const ConfigMap& params)
{
  const auto& keys = known_params();
  for (const auto& [key, value] : params)
  {
    (void)value;
    if (std::find(keys.begin(), keys.end(), key) == keys.end())
    {
      throw std::runtime_error("unknown parameter '" + key +
                               "' (accepted: model, model_path, sha256, max_people, min_box_px, "
                               "min_mean_confidence)");
    }
  }
}

std::string string_param(const ConfigMap& params, const std::string& key, const std::string& fallback)
{
  const auto it = params.find(key);
  if (it == params.end())
  {
    return fallback;
  }
  if (const auto* s = std::get_if<std::string>(&it->second))
  {
    return *s;
  }
  throw std::runtime_error("parameter '" + key + "' must be a string");
}

Settings read_settings(const ConfigMap& params)
{
  Settings s;
  if (const auto v = get_number(params, "max_people"))
  {
    if (!(*v >= 1.0 && *v <= 100.0) || std::floor(*v) != *v)
    {
      throw std::runtime_error("parameter 'max_people' must be a whole number from 1 to 100");
    }
    s.max_people = static_cast<int>(*v);
  }
  if (const auto v = get_number(params, "min_box_px"))
  {
    if (!(*v > 0.0 && std::isfinite(*v)))
    {
      throw std::runtime_error("parameter 'min_box_px' must be a positive number of pixels");
    }
    s.min_box_px = *v;
  }
  if (const auto v = get_number(params, "min_mean_confidence"))
  {
    if (!(*v >= 0.0 && *v <= 1.0))
    {
      throw std::runtime_error("parameter 'min_mean_confidence' must be between 0 and 1");
    }
    s.min_mean_confidence = *v;
  }
  return s;
}

std::string lower(std::string text)
{
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text;
}

void verify_sha256(const std::string& path, const std::string& expected_param)
{
  const std::string expected = lower(expected_param);
  const bool well_formed =
      expected.size() == 64 && std::all_of(expected.begin(), expected.end(), [](char c)
                                           { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); });
  if (!well_formed)
  {
    throw std::runtime_error("parameter 'sha256' must be 64 hexadecimal characters");
  }
  const std::string actual = sha256_file(path);
  if (actual != expected)
  {
    throw std::runtime_error("model file '" + path + "' does not match parameter 'sha256' (expected " +
                             expected + ", file has " + actual + "); refusing to load it");
  }
}

// ── Models ─────────────────────────────────────────────────────────────────

int last_dim(const cv::Mat& m)
{
  return m.dims > 0 ? m.size[m.dims - 1] : 0;
}

std::string shape_of(const cv::Mat& m)
{
  std::string s;
  for (int d = 0; d < m.dims; ++d)
  {
    s += (d ? "x" : "") + std::to_string(m.size[d]);
  }
  return s.empty() ? "empty" : s;
}

cv::dnn::Net load_net(const std::string& path)
{
  cv::dnn::Net net;
  try
  {
    net = cv::dnn::readNet(path);
  }
  catch (const cv::Exception& e)
  {
    throw std::runtime_error("cannot load model '" + path + "': " + e.what());
  }
  if (net.empty())
  {
    throw std::runtime_error("cannot load model '" + path + "'");
  }
  net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
  net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
  return net;
}

// RTMPose with a SimCC head, as exported by MMDeploy (end2end.onnx). Preprocessing and decoding
// follow the model's own pipeline.json and MMPose (rtmpose-t_8xb256-420e_coco-256x192.py,
// mmpose/codecs/utils/post_processing.py get_simcc_maximum):
//   RGB, (pixel - mean) / std with mean [123.675, 116.28, 103.53], std [58.395, 57.12, 57.375];
//   NCHW 1x3x256x192; outputs simcc_x 1x17x384 and simcc_y 1x17x512 (split ratio 2);
//   keypoint = argmax / 2 in input pixels; score = the smaller of the two maxima.
class RtmPose
{
public:
  static constexpr int kWidth = 192;
  static constexpr int kHeight = 256;
  static constexpr double kSplitRatio = 2.0;

  explicit RtmPose(const std::string& path) : net_(load_net(path))
  {
    // One forward pass at load time so a wrong file fails here, not on the first person
    forward(cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar::all(0)));
  }

  PosePoints operator()(const cv::Mat& crop)
  {
    const std::vector<cv::Mat> outs = forward(crop);
    return pose_detail::decode_simcc(outs[0], outs[1], kSplitRatio);
  }

private:
  // Returns {simcc_x, simcc_y}, told apart by length
  std::vector<cv::Mat> forward(const cv::Mat& crop)
  {
    static const double kMean[3] = {123.675, 116.28, 103.53}; // R, G, B
    static const double kStd[3] = {58.395, 57.12, 57.375};
    const int shape[] = {1, 3, kHeight, kWidth};
    cv::Mat blob(4, shape, CV_32F);
    for (int c = 0; c < 3; ++c)
    {
      cv::Mat channel;
      cv::extractChannel(crop, channel, 2 - c); // BGR frame, RGB model
      cv::Mat plane(kHeight, kWidth, CV_32F, blob.ptr<float>(0, c));
      channel.convertTo(plane, CV_32F, 1.0 / kStd[c], -kMean[c] / kStd[c]);
    }
    net_.setInput(blob);
    std::vector<cv::Mat> outs;
    net_.forward(outs, net_.getUnconnectedOutLayersNames());

    const int wx = static_cast<int>(kWidth * kSplitRatio);
    const int wy = static_cast<int>(kHeight * kSplitRatio);
    if (outs.size() != 2)
    {
      throw std::runtime_error("RTMPose model must have 2 outputs (simcc_x, simcc_y), this one has " +
                               std::to_string(outs.size()));
    }
    if (last_dim(outs[0]) == wy && last_dim(outs[1]) == wx)
    {
      std::swap(outs[0], outs[1]);
    }
    for (int i = 0; i < 2; ++i)
    {
      const int want = i == 0 ? wx : wy;
      if (outs[static_cast<size_t>(i)].total() != kBodyKeypoints * static_cast<size_t>(want) ||
          last_dim(outs[static_cast<size_t>(i)]) != want)
      {
        throw std::runtime_error("RTMPose model output " + shape_of(outs[static_cast<size_t>(i)]) +
                                 " is not 1x17x" + std::to_string(want) + " (expected a 256x192 body model)");
      }
    }
    return outs;
  }

  cv::dnn::Net net_;
};

// OpenCV Zoo MediaPipe pose landmark model. Preprocessing and decoding follow the zoo's
// mp_pose.py: RGB, pixel / 255, NHWC 1x256x256x3; output 1x195 = 39 points of
// [x, y, z, visibility, presence] in input pixels, visibility as a logit; a 1x1 pose score,
// below 0.5 the zoo demo reports no pose.
class MediaPipePose
{
public:
  static constexpr int kSide = 256;

  explicit MediaPipePose(const std::string& path) : net_(load_net(path))
  {
    run(cv::Mat(kSide, kSide, CV_8UC3, cv::Scalar::all(0))); // a wrong file fails here
  }

  PosePoints operator()(const cv::Mat& crop) { return run(crop); }

private:
  PosePoints run(const cv::Mat& crop)
  {
    cv::Mat rgb;
    cv::cvtColor(crop, rgb, cv::COLOR_BGR2RGB);
    const int shape[] = {1, kSide, kSide, 3};
    cv::Mat blob(4, shape, CV_32F);
    cv::Mat hwc(kSide, kSide, CV_32FC3, blob.ptr<float>());
    rgb.convertTo(hwc, CV_32F, 1.0 / 255.0);
    net_.setInput(blob);
    std::vector<cv::Mat> outs;
    net_.forward(outs, net_.getUnconnectedOutLayersNames());

    const cv::Mat* landmarks = nullptr;
    const cv::Mat* score = nullptr;
    for (const auto& out : outs)
    {
      if (out.total() == 195)
      {
        landmarks = &out;
      }
      else if (out.total() == 1)
      {
        score = &out;
      }
    }
    if (!landmarks || !score)
    {
      throw std::runtime_error("MediaPipe pose model must output 1x195 landmarks and a 1x1 score");
    }

    // MediaPipe/BlazePose landmark index for each COCO keypoint
    static constexpr int kFromCoco[kBodyKeypoints] = {0,  2,  5,  7,  8,  11, 12, 13, 14,
                                                      15, 16, 23, 24, 25, 26, 27, 28};
    const float* lm = landmarks->ptr<float>();
    const bool pose_present = score->ptr<float>()[0] >= 0.5f;
    PosePoints points{};
    for (size_t k = 0; k < kBodyKeypoints; ++k)
    {
      const float* p = lm + 5 * kFromCoco[k];
      const float visibility = 1.0f / (1.0f + std::exp(-p[3]));
      points[k] = cv::Point3f(p[0], p[1], pose_present ? visibility : 0.0f);
    }
    return points;
  }

  cv::dnn::Net net_;
};

// ── The module ─────────────────────────────────────────────────────────────

class PoseModule : public IPerceptionModule
{
public:
  PoseModule(Settings settings, cv::Size input_size, pose_detail::CropModel model)
      : settings_(settings), input_size_(input_size), model_(std::move(model))
  {
  }

  void update(const Frame& frame, const std::vector<Detection>& tracked, PerceptionOutput& out) override
  {
    if (frame.img.empty() || frame.img.type() != CV_8UC3)
    {
      return;
    }
    const cv::Rect image(0, 0, frame.img.cols, frame.img.rows);
    ++frame_no_;

    std::vector<const Detection*> candidates;
    std::vector<int> present; // every id >= 0 in this frame, whatever its validity
    for (const auto& det : tracked)
    {
      if (det.id < 0)
      {
        continue;
      }
      present.push_back(det.id);
      last_run_.emplace(det.id, frame_no_ - 1); // new: as if run one frame before it appeared
      if (det.validity != Validity::Fresh)
      {
        out.keypoints[det.id] = Keypoints{{}, Validity::Unavailable};
        continue;
      }
      if ((det.bbox & image).height < settings_.min_box_px)
      {
        out.keypoints[det.id] = Keypoints{{}, Validity::Invalid};
        continue;
      }
      candidates.push_back(&det); // gets an entry only if it is run
    }
    forget_absent(present);

    const std::vector<const Detection*> chosen = choose(candidates, out.owner_id);
    if (chosen.size() < candidates.size() && !warned_skipping_)
    {
      spdlog::warn("[{}] {} people are tracked but max_people is {}: {} left out on this frame. The owner "
                   "(when locked) is run on every frame, the others in turn. Not logged again",
                   kName, candidates.size(), settings_.max_people, candidates.size() - chosen.size());
      warned_skipping_ = true;
    }
    for (const Detection* det : chosen)
    {
      last_run_[det->id] = frame_no_;
      out.keypoints[det->id] = estimate(frame.img, det->bbox);
    }
  }

  void reset() override
  {
    last_run_.clear();
    frame_no_ = 0;
  }

  const char* name() const override { return kName; }

private:
  // At most max_people of the candidates, the owner (when it is one) first, the others the ones
  // that have waited longest. See the header comment.
  std::vector<const Detection*> choose(const std::vector<const Detection*>& candidates,
                                       const std::optional<int>& owner_id) const
  {
    size_t slots = static_cast<size_t>(settings_.max_people);
    std::vector<const Detection*> chosen;
    std::vector<const Detection*> others;
    for (const Detection* det : candidates)
    {
      if (owner_id && det->id == *owner_id && chosen.empty())
      {
        chosen.push_back(det);
        --slots;
      }
      else
      {
        others.push_back(det);
      }
    }
    if (others.size() > slots)
    {
      const auto waited_longer = [this](const Detection* a, const Detection* b)
      {
        const uint64_t last_a = last_run_.at(a->id);
        const uint64_t last_b = last_run_.at(b->id);
        return last_a != last_b ? last_a < last_b : a->id < b->id;
      };
      std::stable_sort(others.begin(), others.end(), waited_longer);
      others.resize(slots);
    }
    chosen.insert(chosen.end(), others.begin(), others.end());
    return chosen;
  }

  // Forget the ids that are not in this frame at all. A track that is only Predicted for a
  // while keeps its place in the queue.
  void forget_absent(std::vector<int>& present)
  {
    std::sort(present.begin(), present.end());
    for (auto it = last_run_.begin(); it != last_run_.end();)
    {
      const bool here = std::binary_search(present.begin(), present.end(), it->first);
      it = here ? std::next(it) : last_run_.erase(it);
    }
  }

  Keypoints estimate(const cv::Mat& img, const cv::Rect& box)
  {
    Keypoints kp;
    kp.validity = Validity::Invalid;

    const cv::Matx23d to_crop = pose_detail::frame_to_crop(box, input_size_);
    cv::Mat crop;
    cv::warpAffine(img, crop, to_crop, input_size_, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                   cv::Scalar::all(0));

    PosePoints in_crop{};
    try
    {
      in_crop = model_(crop);
    }
    catch (const std::exception& e) // cv::Exception from the network
    {
      if (!warned_)
      {
        spdlog::error("[{}] Pose model failed on a person ({}); further failures are not logged", kName,
                      e.what());
        warned_ = true;
      }
      return kp;
    }

    // Crop to frame: the inverse of a scale-and-shift
    const double s = 1.0 / to_crop(0, 0);
    const double tx = -to_crop(0, 2) * s;
    const double ty = -to_crop(1, 2) * s;
    double confidence_sum = 0.0;
    for (size_t k = 0; k < kBodyKeypoints; ++k)
    {
      const cv::Point3f& p = in_crop[k];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      {
        return Keypoints{{}, Validity::Invalid};
      }
      const float z = std::clamp(p.z, 0.0f, 1.0f);
      kp.points[k] = cv::Point3f(static_cast<float>(p.x * s + tx), static_cast<float>(p.y * s + ty), z);
      confidence_sum += z;
    }
    if (confidence_sum / static_cast<double>(kBodyKeypoints) >= settings_.min_mean_confidence)
    {
      kp.validity = Validity::Fresh;
    }
    return kp;
  }

  Settings settings_;
  cv::Size input_size_;
  pose_detail::CropModel model_;
  bool warned_{false};
  bool warned_skipping_{false};
  uint64_t frame_no_{0};
  std::map<int, uint64_t> last_run_; // by track id: the frame it was last run on, see choose()
};

} // namespace

namespace pose_detail
{

// Frame to crop: centre the box enlarged by kBoxPadding, grow its shorter side (relative to the
// input's aspect ratio) so nothing is stretched, scale it to the input. Same as MMPose's
// GetBBoxCenterScale + TopdownAffine without rotation.
cv::Matx23d frame_to_crop(const cv::Rect& box, cv::Size input_size)
{
  const double cx = box.x + box.width / 2.0;
  const double cy = box.y + box.height / 2.0;
  double w = std::max(box.width, 1) * kBoxPadding;
  double h = std::max(box.height, 1) * kBoxPadding;
  const double aspect = static_cast<double>(input_size.width) / input_size.height;
  if (w > h * aspect)
  {
    h = w / aspect;
  }
  else
  {
    w = h * aspect;
  }
  const double k = input_size.width / w; // == input_size.height / h
  return cv::Matx23d(k, 0.0, input_size.width / 2.0 - k * cx, 0.0, k, input_size.height / 2.0 - k * cy);
}

// SimCC decode as MMPose get_simcc_maximum: location = argmax / split ratio, score = the smaller
// of the two maxima. These are raw logits (the head is exported with normalize=False), so the
// score is not bounded to 0..1; the module clamps it.
PosePoints decode_simcc(const cv::Mat& simcc_x, const cv::Mat& simcc_y, double split_ratio)
{
  const int wx = last_dim(simcc_x);
  const int wy = last_dim(simcc_y);
  for (const cv::Mat* m : {&simcc_x, &simcc_y})
  {
    if (m->type() != CV_32F || !m->isContinuous() ||
        m->total() != kBodyKeypoints * static_cast<size_t>(last_dim(*m)))
    {
      throw std::runtime_error("SimCC output " + shape_of(*m) + " is not 17 rows of 32-bit floats");
    }
  }
  PosePoints points{};
  for (size_t k = 0; k < kBodyKeypoints; ++k)
  {
    const float* rx = simcc_x.ptr<float>() + k * static_cast<size_t>(wx);
    const float* ry = simcc_y.ptr<float>() + k * static_cast<size_t>(wy);
    const auto ix = std::max_element(rx, rx + wx) - rx;
    const auto iy = std::max_element(ry, ry + wy) - ry;
    points[k] =
        cv::Point3f(static_cast<float>(static_cast<double>(ix) / split_ratio),
                    static_cast<float>(static_cast<double>(iy) / split_ratio), std::min(rx[ix], ry[iy]));
  }
  return points;
}

std::unique_ptr<IPerceptionModule> make_pose_module_with_model(const ModuleConfig& config,
                                                               cv::Size input_size, CropModel model)
{
  return std::make_unique<PoseModule>(read_settings(config.params), input_size, std::move(model));
}

} // namespace pose_detail

std::unique_ptr<IPerceptionModule> make_pose_module(const ModuleConfig& config)
{
  reject_unknown_params(config.params);
  const Settings settings = read_settings(config.params);

  const std::string model = string_param(config.params, "model", "mediapipe_pose");
  std::string default_path;
  if (model == "rtmpose")
  {
    default_path = "models/rtmpose-t_simcc-body7_pt-body7_420e-256x192-026a1439_20230504.onnx";
  }
  else if (model == "mediapipe_pose")
  {
    default_path = "models/pose_estimation_mediapipe_2023mar.onnx";
  }
  else
  {
    throw std::runtime_error("parameter 'model' is '" + model + "' (accepted: rtmpose, mediapipe_pose)");
  }

  const std::string path = string_param(config.params, "model_path", default_path);
  std::error_code ec;
  if (path.empty() || !std::filesystem::is_regular_file(path, ec))
  {
    throw std::runtime_error("model file '" + path +
                             "' not found (model_path is relative to the working directory; see "
                             "models/README.md for how to get it)");
  }
  if (config.params.count("sha256"))
  {
    verify_sha256(path, string_param(config.params, "sha256", ""));
  }

  spdlog::info("[{}] model {} ({}), max {} people, min box {} px, min mean confidence {:.2f}", kName, model,
               path, settings.max_people, settings.min_box_px, settings.min_mean_confidence);
  try
  {
    if (model == "rtmpose")
    {
      auto net = std::make_shared<RtmPose>(path);
      return std::make_unique<PoseModule>(settings, cv::Size(RtmPose::kWidth, RtmPose::kHeight),
                                          [net](const cv::Mat& crop) { return (*net)(crop); });
    }
    auto net = std::make_shared<MediaPipePose>(path);
    return std::make_unique<PoseModule>(settings, cv::Size(MediaPipePose::kSide, MediaPipePose::kSide),
                                        [net](const cv::Mat& crop) { return (*net)(crop); });
  }
  catch (const cv::Exception& e)
  {
    throw std::runtime_error("model file '" + path + "' does not run as model '" + model + "': " + e.what());
  }
}

} // namespace af
