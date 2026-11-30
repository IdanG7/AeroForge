// Person detector: YOLOX-s from OpenCV Zoo (models/object_detection_yolox_2022nov.onnx)
// through OpenCV dnn. Config type `person_yolox`.
//
// Pre- and post-processing follow the Zoo's demo (models/object_detection_yolox/demo.py,
// demo.cpp and yolox.py in github.com/opencv/opencv_zoo, read 2026-11-30):
//  - the frame is scaled to fit a square input (aspect ratio kept), placed at the top-left
//    corner and the rest is filled with 114;
//  - channels are swapped to RGB (demo.py: cvtColor BGR2RGB; demo.cpp: swapRB = true);
//  - no mean or scale normalisation: yolox.py defines mean and std but never applies them;
//  - output rows are decoded on grids of stride 8, 16 and 32: centre = (xy + grid) * stride,
//    size = exp(wh) * stride, score = objectness x class score. The model already applies
//    the sigmoid to both. Only class 0 (person) is kept.
//
// Limits: CPU only; one network pass per frame; people far smaller than the input grid
// (a few pixels tall after scaling) are not found.

#include "aeroforge/modules.hpp"
#include "aeroforge/sha256.hpp"
#include "person_yolox_internal.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace af
{
namespace person_yolox
{

namespace
{
constexpr std::array<int, 3> kStrides{8, 16, 32};
constexpr int kPersonClass = 0;
constexpr int kBoxFields = 5; // cx, cy, w, h, objectness

int expected_rows(int input_size)
{
  int rows = 0;
  for (int stride : kStrides)
  {
    const int cells = input_size / stride;
    rows += cells * cells;
  }
  return rows;
}
} // namespace

Letterbox letterbox_geometry(cv::Size frame, int input_size)
{
  Letterbox lb;
  const double side = input_size;
  lb.scale = std::min(side / frame.height, side / frame.width);
  // Truncated like the Zoo demo; at least one pixel so a very thin frame still has content
  lb.resized = cv::Size(std::clamp(static_cast<int>(frame.width * lb.scale), 1, input_size),
                        std::clamp(static_cast<int>(frame.height * lb.scale), 1, input_size));
  return lb;
}

cv::Rect to_frame(const cv::Rect2d& box_in_input, const Letterbox& letterbox, cv::Size frame)
{
  const double x0 = std::clamp(box_in_input.x / letterbox.scale, 0.0, static_cast<double>(frame.width));
  const double y0 = std::clamp(box_in_input.y / letterbox.scale, 0.0, static_cast<double>(frame.height));
  const double x1 = std::clamp((box_in_input.x + box_in_input.width) / letterbox.scale, 0.0,
                               static_cast<double>(frame.width));
  const double y1 = std::clamp((box_in_input.y + box_in_input.height) / letterbox.scale, 0.0,
                               static_cast<double>(frame.height));
  const int left = cvRound(x0);
  const int top = cvRound(y0);
  const int right = cvRound(x1);
  const int bottom = cvRound(y1);
  if (right <= left || bottom <= top)
  {
    return {};
  }
  return {left, top, right - left, bottom - top};
}

std::vector<Candidate> decode_person_rows(const cv::Mat& rows, int input_size, float score_threshold,
                                          int& rejected)
{
  const int n_rows = expected_rows(input_size);
  const int min_cols = kBoxFields + kPersonClass + 1;
  if (rows.type() != CV_32F || rows.dims != 2 || rows.rows != n_rows || rows.cols < min_cols)
  {
    throw std::invalid_argument("person_yolox: network output is " + std::to_string(rows.rows) + " x " +
                                std::to_string(rows.cols) + ", expected " + std::to_string(n_rows) +
                                " rows of at least " + std::to_string(min_cols) + " values for input_size " +
                                std::to_string(input_size));
  }

  std::vector<Candidate> out;
  int row = 0;
  for (int stride : kStrides)
  {
    const int cells = input_size / stride;
    for (int gy = 0; gy < cells; ++gy)
    {
      for (int gx = 0; gx < cells; ++gx, ++row)
      {
        const float* r = rows.ptr<float>(row);
        const float score = r[4] * r[kBoxFields + kPersonClass];
        if (!std::isfinite(score) || score < 0.0f || score > 1.0f)
        {
          ++rejected;
          continue;
        }
        if (score < score_threshold)
        {
          continue;
        }
        const double cx = (static_cast<double>(r[0]) + gx) * stride;
        const double cy = (static_cast<double>(r[1]) + gy) * stride;
        const double w = std::exp(static_cast<double>(r[2])) * stride;
        const double h = std::exp(static_cast<double>(r[3])) * stride;
        if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) || !std::isfinite(h))
        {
          ++rejected;
          continue;
        }
        out.push_back({cv::Rect2d(cx - w / 2.0, cy - h / 2.0, w, h), score});
      }
    }
  }
  return out;
}

} // namespace person_yolox

namespace
{

struct Params
{
  std::string model_path{"models/object_detection_yolox_2022nov.onnx"};
  std::string sha256;
  int input_size{640};
  double score_threshold{0.4};
  double nms_threshold{0.45};
  int max_detections{50};
};

const char* const kKnownKeys[] = {"model_path",      "sha256",        "input_size",
                                  "score_threshold", "nms_threshold", "max_detections"};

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
  throw std::invalid_argument("person_yolox: " + key + " must be a string");
}

double number_param(const ConfigMap& params, const std::string& key, double fallback)
{
  try
  {
    return get_number(params, key).value_or(fallback);
  }
  catch (const std::runtime_error& e)
  {
    throw std::invalid_argument(std::string("person_yolox: ") + e.what());
  }
}

int int_param(const ConfigMap& params, const std::string& key, int fallback, int lo, int hi)
{
  const double v = number_param(params, key, fallback);
  if (!(v >= lo && v <= hi) || std::floor(v) != v)
  {
    throw std::invalid_argument("person_yolox: " + key + " must be a whole number from " +
                                std::to_string(lo) + " to " + std::to_string(hi));
  }
  return static_cast<int>(v);
}

Params read_params(const ModuleConfig& config)
{
  for (const auto& [key, value] : config.params)
  {
    (void)value;
    if (std::find(std::begin(kKnownKeys), std::end(kKnownKeys), key) == std::end(kKnownKeys))
    {
      throw std::invalid_argument("person_yolox: unknown parameter '" + key +
                                  "' (accepted: model_path, sha256, input_size, score_threshold, "
                                  "nms_threshold, max_detections)");
    }
  }

  Params p;
  p.model_path = string_param(config.params, "model_path", p.model_path);
  p.sha256 = string_param(config.params, "sha256", "");
  p.input_size = int_param(config.params, "input_size", p.input_size, 64, 1280);
  if (p.input_size % 32 != 0)
  {
    throw std::invalid_argument("person_yolox: input_size must be a multiple of 32 (the coarsest grid "
                                "stride), got " +
                                std::to_string(p.input_size));
  }
  p.score_threshold = number_param(config.params, "score_threshold", p.score_threshold);
  if (!(p.score_threshold > 0.0 && p.score_threshold <= 1.0))
  {
    throw std::invalid_argument("person_yolox: score_threshold must be above 0 and at most 1");
  }
  p.nms_threshold = number_param(config.params, "nms_threshold", p.nms_threshold);
  if (!(p.nms_threshold > 0.0 && p.nms_threshold <= 1.0))
  {
    throw std::invalid_argument("person_yolox: nms_threshold (box overlap, IoU) must be above 0 and at "
                                "most 1");
  }
  p.max_detections = int_param(config.params, "max_detections", p.max_detections, 1, 1000);

  if (!p.sha256.empty())
  {
    const bool hex =
        std::all_of(p.sha256.begin(), p.sha256.end(), [](unsigned char c) { return std::isxdigit(c) != 0; });
    if (p.sha256.size() != 64 || !hex)
    {
      throw std::invalid_argument("person_yolox: sha256 must be 64 hex characters (see models/yolox_s.json)");
    }
    std::transform(p.sha256.begin(), p.sha256.end(), p.sha256.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  }
  return p;
}

// Runs the network on a square 8-bit BGR input; returns its output as rows x (5 + classes).
cv::Mat forward_rows(cv::dnn::Net& net, const cv::Mat& input)
{
  // RGB, no normalisation, as in the Zoo demo
  net.setInput(cv::dnn::blobFromImage(input, 1.0, cv::Size(), cv::Scalar(), /*swapRB=*/true));
  cv::Mat out = net.forward();
  if (out.dims != 3 || out.size[0] != 1)
  {
    throw std::runtime_error("person_yolox: network output has " + std::to_string(out.dims) +
                             " dimensions, expected [1, rows, 5 + classes]");
  }
  return out.reshape(1, std::vector<int>{out.size[1], out.size[2]});
}

class PersonYoloxDetector : public IDetector
{
public:
  PersonYoloxDetector(cv::dnn::Net net, const Params& params) : net_(std::move(net)), params_(params) {}

  void process(Frame& frame) override { (void)frame; }

  std::vector<Detection> detect(const Frame& frame) override
  {
    if (frame.img.empty() || frame.img.type() != CV_8UC3)
    {
      if (!warned_input_)
      {
        spdlog::warn("[person_yolox] Need an 8-bit BGR frame; frames without one give no detections");
        warned_input_ = true;
      }
      return {};
    }

    const cv::Size frame_size = frame.img.size();
    const person_yolox::Letterbox lb = person_yolox::letterbox_geometry(frame_size, params_.input_size);
    cv::Mat input(params_.input_size, params_.input_size, CV_8UC3, cv::Scalar::all(114));
    cv::resize(frame.img, input(cv::Rect(cv::Point(0, 0), lb.resized)), lb.resized, 0, 0, cv::INTER_LINEAR);

    int rejected = 0;
    const std::vector<person_yolox::Candidate> candidates = person_yolox::decode_person_rows(
        forward_rows(net_, input), params_.input_size, static_cast<float>(params_.score_threshold), rejected);
    if (rejected > 0 && !warned_values_)
    {
      spdlog::warn("[person_yolox] {} network outputs were not finite or out of range and were ignored "
                   "(reported once)",
                   rejected);
      warned_values_ = true;
    }

    std::vector<cv::Rect2d> boxes;
    std::vector<float> scores;
    boxes.reserve(candidates.size());
    scores.reserve(candidates.size());
    for (const auto& c : candidates)
    {
      boxes.push_back(c.box);
      scores.push_back(c.score);
    }
    std::vector<int> keep;
    cv::dnn::NMSBoxes(boxes, scores, static_cast<float>(params_.score_threshold),
                      static_cast<float>(params_.nms_threshold), keep, 1.0f, params_.max_detections);

    std::vector<Detection> detections;
    detections.reserve(keep.size());
    for (int i : keep)
    {
      const cv::Rect box = person_yolox::to_frame(boxes[static_cast<size_t>(i)], lb, frame_size);
      if (box.empty())
      {
        continue;
      }
      Detection d;
      d.id = -1;
      d.bbox = box;
      d.centroid = cv::Point2f(static_cast<float>(box.x) + static_cast<float>(box.width) / 2.0f,
                               static_cast<float>(box.y) + static_cast<float>(box.height) / 2.0f);
      d.score = scores[static_cast<size_t>(i)];
      d.validity = Validity::Fresh;
      detections.push_back(d);
    }
    return detections;
  }

  const char* name() const override { return "person_yolox"; }

private:
  cv::dnn::Net net_;
  Params params_;
  bool warned_input_{false};
  bool warned_values_{false};
};

} // namespace

std::unique_ptr<IDetector> make_person_yolox_detector(const ModuleConfig& config)
{
  const Params p = read_params(config);

  std::error_code ec;
  if (p.model_path.empty() || !std::filesystem::is_regular_file(p.model_path, ec))
  {
    throw std::invalid_argument("person_yolox: model file '" + p.model_path +
                                "' not found. Download it with `cmake -P tools/fetch_models.cmake` (see "
                                "models/README.md); model_path is relative to the working directory");
  }

  if (!p.sha256.empty())
  {
    const std::string actual = sha256_file(p.model_path);
    if (actual != p.sha256)
    {
      throw std::invalid_argument("person_yolox: model file '" + p.model_path + "' has SHA-256 " + actual +
                                  ", the sha256 parameter expects " + p.sha256 +
                                  ". The file is damaged or a different model; move it away and run "
                                  "`cmake -P tools/fetch_models.cmake` again");
    }
  }

  cv::dnn::Net net;
  try
  {
    net = cv::dnn::readNet(p.model_path);
    // One pass on a blank input checks that the model runs and has the expected output
    const cv::Mat blank(p.input_size, p.input_size, CV_8UC3, cv::Scalar::all(114));
    int rejected = 0;
    (void)person_yolox::decode_person_rows(forward_rows(net, blank), p.input_size, 1.0f, rejected);
  }
  catch (const std::exception& e) // cv::Exception, bad_alloc from a damaged file, wrong output
  {
    throw std::invalid_argument("person_yolox: cannot use model '" + p.model_path + "': " + e.what());
  }

  spdlog::info("[person_yolox] model {}, input {}x{}, score threshold {:.2f}, NMS IoU {:.2f}, at most {}",
               p.model_path, p.input_size, p.input_size, p.score_threshold, p.nms_threshold,
               p.max_detections);
  return std::make_unique<PersonYoloxDetector>(std::move(net), p);
}

} // namespace af
