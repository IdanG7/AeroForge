// Person detector (config type `person_yolox`, milestone B2 of plans/stage-b-perception.md).
//
// Tests tagged [model] need models/object_detection_yolox_2022nov.onnx. Without it they
// skip, unless TIERCEL_REQUIRE_MODELS=1 (set by CTest, because CI fetches every model
// before building), in which case they fail.

#include "person_yolox_internal.hpp"
#include "tiercel/modules.hpp"
#include "tiercel/pipeline.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;

namespace
{

const std::string kSourceDir = TC_SOURCE_DIR;
const std::string kModelPath = kSourceDir + "/models/object_detection_yolox_2022nov.onnx";
const std::string kPeopleDir = kSourceDir + "/tests/data/people";

// The SHA-256 the manifest promises, so the test follows the manifest when it changes
std::string manifest_sha256()
{
  std::ifstream in(kSourceDir + "/models/yolox_s.json");
  return nlohmann::json::parse(in).at("sha256").get<std::string>();
}

bool models_required()
{
  const char* name = "TIERCEL_REQUIRE_MODELS";
#ifdef _WIN32
  char value[8] = {};
  size_t len = 0;
  return getenv_s(&len, value, sizeof(value), name) == 0 && std::string(value) == "1";
#else
  const char* value = std::getenv(name);
  return value != nullptr && std::string(value) == "1";
#endif
}

void require_model()
{
  if (std::filesystem::is_regular_file(kModelPath))
  {
    return;
  }
  if (models_required())
  {
    FAIL("model missing: " << kModelPath << " (run cmake -P tools/fetch_models.cmake)");
  }
  SKIP("model missing: " << kModelPath << " (run cmake -P tools/fetch_models.cmake)");
}

tc::ModuleConfig config_with(const tc::ConfigMap& params)
{
  tc::ModuleConfig config;
  config.name = "detector";
  config.type = "person_yolox";
  config.params = params;
  return config;
}

tc::ModuleConfig model_config()
{
  return config_with({{"model_path", kModelPath}, {"sha256", manifest_sha256()}});
}

tc::Frame frame_of(const cv::Mat& img)
{
  tc::Frame frame;
  frame.img = img;
  return frame;
}

double iou(const cv::Rect& a, const cv::Rect& b)
{
  const double inter = (a & b).area();
  const double uni = static_cast<double>(a.area()) + b.area() - inter;
  return uni > 0 ? inter / uni : 0.0;
}

} // namespace

TEST_CASE("Unusable person detector parameters are refused with the reason", "[person_yolox][failure]")
{
  struct Case
  {
    tc::ConfigMap params;
    const char* message;
  };
  const std::vector<Case> cases{
      {{{"input_size", 100}}, "multiple of 32"},
      {{{"input_size", 0}}, "input_size must be a whole number"},
      {{{"input_size", 4096}}, "input_size must be a whole number"},
      {{{"input_size", 640.5}}, "input_size must be a whole number"},
      {{{"score_threshold", 0.0}}, "score_threshold"},
      {{{"score_threshold", 1.5}}, "score_threshold"},
      {{{"nms_threshold", 0}}, "nms_threshold"},
      {{{"nms_threshold", -0.2}}, "nms_threshold"},
      {{{"max_detections", 0}}, "max_detections"},
      {{{"max_detections", 2.5}}, "max_detections"},
      {{{"score_threshold", std::string("high")}}, "score_threshold' must be a number"},
      {{{"model_path", 3}}, "model_path must be a string"},
      {{{"sha256", std::string("abc")}}, "sha256 must be 64 hex characters"},
      {{{"sha256", std::string(64, 'g')}}, "sha256 must be 64 hex characters"},
      {{{"score_treshold", 0.5}}, "unknown parameter 'score_treshold'"},
  };
  for (const auto& c : cases)
  {
    INFO(c.message);
    REQUIRE_THROWS_AS(tc::make_person_yolox_detector(config_with(c.params)), std::invalid_argument);
    REQUIRE_THROWS_WITH(tc::make_person_yolox_detector(config_with(c.params)),
                        ContainsSubstring("person_yolox") && ContainsSubstring(c.message));
  }
}

TEST_CASE("A missing model file is named together with the way to fetch it", "[person_yolox][failure]")
{
  const tc::ModuleConfig config = config_with({{"model_path", std::string("no/such/model.onnx")}});
  REQUIRE_THROWS_AS(tc::make_person_yolox_detector(config), std::invalid_argument);
  REQUIRE_THROWS_WITH(tc::make_person_yolox_detector(config),
                      ContainsSubstring("no/such/model.onnx") && ContainsSubstring("fetch_models.cmake"));
}

TEST_CASE("A model file whose SHA-256 differs from the configured one is refused", "[person_yolox][failure]")
{
  // Checked before the file is loaded, so any file shows it
  const auto path = std::filesystem::temp_directory_path() / "tiercel_test_not_a_model.onnx";
  {
    std::ofstream out(path, std::ios::binary);
    out << "not a model";
  }
  const std::string wrong(64, '0');
  const tc::ModuleConfig config = config_with({{"model_path", path.string()}, {"sha256", wrong}});
  REQUIRE_THROWS_AS(tc::make_person_yolox_detector(config), std::invalid_argument);
  REQUIRE_THROWS_WITH(tc::make_person_yolox_detector(config), ContainsSubstring("SHA-256") &&
                                                                  ContainsSubstring(wrong) &&
                                                                  ContainsSubstring("fetch_models.cmake"));

  // Without a sha256 the same file gets as far as loading, and fails there with a message
  REQUIRE_THROWS_WITH(tc::make_person_yolox_detector(config_with({{"model_path", path.string()}})),
                      ContainsSubstring("cannot use model"));
  std::filesystem::remove(path);
}

TEST_CASE("Letterboxed boxes map back to frame pixels for a non-square frame", "[person_yolox]")
{
  using tc::person_yolox::letterbox_geometry;
  using tc::person_yolox::to_frame;

  SECTION("landscape: the frame fills the input width, padding below")
  {
    const cv::Size frame(1280, 720);
    const auto lb = letterbox_geometry(frame, 640);
    REQUIRE(lb.scale == 0.5);
    REQUIRE(lb.resized == cv::Size(640, 360));

    REQUIRE(to_frame(cv::Rect2d(100, 50, 200, 100), lb, frame) == cv::Rect(200, 100, 400, 200));
    // Reaching into the padding: clipped to the frame
    REQUIRE(to_frame(cv::Rect2d(600, 300, 100, 100), lb, frame) == cv::Rect(1200, 600, 80, 120));
    REQUIRE(to_frame(cv::Rect2d(-10, -10, 30, 30), lb, frame) == cv::Rect(0, 0, 40, 40));
    // Entirely in the padding: nothing
    REQUIRE(to_frame(cv::Rect2d(0, 400, 50, 50), lb, frame).empty());
  }

  SECTION("portrait: the frame fills the input height, padding on the right")
  {
    const cv::Size frame(480, 960);
    const auto lb = letterbox_geometry(frame, 640);
    REQUIRE(lb.scale == 640.0 / 960.0);
    REQUIRE(lb.resized == cv::Size(320, 640));
    REQUIRE(to_frame(cv::Rect2d(20, 40, 60, 120), lb, frame) == cv::Rect(30, 60, 90, 180));
    REQUIRE(to_frame(cv::Rect2d(400, 0, 100, 100), lb, frame).empty());
  }

  SECTION("a frame smaller than the input is scaled up")
  {
    const cv::Size frame(320, 160);
    const auto lb = letterbox_geometry(frame, 640);
    REQUIRE(lb.scale == 2.0);
    REQUIRE(lb.resized == cv::Size(640, 320));
    REQUIRE(to_frame(cv::Rect2d(64, 32, 128, 64), lb, frame) == cv::Rect(32, 16, 64, 32));
  }
}

TEST_CASE("Decoding keeps finite person scores only", "[person_yolox]")
{
  using tc::person_yolox::decode_person_rows;
  // input 64: grids 8x8 (stride 8), 4x4 (stride 16), 2x2 (stride 32) = 84 rows
  const int input = 64;
  cv::Mat rows = cv::Mat::zeros(84, 85, CV_32F);
  // First row of each grid: 0 (stride 8, 8x8), 64 (stride 16, 4x4), 80 (stride 32, 2x2)
  auto row = [&](int first, int cells, int gx, int gy) { return rows.ptr<float>(first + gy * cells + gx); };

  // A person on the stride-16 grid at cell (1, 2): centre (24, 40), 32 px square, score 0.72
  float* p = row(64, 4, 1, 2);
  p[0] = 0.5f;
  p[1] = 0.5f;
  p[2] = std::log(2.0f);
  p[3] = std::log(2.0f);
  p[4] = 0.9f;
  p[5] = 0.8f;
  // A confident car (class 1) is not a person
  float* car = row(0, 8, 3, 3);
  car[4] = 0.95f;
  car[6] = 0.95f;
  // A weak person below the threshold
  float* weak = row(0, 8, 5, 5);
  weak[4] = 0.5f;
  weak[5] = 0.5f;
  // Non-finite values and a size that overflows exp()
  row(80, 2, 0, 0)[4] = std::numeric_limits<float>::quiet_NaN();
  float* huge = row(80, 2, 1, 1);
  huge[2] = 1000.0f;
  huge[4] = 1.0f;
  huge[5] = 1.0f;
  // Out of range: objectness above 1 means the output is not what we think
  float* odd = row(64, 4, 3, 3);
  odd[4] = 3.0f;
  odd[5] = 1.0f;

  int rejected = 0;
  const auto out = decode_person_rows(rows, input, 0.4f, rejected);
  REQUIRE(rejected == 3);
  REQUIRE(out.size() == 1);
  REQUIRE(out[0].score == 0.9f * 0.8f);
  REQUIRE(std::abs(out[0].box.x - 8.0) < 1e-4);
  REQUIRE(std::abs(out[0].box.y - 24.0) < 1e-4);
  REQUIRE(std::abs(out[0].box.width - 32.0) < 1e-4);
  REQUIRE(std::abs(out[0].box.height - 32.0) < 1e-4);

  // An output that does not fit the input size is an error, not a silent misread
  REQUIRE_THROWS_AS(decode_person_rows(rows, 640, 0.4f, rejected), std::invalid_argument);
}

TEST_CASE("The model loads with the manifest's SHA-256 and reports its name", "[person_yolox][model]")
{
  require_model();
  const auto detector = tc::make_person_yolox_detector(model_config());
  REQUIRE(std::string(detector->name()) == "person_yolox");
}

TEST_CASE("detect_every runs the detector on one frame in N and needs a tracker", "[person_yolox][model]")
{
  require_model();
  const auto pipeline_config = [](tc::ConfigMap detector_params, bool with_tracker)
  {
    detector_params["model_path"] = kModelPath;
    tc::PipelineConfig config;
    config.modules.push_back(config_with(detector_params));
    if (with_tracker)
    {
      config.modules.push_back({"tracker", "bytetrack", {}});
    }
    return config;
  };

  SECTION("every third frame, and again from the first frame after a reset")
  {
    tc::Pipeline pipeline(pipeline_config({{"detect_every", 3}}, true));
    tc::Frame frame = frame_of(cv::Mat(480, 640, CV_8UC3, cv::Scalar::all(128)));
    std::string ran;
    for (int i = 0; i < 8; ++i)
    {
      frame.timestamp_s = i / 30.0;
      ran += pipeline.step(frame, tc::Telemetry{}, false).detector_ran ? 'D' : '-';
    }
    REQUIRE(ran == "D--D--D-");
    pipeline.reset();
    REQUIRE(pipeline.step(frame, tc::Telemetry{}, false).detector_ran);
  }

  SECTION("again on the first frame after a gap or a timestamp that does not increase")
  {
    // 1.01 s after the last frame: a gap is 1 s or more, and exactly 1 s would hang on rounding
    for (const double next_s : {2.0 + 4.0 / 30.0, 1.01 + 4.0 / 30.0, 1.0 / 30.0})
    {
      INFO("next frame at " << next_s << " s");
      tc::Pipeline pipeline(pipeline_config({{"detect_every", 3}}, true));
      tc::Frame frame = frame_of(cv::Mat(480, 640, CV_8UC3, cv::Scalar::all(128)));
      std::string ran;
      for (int i = 0; i < 5; ++i)
      {
        frame.timestamp_s = i / 30.0;
        ran += pipeline.step(frame, tc::Telemetry{}, false).detector_ran ? 'D' : '-';
      }
      REQUIRE(ran == "D--D-"); // on its own cadence the next frame would not be a detection frame
      frame.timestamp_s = next_s;
      REQUIRE(pipeline.step(frame, tc::Telemetry{}, false).detector_ran);
      // and the cadence counts from there
      frame.timestamp_s = next_s + 1.0 / 30.0;
      REQUIRE_FALSE(pipeline.step(frame, tc::Telemetry{}, false).detector_ran);
    }
  }

  SECTION("the default is every frame")
  {
    tc::Pipeline pipeline(pipeline_config({}, false));
    tc::Frame frame = frame_of(cv::Mat(480, 640, CV_8UC3, cv::Scalar::all(128)));
    for (int i = 0; i < 3; ++i)
    {
      frame.timestamp_s = i / 30.0;
      REQUIRE(pipeline.step(frame, tc::Telemetry{}, false).detector_ran);
    }
  }

  SECTION("refused without a tracker, and for values that are not a whole number from 1 to 30")
  {
    REQUIRE_THROWS_WITH(tc::Pipeline(pipeline_config({{"detect_every", 3}}, false)),
                        ContainsSubstring("needs a tracker"));
    for (double bad : {0.0, -1.0, 2.5, 31.0})
    {
      REQUIRE_THROWS_WITH(tc::Pipeline(pipeline_config({{"detect_every", bad}}, true)),
                          ContainsSubstring("detect_every"));
    }
  }
}

TEST_CASE("Blank, empty and non-colour frames give no detections", "[person_yolox][model]")
{
  require_model();
  const auto detector = tc::make_person_yolox_detector(model_config());
  REQUIRE(detector->detect(frame_of(cv::Mat(720, 1280, CV_8UC3, cv::Scalar::all(0)))).empty());
  REQUIRE(detector->detect(frame_of(cv::Mat(720, 1280, CV_8UC3, cv::Scalar::all(128)))).empty());
  REQUIRE(detector->detect(frame_of(cv::Mat(480, 640, CV_8UC3, cv::Scalar::all(255)))).empty());
  REQUIRE(detector->detect(frame_of(cv::Mat())).empty());
  REQUIRE(detector->detect(frame_of(cv::Mat(480, 640, CV_8UC1, cv::Scalar::all(128)))).empty());
}

TEST_CASE("People in the annotated stills are found at IoU 0.5", "[person_yolox][model]")
{
  require_model();

  struct Still
  {
    std::string image;
    std::vector<cv::Rect> people;
  };
  std::vector<Still> stills;
  std::ifstream truth(kPeopleDir + "/truth.jsonl");
  REQUIRE(truth.is_open());
  for (std::string line; std::getline(truth, line);)
  {
    if (line.empty())
    {
      continue;
    }
    const auto j = nlohmann::json::parse(line);
    Still s{j.at("image").get<std::string>(), {}};
    for (const auto& b : j.at("people"))
    {
      s.people.emplace_back(b.at(0).get<int>(), b.at(1).get<int>(), b.at(2).get<int>(), b.at(3).get<int>());
    }
    stills.push_back(std::move(s));
  }
  if (stills.size() < 4)
  {
    SKIP("fewer than 4 annotated stills in tests/data/people (see its README.md)");
  }

  const auto detector = tc::make_person_yolox_detector(model_config());
  int n_truth = 0;
  int n_detected = 0;
  int n_matched = 0;
  double total_ms = 0.0;
  for (const auto& s : stills)
  {
    const cv::Mat img = cv::imread(kPeopleDir + "/" + s.image, cv::IMREAD_COLOR);
    REQUIRE_FALSE(img.empty());

    const auto t0 = std::chrono::steady_clock::now();
    const auto dets = detector->detect(frame_of(img));
    const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - t0;
    const double ms = elapsed.count();
    total_ms += ms;

    for (const auto& d : dets)
    {
      CHECK(d.validity == tc::Validity::Fresh);
      CHECK(d.id == -1);
      CHECK(d.score >= 0.4f);
      CHECK((d.bbox & cv::Rect(0, 0, img.cols, img.rows)) == d.bbox);
    }

    // Greedy one-to-one matching, most confident detection first (detections come sorted)
    std::vector<bool> used(s.people.size(), false);
    int matched = 0;
    std::string matches;
    for (const auto& d : dets)
    {
      int best = -1;
      double best_iou = 0.5;
      for (size_t k = 0; k < s.people.size(); ++k)
      {
        const double v = iou(d.bbox, s.people[k]);
        if (!used[k] && v >= best_iou)
        {
          best = static_cast<int>(k);
          best_iou = v;
        }
      }
      if (best >= 0)
      {
        used[static_cast<size_t>(best)] = true;
        ++matched;
      }
      matches += cv::format(" (score %.2f, IoU %.2f)", d.score, best >= 0 ? best_iou : 0.0);
    }
    n_truth += static_cast<int>(s.people.size());
    n_detected += static_cast<int>(dets.size());
    n_matched += matched;
    std::cout << "[person_yolox] " << s.image << ": " << img.cols << "x" << img.rows << ", "
              << s.people.size() << " annotated, " << dets.size() << " detected, " << matched << " matched, "
              << ms << " ms;" << matches << "\n";
  }

  const double recall = static_cast<double>(n_matched) / n_truth;
  const double precision = n_detected > 0 ? static_cast<double>(n_matched) / n_detected : 0.0;
  std::cout << "[person_yolox] " << stills.size() << " stills: recall " << recall << " (" << n_matched << "/"
            << n_truth << "), precision " << precision << " (" << n_matched << "/" << n_detected << "), "
            << total_ms / static_cast<double>(stills.size()) << " ms per frame (not asserted)\n";

  // Measured 2026-11-30, Windows x64, MSVC RelWithDebInfo, OpenCV 4.11.0, CPU: recall 1.0
  // (11/11) and precision 1.0 (11/11); every detection scored 0.75 or more and overlapped
  // its person with IoU 0.80 or more; about 200 ms per frame on a loaded machine. Asserted
  // 0.85, which lets one of the eleven people be missed (0.91) or one extra box appear
  // (0.92), not two. Eleven people in seven easy stills: this catches a broken detector,
  // it does not measure how good the detector is.
  CHECK(recall >= 0.85);
  CHECK(precision >= 0.85);
}
