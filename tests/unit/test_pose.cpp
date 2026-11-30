#include "aeroforge/config.hpp"
#include "aeroforge/perception.hpp"
#include "aeroforge/sha256.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <set>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>
#include <sstream>
#include <string>
#include <vector>

// Declared again from src/perception/pose_dnn.cpp (no header: only this test uses them).
// Keep both sets of declarations identical.
namespace af
{
using PosePoints = std::array<cv::Point3f, kBodyKeypoints>;
namespace pose_detail
{
using CropModel = std::function<PosePoints(const cv::Mat& crop)>;
cv::Matx23d frame_to_crop(const cv::Rect& box, cv::Size input_size);
PosePoints decode_simcc(const cv::Mat& simcc_x, const cv::Mat& simcc_y, double split_ratio);
std::unique_ptr<IPerceptionModule> make_pose_module_with_model(const ModuleConfig& config,
                                                               cv::Size input_size, CropModel model);
} // namespace pose_detail
} // namespace af

using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;

namespace
{

const cv::Size kInput(192, 256); // RTMPose input, W x H

af::ModuleConfig pose_config(af::ConfigMap params = {})
{
  af::ModuleConfig config;
  config.name = "pose";
  config.type = "pose_rtmpose";
  config.params = std::move(params);
  return config;
}

af::Frame frame_of(int width, int height)
{
  af::Frame frame;
  frame.img = cv::Mat(height, width, CV_8UC3, cv::Scalar(30, 30, 30));
  return frame;
}

af::Detection person(int id, cv::Rect box, af::Validity validity = af::Validity::Fresh)
{
  af::Detection det;
  det.id = id;
  det.bbox = box;
  det.centroid = cv::Point2f(box.x + box.width / 2.0f, box.y + box.height / 2.0f);
  det.validity = validity;
  return det;
}

// `count` people in a row, ids first_id upwards, 60 wide and 160 or more tall (each a little
// taller than the one before). They fit a 1000 x 400 frame up to 13 people.
std::vector<af::Detection> crowd(int count, int first_id = 1)
{
  std::vector<af::Detection> people;
  for (int i = 0; i < count; ++i)
  {
    people.push_back(person(first_id + i, {10 + i * 70, 20, 60, 160 + 3 * i}));
  }
  return people;
}

// The track ids that have an entry in the output, and the ones whose entry is Fresh
std::set<int> ids_in(const af::PerceptionOutput& out)
{
  std::set<int> ids;
  for (const auto& entry : out.keypoints)
  {
    ids.insert(entry.first);
  }
  return ids;
}

std::set<int> fresh_in(const af::PerceptionOutput& out)
{
  std::set<int> ids;
  for (const auto& entry : out.keypoints)
  {
    if (entry.second.validity == af::Validity::Fresh)
    {
      ids.insert(entry.first);
    }
  }
  return ids;
}

// Everything spdlog's default logger writes while this object lives
class LogCapture
{
public:
  LogCapture() : previous_(spdlog::default_logger())
  {
    spdlog::set_default_logger(
        std::make_shared<spdlog::logger>("capture", std::make_shared<spdlog::sinks::ostream_sink_mt>(text_)));
  }
  ~LogCapture() { spdlog::set_default_logger(previous_); }
  LogCapture(const LogCapture&) = delete;
  LogCapture& operator=(const LogCapture&) = delete;

  int lines_containing(const std::string& what) const
  {
    std::istringstream in(text_.str());
    std::string line;
    int found = 0;
    while (std::getline(in, line))
    {
      found += line.find(what) != std::string::npos ? 1 : 0;
    }
    return found;
  }

private:
  std::ostringstream text_;
  std::shared_ptr<spdlog::logger> previous_;
};

// A stand-in for the network: counts its runs and returns the same keypoints every time
struct FakeModel
{
  int runs{0};
  float confidence{0.9f};
  float x{96.0f};
  std::vector<cv::Size> crop_sizes;

  af::pose_detail::CropModel callable()
  {
    return [this](const cv::Mat& crop)
    {
      ++runs;
      crop_sizes.push_back(crop.size());
      af::PosePoints points{};
      for (auto& p : points)
      {
        p = cv::Point3f(x, 128.0f, confidence);
      }
      return points;
    };
  }
};

bool env_is_one(const char* name)
{
#ifdef _WIN32
  char* value = nullptr;
  size_t length = 0;
  if (_dupenv_s(&value, &length, name) != 0 || value == nullptr)
  {
    return false;
  }
  const bool one = std::string(value) == "1";
  std::free(value);
  return one;
#else
  const char* value = std::getenv(name);
  return value != nullptr && std::string(value) == "1";
#endif
}

std::string source_path(const std::string& relative)
{
  return (fs::path(AF_SOURCE_DIR) / relative).string();
}

struct Truth
{
  std::string image;
  cv::Rect box;
  std::map<int, cv::Point2f> points; // COCO index to pixel
};

std::string truth_path()
{
  return source_path("tests/data/pose/truth.jsonl");
}

std::vector<Truth> read_truth()
{
  std::vector<Truth> truth;
  std::ifstream in(truth_path());
  std::string line;
  while (std::getline(in, line))
  {
    if (line.empty())
    {
      continue;
    }
    const auto j = nlohmann::json::parse(line);
    Truth t;
    t.image = j.at("image").get<std::string>();
    const auto& b = j.at("box");
    t.box = cv::Rect(b[0].get<int>(), b[1].get<int>(), b[2].get<int>(), b[3].get<int>());
    for (const auto& [key, value] : j.at("points").items())
    {
      t.points[std::stoi(key)] = cv::Point2f(value[0].get<float>(), value[1].get<float>());
    }
    truth.push_back(t);
  }
  return truth;
}

struct StillsResult
{
  int images{0};
  int fresh{0};
  int correct_02{0}; // within 0.2 x the box's larger side
  int correct_01{0}; // within 0.1 x the box's larger side
  int total{0};
  double ms_per_person{0.0};
};

// Runs the module on every annotated still, one tracked person per image with the annotated
// box. Prints per-image errors.
StillsResult run_stills(af::IPerceptionModule& module, const char* label)
{
  StillsResult r;
  double total_ms = 0.0;
  for (const auto& t : read_truth())
  {
    af::Frame frame;
    frame.img = cv::imread(source_path("tests/data/pose/" + t.image), cv::IMREAD_COLOR);
    REQUIRE_FALSE(frame.img.empty());
    af::PerceptionOutput out;
    const auto start = std::chrono::steady_clock::now();
    module.update(frame, {person(1, t.box)}, out);
    total_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    REQUIRE(out.keypoints.count(1) == 1);
    const af::Keypoints& kp = out.keypoints.at(1);

    ++r.images;
    r.fresh += kp.validity == af::Validity::Fresh ? 1 : 0;
    const double scale = std::max(t.box.width, t.box.height);
    double mean_z = 0.0;
    for (const auto& p : kp.points)
    {
      mean_z += p.z / static_cast<double>(af::kBodyKeypoints);
    }
    std::cout << "  [" << label << "] " << t.image
              << (kp.validity == af::Validity::Fresh ? " fresh" : " NOT fresh") << ", mean confidence "
              << std::round(mean_z * 100.0) / 100.0 << ", error / box side:";
    for (const auto& [index, truth_point] : t.points)
    {
      const cv::Point3f& p = kp.points[static_cast<size_t>(index)];
      const double error = std::hypot(p.x - truth_point.x, p.y - truth_point.y) / scale;
      std::cout << " " << index << "=" << std::round(error * 1000.0) / 1000.0;
      ++r.total;
      r.correct_02 += error <= 0.2 ? 1 : 0;
      r.correct_01 += error <= 0.1 ? 1 : 0;
    }
    std::cout << "\n";
  }
  r.ms_per_person = r.images ? total_ms / r.images : 0.0;
  std::cout << "  [" << label << "] " << r.images << " images, " << r.fresh << " fresh, arm PCK@0.2 "
            << r.correct_02 << "/" << r.total << ", PCK@0.1 " << r.correct_01 << "/" << r.total << ", "
            << r.ms_per_person << " ms per person\n";
  return r;
}

// Skips the calling test when the model file is absent. With AEROFORGE_REQUIRE_MODELS=1 a
// model that tools/fetch_models.cmake fetches (has a manifest) must be present instead.
#define REQUIRE_MODEL_OR_SKIP(path, has_manifest)                                                            \
  do                                                                                                         \
  {                                                                                                          \
    if (!fs::is_regular_file(path))                                                                          \
    {                                                                                                        \
      if ((has_manifest) && env_is_one("AEROFORGE_REQUIRE_MODELS"))                                          \
      {                                                                                                      \
        FAIL("model " << (path) << " is missing; run cmake -P tools/fetch_models.cmake");                    \
      }                                                                                                      \
      SKIP("model " << (path) << " is not present (see models/README.md)");                                  \
    }                                                                                                        \
  } while (false)

constexpr int kMinStills = 4;

// Skips the calling test when there are fewer than kMinStills annotated stills (a missing
// truth file counts as none). With AEROFORGE_REQUIRE_MODELS=1 (set for these tests by ctest,
// see tests/unit/CMakeLists.txt) it fails instead: an accuracy test whose data went missing
// must not pass by not running.
#define REQUIRE_STILLS_OR_SKIP()                                                                             \
  do                                                                                                         \
  {                                                                                                          \
    const int stills_found = static_cast<int>(read_truth().size());                                          \
    if (stills_found < kMinStills)                                                                           \
    {                                                                                                        \
      const std::string why =                                                                                \
          (fs::is_regular_file(truth_path()) ? "only " + std::to_string(stills_found) + " annotated stills"  \
                                             : "the truth file is missing") +                                \
          " (" + truth_path() + "); at least " + std::to_string(kMinStills) + " are needed";                 \
      if (env_is_one("AEROFORGE_REQUIRE_MODELS"))                                                            \
      {                                                                                                      \
        FAIL(why);                                                                                           \
      }                                                                                                      \
      SKIP(why);                                                                                             \
    }                                                                                                        \
  } while (false)

} // namespace

// ── Configuration ─────────────────────────────────────────────────────────

TEST_CASE("Pose parameters are checked when the module is built", "[pose][config]")
{
  using P = af::ConfigMap;
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"model", std::string("openpose")}})),
                      ContainsSubstring("model") && ContainsSubstring("rtmpose") &&
                          ContainsSubstring("mediapipe_pose"));
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"max_poeple", 2}})),
                      ContainsSubstring("unknown parameter 'max_poeple'"));
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"max_people", 0}})),
                      ContainsSubstring("max_people"));
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"max_people", 1.5}})),
                      ContainsSubstring("max_people"));
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"min_box_px", -1}})),
                      ContainsSubstring("min_box_px"));
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"min_mean_confidence", 1.5}})),
                      ContainsSubstring("min_mean_confidence"));
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"model_path", 3}})),
                      ContainsSubstring("model_path") && ContainsSubstring("string"));
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(P{{"model_path", std::string("no/such/model.onnx")}})),
                      ContainsSubstring("no/such/model.onnx") && ContainsSubstring("not found"));

  // The injected-model factory reads the same settings
  REQUIRE_THROWS_WITH(af::pose_detail::make_pose_module_with_model(pose_config(P{{"max_people", -2}}), kInput,
                                                                   FakeModel{}.callable()),
                      ContainsSubstring("max_people"));
}

TEST_CASE("A model file whose SHA-256 does not match is refused before it is loaded",
          "[pose][config][safety]")
{
  const fs::path dir = fs::temp_directory_path() / "aeroforge_tests" / "pose";
  fs::create_directories(dir);
  const std::string path = (dir / "not_a_model.onnx").string();
  {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out << "not a model";
  }
  const std::string actual = af::sha256_file(path);
  const std::string wrong(64, '0');

  af::ConfigMap params{{"model_path", path}, {"sha256", wrong}};
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(params)),
                      ContainsSubstring("does not match") && ContainsSubstring(actual));

  params["sha256"] = std::string("abc");
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(params)), ContainsSubstring("64 hexadecimal"));

  // With the right hash the check passes and loading is what fails (the file is not a network)
  params["sha256"] = actual;
  REQUIRE_THROWS_WITH(af::make_pose_module(pose_config(params)),
                      ContainsSubstring("cannot load model") || ContainsSubstring("does not run"));
}

// ── Which tracks are run ──────────────────────────────────────────────────

TEST_CASE("A box shorter than min_box_px is Invalid and the model is not run", "[pose]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"min_box_px", 80}}), kInput,
                                                           model.callable());
  af::PerceptionOutput out;
  pose->update(frame_of(640, 480), {person(3, {100, 100, 40, 79}), person(4, {300, 100, 40, 80})}, out);
  REQUIRE(out.keypoints.at(3).validity == af::Validity::Invalid);
  REQUIRE(out.keypoints.at(4).validity == af::Validity::Fresh);
  REQUIRE(model.runs == 1);

  SECTION("only the part of the box inside the frame counts")
  {
    af::PerceptionOutput clipped;
    pose->update(frame_of(640, 480), {person(5, {300, 420, 40, 120})}, clipped); // 60 px inside
    REQUIRE(clipped.keypoints.at(5).validity == af::Validity::Invalid);
    REQUIRE(model.runs == 1);
  }
}

TEST_CASE("A track that is only predicted is Unavailable and the model is not run", "[pose]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config(), kInput, model.callable());
  af::PerceptionOutput out;
  pose->update(frame_of(640, 480),
               {person(1, {100, 50, 100, 300}, af::Validity::Predicted),
                person(2, {300, 50, 100, 300}, af::Validity::Stale)},
               out);
  REQUIRE(out.keypoints.at(1).validity == af::Validity::Unavailable);
  REQUIRE(out.keypoints.at(2).validity == af::Validity::Unavailable);
  REQUIRE(model.runs == 0);
}

TEST_CASE("Detections without a track id are ignored", "[pose]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config(), kInput, model.callable());
  af::PerceptionOutput out;
  pose->update(frame_of(640, 480), {person(-1, {100, 50, 100, 300}), person(-7, {300, 50, 100, 300})}, out);
  REQUIRE(out.keypoints.empty());
  REQUIRE(model.runs == 0);
}

TEST_CASE("At most max_people are run and the people left out get no entry", "[pose]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", 2}}), kInput,
                                                           model.callable());
  af::PerceptionOutput out;
  pose->update(frame_of(800, 600),
               {person(1, {10, 10, 70, 150}), person(2, {100, 10, 120, 400}), person(3, {300, 10, 90, 300}),
                person(4, {500, 10, 60, 100}, af::Validity::Predicted)},
               out);
  REQUIRE(model.runs == 2);
  REQUIRE(fresh_in(out).size() == 2);
  REQUIRE(out.keypoints.at(4).validity == af::Validity::Unavailable); // not measured: has its entry
  REQUIRE(out.keypoints.size() == 3);                                 // one of 1, 2, 3 has no entry
  for (const auto& size : model.crop_sizes)
  {
    REQUIRE(size == kInput);
  }
}

TEST_CASE("The owner is run on every frame, even behind more people than max_people",
          "[pose][owner][rotation]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", 3}}), kInput,
                                                           model.callable());
  // Three large boxes (near) and a small one (far): the far one is the owner
  const std::vector<af::Detection> tracked = {person(1, {10, 20, 120, 400}), person(2, {200, 20, 120, 380}),
                                              person(3, {400, 20, 120, 360}), person(9, {700, 20, 40, 100})};

  SECTION("it counts towards max_people, so two of the others are run")
  {
    for (int frame = 0; frame < 6; ++frame)
    {
      af::PerceptionOutput out;
      out.owner_id = 9;
      pose->update(frame_of(1000, 600), tracked, out);
      REQUIRE(out.keypoints.at(9).validity == af::Validity::Fresh);
      REQUIRE(out.keypoints.size() == 3);
    }
    REQUIRE(model.runs == 18);
  }

  SECTION("without an owner the far person is left out like anyone else")
  {
    af::PerceptionOutput out;
    pose->update(frame_of(1000, 600), tracked, out);
    REQUIRE(out.keypoints.size() == 3);
    REQUIRE(model.runs == 3);
  }
}

TEST_CASE("The owner is only given a slot when it can be run", "[pose][owner][rotation]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", 3}}), kInput,
                                                           model.callable());
  std::vector<af::Detection> tracked = crowd(5);

  SECTION("an owner that was only predicted is Unavailable and uses no slot")
  {
    tracked.push_back(person(9, {700, 20, 40, 100}, af::Validity::Predicted));
    af::PerceptionOutput out;
    out.owner_id = 9;
    pose->update(frame_of(1000, 600), tracked, out);
    REQUIRE(out.keypoints.at(9).validity == af::Validity::Unavailable);
    REQUIRE(fresh_in(out).size() == 3);
    REQUIRE(model.runs == 3);
  }

  SECTION("an owner whose box is too short is Invalid and uses no slot")
  {
    tracked.push_back(person(9, {700, 20, 20, 30}));
    af::PerceptionOutput out;
    out.owner_id = 9;
    pose->update(frame_of(1000, 600), tracked, out);
    REQUIRE(out.keypoints.at(9).validity == af::Validity::Invalid);
    REQUIRE(fresh_in(out).size() == 3);
    REQUIRE(model.runs == 3);
  }

  SECTION("an owner id that is not among the tracks changes nothing")
  {
    af::PerceptionOutput out;
    out.owner_id = 77;
    pose->update(frame_of(1000, 600), tracked, out);
    REQUIRE(fresh_in(out).size() == 3);
    REQUIRE(out.keypoints.count(77) == 0);
    REQUIRE(model.runs == 3);
  }

  SECTION("with max_people 1 the owner takes the only slot")
  {
    auto single = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", 1}}), kInput,
                                                               model.callable());
    af::PerceptionOutput out;
    out.owner_id = 4;
    single->update(frame_of(1000, 600), tracked, out);
    REQUIRE(ids_in(out) == std::set<int>{4});
  }
}

TEST_CASE("With more people than slots, everyone is run in turn", "[pose][rotation]")
{
  struct Case
  {
    int people;
    int slots;
    bool with_owner; // the first person is the owner
  };
  for (const Case c : {Case{7, 3, false}, Case{5, 2, false}, Case{4, 3, false}, Case{10, 1, false},
                       Case{3, 3, false}, Case{9, 4, false}, Case{8, 3, true}, Case{6, 2, true}})
  {
    DYNAMIC_SECTION(c.people << " people, max_people " << c.slots
                             << (c.with_owner ? ", one is the owner" : ""))
    {
      FakeModel model;
      auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", c.slots}}), kInput,
                                                               model.callable());
      // Everyone but the owner shares the slots the owner leaves. They are all served within
      // ceil(others / slots left) frames.
      const int others = c.with_owner ? c.people - 1 : c.people;
      const int open_slots = c.with_owner ? c.slots - 1 : c.slots;
      const int window = (others + open_slots - 1) / open_slots;
      const size_t per_frame = static_cast<size_t>(std::min(c.people, c.slots));

      std::vector<std::set<int>> served;
      for (int frame = 0; frame < 4 * window + 3; ++frame)
      {
        af::PerceptionOutput out;
        if (c.with_owner)
        {
          out.owner_id = 1;
        }
        pose->update(frame_of(1000, 400), crowd(c.people), out);
        REQUIRE(out.keypoints.size() == per_frame); // the rest have no entry at all
        REQUIRE(fresh_in(out) == ids_in(out));
        if (c.with_owner)
        {
          REQUIRE(out.keypoints.count(1) == 1);
        }
        served.push_back(ids_in(out));
      }
      for (size_t start = 0; start + static_cast<size_t>(window) <= served.size(); ++start)
      {
        std::set<int> seen;
        for (size_t k = start; k < start + static_cast<size_t>(window); ++k)
        {
          seen.insert(served[k].begin(), served[k].end());
        }
        INFO("frames " << start << " to " << start + static_cast<size_t>(window) - 1);
        REQUIRE(seen.size() == static_cast<size_t>(c.people));
      }
    }
  }
}

TEST_CASE("A person who stays is not starved by people who come and go", "[pose][rotation]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", 2}}), kInput,
                                                           model.callable());
  // Three people stay (small boxes). Every frame a new, larger person appears for that frame only.
  std::vector<int> last_run(4, -1);
  for (int frame = 0; frame < 30; ++frame)
  {
    const std::vector<af::Detection> tracked = {person(1, {10, 20, 60, 160}), person(2, {100, 20, 60, 160}),
                                                person(3, {200, 20, 60, 160}),
                                                person(100 + frame, {400, 20, 120, 380})};
    af::PerceptionOutput out;
    pose->update(frame_of(1000, 600), tracked, out);
    const std::set<int> run = fresh_in(out);
    for (int id = 1; id <= 3; ++id)
    {
      if (run.count(id) == 1)
      {
        last_run[static_cast<size_t>(id)] = frame;
      }
      INFO("person " << id << " at frame " << frame);
      REQUIRE(frame - last_run[static_cast<size_t>(id)] <= 3);
    }
  }
}

TEST_CASE("Leaving people out because of max_people is logged once per run", "[pose][rotation][log]")
{
  SECTION("when people are left out: once, at warning level, however many frames")
  {
    LogCapture log;
    FakeModel model;
    auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", 2}}), kInput,
                                                             model.callable());
    for (int frame = 0; frame < 10; ++frame)
    {
      af::PerceptionOutput out;
      pose->update(frame_of(1000, 400), crowd(5), out);
    }
    pose->reset(); // a tracking reset in the middle of the run does not make it say so again
    for (int frame = 0; frame < 10; ++frame)
    {
      af::PerceptionOutput out;
      pose->update(frame_of(1000, 400), crowd(5), out);
    }
    REQUIRE(log.lines_containing("max_people") == 1);
    REQUIRE(log.lines_containing("[warning]") == 1);
  }

  SECTION("when everyone fits: not at all")
  {
    LogCapture log;
    FakeModel model;
    auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"max_people", 5}}), kInput,
                                                             model.callable());
    for (int frame = 0; frame < 10; ++frame)
    {
      af::PerceptionOutput out;
      pose->update(frame_of(1000, 400), crowd(5), out);
    }
    REQUIRE(log.lines_containing("max_people") == 0);
  }
}

TEST_CASE("Low mean confidence or a non-finite value gives Invalid", "[pose]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config({{"min_mean_confidence", 0.5}}),
                                                           kInput, model.callable());
  const auto run = [&]()
  {
    af::PerceptionOutput out;
    pose->update(frame_of(640, 480), {person(1, {100, 50, 100, 300})}, out);
    return out.keypoints.at(1);
  };

  model.confidence = 0.5f;
  REQUIRE(run().validity == af::Validity::Fresh);
  model.confidence = 0.49f;
  REQUIRE(run().validity == af::Validity::Invalid);
  model.confidence = 3.0f; // raw scores above 1 are clamped
  REQUIRE(run().points[0].z == 1.0f);
  model.confidence = 0.9f;
  model.x = std::numeric_limits<float>::quiet_NaN();
  REQUIRE(run().validity == af::Validity::Invalid);
  model.x = std::numeric_limits<float>::infinity();
  REQUIRE(run().validity == af::Validity::Invalid);
}

TEST_CASE("Empty or non-colour frames produce nothing", "[pose]")
{
  FakeModel model;
  auto pose = af::pose_detail::make_pose_module_with_model(pose_config(), kInput, model.callable());
  const std::vector<af::Detection> tracked = {person(1, {100, 50, 100, 300})};

  af::PerceptionOutput out;
  pose->update(af::Frame{}, tracked, out);
  REQUIRE(out.keypoints.empty());

  af::Frame grey;
  grey.img = cv::Mat(480, 640, CV_8UC1, cv::Scalar(0));
  pose->update(grey, tracked, out);
  REQUIRE(out.keypoints.empty());
  REQUIRE(model.runs == 0);
  REQUIRE(std::string(pose->name()) == "pose_rtmpose");
}

// ── Crop geometry ─────────────────────────────────────────────────────────

TEST_CASE("The crop keeps the model's aspect ratio and pads the box by 25 percent", "[pose][geometry]")
{
  // Tall box (narrower than 192:256): the width grows. Wide box: the height grows.
  for (const cv::Rect box : {cv::Rect(100, 50, 60, 300), cv::Rect(40, 200, 400, 100)})
  {
    const cv::Matx23d m = af::pose_detail::frame_to_crop(box, kInput);
    REQUIRE(m(0, 0) == Catch::Approx(m(1, 1))); // same scale on both axes: no stretching
    REQUIRE(m(0, 1) == 0.0);
    REQUIRE(m(1, 0) == 0.0);
    const cv::Point2d centre(box.x + box.width / 2.0, box.y + box.height / 2.0);
    REQUIRE(m(0, 0) * centre.x + m(0, 2) == Catch::Approx(kInput.width / 2.0));
    REQUIRE(m(1, 1) * centre.y + m(1, 2) == Catch::Approx(kInput.height / 2.0));
    // The enlarged box fills the input along its limiting side and fits along the other
    const double fill_w = m(0, 0) * box.width * 1.25 / kInput.width;
    const double fill_h = m(1, 1) * box.height * 1.25 / kInput.height;
    REQUIRE(std::max(fill_w, fill_h) == Catch::Approx(1.0));
    REQUIRE(std::min(fill_w, fill_h) <= 1.0);
  }
}

TEST_CASE("Keypoints found in the crop are mapped back to the frame", "[pose][geometry]")
{
  // The fake model returns, for every keypoint, the brightest pixel of the crop it is given.
  // A single bright dot drawn in the frame must come back at its own frame position.
  const auto brightest = [](const cv::Mat& crop)
  {
    cv::Mat grey;
    cv::cvtColor(crop, grey, cv::COLOR_BGR2GRAY);
    cv::Point at;
    cv::minMaxLoc(grey, nullptr, nullptr, nullptr, &at);
    af::PosePoints points{};
    for (auto& p : points)
    {
      p = cv::Point3f(static_cast<float>(at.x), static_cast<float>(at.y), 1.0f);
    }
    return points;
  };
  auto pose =
      af::pose_detail::make_pose_module_with_model(pose_config({{"min_box_px", 10}}), kInput, brightest);

  struct Case
  {
    cv::Rect box;
    cv::Point dot;
  };
  // Inside the frame, partly off the left edge, partly off the bottom, and a wide box
  for (const Case c : {Case{{200, 100, 100, 250}, {240, 180}}, Case{{-60, 100, 120, 260}, {20, 300}},
                       Case{{400, 300, 90, 260}, {450, 470}}, Case{{100, 50, 300, 120}, {350, 90}}})
  {
    af::Frame frame = frame_of(640, 480);
    cv::circle(frame.img, c.dot, 2, cv::Scalar(255, 255, 255), cv::FILLED);
    af::PerceptionOutput out;
    pose->update(frame, {person(9, c.box)}, out);
    const af::Keypoints& kp = out.keypoints.at(9);
    REQUIRE(kp.validity == af::Validity::Fresh);
    // One crop pixel is at most 1 / scale frame pixels; allow two of them
    const cv::Matx23d m = af::pose_detail::frame_to_crop(c.box, kInput);
    const double tolerance = 2.0 / m(0, 0);
    CAPTURE(c.box, c.dot, kp.points[0].x, kp.points[0].y);
    REQUIRE(std::abs(kp.points[0].x - c.dot.x) <= tolerance);
    REQUIRE(std::abs(kp.points[0].y - c.dot.y) <= tolerance);
  }
}

TEST_CASE("SimCC outputs decode to argmax over the split ratio, scored by the smaller maximum",
          "[pose][decode]")
{
  const int sx[] = {1, 17, 384};
  const int sy[] = {1, 17, 512};
  cv::Mat simcc_x(3, sx, CV_32F, cv::Scalar(-1.0f));
  cv::Mat simcc_y(3, sy, CV_32F, cv::Scalar(-1.0f));
  for (int k = 0; k < 17; ++k)
  {
    simcc_x.at<float>(0, k, 10 * k + 1) = 0.25f + 0.01f * static_cast<float>(k);
    simcc_y.at<float>(0, k, 20 * k + 3) = 0.6f;
  }
  const af::PosePoints points = af::pose_detail::decode_simcc(simcc_x, simcc_y, 2.0);
  for (size_t k = 0; k < points.size(); ++k)
  {
    REQUIRE(points[k].x == Catch::Approx((10.0 * static_cast<double>(k) + 1.0) / 2.0));
    REQUIRE(points[k].y == Catch::Approx((20.0 * static_cast<double>(k) + 3.0) / 2.0));
    REQUIRE(points[k].z == Catch::Approx(0.25 + 0.01 * static_cast<double>(k)));
  }

  const int wrong[] = {1, 16, 384};
  REQUIRE_THROWS(af::pose_detail::decode_simcc(cv::Mat(3, wrong, CV_32F), simcc_y, 2.0));
}

// ── Real models on annotated stills ───────────────────────────────────────
//
// PCK here: an arm keypoint (COCO 5-10) is correct when it is within 0.2 x the larger side of
// the annotated person box. Not the torso-based PCK: the hips were not annotated. The points
// were placed by hand (tests/data/pose/README.md), so they carry a few pixels of error.
//
// At 0.2 x box side that tolerance is loose: a left/right swap of an arm can stay inside it.
// PCK@0.1 is asserted as well, which a swap would fail.
//
// Measured 2026-11-30 on 7 stills (42 arm points), RelWithDebInfo build, OpenCV 4.11 cv::dnn
// on the CPU (Intel Core i5-11600K), both models:
//   PCK@0.2 42/42, PCK@0.1 42/42, all 7 people Fresh; largest error 0.054 x box side
//   (RTMPose-t) and 0.065 (MediaPipe). About 10 ms (RTMPose-t) and 13 ms (MediaPipe) per person.
// Asserted with a margin: PCK@0.2 >= 95 %, PCK@0.1 >= 85 %, every person Fresh. Time is
// printed, not asserted.
static void require_measured_accuracy(const StillsResult& r)
{
  REQUIRE(r.total == 6 * r.images);
  REQUIRE(r.fresh == r.images);
  REQUIRE(r.correct_02 * 100 >= 95 * r.total);
  REQUIRE(r.correct_01 * 100 >= 85 * r.total);
}

TEST_CASE("RTMPose finds the arm keypoints on annotated stills", "[pose][model][rtmpose]")
{
  const std::string path =
      source_path("models/rtmpose-t_simcc-body7_pt-body7_420e-256x192-026a1439_20230504.onnx");
  REQUIRE_MODEL_OR_SKIP(path, false); // no manifest: the model ships only in a zip archive
  REQUIRE_STILLS_OR_SKIP();

  auto pose = af::make_pose_module(pose_config({{"model", std::string("rtmpose")}, {"model_path", path}}));
  require_measured_accuracy(run_stills(*pose, "rtmpose-t"));
}

TEST_CASE("MediaPipe pose finds the arm keypoints on annotated stills", "[pose][model][mediapipe]")
{
  const std::string path = source_path("models/pose_estimation_mediapipe_2023mar.onnx");
  REQUIRE_MODEL_OR_SKIP(path, true);
  REQUIRE_STILLS_OR_SKIP();

  auto pose =
      af::make_pose_module(pose_config({{"model", std::string("mediapipe_pose")}, {"model_path", path}}));
  require_measured_accuracy(run_stills(*pose, "mediapipe"));
}
