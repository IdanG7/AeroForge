// B9.6: what the headless teaching runs and the scored run left behind (the runs themselves are
// ctest tests of the application, see CMakeLists.txt; this checks their files).
//
// 1. The file `tiercel-track --teach` wrote holds, for each gesture, exactly what a TeachSession
//    makes of the same frames. The twin is driven here by hand, from the frames the log holds
//    and the schedule of the design (section 3.2) written out as numbers: the owner is first
//    seen on frame 0, so the lead ends at 2 s, and demonstration k is captured from
//    5 + 7k s to 7 + 7k s. Only `created_utc`, the time of the wall clock, may differ.
// 2. The scored run read that file and its report says what the evaluator measured on the
//    generated windows.

#include "tiercel/config.hpp"
#include "tiercel/perception.hpp"
#include "tiercel/taught_gestures.hpp"

#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace tt = tc::taught;

namespace
{

constexpr double kFps = 30.0;

// The setup the teaching run recorded: the pose model of a replayed log, not mirrored (a file)
tt::Setup replay_setup()
{
  tt::Setup s;
  s.pose_model = "keypoint_replay";
  s.input_mirrored = false;
  s.frame_interval_s = 0.0;
  return s;
}

std::vector<tc::PerceptionOutput> frames_of(const std::string& log_path)
{
  tc::ModuleConfig config;
  config.name = "keypoints";
  config.type = "keypoint_replay";
  config.params.insert_or_assign("path", log_path);
  const std::unique_ptr<tc::IPerceptionModule> replay = tc::make_keypoint_replay_module(config);

  std::vector<tc::PerceptionOutput> frames;
  tc::Frame frame;
  for (uint64_t i = 0;; ++i)
  {
    tc::PerceptionOutput out;
    replay->update(frame, {}, out);
    if (out.keypoints.empty() && i > 0)
    {
      break; // past the end of the log: nothing is replayed any more
    }
    frames.push_back(std::move(out));
  }
  return frames;
}

// The session the app's schedule amounts to, driven by hand
tt::TeachReport teach_by_hand(const std::string& name, const std::string& log_path,
                              const tt::TaughtFile& existing)
{
  const std::vector<tc::PerceptionOutput> frames = frames_of(log_path);
  REQUIRE(frames.size() >= 1200);
  tt::TeachSession session(name, replay_setup(), existing);
  for (int k = 0; k < 5; ++k)
  {
    const size_t first = static_cast<size_t>((5 + 7 * k) * 30);
    const size_t end = static_cast<size_t>((7 + 7 * k) * 30);
    session.start_demonstration(static_cast<double>(5 + 7 * k));
    for (size_t i = first; i < end; ++i)
    {
      session.add(static_cast<double>(i) / kFps, frames[i]);
    }
    session.end_demonstration(static_cast<double>(7 + 7 * k));
  }
  return session.report();
}

const tt::TaughtGesture& gesture_named(const tt::TaughtFile& file, const std::string& name)
{
  for (const tt::TaughtGesture& g : file.gestures)
  {
    if (g.name == name)
    {
      return g;
    }
  }
  throw std::runtime_error("no gesture '" + name + "' in the file");
}

// Everything but the time the gesture was made
void check_same(const tt::TaughtGesture& got, const tt::TaughtGesture& twin)
{
  CHECK(got.name == twin.name);
  CHECK(got.setup.pose_model == twin.setup.pose_model);
  CHECK(got.setup.input_mirrored == twin.setup.input_mirrored);
  CHECK(got.setup.frame_interval_s == twin.setup.frame_interval_s);
  CHECK(got.centre == twin.centre);
  CHECK(got.tolerance == twin.tolerance);
  REQUIRE(got.demonstrations.size() == twin.demonstrations.size());
  for (size_t i = 0; i < twin.demonstrations.size(); ++i)
  {
    INFO("demonstration " << i);
    CHECK(got.demonstrations[i].frames == twin.demonstrations[i].frames);
    CHECK(got.demonstrations[i].median == twin.demonstrations[i].median);
    CHECK(got.demonstrations[i].jitter == twin.demonstrations[i].jitter);
  }
}

} // namespace

TEST_CASE("Headless teaching writes what a TeachSession makes of the same frames", "[taught][headless]")
{
  const tt::TaughtFile file = tt::load_taught_file(TC_TAUGHT_FILE, replay_setup());
  REQUIRE(file.gestures.size() == 2);

  // wing_up_left was taught first, into an empty file, so the twin has nothing before it
  const tt::TeachReport wing = teach_by_hand("wing_up_left", TC_TEACH_LOG_WING, {});
  REQUIRE(wing.ok);
  REQUIRE(wing.gesture);
  check_same(gesture_named(file, "wing_up_left"), *wing.gesture);

  // fore_cross was added to the file that held wing_up_left
  tt::TaughtFile before;
  before.gestures.push_back(*wing.gesture);
  const tt::TeachReport cross = teach_by_hand("fore_cross", TC_TEACH_LOG_CROSS, before);
  REQUIRE(cross.ok);
  REQUIRE(cross.gesture);
  check_same(gesture_named(file, "fore_cross"), *cross.gesture);
}

TEST_CASE("The scored run read the taught file and was measured on the generated windows",
          "[taught][headless][score]")
{
  std::ifstream in(TC_SCORE_REPORT);
  REQUIRE(in);
  const nlohmann::json report = nlohmann::json::parse(in);

  // Intents are only logged: the report says so, and says which modules ran
  CHECK(report.at("perception").at("modules") ==
        nlohmann::json::array({"keypoint_replay", "gesture_arm", "gesture_taught"}));
  CHECK(report.at("perception").at("intents_to_control") == 0);
  CHECK(report.at("perception").at("intents").get<int>() > 0);

  const nlohmann::json& score = report.at("evaluation_gestures");
  CHECK(score.at("frames").get<int>() == 3001);

  // Both gestures were made three times by the owner, in windows of their own name
  const nlohmann::json& names = score.at("by_taught_name");
  REQUIRE(names.contains("wing_up_left"));
  REQUIRE(names.contains("fore_cross"));
  CHECK(names.at("wing_up_left").at("events") == 3);
  CHECK(names.at("fore_cross").at("events") == 3);

  // A taught intent of the right name inside the window of its own gesture is a detection:
  // the run is gated on a share of them (see CMakeLists.txt), and here each name is checked
  // on its own, so that a name that never matches cannot hide behind the other
  CHECK(names.at("wing_up_left").at("detected").get<int>() >= 1);
  CHECK(names.at("fore_cross").at("detected").get<int>() >= 1);

  // Nothing taught was issued outside a window of its own name: not for the bystander who made
  // the same confirm and pose, not during a recall, not in another gesture's window
  CHECK(score.at("false_taught") == 0);
  CHECK(score.at("taught_during_recall") == 0);
  CHECK(score.at("taught_confusions") == 0);
}
