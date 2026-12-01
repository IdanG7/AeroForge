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

// The name is a plain pointer, not a std::string reference: GCC takes a reference returned from a
// call that was given a temporary string for one that may dangle
const tt::TaughtGesture& gesture_named(const tt::TaughtFile& file, const char* name)
{
  for (const tt::TaughtGesture& g : file.gestures)
  {
    if (g.name == name)
    {
      return g;
    }
  }
  throw std::runtime_error(std::string("no gesture '") + name + "' in the file");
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

TEST_CASE("Teaching with the window's logic and scripted keys writes what the fixed schedule writes",
          "[taught][window]")
{
  // The keys press T at 2 + 7k s, so each capture starts at 5 + 7k s as in the fixed schedule:
  // the same frames make the same demonstrations, the same template and the same tolerances
  const tt::TaughtFile by_keys = tt::load_taught_file(TC_WINDOW_FILE, replay_setup());
  REQUIRE(by_keys.gestures.size() == 1);
  const tt::TaughtFile by_schedule = tt::load_taught_file(TC_TAUGHT_FILE, replay_setup());
  check_same(gesture_named(by_keys, "wing_up_left"), gesture_named(by_schedule, "wing_up_left"));
}

TEST_CASE("The report of a run with keys says what every demonstration measured", "[taught][window][report]")
{
  std::ifstream in(TC_WINDOW_REPORT);
  REQUIRE(in);
  const nlohmann::json whole = nlohmann::json::parse(in);
  const nlohmann::json& report = whole.at("teach");
  const tt::TaughtFile file = tt::load_taught_file(TC_WINDOW_FILE, replay_setup());
  const tt::TaughtGesture& saved = gesture_named(file, "wing_up_left");

  CHECK(report.at("verdict") == "ok");
  CHECK(report.at("saved") == true);
  CHECK(report.at("demonstrations_wanted") == 5);
  CHECK(report.at("demonstrations_kept") == 5);
  CHECK(report.at("attempts") == 5);

  const nlohmann::json& demos = report.at("demonstrations");
  REQUIRE(demos.size() == 5);
  for (size_t k = 0; k < demos.size(); ++k)
  {
    INFO("demonstration " << k);
    CHECK(demos[k].at("number") == static_cast<int>(k) + 1);
    CHECK(demos[k].at("kept") == true);
    // 2 s at 30 frames per second arrive; the log drops points at random, so only some are usable
    // (at least the half that a demonstration needs), and which ones is not asserted
    CHECK(demos[k].at("frames_arrived") == 60);
    CHECK(demos[k].at("frames_expected").get<double>() == 60.0);
    CHECK(demos[k].at("frames_usable").get<int>() >= 30);
    CHECK(demos[k].at("frames_usable").get<int>() <= 60);
    CHECK(demos[k].at("frames_usable").get<int>() == saved.demonstrations[k].frames);
    REQUIRE(demos[k].at("median").size() == tt::kFeatureCount);
    REQUIRE(demos[k].at("jitter").size() == tt::kFeatureCount);
    // what was measured is what the file stores
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      CHECK(demos[k].at("median")[i].get<double>() == saved.demonstrations[k].median[i]);
      CHECK(demos[k].at("jitter")[i].get<double>() == saved.demonstrations[k].jitter[i]);
    }
  }
  const nlohmann::json& measured = report.at("measured");
  REQUIRE_FALSE(measured.is_null());
  CHECK(measured.at("from_demonstrations") == 5);
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    CHECK(measured.at("tolerance")[i].get<double>() == saved.tolerance[i]);
    CHECK(measured.at("centre")[i].get<double>() == saved.centre[i]);
  }
}

TEST_CASE("Keys that stop a demonstration and keys that do nothing leave the right gesture",
          "[taught][window]")
{
  // 3 demonstrations asked for; T pressed while one runs does nothing; Backspace in a countdown
  // stops that demonstration only
  std::ifstream in(TC_WINDOW_KEYS_REPORT);
  REQUIRE(in);
  const nlohmann::json report = nlohmann::json::parse(in).at("teach");
  CHECK(report.at("verdict") == "ok");
  CHECK(report.at("saved") == true);
  CHECK(report.at("demonstrations_wanted") == 3);
  CHECK(report.at("demonstrations_kept") == 3);
  CHECK(report.at("attempts") == 3); // the one that was stopped was never made
  CHECK(report.at("demonstrations").size() == 3);

  const tt::TaughtFile file = tt::load_taught_file(TC_WINDOW_KEYS_FILE, replay_setup());
  REQUIRE(file.gestures.size() == 1);
  CHECK(file.gestures[0].name == "wing_up_left");
  CHECK(file.gestures[0].demonstrations.size() == 3);
}

TEST_CASE("A demonstration stopped with Backspace stays in the report, flagged, and is not in the gesture",
          "[taught][window][report]")
{
  // 2:T starts a demonstration, 6:Backspace stops it in its hold, and three more are kept
  std::ifstream in(TC_WINDOW_DISCARD_REPORT);
  REQUIRE(in);
  const nlohmann::json whole = nlohmann::json::parse(in);
  const nlohmann::json& report = whole.at("teach");
  CHECK(report.at("verdict") == "ok");
  CHECK(report.at("saved") == true);
  CHECK(report.at("demonstrations_kept") == 3);
  CHECK(report.at("attempts") == 3); // the one that was stopped is not an attempt that counts

  const nlohmann::json& demos = report.at("demonstrations");
  REQUIRE(demos.size() == 4);
  CHECK(demos[0].at("discarded") == true);
  CHECK(demos[0].at("kept") == false);
  CHECK(demos[0].at("order") == 1);
  CHECK(demos[0].at("frames_arrived").get<int>() >= 20);
  CHECK_FALSE(demos[0].at("problem").get<std::string>().empty());
  for (size_t k = 1; k < demos.size(); ++k)
  {
    INFO("demonstration " << k);
    CHECK(demos[k].at("discarded") == false);
    CHECK(demos[k].at("kept") == true);
    CHECK(demos[k].at("number") == static_cast<int>(k));
    CHECK(demos[k].at("order") == static_cast<int>(k) + 1);
  }
  // the template is made of the three kept ones only
  CHECK(report.at("measured").at("from_demonstrations") == 3);
  const tt::TaughtFile file = tt::load_taught_file(TC_WINDOW_DISCARD_FILE, replay_setup());
  REQUIRE(file.gestures.size() == 1);
  CHECK(file.gestures[0].demonstrations.size() == 3);
}

TEST_CASE("The note of a run that was quit says so", "[taught][window][report]")
{
  // 2:T,9:T,16:T,23:T,30:T keep all five, and 36:Esc quits instead of saving
  std::ifstream in(TC_WINDOW_ESC_REPORT);
  REQUIRE(in);
  const nlohmann::json whole = nlohmann::json::parse(in);
  const nlohmann::json& report = whole.at("teach");
  CHECK(report.at("saved") == false);
  CHECK(report.at("demonstrations_kept") == 5);
  const std::string note = report.at("note").get<std::string>();
  CHECK(note.find("quit before saving") != std::string::npos);
  CHECK(note.find("nothing was written") != std::string::npos);
  CHECK(note.find("Esc") != std::string::npos);
  CHECK(note.find("accepted") != std::string::npos); // the gesture would have been accepted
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
