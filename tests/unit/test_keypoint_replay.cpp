#include "../support/synthetic_pose.hpp"
#include "perception/gesture_arm.hpp"
#include "tiercel/config.hpp"
#include "tiercel/perception.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;

namespace
{

fs::path fresh_dir(const std::string& name)
{
  const fs::path dir = fs::temp_directory_path() / "tiercel_tests" / "keypoint_replay" / name;
  std::error_code ec;
  fs::remove_all(dir, ec);
  fs::create_directories(dir);
  return dir;
}

std::string write_lines(const fs::path& dir, const std::string& file, const std::vector<std::string>& lines)
{
  const fs::path path = dir / file;
  std::ofstream out(path, std::ios::binary);
  for (const auto& line : lines)
  {
    out << line << "\n";
  }
  return path.generic_string();
}

tc::PipelineConfig config_for(const std::string& path, bool with_gestures, const std::string& controller = "")
{
  std::string yaml = "pipeline:\n  input:\n    type: webcam\n" + controller +
                     "  perception:\n    - type: keypoint_replay\n      name: replay\n      params:\n"
                     "        path: \"" +
                     path + "\"\n";
  if (with_gestures)
  {
    yaml += "    - type: gesture_arm\n      name: arms\n";
  }
  return tc::parse_config(yaml, "test");
}

tc::Frame frame_at(uint64_t seq, double t)
{
  tc::Frame frame;
  frame.seq = seq;
  frame.timestamp_s = t;
  return frame;
}

tc::Keypoints distinct_keypoints(float base, tc::Validity validity)
{
  tc::Keypoints kp;
  kp.validity = validity;
  for (size_t i = 0; i < tc::kBodyKeypoints; ++i)
  {
    kp.points[i] =
        cv::Point3f(base + 0.25f * static_cast<float>(i), base * 2.0f - static_cast<float>(i) * 0.1f,
                    0.05f * static_cast<float>(i % 19));
  }
  return kp;
}

void require_same(const tc::Keypoints& a, const tc::Keypoints& b)
{
  REQUIRE(a.validity == b.validity);
  for (size_t i = 0; i < tc::kBodyKeypoints; ++i)
  {
    REQUIRE(a.points[i].x == b.points[i].x);
    REQUIRE(a.points[i].y == b.points[i].y);
    REQUIRE(a.points[i].z == b.points[i].z);
  }
}

// A log line that is valid, as perception_json_line writes it
std::string good_line(uint64_t index, int id = 1)
{
  tc::PerceptionOutput out;
  out.keypoints.insert_or_assign(id,
                                 distinct_keypoints(100.0f + static_cast<float>(index), tc::Validity::Fresh));
  return tc::perception_json_line(index, out);
}

const char* kController = "  modules:\n"
                          "    - type: pid_velocity\n"
                          "      params:\n"
                          "        desired_offset_m: [-3, 0, 0]\n"
                          "        kp: [1, 1, 1]\n"
                          "        max_speed_mps: 2.0\n";

} // namespace

TEST_CASE("A perception log written by perception_json_line is replayed frame for frame", "[replay]")
{
  const fs::path dir = fresh_dir("round_trip");

  // Frames 0, 1 and 3 have lines; frame 2 does not
  tc::PerceptionOutput f0;
  f0.keypoints.insert_or_assign(4, distinct_keypoints(10.0f, tc::Validity::Fresh));
  f0.keypoints.insert_or_assign(9, distinct_keypoints(300.5f, tc::Validity::Predicted));
  f0.owner_id = 4;
  f0.owner_validity = tc::Validity::Predicted;
  f0.count = tc::PeopleCount{1, 2, tc::Validity::Fresh}; // not replayed: other modules own it
  tc::Intent recorded_intent;
  recorded_intent.kind = tc::IntentKind::Recall;
  f0.intents.push_back(recorded_intent); // not replayed either

  tc::PerceptionOutput f1;
  f1.keypoints.insert_or_assign(4, distinct_keypoints(11.0f, tc::Validity::Stale));

  tc::PerceptionOutput f3;
  f3.keypoints.insert_or_assign(2, distinct_keypoints(0.1f, tc::Validity::Fresh));
  f3.owner_id = 2;
  f3.owner_validity = tc::Validity::Fresh;

  const std::string path = write_lines(
      dir, "log.jsonl",
      {tc::perception_json_line(0, f0), tc::perception_json_line(1, f1), tc::perception_json_line(3, f3)});

  tc::Perception perception(config_for(path, false), false);
  REQUIRE(perception.module_names() == std::vector<std::string>{"keypoint_replay"});

  // The module counts update() calls; the frame's own seq and time play no part
  const tc::PerceptionOutput r0 = perception.update(frame_at(500, 12.0), {});
  REQUIRE(r0.keypoints.size() == 2);
  require_same(r0.keypoints.at(4), f0.keypoints.at(4));
  require_same(r0.keypoints.at(9), f0.keypoints.at(9));
  REQUIRE(r0.owner_id == std::optional<int>(4));
  REQUIRE(r0.owner_validity == tc::Validity::Predicted);
  REQUIRE_FALSE(r0.count.has_value());
  REQUIRE(r0.intents.empty());

  const tc::PerceptionOutput r1 = perception.update(frame_at(0, 0.0), {});
  REQUIRE(r1.keypoints.size() == 1);
  require_same(r1.keypoints.at(4), f1.keypoints.at(4));
  REQUIRE_FALSE(r1.owner_id.has_value());

  const tc::PerceptionOutput r2 = perception.update(frame_at(2, 0.1), {});
  REQUIRE(r2.keypoints.empty());
  REQUIRE_FALSE(r2.owner_id.has_value());

  const tc::PerceptionOutput r3 = perception.update(frame_at(3, 0.2), {});
  REQUIRE(r3.keypoints.size() == 1);
  require_same(r3.keypoints.at(2), f3.keypoints.at(2));
  REQUIRE(r3.owner_id == std::optional<int>(2));
  REQUIRE(r3.owner_validity == tc::Validity::Fresh);

  // past the end of the log: nothing
  REQUIRE(perception.update(frame_at(4, 0.3), {}).keypoints.empty());
  REQUIRE(perception.update(frame_at(5, 0.4), {}).keypoints.empty());

  // reset does not start the count again: see the next test
  perception.reset();
  REQUIRE(perception.update(frame_at(9, 9.0), {}).keypoints.empty());
}

TEST_CASE("A tracking reset in the middle of a run does not rewind the replay", "[replay]")
{
  // The log's "index" is the run's frame index. A reset of the tracking does not restart that
  // index, so frame N after the reset must still get frame N's keypoints, not frame 0's.
  const fs::path dir = fresh_dir("reset");
  const std::string path =
      write_lines(dir, "log.jsonl", {good_line(0), good_line(1), good_line(2), good_line(3)});
  tc::Perception perception(config_for(path, false), false);

  const auto replayed = [](uint64_t index)
  { return distinct_keypoints(100.0f + static_cast<float>(index), tc::Validity::Fresh); };
  for (uint64_t i = 0; i < 2; ++i)
  {
    const tc::PerceptionOutput out = perception.update(frame_at(i, 0.1 * static_cast<double>(i)), {});
    require_same(out.keypoints.at(1), replayed(i));
  }

  perception.reset();

  for (uint64_t i = 2; i < 4; ++i)
  {
    const tc::PerceptionOutput out = perception.update(frame_at(i, 0.1 * static_cast<double>(i)), {});
    REQUIRE(out.keypoints.size() == 1);
    require_same(out.keypoints.at(1), replayed(i));
  }
  REQUIRE(perception.update(frame_at(4, 0.4), {}).keypoints.empty()); // past the end of the log
}

TEST_CASE("Replay adds to what earlier modules wrote and leaves other fields alone", "[replay]")
{
  const fs::path dir = fresh_dir("adds");
  const std::string path = write_lines(dir, "log.jsonl", {good_line(0, 7)});
  const auto config = config_for(path, false);

  tc::ModuleConfig module_config = config.perception[0];
  auto module = tc::make_keypoint_replay_module(module_config);
  REQUIRE(std::string(module->name()) == "keypoint_replay");

  tc::PerceptionOutput out;
  out.count = tc::PeopleCount{3, 4, tc::Validity::Fresh};
  module->update(frame_at(0, 0.0), {}, out);
  REQUIRE(out.keypoints.count(7) == 1);
  REQUIRE(out.count.has_value());
  REQUIRE(out.count->high == 4);
  REQUIRE(out.intents.empty());
}

TEST_CASE("A gesture sequence replayed from a log gives the intents the live sequence gives",
          "[replay][gesture]")
{
  using synthpose::Activity;
  const fs::path dir = fresh_dir("gesture_sequence");

  // idle, confirm, point left, idle, recall, idle: with mild noise
  synthpose::Rng rng(77);
  synthpose::Timeline tl;
  tl.add(synthpose::make_performance(Activity::Idle, rng, 1.0));
  tl.add(synthpose::make_performance(Activity::Confirm, rng, 1.6));
  tl.add(synthpose::make_performance(Activity::PointLeft, rng, 4.0));
  tl.add(synthpose::make_performance(Activity::Idle, rng, 1.0));
  tl.add(synthpose::make_performance(Activity::Recall, rng, 1.5));
  tl.add(synthpose::make_performance(Activity::Idle, rng, 1.0));
  synthpose::Noise noise;
  noise.jitter_sigma = 0.03;
  noise.dropout = 0.02;
  const auto samples = synthpose::render(tl, synthpose::Body{}, noise, rng);

  const auto write_log = [&](const std::string& file, bool with_owner)
  {
    const std::string path = (dir / file).generic_string();
    tc::PerceptionLog log;
    REQUIRE(log.open(path));
    uint64_t index = 0;
    for (const auto& s : samples)
    {
      tc::PerceptionOutput out;
      out.keypoints.insert_or_assign(1, s.keypoints);
      if (with_owner)
      {
        out.owner_id = 1;
        out.owner_validity = tc::Validity::Fresh;
      }
      log.write(index++, out);
    }
    log.close();
    return path;
  };

  const auto replay = [&](const std::string& path)
  {
    tc::Perception perception(config_for(path, true), false);
    REQUIRE(perception.module_names() == std::vector<std::string>{"keypoint_replay", "gesture_arm"});
    std::vector<tc::Intent> intents;
    for (size_t i = 0; i < samples.size(); ++i)
    {
      const auto out = perception.update(frame_at(i, samples[i].t_s), {});
      intents.insert(intents.end(), out.intents.begin(), out.intents.end());
    }
    return intents;
  };

  SECTION("with the owner in the log: confirm, then point left, then recall")
  {
    const auto intents = replay(write_log("owner.jsonl", true));
    REQUIRE(intents.size() == 3);
    REQUIRE(intents[0].kind == tc::IntentKind::Confirm);
    REQUIRE(intents[1].kind == tc::IntentKind::PointLeft);
    REQUIRE(intents[2].kind == tc::IntentKind::Recall);
    for (const auto& i : intents)
    {
      REQUIRE(i.track_id == 1);
      REQUIRE(i.validity == tc::Validity::Fresh);
      REQUIRE(i.confidence > 0.7f);
    }
    REQUIRE(intents[0].timestamp_s < intents[1].timestamp_s);
    REQUIRE(intents[1].timestamp_s < intents[2].timestamp_s);
    REQUIRE(intents[1].bearing_deg.has_value());
    REQUIRE(std::fabs(*intents[1].bearing_deg) <
            15.0); // the left arm of a person facing the camera: out to the right

    // The same keypoints fed straight to the state machine give the same intents
    tc::gesture::GestureStateMachine direct;
    std::vector<tc::Intent> expected;
    for (const auto& s : samples)
    {
      tc::PerceptionOutput out;
      out.keypoints.insert_or_assign(1, s.keypoints);
      out.owner_id = 1;
      out.owner_validity = tc::Validity::Fresh;
      direct.update(s.t_s, out);
      expected.insert(expected.end(), out.intents.begin(), out.intents.end());
    }
    REQUIRE(expected.size() == intents.size());
    for (size_t i = 0; i < expected.size(); ++i)
    {
      REQUIRE(intents[i].kind == expected[i].kind);
      REQUIRE(intents[i].timestamp_s == Approx(expected[i].timestamp_s).margin(1e-9));
      REQUIRE(intents[i].confidence == Approx(expected[i].confidence).margin(1e-4));
    }
  }

  SECTION("with no owner in the log only the recall gets through")
  {
    const auto intents = replay(write_log("no_owner.jsonl", false));
    REQUIRE(intents.size() == 1);
    REQUIRE(intents[0].kind == tc::IntentKind::Recall);
  }
}

TEST_CASE("A malformed log is refused with the file and the line", "[replay][failure]")
{
  const fs::path dir = fresh_dir("malformed");

  struct Case
  {
    const char* what;
    std::string line;
    std::string message;
  };

  // Valid 17 keypoints, to build the broken ones from
  std::string keypoints = "[";
  for (int i = 0; i < 17; ++i)
  {
    keypoints += std::string(i == 0 ? "" : ",") + "[1.0,2.0,0.9]";
  }
  keypoints += "]";
  const auto person = [&](const std::string& body) { return "{\"index\":0,\"people\":[" + body + "]}"; };

  const std::vector<Case> cases = {
      {"not JSON", "this is not json", "line 2"},
      {"no index", "{\"people\":[]}", "index"},
      {"negative index", "{\"index\":-1,\"people\":[]}", "index"},
      {"fractional index", "{\"index\":1.5,\"people\":[]}", "index"},
      {"people is not a list", "{\"index\":0,\"people\":3}", "people"},
      {"a person without an id", person("{\"validity\":\"fresh\",\"keypoints\":" + keypoints + "}"), "id"},
      {"a person without validity", person("{\"id\":1,\"keypoints\":" + keypoints + "}"), "validity"},
      {"an unknown validity", person("{\"id\":1,\"validity\":\"maybe\",\"keypoints\":" + keypoints + "}"),
       "validity"},
      {"a person without keypoints", person("{\"id\":1,\"validity\":\"fresh\"}"), "keypoints"},
      {"16 keypoints",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":" + keypoints.substr(0, keypoints.rfind(",[")) +
              "]}"),
       "17"},
      {"a keypoint with two numbers",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":[[1,2]" +
              keypoints.substr(keypoints.find(",[")) + "}"),
       "keypoint"},
      {"a keypoint that is not a number",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":[[1,2,\"high\"]" +
              keypoints.substr(keypoints.find(",[")) + "}"),
       "keypoint"},
      {"a keypoint that is null (NaN written by the logger)",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":[[null,2,0.5]" +
              keypoints.substr(keypoints.find(",[")) + "}"),
       "keypoint"},
      {"a keypoint far beyond any pixel (1e7)",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":[[1e7,2,0.5]" +
              keypoints.substr(keypoints.find(",[")) + "}"),
       "range"},
      {"a keypoint beyond the float range (1e300)",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":[[1,-1e300,0.5]" +
              keypoints.substr(keypoints.find(",[")) + "}"),
       "range"},
      {"a keypoint beyond the double range (1e999)",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":[[1,2,1e999]" +
              keypoints.substr(keypoints.find(",[")) + "}"),
       "keypoint"},
      {"a confidence out of range",
       person("{\"id\":1,\"validity\":\"fresh\",\"keypoints\":[[1,2,-2000000]" +
              keypoints.substr(keypoints.find(",[")) + "}"),
       "range"},
      {"an owner without an id", "{\"index\":0,\"people\":[],\"owner\":{\"validity\":\"fresh\"}}", "owner"},
      {"an owner with an unknown validity",
       "{\"index\":0,\"people\":[],\"owner\":{\"id\":1,\"validity\":\"x\"}}", "owner"},
      {"the same frame twice", good_line(5), "duplicate"},
  };

  for (const Case& c : cases)
  {
    DYNAMIC_SECTION(c.what)
    {
      // the broken line is the second, so the message must say line 2
      const std::string path = write_lines(dir, "bad.jsonl", {good_line(5), c.line});
      REQUIRE_THROWS_WITH(tc::Perception(config_for(path, false), false), ContainsSubstring(path) &&
                                                                              ContainsSubstring("line 2") &&
                                                                              ContainsSubstring(c.message));
    }
  }

  SECTION("a good line after a bad one is not reached, and the first line is named when it is the bad one")
  {
    const std::string path = write_lines(dir, "first.jsonl", {"{", good_line(0)});
    REQUIRE_THROWS_WITH(tc::Perception(config_for(path, false), false), ContainsSubstring("line 1"));
  }

  SECTION("a real NaN in a recorded keypoint is refused when replayed")
  {
    tc::PerceptionOutput out;
    out.keypoints.insert_or_assign(1, distinct_keypoints(1.0f, tc::Validity::Fresh));
    out.keypoints[1].points[9].x = std::numeric_limits<float>::quiet_NaN();
    const std::string path = write_lines(dir, "nan.jsonl", {tc::perception_json_line(0, out)});
    REQUIRE_THROWS_WITH(tc::Perception(config_for(path, false), false), ContainsSubstring("keypoint"));
  }
}

TEST_CASE("Keypoint values of up to 1e6 in size are replayed as they are", "[replay]")
{
  const fs::path dir = fresh_dir("big_values");
  std::string keypoints = "[[1000000,-1000000,0.5]";
  for (int i = 1; i < 17; ++i)
  {
    keypoints += ",[1.0,2.0,0.9]";
  }
  keypoints += "]";
  const std::string line =
      "{\"index\":0,\"people\":[{\"id\":1,\"validity\":\"fresh\",\"keypoints\":" + keypoints + "}]}";
  const std::string path = write_lines(dir, "big.jsonl", {line});
  tc::Perception perception(config_for(path, false), false);
  const tc::PerceptionOutput out = perception.update(frame_at(0, 0.0), {});
  REQUIRE(out.keypoints.at(1).points[0].x == 1000000.0f);
  REQUIRE(out.keypoints.at(1).points[0].y == -1000000.0f);
  REQUIRE(out.keypoints.at(1).points[16].x == 1.0f);
}

TEST_CASE("Replay refuses files it cannot use", "[replay][failure]")
{
  const fs::path dir = fresh_dir("unusable");

  SECTION("a missing file names the path")
  {
    const std::string path = (dir / "nothing.jsonl").generic_string();
    REQUIRE_THROWS_WITH(tc::Perception(config_for(path, false), false),
                        ContainsSubstring("replay") && ContainsSubstring(path));
  }

  SECTION("a file with no frames in it")
  {
    const std::string path = write_lines(dir, "empty.jsonl", {"", "   ", ""});
    REQUIRE_THROWS_WITH(tc::Perception(config_for(path, false), false),
                        ContainsSubstring(path) && ContainsSubstring("no frames"));
  }

  SECTION("a directory is not a log")
  {
    REQUIRE_THROWS_WITH(tc::Perception(config_for(dir.generic_string(), false), false),
                        ContainsSubstring(dir.generic_string()));
  }

  SECTION("blank lines between frames are skipped")
  {
    const std::string path = write_lines(dir, "blank.jsonl", {good_line(0), "", good_line(1), ""});
    tc::Perception perception(config_for(path, false), false);
    REQUIRE(perception.update(frame_at(0, 0.0), {}).keypoints.size() == 1);
    REQUIRE(perception.update(frame_at(1, 0.0), {}).keypoints.size() == 1);
  }
}

TEST_CASE("Replay needs a path and refuses parameters it does not know", "[replay][failure]")
{
  const auto build = [](const std::string& params_yaml)
  {
    return tc::Perception(tc::parse_config("pipeline:\n  input:\n    type: webcam\n  perception:\n"
                                           "    - type: keypoint_replay\n      name: replay\n" +
                                               params_yaml,
                                           "test"),
                          false);
  };
  REQUIRE_THROWS_WITH(build(""), ContainsSubstring("replay") && ContainsSubstring("path"));
  REQUIRE_THROWS_WITH(build("      params:\n        file: x.jsonl\n"), ContainsSubstring("file"));
  REQUIRE_THROWS_WITH(build("      params:\n        path: 3\n"), ContainsSubstring("path"));
  REQUIRE_THROWS_WITH(build("      params:\n        path: \"\"\n"), ContainsSubstring("path"));
}

TEST_CASE("Replay refuses files and lines over its limits", "[replay][failure]")
{
  const fs::path dir = fresh_dir("limits");

  SECTION("a file over 256 MB is refused without being read")
  {
    const fs::path path = dir / "huge.jsonl";
    {
      std::ofstream out(path, std::ios::binary);
      out << good_line(0) << "\n";
    }
    fs::resize_file(path, 256ULL * 1024 * 1024 + 1);
    REQUIRE_THROWS_WITH(tc::Perception(config_for(path.generic_string(), false), false),
                        ContainsSubstring(path.generic_string()) && ContainsSubstring("256 MB"));
  }

  SECTION("a line over 1 MB is refused and named")
  {
    const std::string padding(1024 * 1024 + 10, 'x');
    const std::string long_line = "{\"index\":1,\"people\":[],\"note\":\"" + padding + "\"}";
    const std::string path = write_lines(dir, "long.jsonl", {good_line(0), long_line, good_line(2)});
    REQUIRE_THROWS_WITH(tc::Perception(config_for(path, false), false),
                        ContainsSubstring(path) && ContainsSubstring("line 2") && ContainsSubstring("1 MB"));
  }

  SECTION("a line close to the limit is accepted")
  {
    const std::string padding(1000 * 1000, 'x');
    const std::string long_line = "{\"index\":1,\"people\":[],\"note\":\"" + padding + "\"}";
    const std::string path = write_lines(dir, "near.jsonl", {good_line(0), long_line});
    REQUIRE_NOTHROW(tc::Perception(config_for(path, false), false));
  }

  SECTION("a last line without a newline is read")
  {
    const fs::path path = dir / "no_newline.jsonl";
    {
      std::ofstream out(path, std::ios::binary);
      out << good_line(0) << "\n" << good_line(1);
    }
    tc::Perception perception(config_for(path.generic_string(), false), false);
    REQUIRE(perception.update(frame_at(0, 0.0), {}).keypoints.size() == 1);
    REQUIRE(perception.update(frame_at(1, 0.0), {}).keypoints.size() == 1);
  }

  SECTION("Windows line endings are accepted")
  {
    const fs::path path = dir / "crlf.jsonl";
    {
      std::ofstream out(path, std::ios::binary);
      out << good_line(0) << "\r\n" << good_line(1) << "\r\n";
    }
    tc::Perception perception(config_for(path.generic_string(), false), false);
    REQUIRE(perception.update(frame_at(0, 0.0), {}).keypoints.size() == 1);
    REQUIRE(perception.update(frame_at(1, 0.0), {}).keypoints.size() == 1);
  }
}

TEST_CASE("Replay produces no intents, so it may run beside a controller", "[replay][safety]")
{
  const fs::path dir = fresh_dir("controller");
  const std::string path = write_lines(dir, "log.jsonl", {good_line(0)});
  REQUIRE_FALSE(tc::produces_intents("keypoint_replay"));
  REQUIRE_NOTHROW(tc::Perception(config_for(path, false, kController), true));
  // the gesture module after it still may not
  REQUIRE_THROWS_WITH(tc::Perception(config_for(path, true, kController), true),
                      ContainsSubstring("produces intents"));
}
