#include "tiercel/config.hpp"
#include "tiercel/perception.hpp"
#include "tiercel/pipeline.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;

namespace
{

tc::PipelineConfig config_with(const std::string& perception_yaml, const std::string& modules_yaml = "")
{
  return tc::parse_config("pipeline:\n  input:\n    type: webcam\n" + modules_yaml + perception_yaml, "test");
}

const char* kController = "  modules:\n"
                          "    - type: pid_velocity\n"
                          "      params:\n"
                          "        desired_offset_m: [-3, 0, 0]\n"
                          "        kp: [1, 1, 1]\n"
                          "        max_speed_mps: 2.0\n";

} // namespace

TEST_CASE("The perception list is read from the config like the module list", "[perception][config]")
{
  SECTION("absent means none")
  {
    REQUIRE(config_with("").perception.empty());
  }

  SECTION("entries keep their order, name and parameters")
  {
    const auto c = config_with("  perception:\n"
                               "    - type: people_count\n"
                               "      params:\n"
                               "        min_track_s: 0.5\n"
                               "    - type: gesture_arm\n"
                               "      name: arms\n");
    REQUIRE(c.perception.size() == 2);
    REQUIRE(c.perception[0].type == "people_count");
    REQUIRE(c.perception[0].name == "people_count");
    REQUIRE(tc::get_number(c.perception[0].params, "min_track_s") == 0.5);
    REQUIRE(c.perception[1].name == "arms");
    REQUIRE(c.modules.empty());
  }

  SECTION("a malformed list names the key")
  {
    REQUIRE_THROWS_WITH(config_with("  perception: 3\n"),
                        ContainsSubstring("pipeline.perception must be a list"));
    REQUIRE_THROWS_WITH(config_with("  perception:\n    - name: x\n"),
                        ContainsSubstring("pipeline.perception[0]") && ContainsSubstring("type"));
  }
}

TEST_CASE("Perception with no modules does nothing", "[perception]")
{
  tc::Perception perception(config_with(""), false);
  REQUIRE(perception.empty());
  REQUIRE(perception.module_names().empty());

  tc::Frame frame;
  frame.img = cv::Mat(48, 64, CV_8UC3, cv::Scalar(0, 0, 0));
  const tc::PerceptionOutput out = perception.update(frame, {});
  REQUIRE(out.keypoints.empty());
  REQUIRE_FALSE(out.owner_id.has_value());
  REQUIRE_FALSE(out.count.has_value());
  REQUIRE(out.intents.empty());
  perception.reset();
}

TEST_CASE("An unknown perception module fails with a clear message", "[perception][failure]")
{
  REQUIRE_THROWS_WITH(tc::Perception(config_with("  perception:\n    - type: telepathy\n"), false),
                      ContainsSubstring("telepathy") && ContainsSubstring("unknown type") &&
                          ContainsSubstring("people_count"));
}

TEST_CASE("A module order that cannot work is refused", "[perception][config]")
{
  const auto order = [](const std::string& types_yaml)
  { return config_with("  perception:\n" + types_yaml); };
  const std::string replay = "    - type: keypoint_replay\n      params:\n        path: unused.jsonl\n";
  const std::string pose = "    - type: pose_rtmpose\n";
  const std::string owner = "    - type: owner_aruco\n      params:\n        marker_id: 0\n";
  const std::string gestures = "    - type: gesture_arm\n";
  const std::string gestures_anyone =
      "    - type: gesture_arm\n      params:\n        require_owner: false\n";

  SECTION("the working orders pass")
  {
    REQUIRE_NOTHROW(tc::require_perception_order(order("")));
    REQUIRE_NOTHROW(
        tc::require_perception_order(order(owner + pose + "    - type: people_count\n" + gestures)));
    REQUIRE_NOTHROW(tc::require_perception_order(order(pose + gestures_anyone)));
    REQUIRE_NOTHROW(tc::require_perception_order(order(replay + gestures)));
    REQUIRE_NOTHROW(tc::require_perception_order(order(replay + owner + gestures)));
  }

  SECTION("gestures need keypoints listed before them")
  {
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + gestures + pose)),
                        ContainsSubstring("gesture_arm") && ContainsSubstring("needs keypoints"));
  }

  SECTION("gestures that require the owner need an owner source before them")
  {
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(pose + gestures)),
                        ContainsSubstring("needs an owner"));
  }

  SECTION("taught gestures: the working orders pass")
  {
    const std::string taught = "    - type: gesture_taught\n";
    REQUIRE_NOTHROW(tc::require_perception_order(order(owner + pose + gestures + taught)));
    REQUIRE_NOTHROW(tc::require_perception_order(order(replay + gestures + taught)));
    REQUIRE_NOTHROW(tc::require_perception_order(order(replay + owner + gestures + taught)));
  }

  SECTION("taught gestures go after gesture_arm")
  {
    const std::string taught = "    - type: gesture_taught\n";
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + pose + taught)),
                        ContainsSubstring("gesture_taught") && ContainsSubstring("after gesture_arm"));
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + pose + taught + gestures)),
                        ContainsSubstring("after gesture_arm"));
  }

  SECTION("taught gestures need keypoints and an owner before them")
  {
    const std::string taught = "    - type: gesture_taught\n";
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + taught)),
                        ContainsSubstring("gesture_taught") && ContainsSubstring("needs keypoints"));
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(pose + gestures_anyone + taught)),
                        ContainsSubstring("gesture_taught") && ContainsSubstring("needs an owner"));
  }

  SECTION("taught gestures may be listed once")
  {
    const std::string taught = "    - type: gesture_taught\n";
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + pose + gestures + taught + taught)),
                        ContainsSubstring("gesture_taught") && ContainsSubstring("only once"));
  }

  SECTION("a module that writes the keypoints or the intents may be listed once: the last would win")
  {
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + pose + gestures + gestures)),
                        ContainsSubstring("gesture_arm") && ContainsSubstring("only once"));
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + pose + pose + gestures)),
                        ContainsSubstring("pose_rtmpose") && ContainsSubstring("only once"));
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(replay + replay + gestures)),
                        ContainsSubstring("keypoint_replay") && ContainsSubstring("only once"));
    // one of each is still fine
    REQUIRE_NOTHROW(tc::require_perception_order(order(owner + pose + gestures)));
  }

  SECTION("the owner lock goes before the pose model")
  {
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(pose + owner + gestures)),
                        ContainsSubstring("owner_aruco") && ContainsSubstring("before pose_rtmpose"));
  }

  SECTION("two keypoint sources are refused, and a replay never follows the owner lock")
  {
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(pose + replay)), ContainsSubstring("both write"));
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(replay + pose)), ContainsSubstring("both write"));
    REQUIRE_THROWS_WITH(tc::require_perception_order(order(owner + replay)),
                        ContainsSubstring("before owner_aruco"));
  }
}

TEST_CASE("Intents are kept away from control", "[perception][safety]")
{
  SECTION("only gesture and voice modules count as intent sources")
  {
    REQUIRE(tc::produces_intents("gesture_arm"));
    REQUIRE(tc::produces_intents("gesture_taught"));
    REQUIRE(tc::produces_intents("voice_commands"));
    REQUIRE_FALSE(tc::produces_intents("people_count"));
    REQUIRE_FALSE(tc::produces_intents("pose_rtmpose"));
    REQUIRE_FALSE(tc::produces_intents("my_gesture_arm"));
  }

  SECTION("an intent source together with a controller is refused")
  {
    const auto c = config_with("  perception:\n    - type: gesture_arm\n      name: arms\n", kController);
    REQUIRE_THROWS_WITH(tc::require_intents_isolated(c, true),
                        ContainsSubstring("arms") && ContainsSubstring("controller"));
    REQUIRE_NOTHROW(tc::require_intents_isolated(c, false));
  }

  SECTION("every known module type is classified, and gestures are the intent sources")
  {
    std::vector<std::string> sources;
    for (const auto& known : tc::perception_types())
    {
      REQUIRE(tc::produces_intents(known.type) == known.produces_intents);
      if (known.produces_intents)
      {
        sources.emplace_back(known.type);
      }
    }
    std::sort(sources.begin(), sources.end()); // the table's order is not part of the contract
    REQUIRE(sources == std::vector<std::string>{"gesture_arm", "gesture_taught"});
  }

  SECTION("a taught-gesture module beside a controller is refused")
  {
    const auto c = config_with("  perception:\n    - type: gesture_taught\n      name: mine\n", kController);
    REQUIRE_THROWS_WITH(tc::require_intents_isolated(c, true),
                        ContainsSubstring("mine") && ContainsSubstring("controller"));
    REQUIRE_NOTHROW(tc::require_intents_isolated(c, false));
    REQUIRE_THROWS_WITH(tc::Perception(c, true), ContainsSubstring("produces intents"));
  }

  SECTION("building the modules runs the check: no caller can skip it")
  {
    const auto c = config_with("  perception:\n    - type: gesture_arm\n      name: arms\n", kController);
    REQUIRE_THROWS_WITH(tc::Perception(c, true), ContainsSubstring("produces intents"));
    // Without a controller that check passes; this config then fails the order check,
    // because gestures have nothing to read
    REQUIRE_THROWS_WITH(tc::Perception(c, false), ContainsSubstring("needs keypoints"));
  }

  SECTION("perception that produces no intents may run beside a controller")
  {
    const auto c = config_with("  perception:\n    - type: people_count\n", kController);
    REQUIRE_NOTHROW(tc::require_intents_isolated(c, true));
  }
}

TEST_CASE("The perception log holds results per frame and no image data", "[perception][recording]")
{
  tc::PerceptionOutput out;
  tc::Keypoints kp;
  kp.validity = tc::Validity::Fresh;
  kp.points[9] = cv::Point3f(120.5f, 80.0f, 0.9f); // left wrist
  out.keypoints.insert_or_assign(4, kp);
  out.owner_id = 4;
  out.owner_validity = tc::Validity::Predicted;
  out.count = tc::PeopleCount{2, 3, tc::Validity::Fresh};
  tc::Intent intent;
  intent.kind = tc::IntentKind::PointLeft;
  intent.track_id = 4;
  intent.timestamp_s = 1.25;
  intent.confidence = 0.8f;
  intent.validity = tc::Validity::Fresh;
  intent.bearing_deg = -90.0;
  out.intents.push_back(intent);

  const std::string line = tc::perception_json_line(7, out);
  REQUIRE(line.find('\n') == std::string::npos);
  REQUIRE_THAT(line, ContainsSubstring("\"index\":7"));
  REQUIRE_THAT(line, ContainsSubstring("\"id\":4"));
  REQUIRE_THAT(line, ContainsSubstring("120.5"));
  REQUIRE_THAT(line, ContainsSubstring("\"low\":2") && ContainsSubstring("\"high\":3"));
  REQUIRE_THAT(line, ContainsSubstring("point_left") && ContainsSubstring("\"bearing_deg\":-90.0"));

  const fs::path dir = fs::temp_directory_path() / "tiercel_tests" / "perception_log";
  std::error_code ec;
  fs::remove_all(dir, ec);
  fs::create_directories(dir);
  const std::string path = (dir / "perception.jsonl").string();

  tc::PerceptionLog log;
  log.write(0, out); // not open: ignored
  REQUIRE(log.open(path));
  log.write(7, out);
  log.write(8, tc::PerceptionOutput{});
  log.close();
  REQUIRE_FALSE(log.is_open());

  std::ifstream in(path);
  std::string first;
  std::string second;
  std::string third;
  REQUIRE(std::getline(in, first));
  REQUIRE(std::getline(in, second));
  REQUIRE_FALSE(std::getline(in, third));
  REQUIRE(first == line);
  REQUIRE_THAT(second, ContainsSubstring("\"index\":8") && ContainsSubstring("\"intents\":[]"));

  // Never overwrites
  tc::PerceptionLog again;
  REQUIRE_FALSE(again.open(path));
  REQUIRE_FALSE(again.open(""));
}

TEST_CASE("Intent kinds have stable names and numbers", "[perception]")
{
  REQUIRE(std::string(tc::to_string(tc::IntentKind::Recall)) == "recall");
  REQUIRE(std::string(tc::to_string(tc::IntentKind::PointRight)) == "point_right");
  REQUIRE(std::string(tc::to_string(tc::IntentKind::Taught)) == "taught");
  // Taught is appended: the existing values do not move
  REQUIRE(static_cast<int>(tc::IntentKind::Recall) == 0);
  REQUIRE(static_cast<int>(tc::IntentKind::Confirm) == 1);
  REQUIRE(static_cast<int>(tc::IntentKind::PointLeft) == 2);
  REQUIRE(static_cast<int>(tc::IntentKind::PointRight) == 3);
  REQUIRE(static_cast<int>(tc::IntentKind::Taught) == 4);
  const tc::Intent fresh;
  REQUIRE(fresh.name.empty());
  REQUIRE_FALSE(fresh.match_distance.has_value());
}

TEST_CASE("A taught intent is logged with its name and distance; fixed intents are unchanged",
          "[perception][recording]")
{
  SECTION("a fixed intent's line is byte for byte what it was")
  {
    tc::PerceptionOutput out;
    tc::Intent intent;
    intent.kind = tc::IntentKind::PointLeft;
    intent.track_id = 4;
    intent.timestamp_s = 1.25;
    intent.confidence = 0.5f;
    intent.validity = tc::Validity::Fresh;
    intent.bearing_deg = -90.0;
    out.intents.push_back(intent);
    REQUIRE(tc::perception_json_line(7, out) ==
            "{\"index\":7,\"intents\":[{\"bearing_deg\":-90.0,\"confidence\":0.5,\"id\":4,"
            "\"kind\":\"point_left\",\"t\":1.25,\"validity\":\"fresh\"}],\"people\":[]}");

    out.intents[0].kind = tc::IntentKind::Recall;
    out.intents[0].bearing_deg.reset();
    REQUIRE(tc::perception_json_line(8, out) ==
            "{\"index\":8,\"intents\":[{\"confidence\":0.5,\"id\":4,"
            "\"kind\":\"recall\",\"t\":1.25,\"validity\":\"fresh\"}],\"people\":[]}");
  }

  SECTION("a taught intent carries name and distance")
  {
    tc::PerceptionOutput out;
    tc::Intent intent;
    intent.kind = tc::IntentKind::Taught;
    intent.name = "wing_up_left";
    intent.track_id = 2;
    intent.timestamp_s = 3.5;
    intent.confidence = 0.5f;
    intent.validity = tc::Validity::Fresh;
    intent.match_distance = 0.75f;
    out.intents.push_back(intent);
    REQUIRE(tc::perception_json_line(1, out) ==
            "{\"index\":1,\"intents\":[{\"confidence\":0.5,\"distance\":0.75,\"id\":2,"
            "\"kind\":\"taught\",\"name\":\"wing_up_left\",\"t\":3.5,\"validity\":\"fresh\"}],"
            "\"people\":[]}");

    out.intents[0].match_distance.reset();
    const std::string without = tc::perception_json_line(1, out);
    REQUIRE_THAT(without, ContainsSubstring("\"name\":\"wing_up_left\""));
    REQUIRE(without.find("distance") == std::string::npos);
  }

  SECTION("a name with quotes, line breaks or control characters stays one escaped line")
  {
    // Names are validated when a taught-gesture file is loaded (not built yet). The log writer
    // must be safe without that: one line per frame, nothing a name can break out of.
    tc::PerceptionOutput out;
    tc::Intent intent;
    intent.kind = tc::IntentKind::Taught;
    intent.name = std::string("a\"}],\"people\":[{\"id\":9}]}\n{\"index\":99") + '\r' + '\t' + '\\' + '\x01';
    out.intents.push_back(intent);
    const std::string line = tc::perception_json_line(1, out);
    REQUIRE(line.find('\n') == std::string::npos);
    REQUIRE(line.find('\r') == std::string::npos);
    REQUIRE(line.find('\x01') == std::string::npos);
    REQUIRE_THAT(line, ContainsSubstring("\\n{\\\"index\\\":99")); // the break and quotes are escaped
    REQUIRE(line.rfind("\"people\":[]}") == line.size() - std::string("\"people\":[]}").size());
    // No unescaped quote lets the name end early: every quote inside it has a backslash before it
    REQUIRE(line.find("a\"}]") == std::string::npos);
  }
}
