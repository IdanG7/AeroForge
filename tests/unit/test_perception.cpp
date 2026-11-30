#include "aeroforge/config.hpp"
#include "aeroforge/perception.hpp"
#include "aeroforge/pipeline.hpp"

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

af::PipelineConfig config_with(const std::string& perception_yaml, const std::string& modules_yaml = "")
{
  return af::parse_config("pipeline:\n  input:\n    type: webcam\n" + modules_yaml + perception_yaml, "test");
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
    REQUIRE(af::get_number(c.perception[0].params, "min_track_s") == 0.5);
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
  af::Perception perception(config_with(""), false);
  REQUIRE(perception.empty());
  REQUIRE(perception.module_names().empty());

  af::Frame frame;
  frame.img = cv::Mat(48, 64, CV_8UC3, cv::Scalar(0, 0, 0));
  const af::PerceptionOutput out = perception.update(frame, {});
  REQUIRE(out.keypoints.empty());
  REQUIRE_FALSE(out.owner_id.has_value());
  REQUIRE_FALSE(out.count.has_value());
  REQUIRE(out.intents.empty());
  perception.reset();
}

TEST_CASE("Unknown and unfinished perception modules fail with a clear message", "[perception][failure]")
{
  REQUIRE_THROWS_WITH(af::Perception(config_with("  perception:\n    - type: telepathy\n"), false),
                      ContainsSubstring("telepathy") && ContainsSubstring("unknown type") &&
                          ContainsSubstring("people_count"));

  // Placeholders until their milestones land: configuring one must say so, not half-work
  for (const char* type : {"pose_rtmpose", "owner_aruco", "people_count", "gesture_arm", "keypoint_replay"})
  {
    const std::string yaml = std::string("  perception:\n    - type: ") + type + "\n";
    REQUIRE_THROWS_WITH(af::Perception(config_with(yaml), false),
                        ContainsSubstring(type) && ContainsSubstring("not implemented yet"));
  }
}

TEST_CASE("The planned detector and tracker types are known but not implemented", "[perception][failure]")
{
  REQUIRE_THROWS_WITH(af::Pipeline(config_with("", "  modules:\n    - type: person_yolox\n")),
                      ContainsSubstring("person_yolox") && ContainsSubstring("not implemented yet"));
  REQUIRE_THROWS_WITH(af::Pipeline(config_with("", "  modules:\n    - type: bytetrack\n")),
                      ContainsSubstring("bytetrack") && ContainsSubstring("not implemented yet"));
}

TEST_CASE("Intents are kept away from control", "[perception][safety]")
{
  SECTION("only gesture and voice modules count as intent sources")
  {
    REQUIRE(af::produces_intents("gesture_arm"));
    REQUIRE(af::produces_intents("gesture_taught"));
    REQUIRE(af::produces_intents("voice_commands"));
    REQUIRE_FALSE(af::produces_intents("people_count"));
    REQUIRE_FALSE(af::produces_intents("pose_rtmpose"));
    REQUIRE_FALSE(af::produces_intents("my_gesture_arm"));
  }

  SECTION("an intent source together with a controller is refused")
  {
    const auto c = config_with("  perception:\n    - type: gesture_arm\n      name: arms\n", kController);
    REQUIRE_THROWS_WITH(af::require_intents_isolated(c, true),
                        ContainsSubstring("arms") && ContainsSubstring("controller"));
    REQUIRE_NOTHROW(af::require_intents_isolated(c, false));
  }

  SECTION("every known module type is classified, and gestures are the intent sources")
  {
    std::vector<std::string> sources;
    for (const auto& known : af::perception_types())
    {
      REQUIRE(af::produces_intents(known.type) == known.produces_intents);
      if (known.produces_intents)
      {
        sources.emplace_back(known.type);
      }
    }
    REQUIRE(sources == std::vector<std::string>{"gesture_arm"});
  }

  SECTION("building the modules runs the check: no caller can skip it")
  {
    const auto c = config_with("  perception:\n    - type: gesture_arm\n      name: arms\n", kController);
    REQUIRE_THROWS_WITH(af::Perception(c, true), ContainsSubstring("produces intents"));
    // Without a controller the check passes and the placeholder is what stops it
    REQUIRE_THROWS_WITH(af::Perception(c, false), ContainsSubstring("not implemented yet"));
  }

  SECTION("perception that produces no intents may run beside a controller")
  {
    const auto c = config_with("  perception:\n    - type: people_count\n", kController);
    REQUIRE_NOTHROW(af::require_intents_isolated(c, true));
  }
}

TEST_CASE("The perception log holds results per frame and no image data", "[perception][recording]")
{
  af::PerceptionOutput out;
  af::Keypoints kp;
  kp.validity = af::Validity::Fresh;
  kp.points[9] = cv::Point3f(120.5f, 80.0f, 0.9f); // left wrist
  out.keypoints[4] = kp;
  out.owner_id = 4;
  out.owner_validity = af::Validity::Predicted;
  out.count = af::PeopleCount{2, 3, af::Validity::Fresh};
  af::Intent intent;
  intent.kind = af::IntentKind::PointLeft;
  intent.track_id = 4;
  intent.timestamp_s = 1.25;
  intent.confidence = 0.8f;
  intent.validity = af::Validity::Fresh;
  intent.bearing_deg = -90.0;
  out.intents.push_back(intent);

  const std::string line = af::perception_json_line(7, out);
  REQUIRE(line.find('\n') == std::string::npos);
  REQUIRE_THAT(line, ContainsSubstring("\"index\":7"));
  REQUIRE_THAT(line, ContainsSubstring("\"id\":4"));
  REQUIRE_THAT(line, ContainsSubstring("120.5"));
  REQUIRE_THAT(line, ContainsSubstring("\"low\":2") && ContainsSubstring("\"high\":3"));
  REQUIRE_THAT(line, ContainsSubstring("point_left") && ContainsSubstring("\"bearing_deg\":-90.0"));

  const fs::path dir = fs::temp_directory_path() / "aeroforge_tests" / "perception_log";
  std::error_code ec;
  fs::remove_all(dir, ec);
  fs::create_directories(dir);
  const std::string path = (dir / "perception.jsonl").string();

  af::PerceptionLog log;
  log.write(0, out); // not open: ignored
  REQUIRE(log.open(path));
  log.write(7, out);
  log.write(8, af::PerceptionOutput{});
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
  af::PerceptionLog again;
  REQUIRE_FALSE(again.open(path));
  REQUIRE_FALSE(again.open(""));
}
