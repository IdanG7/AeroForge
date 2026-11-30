// B9.3: loading, validating and saving the taught-gestures file
// (plans/stage-b9-taught-gestures.md, sections 3.4 to 3.7 and 5, and the status block).
//
// The file is untrusted input, so most of this is a table of malformed files, each of which must
// be refused with a message that names the fault. The numbers in the fixtures under
// tests/data/taught/ were worked out by a separate script from the formulas of section 2.4, not
// by calling the code under test; the hostile but internally consistent files below are built
// from the synthetic postures of tests/support/synthetic_taught.hpp.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "perception/taught_internal.hpp"
#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using nlohmann::json;
using synthpose::Arm;
using synthpose::Posture;
namespace tt = tc::taught;
namespace fs = std::filesystem;

namespace
{

// ── Paths: UTF-8 strings in, std::filesystem inside ───────────────────────

fs::path to_path(const std::string& utf8)
{
  return fs::path(std::u8string(reinterpret_cast<const char8_t*>(utf8.data()), utf8.size()));
}

std::string to_utf8(const fs::path& p)
{
  const std::u8string s = p.u8string();
  return std::string(reinterpret_cast<const char*>(s.data()), s.size());
}

// A fresh folder under the temp directory, removed afterwards
class ScratchDir
{
public:
  ScratchDir()
  {
    static std::atomic<unsigned> counter{0};
    std::random_device rd;
    std::ostringstream name;
    name << "tiercel_taught_store_" << std::hex << rd() << "_" << counter.fetch_add(1) << "_"
         << std::chrono::steady_clock::now().time_since_epoch().count();
    root_ = fs::temp_directory_path() / name.str();
    fs::create_directories(root_);
  }
  ~ScratchDir()
  {
    std::error_code ec;
    fs::remove_all(root_, ec);
  }
  ScratchDir(const ScratchDir&) = delete;
  ScratchDir& operator=(const ScratchDir&) = delete;

  const fs::path& root() const { return root_; }

  // A path in the folder, as UTF-8
  std::string path(const std::string& leaf) const { return to_utf8(root_ / to_path(leaf)); }

  // Creates a subfolder with a non-ASCII name (accents, CJK, a character outside the basic
  // multilingual plane) and returns it as UTF-8
  std::string non_ascii_dir() const
  {
    const std::u8string name = u8"café_日本語_\U0001F600";
    const fs::path dir = root_ / fs::path(name);
    fs::create_directories(dir);
    return to_utf8(dir);
  }

  // Writes bytes exactly (binary), returns the path
  std::string write(const std::string& leaf, const std::string& bytes) const
  {
    const std::string p = path(leaf);
    std::ofstream out(to_path(p), std::ios::binary | std::ios::trunc);
    out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    out.close();
    REQUIRE(out.good() == true);
    return p;
  }

private:
  fs::path root_;
};

std::string read_bytes(const std::string& utf8_path)
{
  std::ifstream in(to_path(utf8_path), std::ios::binary);
  REQUIRE(in.is_open());
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

std::vector<std::string> entries(const fs::path& dir)
{
  std::vector<std::string> names;
  for (const auto& e : fs::directory_iterator(dir))
  {
    names.push_back(to_utf8(e.path().filename()));
  }
  std::sort(names.begin(), names.end());
  return names;
}

const std::string kFixtureDir = std::string(TC_SOURCE_DIR) + "/tests/data/taught/";

// ── Gestures ──────────────────────────────────────────────────────────────

tt::Setup default_setup()
{
  return tt::Setup{"mediapipe_pose", true, 0.205};
}

// A taught gesture of `posture` with clean demonstrations: every demonstration's median is the
// worked-out feature vector and the jitter is small, so the template is that vector and the
// tolerances are the floors (3 times the median jitter is below them)
tt::TaughtGesture taught(const std::string& name, const Posture& posture, int demos = 5)
{
  tt::TaughtGesture g = synthtaught::gesture_for(name, posture);
  g.created_utc = "2026-12-02T14:03:11Z";
  g.setup = default_setup();
  for (int j = 0; j < demos; ++j)
  {
    tt::Demonstration d;
    d.frames = 8 + j;
    d.median = g.centre;
    d.jitter = {3.0 + 0.1 * j, 3.5, 3.0, 3.5, 0.05, 0.05};
    g.demonstrations.push_back(d);
  }
  return g;
}

tt::TaughtFile two_gestures()
{
  return tt::TaughtFile{
      {taught("wing_up_left", synthtaught::wing_up_left()), taught("out_and_up", synthtaught::out_and_up())}};
}

// Eight poses that are clear of the fixed gestures, of rest and of each other at the floors
std::vector<synthtaught::NamedPosture> eight_poses()
{
  std::vector<synthtaught::NamedPosture> poses = synthtaught::accepted_test_poses();
  poses.push_back({"wing_up_right", Posture{Arm{6.0, 8.0}, Arm{175.0, 175.0}}});
  poses.push_back({"up_and_out", Posture{Arm{90.0, 90.0}, Arm{175.0, 175.0}}});
  poses.push_back({"elbows_out", Posture{Arm{90.0, 0.0}, Arm{90.0, 0.0}}});
  poses.push_back({"up_and_across", Posture{Arm{175.0, 175.0}, Arm{-45.0, -45.0}}});
  return poses;
}

void require_same(const tt::TaughtFile& a, const tt::TaughtFile& b)
{
  REQUIRE(a.gestures.size() == b.gestures.size());
  for (size_t g = 0; g < a.gestures.size(); ++g)
  {
    const auto& x = a.gestures[g];
    const auto& y = b.gestures[g];
    INFO("gesture " << g);
    REQUIRE(x.name == y.name);
    REQUIRE(x.created_utc == y.created_utc);
    REQUIRE(x.setup.pose_model == y.setup.pose_model);
    REQUIRE(x.setup.input_mirrored == y.setup.input_mirrored);
    REQUIRE(x.setup.frame_interval_s == y.setup.frame_interval_s);
    REQUIRE(x.centre == y.centre);
    REQUIRE(x.tolerance == y.tolerance);
    REQUIRE(x.demonstrations.size() == y.demonstrations.size());
    for (size_t d = 0; d < x.demonstrations.size(); ++d)
    {
      REQUIRE(x.demonstrations[d].frames == y.demonstrations[d].frames);
      REQUIRE(x.demonstrations[d].median == y.demonstrations[d].median);
      REQUIRE(x.demonstrations[d].jitter == y.demonstrations[d].jitter);
    }
  }
}

// An independent writer, so that hostile but consistent files can be made without save_taught_file
json numbers(const std::array<double, tt::kFeatureCount>& a)
{
  return json(std::vector<double>(a.begin(), a.end()));
}

json to_json(const tt::TaughtFile& file)
{
  json names = json::array();
  for (const char* n : tt::kFeatureNames)
  {
    names.push_back(n);
  }
  json gestures = json::array();
  for (const auto& g : file.gestures)
  {
    json demos = json::array();
    for (const auto& d : g.demonstrations)
    {
      demos.push_back({{"frames", d.frames}, {"median", numbers(d.median)}, {"jitter", numbers(d.jitter)}});
    }
    gestures.push_back({{"name", g.name},
                        {"created_utc", g.created_utc},
                        {"setup",
                         {{"pose_model", g.setup.pose_model},
                          {"input_mirrored", g.setup.input_mirrored},
                          {"frame_interval_s", g.setup.frame_interval_s}}},
                        {"demonstrations", demos},
                        {"centre", numbers(g.centre)},
                        {"tolerance", numbers(g.tolerance)}});
  }
  return {{"format", "tiercel-taught-gestures"},
          {"version", 1},
          {"features", tt::kFeaturesVersion},
          {"feature_names", names},
          {"gestures", gestures}};
}

// ── Outcomes ──────────────────────────────────────────────────────────────

struct Outcome
{
  std::string kind; // "none", "runtime_error", "invalid_argument" or "other"
  std::string message;
};

template <class F> Outcome run(F&& f)
{
  try
  {
    f();
    return {"none", ""};
  }
  catch (const std::runtime_error& e)
  {
    return {"runtime_error", e.what()};
  }
  catch (const std::invalid_argument& e)
  {
    return {"invalid_argument", e.what()};
  }
  catch (const std::exception& e)
  {
    return {"other", e.what()};
  }
}

Outcome try_load(const std::string& path, const std::optional<tt::Setup>& setup = default_setup())
{
  return run([&] { (void)tt::load_taught_file(path, setup); });
}

Outcome try_save(const std::string& path, const tt::TaughtFile& file, bool replace)
{
  return run([&] { tt::save_taught_file(path, file, replace); });
}

// ── The table of malformed files ──────────────────────────────────────────

struct Case
{
  std::string label;
  std::function<std::string(const std::string&)> make; // from the text of the valid fixture
  std::vector<std::string> expect;                     // the message names the fault
};

using Cases = std::vector<Case>;

void add_text(Cases& cases, const std::string& label, std::vector<std::string> expect,
              std::function<std::string(const std::string&)> make)
{
  cases.push_back({label, std::move(make), std::move(expect)});
}

void add_json(Cases& cases, const std::string& label, std::vector<std::string> expect,
              std::function<void(json&)> edit)
{
  cases.push_back({label,
                   [edit = std::move(edit)](const std::string& text)
                   {
                     json j = json::parse(text);
                     edit(j);
                     return j.dump();
                   },
                   std::move(expect)});
}

std::string replace_first(std::string text, const std::string& from, const std::string& to)
{
  const auto at = text.find(from);
  REQUIRE(at != std::string::npos);
  text.replace(at, from.size(), to);
  return text;
}

// A file made of the given gestures, consistent in itself
std::string file_text(const tt::TaughtFile& f)
{
  return to_json(f).dump();
}

Cases malformed_cases()
{
  Cases c;

  // ---- not a usable document ----
  add_text(c, "not JSON", {"not valid JSON"},
           [](const std::string&) { return std::string("this is not json"); });
  add_text(c, "empty file", {"empty"}, [](const std::string&) { return std::string(); });
  add_text(c, "only whitespace", {"empty"}, [](const std::string&) { return std::string("  \n\t "); });
  add_text(c, "truncated", {"not valid JSON"},
           [](const std::string& t) { return t.substr(0, t.size() / 2); });
  add_text(c, "text after the document", {"not valid JSON"}, [](const std::string& t) { return t + "\n{}"; });
  add_text(c, "byte-order mark", {"byte-order mark"},
           [](const std::string& t) { return "\xEF\xBB\xBF" + t; });
  add_text(c, "comment", {"not valid JSON"}, [](const std::string& t) { return "// edited\n" + t; });
  add_text(c, "NaN literal", {"not valid JSON"},
           [](const std::string& t) { return replace_first(t, "1.495", "NaN"); });
  add_text(c, "Infinity literal", {"not valid JSON"},
           [](const std::string& t) { return replace_first(t, "1.495", "Infinity"); });
  add_text(c, "-Infinity literal", {"not valid JSON"},
           [](const std::string& t) { return replace_first(t, "1.495", "-Infinity"); });
  add_text(c, "number past the range of a double", {"not valid JSON", "number overflow"},
           [](const std::string& t) { return replace_first(t, "1.495", "1e999"); });
  add_text(c, "number of 400 digits", {"not valid JSON", "number overflow"},
           [](const std::string& t) { return replace_first(t, "1.495", std::string(400, '9') + ".5"); });
  add_text(c, "invalid UTF-8 in a string", {"not valid JSON"},
           [](const std::string& t) { return replace_first(t, "mediapipe_pose", "mediapipe\xFF"); });
  add_text(c, "NUL byte inside the text", {"not valid JSON"},
           [](const std::string& t) { return replace_first(t, "wing_up_left", std::string("wing\0up", 7)); });
  add_text(c, "duplicate key at the top", {"duplicate key 'version'"}, [](const std::string& t)
           { return replace_first(t, "\"version\": 1,", "\"version\": 1, \"version\": 1,"); });
  add_text(c, "duplicate key in a gesture", {"duplicate key 'tolerance'"},
           [](const std::string& t) {
             return replace_first(t, "\"tolerance\": [",
                                  "\"tolerance\": [1, 2, 3, 4, 5, 6], \"tolerance\": [");
           });
  add_text(c, "duplicate key in a setup", {"duplicate key 'pose_model'"}, [](const std::string& t)
           { return replace_first(t, "\"pose_model\": ", "\"pose_model\": \"x\", \"pose_model\": "); });
  add_text(c, "nesting 7 deep", {"nested deeper than 6"},
           [](const std::string&) { return std::string("[[[[[[[0]]]]]]]"); });
  add_text(c, "nesting 60000 deep", {"nested deeper than 6"},
           [](const std::string&) { return std::string(60000, '['); });
  add_text(c, "objects 1000 deep", {"nested deeper than 6"},
           [](const std::string&)
           {
             std::string s;
             for (int i = 0; i < 1000; ++i)
             {
               s += "{\"a\":";
             }
             return s;
           });
  add_text(c, "brackets in strings do not count as nesting", {"format"},
           [](const std::string&) { return std::string("{\"format\":\"[[[[[[[[[[[[\"}"); });
  add_text(c, "the top level is an array", {"must be an object"},
           [](const std::string&) { return std::string("[]"); });
  add_text(c, "the top level is a number", {"must be an object"},
           [](const std::string&) { return std::string("42"); });
  add_text(c, "the top level is null", {"must be an object"},
           [](const std::string&) { return std::string("null"); });

  // ---- header ----
  add_json(c, "format missing", {"missing key 'format'"}, [](json& j) { j.erase("format"); });
  add_json(c, "format wrong", {"format", "tiercel-taught-gestures"},
           [](json& j) { j["format"] = "something-else"; });
  add_json(c, "format not a string", {"format", "string"}, [](json& j) { j["format"] = 1; });
  add_json(c, "version missing", {"missing key 'version'"}, [](json& j) { j.erase("version"); });
  add_json(c, "version newer", {"written by a newer Tiercel", "version 2"},
           [](json& j) { j["version"] = 2; });
  add_json(c, "version far newer", {"written by a newer Tiercel"}, [](json& j) { j["version"] = 1000000; });
  add_json(c, "version zero", {"version", "0"}, [](json& j) { j["version"] = 0; });
  add_json(c, "version negative", {"version", "-1"}, [](json& j) { j["version"] = -1; });
  add_json(c, "version a string", {"version", "integer"}, [](json& j) { j["version"] = "1"; });
  add_json(c, "version a float", {"version", "integer"}, [](json& j) { j["version"] = 1.0; });
  add_json(c, "features wrong", {"features", "arm_angles_v1"},
           [](json& j) { j["features"] = "arm_angles_v2"; });
  add_json(c, "features missing", {"missing key 'features'"}, [](json& j) { j.erase("features"); });
  add_json(c, "feature_names reordered", {"feature_names[0]", "upper_left_deg"},
           [](json& j) { std::swap(j["feature_names"][0], j["feature_names"][1]); });
  add_json(c, "feature_names short", {"feature_names", "6"}, [](json& j) { j["feature_names"].erase(5); });
  add_json(c, "feature_names long", {"feature_names", "6"},
           [](json& j) { j["feature_names"].push_back("x"); });
  add_json(c, "feature_names not an array", {"feature_names", "array"},
           [](json& j) { j["feature_names"] = "x"; });
  add_json(c, "feature_names holds a number", {"feature_names[2]"},
           [](json& j) { j["feature_names"][2] = 7; });
  add_json(c, "unknown key at the top", {"unknown key 'extra'"}, [](json& j) { j["extra"] = 1; });
  add_json(c, "gestures missing", {"missing key 'gestures'"}, [](json& j) { j.erase("gestures"); });

  // ---- gestures ----
  add_json(c, "gestures empty", {"gestures", "at least 1"}, [](json& j) { j["gestures"] = json::array(); });
  add_json(c, "gestures not an array", {"gestures", "array"}, [](json& j) { j["gestures"] = 5; });
  add_json(c, "nine gestures", {"gestures", "at most 8"},
           [](json& j)
           {
             const json one = j["gestures"][0];
             j["gestures"] = json::array();
             for (int i = 0; i < 9; ++i)
             {
               json g = one;
               g["name"] = "gesture_" + std::to_string(i);
               j["gestures"].push_back(g);
             }
           });
  add_json(c, "five thousand gestures", {"gestures", "at most 8"},
           [](json& j)
           {
             j["gestures"] = json::array();
             for (int i = 0; i < 5000; ++i)
             {
               j["gestures"].push_back(1);
             }
           });
  add_json(c, "a gesture that is a number", {"gestures[1]", "object"}, [](json& j) { j["gestures"][1] = 3; });
  add_json(c, "a gesture that is null", {"gestures[0]", "object"},
           [](json& j) { j["gestures"][0] = nullptr; });
  add_json(c, "unknown key in a gesture", {"gestures[1]", "unknown key 'comment'"},
           [](json& j) { j["gestures"][1]["comment"] = "hand edited"; });
  add_json(c, "gesture without name", {"gestures[0]", "missing key 'name'"},
           [](json& j) { j["gestures"][0].erase("name"); });
  add_json(c, "gesture without centre", {"gestures[0]", "missing key 'centre'"},
           [](json& j) { j["gestures"][0].erase("centre"); });
  add_json(c, "gesture without tolerance", {"gestures[0]", "missing key 'tolerance'"},
           [](json& j) { j["gestures"][0].erase("tolerance"); });
  add_json(c, "gesture without demonstrations", {"gestures[0]", "missing key 'demonstrations'"},
           [](json& j) { j["gestures"][0].erase("demonstrations"); });
  add_json(c, "gesture without setup", {"gestures[0]", "missing key 'setup'"},
           [](json& j) { j["gestures"][0].erase("setup"); });
  add_json(c, "gesture without created_utc", {"gestures[0]", "missing key 'created_utc'"},
           [](json& j) { j["gestures"][0].erase("created_utc"); });

  // ---- names ----
  const std::vector<std::pair<std::string, std::string>> bad_names = {
      {"", "empty"},
      {"a", "a"},
      {"A_b", "A_b"},
      {"Wing", "Wing"},
      {"1abc", "1abc"},
      {"_abc", "_abc"},
      {"has space", "has space"},
      {"with-dash", "with-dash"},
      {"line\nbreak", "line"},
      {"tab\there", "tab"},
      {"quote\"d", "quote"},
      {"back\\slash", "back"},
      {"caf\xC3\xA9", "caf"},
      {std::string(33, 'a'), "32"},
      {std::string(65, 'a'), "64"},
      {"x\x01y", "x"},
  };
  for (const auto& [name, mention] : bad_names)
  {
    add_json(c, "name '" + mention + "' (" + std::to_string(name.size()) + " bytes)", {"gestures[0].name"},
             [name = name](json& j) { j["gestures"][0]["name"] = name; });
  }
  for (const char* reserved : tt::kReservedNames)
  {
    add_json(c, std::string("reserved name ") + reserved, {"gestures[0].name", "reserved", reserved},
             [reserved](json& j) { j["gestures"][0]["name"] = reserved; });
  }
  add_json(c, "name not a string", {"gestures[0].name", "string"},
           [](json& j) { j["gestures"][0]["name"] = 12; });
  add_json(c, "duplicate name", {"gestures[1].name", "duplicate", "wing_up_left"},
           [](json& j) { j["gestures"][1]["name"] = "wing_up_left"; });

  // ---- created_utc ----
  const std::vector<std::string> bad_dates = {"",
                                              "yesterday",
                                              "2026-12-02",
                                              "2026-12-02 14:03:11",
                                              "2026-12-02T14:03:11",
                                              "2026-12-02T14:03:11+01:00",
                                              "2026-12-02T14:03:11.5Z",
                                              "2026-13-02T14:03:11Z",
                                              "2026-00-02T14:03:11Z",
                                              "2026-12-32T14:03:11Z",
                                              "2026-12-00T14:03:11Z",
                                              "2026-02-29T14:03:11Z",
                                              "2026-04-31T14:03:11Z",
                                              "2026-12-02T24:03:11Z",
                                              "2026-12-02T14:60:11Z",
                                              "2026-12-02T14:03:61Z",
                                              "2026-12-0aT14:03:11Z",
                                              "0000-12-02T14:03:11Z"};
  for (const auto& d : bad_dates)
  {
    add_json(c, "created_utc '" + d + "'", {"gestures[0].created_utc"},
             [d](json& j) { j["gestures"][0]["created_utc"] = d; });
  }
  add_json(c, "created_utc not a string", {"gestures[0].created_utc", "string"},
           [](json& j) { j["gestures"][0]["created_utc"] = 20261202; });

  // ---- setup ----
  add_json(c, "setup not an object", {"gestures[0].setup", "object"},
           [](json& j) { j["gestures"][0]["setup"] = "x"; });
  add_json(c, "setup without pose_model", {"gestures[0].setup", "missing key 'pose_model'"},
           [](json& j) { j["gestures"][0]["setup"].erase("pose_model"); });
  add_json(c, "setup without input_mirrored", {"gestures[0].setup", "missing key 'input_mirrored'"},
           [](json& j) { j["gestures"][0]["setup"].erase("input_mirrored"); });
  add_json(c, "setup without frame_interval_s", {"gestures[0].setup", "missing key 'frame_interval_s'"},
           [](json& j) { j["gestures"][0]["setup"].erase("frame_interval_s"); });
  add_json(c, "unknown key in setup", {"gestures[0].setup", "unknown key 'camera'"},
           [](json& j) { j["gestures"][0]["setup"]["camera"] = "usb"; });
  add_json(c, "pose_model empty", {"gestures[0].setup.pose_model"},
           [](json& j) { j["gestures"][0]["setup"]["pose_model"] = ""; });
  add_json(c, "pose_model 65 bytes", {"gestures[0].setup.pose_model", "64"},
           [](json& j) { j["gestures"][0]["setup"]["pose_model"] = std::string(65, 'm'); });
  add_json(c, "pose_model with a line break", {"gestures[0].setup.pose_model"},
           [](json& j) { j["gestures"][0]["setup"]["pose_model"] = "mediapipe\npose"; });
  add_json(c, "pose_model non-ASCII", {"gestures[0].setup.pose_model"},
           [](json& j) { j["gestures"][0]["setup"]["pose_model"] = "p\xC3\xB6se"; });
  add_json(c, "pose_model a number", {"gestures[0].setup.pose_model", "string"},
           [](json& j) { j["gestures"][0]["setup"]["pose_model"] = 3; });
  add_json(c, "input_mirrored a string", {"gestures[0].setup.input_mirrored", "true or false"},
           [](json& j) { j["gestures"][0]["setup"]["input_mirrored"] = "yes"; });
  add_json(c, "input_mirrored a number", {"gestures[0].setup.input_mirrored", "true or false"},
           [](json& j) { j["gestures"][0]["setup"]["input_mirrored"] = 1; });
  add_json(c, "frame_interval_s zero", {"gestures[0].setup.frame_interval_s"},
           [](json& j) { j["gestures"][0]["setup"]["frame_interval_s"] = 0.0; });
  add_json(c, "frame_interval_s negative", {"gestures[0].setup.frame_interval_s"},
           [](json& j) { j["gestures"][0]["setup"]["frame_interval_s"] = -0.2; });
  add_json(c, "frame_interval_s over 10 s", {"gestures[0].setup.frame_interval_s"},
           [](json& j) { j["gestures"][0]["setup"]["frame_interval_s"] = 10.5; });
  add_json(c, "frame_interval_s a string", {"gestures[0].setup.frame_interval_s", "number"},
           [](json& j) { j["gestures"][0]["setup"]["frame_interval_s"] = "0.2"; });
  add_json(c, "frame_interval_s null", {"gestures[0].setup.frame_interval_s", "number"},
           [](json& j) { j["gestures"][0]["setup"]["frame_interval_s"] = nullptr; });

  // ---- demonstrations ----
  add_json(c, "demonstrations not an array", {"gestures[0].demonstrations", "array"},
           [](json& j) { j["gestures"][0]["demonstrations"] = 5; });
  add_json(c, "two demonstrations", {"gestures[0].demonstrations", "at least 3"},
           [](json& j)
           {
             auto& d = j["gestures"][0]["demonstrations"];
             d.erase(d.begin() + 2, d.end());
           });
  add_json(c, "no demonstrations", {"gestures[0].demonstrations", "at least 3"},
           [](json& j) { j["gestures"][0]["demonstrations"] = json::array(); });
  add_json(c, "twenty-one demonstrations", {"gestures[0].demonstrations", "at most 20"},
           [](json& j)
           {
             const json one = j["gestures"][0]["demonstrations"][0];
             j["gestures"][0]["demonstrations"] = json::array();
             for (int i = 0; i < 21; ++i)
             {
               j["gestures"][0]["demonstrations"].push_back(one);
             }
           });
  add_json(c, "a demonstration that is a string", {"gestures[0].demonstrations[1]", "object"},
           [](json& j) { j["gestures"][0]["demonstrations"][1] = "x"; });
  add_json(c, "unknown key in a demonstration", {"gestures[0].demonstrations[2]", "unknown key 'note'"},
           [](json& j) { j["gestures"][0]["demonstrations"][2]["note"] = "x"; });
  add_json(c, "demonstration without frames", {"gestures[0].demonstrations[2]", "missing key 'frames'"},
           [](json& j) { j["gestures"][0]["demonstrations"][2].erase("frames"); });
  add_json(c, "demonstration without median", {"gestures[0].demonstrations[2]", "missing key 'median'"},
           [](json& j) { j["gestures"][0]["demonstrations"][2].erase("median"); });
  add_json(c, "demonstration without jitter", {"gestures[0].demonstrations[2]", "missing key 'jitter'"},
           [](json& j) { j["gestures"][0]["demonstrations"][2].erase("jitter"); });
  const std::vector<std::pair<std::string, json>> bad_frames = {
      {"2", 2},          {"0", 0},
      {"-5", -5},        {"1.5", 1.5},
      {"a string", "9"}, {"true", true},
      {"null", nullptr}, {"10001", 10001},
      {"1e30", 1e30},    {"huge integer", 9223372036854775807LL}};
  for (const auto& [label, value] : bad_frames)
  {
    add_json(c, "frames " + label, {"gestures[0].demonstrations[1].frames"},
             [value = value](json& j) { j["gestures"][0]["demonstrations"][1]["frames"] = value; });
  }
  add_json(c, "median of 5 numbers", {"gestures[0].demonstrations[1].median", "6"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"].erase(5); });
  add_json(c, "median of 7 numbers", {"gestures[0].demonstrations[1].median", "6"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"].push_back(1.0); });
  add_json(c, "median not an array", {"gestures[0].demonstrations[1].median", "array"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"] = 1.0; });
  add_json(c, "median holds a string", {"gestures[0].demonstrations[1].median[3]", "number"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][3] = "8"; });
  add_json(c, "median holds null", {"gestures[0].demonstrations[1].median[3]"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][3] = nullptr; });
  add_json(c, "median holds true", {"gestures[0].demonstrations[1].median[0]", "number"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][0] = true; });
  add_json(c, "median angle 181", {"gestures[0].demonstrations[1].median[0]", "outside"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][0] = 181.0; });
  add_json(c, "median angle -180", {"gestures[0].demonstrations[1].median[2]", "outside"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][2] = -180.0; });
  add_json(c, "median angle 1e300", {"gestures[0].demonstrations[1].median[1]", "outside"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][1] = 1e300; });
  add_json(c, "median reach negative", {"gestures[0].demonstrations[1].median[4]", "outside"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][4] = -0.1; });
  add_json(c, "median reach 5.5", {"gestures[0].demonstrations[1].median[5]", "outside"},
           [](json& j) { j["gestures"][0]["demonstrations"][1]["median"][5] = 5.5; });
  add_json(c, "jitter of 5 numbers", {"gestures[0].demonstrations[3].jitter", "6"},
           [](json& j) { j["gestures"][0]["demonstrations"][3]["jitter"].erase(0); });
  add_json(c, "jitter negative", {"gestures[0].demonstrations[3].jitter[1]", "outside"},
           [](json& j) { j["gestures"][0]["demonstrations"][3]["jitter"][1] = -1.0; });
  add_json(c, "jitter angle above a third of the cap",
           {"gestures[0].demonstrations[3].jitter[2]", "moved during"},
           [](json& j) { j["gestures"][0]["demonstrations"][3]["jitter"][2] = 10.5; });
  add_json(c, "jitter reach above a third of the cap",
           {"gestures[0].demonstrations[3].jitter[5]", "moved during"},
           [](json& j) { j["gestures"][0]["demonstrations"][3]["jitter"][5] = 0.25; });
  add_json(c, "jitter angle 400", {"gestures[0].demonstrations[3].jitter[0]"},
           [](json& j) { j["gestures"][0]["demonstrations"][3]["jitter"][0] = 400.0; });

  // ---- centre and tolerance ----
  add_json(c, "centre of 5 numbers", {"gestures[0].centre", "6"},
           [](json& j) { j["gestures"][0]["centre"].erase(5); });
  add_json(c, "centre not an array", {"gestures[0].centre", "array"},
           [](json& j) { j["gestures"][0]["centre"] = 3; });
  add_json(c, "centre holds null", {"gestures[0].centre[2]"},
           [](json& j) { j["gestures"][0]["centre"][2] = nullptr; });
  add_json(c, "centre angle out of range", {"gestures[0].centre[0]", "outside"},
           [](json& j) { j["gestures"][0]["centre"][0] = 185.0; });
  add_json(c, "centre angle edited by 0.5 degrees", {"gestures[0].centre[1]", "recomputed"}, [](json& j)
           { j["gestures"][0]["centre"][1] = j["gestures"][0]["centre"][1].get<double>() + 0.5; });
  add_json(c, "centre angle edited by 40 degrees", {"gestures[0].centre[2]", "recomputed"}, [](json& j)
           { j["gestures"][0]["centre"][2] = j["gestures"][0]["centre"][2].get<double>() + 40.0; });
  add_json(c, "centre reach edited by 0.05", {"gestures[0].centre[4]", "recomputed"}, [](json& j)
           { j["gestures"][0]["centre"][4] = j["gestures"][0]["centre"][4].get<double>() + 0.05; });
  add_json(c, "tolerance of 7 numbers", {"gestures[0].tolerance", "6"},
           [](json& j) { j["gestures"][0]["tolerance"].push_back(1.0); });
  add_json(c, "tolerance not an array", {"gestures[0].tolerance", "array"},
           [](json& j) { j["gestures"][0]["tolerance"] = "wide"; });
  add_json(c, "tolerance holds a string", {"gestures[0].tolerance[3]", "number"},
           [](json& j) { j["gestures"][0]["tolerance"][3] = "12"; });
  add_json(c, "tolerance angle zero", {"gestures[0].tolerance[0]"},
           [](json& j) { j["gestures"][0]["tolerance"][0] = 0.0; });
  add_json(c, "tolerance angle negative", {"gestures[0].tolerance[0]"},
           [](json& j) { j["gestures"][0]["tolerance"][0] = -12.0; });
  add_json(c, "tolerance angle below the floor", {"gestures[0].tolerance[1]", "floor"},
           [](json& j) { j["gestures"][0]["tolerance"][1] = 11.9; });
  add_json(c, "tolerance angle above the cap", {"gestures[0].tolerance[2]", "cap"},
           [](json& j) { j["gestures"][0]["tolerance"][2] = 30.1; });
  add_json(c, "tolerance reach below the floor", {"gestures[0].tolerance[4]", "floor"},
           [](json& j) { j["gestures"][0]["tolerance"][4] = 0.19; });
  add_json(c, "tolerance reach above the cap", {"gestures[0].tolerance[5]", "cap"},
           [](json& j) { j["gestures"][0]["tolerance"][5] = 0.61; });
  add_json(c, "tolerance reach at the old cap", {"gestures[0].tolerance[5]", "recomputed"},
           [](json& j) { j["gestures"][0]["tolerance"][5] = 0.45; });
  add_json(c, "tolerance within limits but not what the demonstrations give",
           {"gestures[0].tolerance[0]", "recomputed"},
           [](json& j) { j["gestures"][0]["tolerance"][0] = 20.0; });
  add_json(c, "tolerance widened on the second gesture", {"gestures[1].tolerance[3]", "recomputed"},
           [](json& j) { j["gestures"][1]["tolerance"][3] = 25.0; });
  add_json(c, "demonstrations too different from each other", {"gestures[0]", "upper_left_deg", "varied by"},
           [](json& j)
           {
             // medians 100, 175 x4: a spread of 75 degrees, over the cap of 30 even before 1.5 times
             j["gestures"][0]["demonstrations"][0]["median"][0] = 100.0;
           });
  add_json(c, "reach too different between demonstrations", {"gestures[0]", "reach_left_sw", "varied by"},
           [](json& j) { j["gestures"][0]["demonstrations"][0]["median"][4] = 0.5; });

  // ---- hostile, internally consistent files: the separation checks run again on load ----
  add_text(c, "hand-written Y pose (overlaps recall)", {"gestures[0]", "y_pose", "recall"},
           [](const std::string&) { return file_text({{taught("y_pose", synthtaught::y_pose())}}); });
  add_text(c, "hand-written cactus (overlaps recall)", {"gestures[0]", "cactus", "recall"},
           [](const std::string&) { return file_text({{taught("cactus", synthtaught::cactus())}}); });
  add_text(c, "hand-written arms at rest", {"gestures[0]", "rest_pose", "arms at rest"},
           [](const std::string&)
           { return file_text({{taught("rest_pose", synthtaught::arms_at_rest())}}); });
  add_text(c, "second gesture overlaps recall", {"gestures[1]", "y_pose", "recall"},
           [](const std::string&)
           {
             return file_text({{taught("wing_up_left", synthtaught::wing_up_left()),
                                taught("y_pose", synthtaught::y_pose())}});
           });
  add_text(c, "two gestures too close to each other",
           {"gestures[1]", "out_up_copy", "too close", "out_and_up"},
           [](const std::string&)
           {
             return file_text({{taught("out_and_up", synthtaught::out_and_up()),
                                taught("out_up_copy", Posture{Arm{165.0, 165.0}, Arm{90.0, 90.0}})}});
           });
  add_text(c, "the same pose taught twice", {"gestures[1]", "too close"},
           [](const std::string&)
           {
             return file_text({{taught("wing_up_left", synthtaught::wing_up_left()),
                                taught("wing_again", synthtaught::wing_up_left())}});
           });
  return c;
}

// ── The default location, with a controlled environment ───────────────────

class EnvVar
{
public:
  explicit EnvVar(std::string name) : name_(std::move(name)) { old_ = get(name_); }
  ~EnvVar()
  {
    if (old_)
    {
      set(*old_);
    }
    else
    {
      unset();
    }
  }
  EnvVar(const EnvVar&) = delete;
  EnvVar& operator=(const EnvVar&) = delete;

#ifdef _WIN32
  static std::optional<fs::path> get(const std::string& name)
  {
    const std::wstring wide(name.begin(), name.end());
    wchar_t* value = nullptr;
    size_t size = 0;
    if (_wdupenv_s(&value, &size, wide.c_str()) != 0 || value == nullptr)
    {
      return std::nullopt;
    }
    fs::path result(value);
    std::free(value);
    return result;
  }
  void set(const fs::path& value) const
  {
    const std::wstring wide(name_.begin(), name_.end());
    (void)_wputenv_s(wide.c_str(), value.c_str());
  }
  void unset() const
  {
    const std::wstring wide(name_.begin(), name_.end());
    (void)_wputenv_s(wide.c_str(), L"");
  }
#else
  static std::optional<fs::path> get(const std::string& name)
  {
    const char* value = std::getenv(name.c_str());
    if (value == nullptr)
    {
      return std::nullopt;
    }
    return fs::path(value);
  }
  void set(const fs::path& value) const { (void)setenv(name_.c_str(), value.c_str(), 1); }
  void unset() const { (void)unsetenv(name_.c_str()); }
#endif

  void set_value(const fs::path& value) const { set(value); }
  void clear() const { unset(); }

private:
  std::string name_;
  std::optional<fs::path> old_;
};

} // namespace

// ── Round trip ────────────────────────────────────────────────────────────

TEST_CASE("A saved file loads back exactly", "[taught][store]")
{
  ScratchDir dir;
  const tt::TaughtFile original = two_gestures();
  const std::string path = dir.path("taught.json");

  tt::save_taught_file(path, original, false);
  const tt::TaughtFile loaded = tt::load_taught_file(path, default_setup());
  require_same(original, loaded);

  // Saving what was loaded gives the same bytes: no digit is lost on the way
  const std::string again = dir.path("again.json");
  tt::save_taught_file(again, loaded, false);
  REQUIRE(read_bytes(again) == read_bytes(path));
}

TEST_CASE("Numbers that need all their digits survive a round trip", "[taught][store]")
{
  ScratchDir dir;
  tt::TaughtGesture g = taught("wing_up_left", synthtaught::wing_up_left());
  g.setup.frame_interval_s = 1.0 / 3.0;
  for (auto& d : g.demonstrations)
  {
    d.jitter = {1.0 / 3.0, 2.0 / 3.0, 3.1415926535897931, 0.1 + 0.2, 1.0 / 21.0, 1.0 / 19.0};
  }
  const tt::TaughtFile original{{g}};
  const std::string path = dir.path("digits.json");
  tt::save_taught_file(path, original, false);
  require_same(original, tt::load_taught_file(path, default_setup()));
}

TEST_CASE("The fixture file loads, and saving it writes the same bytes", "[taught][store]")
{
  const std::string path = kFixtureDir + "example_v1.json";
  const tt::TaughtFile file = tt::load_taught_file(path, default_setup());

  REQUIRE(file.gestures.size() == 2);
  const auto& wing = file.gestures[0];
  REQUIRE(wing.name == "wing_up_left");
  REQUIRE(wing.created_utc == "2026-12-02T14:03:11Z");
  REQUIRE(wing.setup.pose_model == "mediapipe_pose");
  REQUIRE(wing.setup.input_mirrored == true);
  REQUIRE(wing.setup.frame_interval_s == 0.205);
  REQUIRE(wing.demonstrations.size() == 5);
  REQUIRE(wing.demonstrations[0].frames == 9);
  REQUIRE(wing.demonstrations[0].median[0] == 174.0);
  REQUIRE(wing.demonstrations[0].jitter[4] == 0.055);
  // worked out by hand: template of the five demonstrations, tolerances at the floors
  REQUIRE(wing.centre[0] == 175.0);
  REQUIRE(wing.centre[4] == 1.5);
  REQUIRE(wing.tolerance[0] == tt::kAngleToleranceFloorDeg);
  REQUIRE(wing.tolerance[5] == tt::kReachToleranceFloorSw);
  REQUIRE(file.gestures[1].name == "out_and_up");
  REQUIRE(file.gestures[1].centre[2] == 90.0);

  ScratchDir dir;
  const std::string out = dir.path("out.json");
  tt::save_taught_file(out, file, false);
  REQUIRE(read_bytes(out) == read_bytes(path));
}

TEST_CASE("Hand-made fixtures that must be refused are refused", "[taught][store]")
{
  const auto recall = try_load(kFixtureDir + "bad_overlaps_recall.json");
  CHECK(recall.kind == "runtime_error");
  CHECK_THAT(recall.message, ContainsSubstring("y_pose"));
  CHECK_THAT(recall.message, ContainsSubstring("recall"));

  const auto newer = try_load(kFixtureDir + "bad_newer_version.json");
  CHECK(newer.kind == "runtime_error");
  CHECK_THAT(newer.message, ContainsSubstring("written by a newer Tiercel"));

  const auto unknown = try_load(kFixtureDir + "bad_unknown_key.json");
  CHECK(unknown.kind == "runtime_error");
  CHECK_THAT(unknown.message, ContainsSubstring("unknown key 'comment'"));
  CHECK_THAT(unknown.message, ContainsSubstring("gestures[1]"));
}

TEST_CASE("The largest legal file fits inside the size limit", "[taught][store]")
{
  // 8 gestures of 20 demonstrations with numbers that need every digit, the longest name and
  // the longest pose model name: the worst case for the size
  const auto poses = eight_poses();
  REQUIRE(poses.size() == tt::kMaxGestures);
  tt::TaughtFile file;
  for (const auto& p : poses)
  {
    tt::TaughtGesture g = taught(p.name, p.posture, tt::kMaxDemonstrations);
    g.name = (p.name + std::string(tt::kMaxNameLength, 'x')).substr(0, tt::kMaxNameLength);
    g.setup.pose_model = std::string(tt::kMaxStringBytes, 'm');
    g.setup.frame_interval_s = 0.20512345678901234;
    for (auto& d : g.demonstrations)
    {
      d.frames = 9999;
      d.jitter = {3.1234567890123456, 3.2345678901234567,   3.3456789012345678,
                  3.4567890123456789, 0.051234567890123456, 0.052345678901234567};
    }
    file.gestures.push_back(g);
  }

  ScratchDir dir;
  const std::string path = dir.path("largest.json");
  tt::save_taught_file(path, file, false);
  const auto size = fs::file_size(to_path(path));
  INFO("largest legal file: " << size << " bytes of " << tt::kMaxFileBytes);
  REQUIRE(size < tt::kMaxFileBytes);
  tt::TaughtFile again =
      tt::load_taught_file(path, tt::Setup{std::string(tt::kMaxStringBytes, 'm'), true, 0.2});
  require_same(file, again);
}

// ── Saving ────────────────────────────────────────────────────────────────

TEST_CASE("Saving refuses to overwrite a file unless asked", "[taught][store]")
{
  ScratchDir dir;
  const std::string path = dir.path("taught.json");
  const tt::TaughtFile first{{taught("wing_up_left", synthtaught::wing_up_left())}};
  const tt::TaughtFile second = two_gestures();

  tt::save_taught_file(path, first, false);
  const std::string before = read_bytes(path);

  const auto refused = try_save(path, second, false);
  CHECK(refused.kind == "runtime_error");
  CHECK_THAT(refused.message, ContainsSubstring("already exists"));
  CHECK_THAT(refused.message, ContainsSubstring("replace"));
  CHECK(read_bytes(path) == before);
  CHECK(entries(dir.root()) == std::vector<std::string>{"taught.json"});

  tt::save_taught_file(path, second, true);
  require_same(second, tt::load_taught_file(path, default_setup()));
  CHECK(read_bytes(path) != before);
  CHECK(entries(dir.root()) == std::vector<std::string>{"taught.json"});

  // replace = true on a path that does not exist yet is just a save
  const std::string fresh = dir.path("fresh.json");
  tt::save_taught_file(fresh, first, true);
  require_same(first, tt::load_taught_file(fresh, default_setup()));
}

TEST_CASE("A save that fails leaves no temporary file and the old file untouched", "[taught][store]")
{
  ScratchDir dir;
  const std::string path = dir.path("taught.json");
  tt::save_taught_file(path, two_gestures(), false);
  const std::string before = read_bytes(path);

  // a gesture that overlaps recall: the file would be refused on load, so it is not written
  const tt::TaughtFile bad{{taught("y_pose", synthtaught::y_pose())}};
  const auto refused = try_save(path, bad, true);
  CHECK(refused.kind == "invalid_argument");
  CHECK_THAT(refused.message, ContainsSubstring("recall"));
  CHECK(read_bytes(path) == before);
  CHECK(entries(dir.root()) == std::vector<std::string>{"taught.json"});

  // the target is a folder
  fs::create_directories(dir.root() / "a_folder");
  const auto folder = try_save(dir.path("a_folder"), two_gestures(), true);
  CHECK(folder.kind == "runtime_error");
  CHECK(entries(dir.root()) == (std::vector<std::string>{"a_folder", "taught.json"}));
  CHECK(entries(dir.root() / "a_folder").empty());

  // the parent "folder" is a file
  const auto under_file = try_save(dir.path("taught.json/inner.json"), two_gestures(), true);
  CHECK(under_file.kind == "runtime_error");
  CHECK(entries(dir.root()) == (std::vector<std::string>{"a_folder", "taught.json"}));
  CHECK(read_bytes(path) == before);
}

TEST_CASE("Saving creates the folder it needs", "[taught][store]")
{
  ScratchDir dir;
  const std::string path = dir.path("one/two/taught.json");
  tt::save_taught_file(path, two_gestures(), false);
  require_same(two_gestures(), tt::load_taught_file(path, default_setup()));
}

// ── The temporary file is created, never opened ───────────────────────────

// A symbolic link at `link` pointing to `to`; false where this system does not allow one (Windows
// without the privilege)
bool make_symlink(const fs::path& to, const fs::path& link)
{
  std::error_code ec;
  fs::create_symlink(to, link, ec);
  return !ec;
}

TEST_CASE("A new file is created, and a name that is taken is never opened", "[taught][store]")
{
  ScratchDir dir;
  const fs::path fresh = dir.root() / "fresh.bin";
  CHECK(tt::detail::write_new_file(fresh, "abc"));
  CHECK(read_bytes(to_utf8(fresh)) == "abc");

  // The name is taken by a file: it is left as it was
  CHECK_FALSE(tt::detail::write_new_file(fresh, "overwritten"));
  CHECK(read_bytes(to_utf8(fresh)) == "abc");

  // The name is taken by a folder
  fs::create_directories(dir.root() / "folder");
  CHECK_FALSE(tt::detail::write_new_file(dir.root() / "folder", "x"));
  CHECK(fs::is_directory(dir.root() / "folder"));

  // Any other failure is an error, not a false
  CHECK_THROWS_AS(tt::detail::write_new_file(dir.root() / "no_such_folder" / "x.bin", "x"),
                  std::runtime_error);

  CHECK(entries(dir.root()) == (std::vector<std::string>{"folder", "fresh.bin"}));
}

TEST_CASE("A finished file is moved to a free name, and never over a name that is taken", "[taught][store]")
{
  ScratchDir dir;
  const fs::path from = dir.root() / "new.tmp";
  const fs::path to = dir.root() / "taught.json";
  REQUIRE(tt::detail::write_new_file(from, "new"));

  // Another process created the target after the save looked: it is left as it was
  REQUIRE(tt::detail::write_new_file(to, "theirs"));
  CHECK_FALSE(tt::detail::move_to_free_name(from, to));
  CHECK(read_bytes(to_utf8(to)) == "theirs");
  CHECK(read_bytes(to_utf8(from)) == "new");

  // A folder at the target
  fs::create_directories(dir.root() / "folder");
  CHECK_FALSE(tt::detail::move_to_free_name(from, dir.root() / "folder"));
  CHECK(fs::is_directory(dir.root() / "folder"));
  CHECK(read_bytes(to_utf8(from)) == "new");

  // A free name
  const fs::path free_name = dir.root() / "free.json";
  CHECK(tt::detail::move_to_free_name(from, free_name));
  CHECK(read_bytes(to_utf8(free_name)) == "new");
  CHECK_FALSE(fs::exists(from));

  // A source that is not there is an error, not a false
  CHECK_THROWS_AS(tt::detail::move_to_free_name(dir.root() / "missing.tmp", dir.root() / "other.json"),
                  std::runtime_error);
}

TEST_CASE("A symbolic link at the temporary name is not followed", "[taught][store]")
{
  ScratchDir dir;
  const fs::path victim = dir.root() / "victim.txt";
  dir.write("victim.txt", "precious");
  if (!make_symlink(victim, dir.root() / "link.tmp"))
  {
    SKIP("this system does not let this user create symbolic links");
  }
  CHECK_FALSE(tt::detail::write_new_file(dir.root() / "link.tmp", "overwritten"));
  CHECK(read_bytes(to_utf8(victim)) == "precious");

  // A link to nothing: creating through it would make the file it points to
  const fs::path missing = dir.root() / "never_created.txt";
  REQUIRE(make_symlink(missing, dir.root() / "dangling.tmp"));
  CHECK_FALSE(tt::detail::write_new_file(dir.root() / "dangling.tmp", "x"));
  CHECK_FALSE(fs::exists(missing));
}

TEST_CASE("A dangling symbolic link at the target counts as an existing file", "[taught][store]")
{
  ScratchDir dir;
  const fs::path missing = dir.root() / "gone.json";
  if (!make_symlink(missing, dir.root() / "taught.json"))
  {
    SKIP("this system does not let this user create symbolic links");
  }
  const auto refused = try_save(dir.path("taught.json"), two_gestures(), false);
  CHECK(refused.kind == "runtime_error");
  CHECK_THAT(refused.message, ContainsSubstring("already exists"));
  // Nothing was written: not through the link, not over it
  CHECK_FALSE(fs::exists(missing));
  CHECK(fs::is_symlink(dir.root() / "taught.json"));
  CHECK(entries(dir.root()) == std::vector<std::string>{"taught.json"});
}

TEST_CASE("Saving refuses what loading would refuse", "[taught][store]")
{
  ScratchDir dir;
  const std::string path = dir.path("taught.json");

  // nothing to save
  CHECK(try_save(path, tt::TaughtFile{}, false).kind == "invalid_argument");

  // more than 8 gestures
  tt::TaughtFile nine;
  for (int i = 0; i < 9; ++i)
  {
    nine.gestures.push_back(taught("g" + std::to_string(i), synthtaught::wing_up_left()));
  }
  const auto too_many = try_save(path, nine, false);
  CHECK(too_many.kind == "invalid_argument");
  CHECK_THAT(too_many.message, ContainsSubstring("at most 8"));

  // a duplicate name
  tt::TaughtFile twice = two_gestures();
  twice.gestures[1].name = twice.gestures[0].name;
  const auto dup = try_save(path, twice, false);
  CHECK(dup.kind == "invalid_argument");
  CHECK_THAT(dup.message, ContainsSubstring("duplicate"));

  // a reserved name
  tt::TaughtFile reserved = two_gestures();
  reserved.gestures[0].name = "recall";
  CHECK_THAT(try_save(path, reserved, false).message, ContainsSubstring("reserved"));

  // not a number
  tt::TaughtFile nan = two_gestures();
  nan.gestures[0].demonstrations[0].median[2] = std::numeric_limits<double>::quiet_NaN();
  const auto nan_out = try_save(path, nan, false);
  CHECK(nan_out.kind == "invalid_argument");
  CHECK_THAT(nan_out.message, ContainsSubstring("finite"));

  // a centre that does not follow from the demonstrations
  tt::TaughtFile edited = two_gestures();
  edited.gestures[1].centre[0] += 3.0;
  CHECK_THAT(try_save(path, edited, false).message, ContainsSubstring("recomputed"));

  // none of these wrote anything
  CHECK(entries(dir.root()).empty());
}

TEST_CASE("Saving and loading work in a folder with a non-ASCII name", "[taught][store]")
{
  ScratchDir dir;
  const std::string folder = dir.non_ascii_dir();
  const std::string path = folder + "/taught_\xC3\xA9.json"; // taught_<e acute>.json

  tt::save_taught_file(path, two_gestures(), false);
  REQUIRE(fs::exists(to_path(path)));
  require_same(two_gestures(), tt::load_taught_file(path, default_setup()));

  // an existing file is still protected
  CHECK_THAT(try_save(path, two_gestures(), false).message, ContainsSubstring("already exists"));
  tt::save_taught_file(path, two_gestures(), true);

  // and nothing but the file is left in that folder
  CHECK(entries(to_path(folder)).size() == 1);

  // the message names the path as the caller wrote it
  const auto missing = try_load(folder + "/missing.json");
  CHECK(missing.kind == "runtime_error");
  CHECK_THAT(missing.message, ContainsSubstring(folder));
}

// ── Loading: the setup ────────────────────────────────────────────────────

TEST_CASE("A file taught on a different setup is refused", "[taught][store]")
{
  ScratchDir dir;
  const std::string path = dir.path("taught.json");
  tt::save_taught_file(path, two_gestures(), false); // mediapipe_pose, mirrored, 0.205 s

  // the same setup loads, and so does another frame interval (a frame rate is not a setup)
  CHECK(try_load(path, tt::Setup{"mediapipe_pose", true, 0.205}).kind == "none");
  CHECK(try_load(path, tt::Setup{"mediapipe_pose", true, 0.033}).kind == "none");

  const auto model = try_load(path, tt::Setup{"rtmpose", true, 0.205});
  CHECK(model.kind == "runtime_error");
  CHECK_THAT(model.message, ContainsSubstring("pose_model"));
  CHECK_THAT(model.message, ContainsSubstring("mediapipe_pose"));
  CHECK_THAT(model.message, ContainsSubstring("rtmpose"));
  CHECK_THAT(model.message, ContainsSubstring("wing_up_left"));

  const auto mirror = try_load(path, tt::Setup{"mediapipe_pose", false, 0.205});
  CHECK(mirror.kind == "runtime_error");
  CHECK_THAT(mirror.message, ContainsSubstring("input_mirrored"));

  // nullopt is setup_check: false
  CHECK(try_load(path, std::nullopt).kind == "none");
}

TEST_CASE("Every gesture in the file must match the setup", "[taught][store]")
{
  ScratchDir dir;
  tt::TaughtFile mixed = two_gestures();
  mixed.gestures[1].setup.pose_model = "rtmpose";
  const std::string path = dir.path("mixed.json");
  tt::save_taught_file(path, mixed, false);

  const auto out = try_load(path, tt::Setup{"mediapipe_pose", true, 0.205});
  CHECK(out.kind == "runtime_error");
  CHECK_THAT(out.message, ContainsSubstring("gestures[1]"));
  CHECK_THAT(out.message, ContainsSubstring("out_and_up"));
  CHECK(try_load(path, std::nullopt).kind == "none");
}

// ── Loading: the file itself ──────────────────────────────────────────────

TEST_CASE("Loading refuses a path that is not a readable file", "[taught][store]")
{
  ScratchDir dir;

  const auto empty = try_load("");
  CHECK(empty.kind == "invalid_argument");
  CHECK_THAT(empty.message, ContainsSubstring("empty"));

  const auto nul = try_load(std::string("a\0b.json", 8));
  CHECK(nul.kind == "invalid_argument");

  const auto missing = try_load(dir.path("not_there.json"));
  CHECK(missing.kind == "runtime_error");
  CHECK_THAT(missing.message, ContainsSubstring("not_there.json"));
  CHECK_THAT(missing.message, ContainsSubstring("does not exist"));

  fs::create_directories(dir.root() / "a_folder");
  const auto folder = try_load(dir.path("a_folder"));
  CHECK(folder.kind == "runtime_error");
  CHECK_THAT(folder.message, ContainsSubstring("not a regular file"));

  // nothing was created by trying
  CHECK(entries(dir.root()) == std::vector<std::string>{"a_folder"});
}

TEST_CASE("Loading refuses a file over the size limit before reading it as JSON", "[taught][store]")
{
  ScratchDir dir;
  const std::string valid = read_bytes(kFixtureDir + "example_v1.json");
  REQUIRE(valid.size() < tt::kMaxFileBytes);

  // padded with blanks to exactly the limit: loads
  const std::string at_limit = valid + std::string(tt::kMaxFileBytes - valid.size(), ' ');
  REQUIRE(at_limit.size() == tt::kMaxFileBytes);
  CHECK(try_load(dir.write("at_limit.json", at_limit)).kind == "none");

  // one byte more: refused, and the message says why
  const auto over = try_load(dir.write("over.json", at_limit + " "));
  CHECK(over.kind == "runtime_error");
  CHECK_THAT(over.message, ContainsSubstring("larger than"));
  CHECK_THAT(over.message, ContainsSubstring(std::to_string(tt::kMaxFileBytes)));

  // a large file of garbage is refused for its size, not parsed
  const auto big = try_load(dir.write("big.json", std::string(20u << 20, '['))); // 20 MiB
  CHECK(big.kind == "runtime_error");
  CHECK_THAT(big.message, ContainsSubstring("larger than"));
}

TEST_CASE("Every malformed file is refused with a message that names the fault", "[taught][store]")
{
  ScratchDir dir;
  const std::string valid = read_bytes(kFixtureDir + "example_v1.json");
  CHECK(try_load(dir.write("valid.json", valid)).kind == "none"); // the table edits a good file

  const Cases cases = malformed_cases();
  REQUIRE(cases.size() >= 150);

  size_t refused = 0;
  for (const Case& c : cases)
  {
    const std::string text = c.make(valid);
    const std::string path = dir.write("case.json", text);
    const Outcome out = try_load(path);
    INFO("case: " << c.label << "\n  message: " << out.message);
    CHECK(text != valid);
    CHECK(out.kind == "runtime_error");
    CHECK_THAT(out.message, ContainsSubstring("case.json"));
    for (const std::string& want : c.expect)
    {
      CHECK_THAT(out.message, ContainsSubstring(want));
    }
    refused += out.kind == "runtime_error" ? 1 : 0;
  }
  CHECK(refused == cases.size());
}

TEST_CASE("Values at the edge of what is legal are accepted", "[taught][store]")
{
  ScratchDir dir;
  const std::string valid = read_bytes(kFixtureDir + "example_v1.json");

  // a name of 32 characters, the shortest name of 2, digits and underscores
  json j = json::parse(valid);
  j["gestures"][0]["name"] = std::string("a") + std::string(31, '_');
  j["gestures"][1]["name"] = "a1";
  CHECK(try_load(dir.write("names.json", j.dump())).kind == "none");

  // 29 February of a leap year, the last second of the day
  j = json::parse(valid);
  j["gestures"][0]["created_utc"] = "2028-02-29T23:59:59Z";
  CHECK(try_load(dir.write("date.json", j.dump())).kind == "none");

  // an angle of exactly 180 is legal: the range is (-180, 180]
  tt::TaughtFile up{{taught("straight_up", Posture{Arm{180.0, 180.0}, Arm{6.0, 8.0}})}};
  const std::string up_path = dir.path("up.json");
  tt::save_taught_file(up_path, up, false);
  require_same(up, tt::load_taught_file(up_path, default_setup()));

  // 3 and 20 demonstrations
  tt::TaughtFile few{{taught("wing_up_left", synthtaught::wing_up_left(), tt::kMinDemonstrations)}};
  tt::TaughtFile many{{taught("wing_up_left", synthtaught::wing_up_left(), tt::kMaxDemonstrations)}};
  tt::save_taught_file(dir.path("few.json"), few, false);
  tt::save_taught_file(dir.path("many.json"), many, false);
  CHECK(tt::load_taught_file(dir.path("few.json"), default_setup()).gestures[0].demonstrations.size() == 3);
  CHECK(tt::load_taught_file(dir.path("many.json"), default_setup()).gestures[0].demonstrations.size() == 20);

  // strings of exactly 64 bytes
  j = json::parse(valid);
  j["gestures"][0]["setup"]["pose_model"] = std::string(tt::kMaxStringBytes, 'p');
  CHECK(try_load(dir.write("long.json", j.dump()), std::nullopt).kind == "none");
}

TEST_CASE("Spread between demonstrations widens the tolerance, checked on the circle", "[taught][store]")
{
  // upper_left medians 170, 175, 180, -175, -170 (across the +-180 seam): the circular median is
  // 180, the largest distance from it 10 degrees, and 1.5 * 10 = 15 is above the floor of 12.
  // With a median jitter of 2 (3 * 2 = 6) the tolerance is 15. Worked by hand.
  ScratchDir dir;
  tt::TaughtGesture g = taught("wing_up_left", synthtaught::wing_up_left());
  const std::array<double, 5> medians = {170.0, 175.0, 180.0, -175.0, -170.0};
  for (size_t j = 0; j < 5; ++j)
  {
    g.demonstrations[j].median[0] = medians[j];
    g.demonstrations[j].jitter[0] = 2.0;
  }
  g.centre[0] = 180.0;
  g.tolerance[0] = 15.0;
  const tt::TaughtFile file{{g}};
  const std::string path = dir.path("seam.json");
  tt::save_taught_file(path, file, false);
  require_same(file, tt::load_taught_file(path, default_setup()));

  // the same demonstrations with the plain (non-circular) median 170 do not agree with the file
  tt::TaughtFile wrong = file;
  wrong.gestures[0].centre[0] = 170.0;
  const auto out = try_save(dir.path("wrong.json"), wrong, false);
  CHECK(out.kind == "invalid_argument");
  CHECK_THAT(out.message, ContainsSubstring("centre[0]"));
  CHECK_THAT(out.message, ContainsSubstring("recomputed"));

  // a tolerance of 12 where the spread asks for 15 does not agree either
  tt::TaughtFile narrow = file;
  narrow.gestures[0].tolerance[0] = 12.0;
  CHECK_THAT(try_save(dir.path("narrow.json"), narrow, false).message, ContainsSubstring("tolerance[0]"));
}

TEST_CASE("A pose close to both hands on the hips is accepted: that check only warns", "[taught][store]")
{
  ScratchDir dir;
  const tt::TaughtFile file{{taught("hands_on_hips", synthtaught::hands_on_hips())}};
  // the same pose may overlap a fixed gesture or rest; skip the comparison if it does
  const auto saved = try_save(dir.path("hips.json"), file, false);
  INFO(saved.message);
  CHECK(saved.kind == "none");
}

// ── The default location ──────────────────────────────────────────────────

TEST_CASE("The default taught-gestures path is per user and outside the repository", "[taught][store]")
{
  ScratchDir dir;
  const std::string non_ascii = dir.non_ascii_dir();
  const fs::path base = to_path(non_ascii);

#ifdef _WIN32
  EnvVar local_app_data("LOCALAPPDATA");
  local_app_data.set_value(base);
  const std::string got = tt::default_taught_path();
  CHECK(to_path(got) == base / "Tiercel" / "taught_gestures.json");

  local_app_data.clear();
  const auto out = run([] { (void)tt::default_taught_path(); });
  CHECK(out.kind == "runtime_error");
  CHECK_THAT(out.message, ContainsSubstring("LOCALAPPDATA"));
#elif defined(__APPLE__)
  EnvVar home("HOME");
  home.set_value(base);
  CHECK(to_path(tt::default_taught_path()) ==
        base / "Library" / "Application Support" / "Tiercel" / "taught_gestures.json");

  home.clear();
  const auto out = run([] { (void)tt::default_taught_path(); });
  CHECK(out.kind == "runtime_error");
  CHECK_THAT(out.message, ContainsSubstring("HOME"));
#else
  EnvVar xdg("XDG_DATA_HOME");
  EnvVar home("HOME");

  xdg.set_value(base);
  CHECK(to_path(tt::default_taught_path()) == base / "tiercel" / "taught_gestures.json");

  // a relative XDG_DATA_HOME is ignored, as the XDG specification says
  xdg.set_value("relative/dir");
  home.set_value(base);
  CHECK(to_path(tt::default_taught_path()) == base / ".local" / "share" / "tiercel" / "taught_gestures.json");

  xdg.clear();
  CHECK(to_path(tt::default_taught_path()) == base / ".local" / "share" / "tiercel" / "taught_gestures.json");

  home.clear();
  const auto out = run([] { (void)tt::default_taught_path(); });
  CHECK(out.kind == "runtime_error");
  CHECK_THAT(out.message, ContainsSubstring("HOME"));
#endif
}
