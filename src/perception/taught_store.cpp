// B9.3: loading, validating and saving the taught-gestures file
// (plans/stage-b9-taught-gestures.md, sections 3.4 to 3.7 and 5, and the status block).
//
// The file is untrusted input: somebody may have edited it, and a hostile one is a file whose
// only purpose is to make a taught gesture fire when it should not. So the whole file is refused
// on the first fault, with a message that says where (gestures[1].tolerance[2]) and what.
// Nothing here executes or evaluates anything from the file; it is read as data, bounded in size,
// nesting and count before it is looked at in detail, and every number is range-checked.

#include "taught_internal.hpp"
#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

namespace tc::taught
{

namespace
{

using nlohmann::json;
namespace fs = std::filesystem;

// ── Limits that only this file needs ──────────────────────────────────────

// Frames in one demonstration: the least of section 2.4, and a ceiling far above 2 s of capture
// at any frame rate a camera has
constexpr int kMinFramesPerDemonstration = 3;
constexpr int kMaxFramesPerDemonstration = 10000;
// A wrist further than this from its shoulder (in shoulder widths) is not a measurement. A
// stretched arm is about 2.
constexpr double kMaxReachSw = 5.0;
constexpr double kMaxFrameIntervalS = 10.0;
// How closely the stored centre and tolerance must agree with the recomputed ones. Wider than
// rounding in a hand-written file, far narrower than anything a gesture can tell apart.
constexpr double kRecomputeAgreement = 0.01;
constexpr const char* kFormatName = "tiercel-taught-gestures";
constexpr size_t kMaxPathBytes = 4096;
constexpr size_t kMaxParserMessageBytes = 200;

// A fault in the content of a file or of a TaughtFile. Carries "where: what".
class FileError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

[[noreturn]] void fail(const std::string& where, const std::string& what)
{
  throw FileError(where.empty() ? what : where + ": " + what);
}

using detail::feature_difference;
using detail::kJitterFactor;
using detail::kSpreadFactor;
using detail::median_of;
using detail::quoted;

std::string num(double v)
{
  std::ostringstream s;
  s << std::setprecision(6) << v;
  return s.str();
}

std::string at(const std::string& where, size_t index)
{
  return where + "[" + std::to_string(index) + "]";
}

const char* unit_of(size_t feature)
{
  return is_angle_feature(feature) ? "degrees" : "shoulder widths";
}

// ── Paths: UTF-8 strings in, std::filesystem inside ───────────────────────

fs::path path_from_utf8(const std::string& utf8, const char* who)
{
  if (utf8.empty())
  {
    throw std::invalid_argument(std::string(who) + ": the path is empty");
  }
  if (utf8.size() > kMaxPathBytes)
  {
    throw std::invalid_argument(std::string(who) + ": the path is longer than " +
                                std::to_string(kMaxPathBytes) + " bytes");
  }
  if (utf8.find('\0') != std::string::npos)
  {
    throw std::invalid_argument(std::string(who) + ": the path contains a NUL character");
  }
  try
  {
    // The char8_t constructor converts from UTF-8 on every platform (u8path is deprecated in C++20)
    return fs::path(std::u8string(reinterpret_cast<const char8_t*>(utf8.data()), utf8.size()));
  }
  catch (const std::exception& e)
  {
    throw std::invalid_argument(std::string(who) + ": the path is not valid UTF-8 (" + e.what() + ")");
  }
}

std::string path_to_utf8(const fs::path& p)
{
  const std::u8string s = p.u8string();
  return std::string(reinterpret_cast<const char*>(s.data()), s.size());
}

// ── Reading the text ──────────────────────────────────────────────────────

// The text of the file, after the checks that need no parsing: it is a regular file, it is not
// larger than kMaxFileBytes (also while reading, since the size can change), it is not empty,
// and it does not start with a byte-order mark
std::string read_limited(const fs::path& path)
{
  std::error_code ec;
  const fs::file_status status = fs::status(path, ec);
  if (status.type() == fs::file_type::not_found)
  {
    fail("", "the file does not exist");
  }
  if (ec)
  {
    fail("", "the file cannot be examined (" + ec.message() + ")");
  }
  if (!fs::is_regular_file(status))
  {
    fail("", "this is not a regular file");
  }
  const std::uintmax_t size = fs::file_size(path, ec);
  if (!ec && size > kMaxFileBytes)
  {
    fail("", "the file is larger than " + std::to_string(kMaxFileBytes) + " bytes (it has " +
                 std::to_string(size) + ")");
  }

  std::ifstream in(path, std::ios::binary);
  if (!in.is_open())
  {
    fail("", "the file cannot be opened");
  }
  std::string text(kMaxFileBytes + 1, '\0');
  in.read(text.data(), static_cast<std::streamsize>(text.size()));
  const auto got = static_cast<size_t>(in.gcount());
  if (got > kMaxFileBytes)
  {
    fail("", "the file is larger than " + std::to_string(kMaxFileBytes) + " bytes");
  }
  text.resize(got);

  if (text.find_first_not_of(" \t\r\n") == std::string::npos)
  {
    fail("", "the file is empty");
  }
  if (text.compare(0, 3, "\xEF\xBB\xBF") == 0)
  {
    fail("", "the file starts with a byte-order mark; save it as plain UTF-8 without one");
  }
  return text;
}

// Brackets nested deeper than kMaxNestingDepth are refused before the parser sees them, so that a
// hostile file cannot make it recurse. Brackets inside strings do not count.
void check_nesting(const std::string& text)
{
  int depth = 0;
  bool in_string = false;
  bool escaped = false;
  for (const char ch : text)
  {
    if (in_string)
    {
      if (escaped)
      {
        escaped = false;
      }
      else if (ch == '\\')
      {
        escaped = true;
      }
      else if (ch == '"')
      {
        in_string = false;
      }
    }
    else if (ch == '"')
    {
      in_string = true;
    }
    else if (ch == '[' || ch == '{')
    {
      if (++depth > kMaxNestingDepth)
      {
        fail("", "the file is nested deeper than " + std::to_string(kMaxNestingDepth) + " levels");
      }
    }
    else if ((ch == ']' || ch == '}') && depth > 0)
    {
      --depth;
    }
  }
}

// Parses strictly (no comments, nothing after the document) and refuses a key that appears twice
// in one object, which a plain parse would silently resolve to the last one
json parse_strict(const std::string& text)
{
  std::vector<std::set<std::string>> keys;
  const auto callback = [&keys](int, json::parse_event_t event, json& parsed)
  {
    switch (event)
    {
      case json::parse_event_t::object_start:
        keys.emplace_back();
        break;
      case json::parse_event_t::key:
        if (!keys.back().insert(parsed.get<std::string>()).second)
        {
          fail("", "duplicate key " + quoted(parsed.get<std::string>()));
        }
        break;
      case json::parse_event_t::object_end:
        keys.pop_back();
        break;
      default:
        break;
    }
    return true;
  };
  try
  {
    return json::parse(text, callback, true, false);
  }
  catch (const json::exception& e)
  {
    // A syntax error, or a number that does not fit a double (1e999)
    fail("", "the file is not valid JSON (" + quoted(e.what(), kMaxParserMessageBytes) + ")");
  }
}

// ── Reading values out of the parsed document ─────────────────────────────

void check_keys(const json& object, const std::string& where, std::initializer_list<const char*> keys)
{
  if (!object.is_object())
  {
    fail(where, "must be an object");
  }
  for (auto it = object.begin(); it != object.end(); ++it)
  {
    const bool known = std::any_of(keys.begin(), keys.end(), [&](const char* k) { return it.key() == k; });
    if (!known)
    {
      fail(where, "unknown key " + quoted(it.key()));
    }
  }
  for (const char* key : keys)
  {
    if (!object.contains(key))
    {
      fail(where, std::string("missing key '") + key + "'");
    }
  }
}

const std::string& string_at(const json& value, const std::string& where)
{
  if (!value.is_string())
  {
    fail(where, "must be a string");
  }
  const std::string& s = value.get_ref<const std::string&>();
  if (s.size() > kMaxStringBytes)
  {
    fail(where, "is longer than " + std::to_string(kMaxStringBytes) + " bytes");
  }
  return s;
}

double number_at(const json& value, const std::string& where)
{
  if (!value.is_number())
  {
    fail(where, "must be a number");
  }
  const double v = value.get<double>();
  if (!std::isfinite(v))
  {
    fail(where, "is not a finite number");
  }
  return v;
}

bool bool_at(const json& value, const std::string& where)
{
  if (!value.is_boolean())
  {
    fail(where, "must be true or false");
  }
  return value.get<bool>();
}

// An integer in [lo, hi]. The whole range of both integer types in the parser is handled here, so
// nothing wraps around.
long long integer_at(const json& value, const std::string& where, long long lo, long long hi)
{
  if (!value.is_number_integer())
  {
    fail(where, "must be an integer");
  }
  if (value.is_number_unsigned())
  {
    const auto u = value.get<std::uint64_t>();
    if ((lo > 0 && u < static_cast<std::uint64_t>(lo)) || u > static_cast<std::uint64_t>(hi))
    {
      fail(where, std::to_string(u) + " is outside " + std::to_string(lo) + " to " + std::to_string(hi));
    }
    return static_cast<long long>(u);
  }
  const long long v = value.get<long long>();
  if (v < lo || v > hi)
  {
    fail(where, std::to_string(v) + " is outside " + std::to_string(lo) + " to " + std::to_string(hi));
  }
  return v;
}

std::array<double, kFeatureCount> six_numbers(const json& value, const std::string& where)
{
  if (!value.is_array())
  {
    fail(where, "must be an array");
  }
  if (value.size() != kFeatureCount)
  {
    fail(where, "must hold exactly " + std::to_string(kFeatureCount) + " numbers (it has " +
                    std::to_string(value.size()) + ")");
  }
  std::array<double, kFeatureCount> out{};
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    out[i] = number_at(value[i], at(where, i));
  }
  return out;
}

Setup setup_from(const json& value, const std::string& where)
{
  check_keys(value, where, {"pose_model", "input_mirrored", "frame_interval_s"});
  Setup s;
  s.pose_model = string_at(value["pose_model"], where + ".pose_model");
  s.input_mirrored = bool_at(value["input_mirrored"], where + ".input_mirrored");
  s.frame_interval_s = number_at(value["frame_interval_s"], where + ".frame_interval_s");
  return s;
}

Demonstration demonstration_from(const json& value, const std::string& where)
{
  check_keys(value, where, {"frames", "median", "jitter"});
  Demonstration d;
  d.frames = static_cast<int>(
      integer_at(value["frames"], where + ".frames", kMinFramesPerDemonstration, kMaxFramesPerDemonstration));
  d.median = six_numbers(value["median"], where + ".median");
  d.jitter = six_numbers(value["jitter"], where + ".jitter");
  return d;
}

TaughtGesture gesture_from(const json& value, const std::string& where)
{
  check_keys(value, where, {"name", "created_utc", "setup", "demonstrations", "centre", "tolerance"});
  TaughtGesture g;
  g.name = string_at(value["name"], where + ".name");
  g.created_utc = string_at(value["created_utc"], where + ".created_utc");
  g.setup = setup_from(value["setup"], where + ".setup");

  const json& demos = value["demonstrations"];
  const std::string demos_where = where + ".demonstrations";
  if (!demos.is_array())
  {
    fail(demos_where, "must be an array");
  }
  if (demos.size() < static_cast<size_t>(kMinDemonstrations))
  {
    fail(demos_where, "must hold at least " + std::to_string(kMinDemonstrations) +
                          " demonstrations (it has " + std::to_string(demos.size()) + ")");
  }
  if (demos.size() > static_cast<size_t>(kMaxDemonstrations))
  {
    fail(demos_where, "must hold at most " + std::to_string(kMaxDemonstrations) + " demonstrations (it has " +
                          std::to_string(demos.size()) + ")");
  }
  for (size_t j = 0; j < demos.size(); ++j)
  {
    g.demonstrations.push_back(demonstration_from(demos[j], at(demos_where, j)));
  }
  g.centre = six_numbers(value["centre"], where + ".centre");
  g.tolerance = six_numbers(value["tolerance"], where + ".tolerance");
  return g;
}

// The header, then the gestures. Refuses a count above kMaxGestures before looking at any of them.
TaughtFile file_from(const json& root)
{
  if (!root.is_object())
  {
    fail("top level", "must be an object");
  }
  // The version is looked at before the keys, so that a file written by a newer Tiercel (which
  // may have keys this one does not know) is told so rather than called unknown
  if (root.contains("format"))
  {
    if (string_at(root["format"], "format") != kFormatName)
    {
      fail("format", std::string("must be \"") + kFormatName + "\"");
    }
  }
  if (root.contains("version"))
  {
    const json& v = root["version"];
    if (!v.is_number_integer())
    {
      fail("version", "must be an integer");
    }
    if (v.is_number_unsigned() ? v.get<std::uint64_t>() > static_cast<std::uint64_t>(kFileVersion)
                               : v.get<long long>() > kFileVersion)
    {
      fail("version", "this file (version " +
                          (v.is_number_unsigned() ? std::to_string(v.get<std::uint64_t>())
                                                  : std::to_string(v.get<long long>())) +
                          ") was written by a newer Tiercel; this build reads version " +
                          std::to_string(kFileVersion));
    }
    if (v.get<long long>() != kFileVersion)
    {
      fail("version",
           "must be " + std::to_string(kFileVersion) + " (it is " + std::to_string(v.get<long long>()) + ")");
    }
  }
  check_keys(root, "top level", {"format", "version", "features", "feature_names", "gestures"});

  if (string_at(root["features"], "features") != kFeaturesVersion)
  {
    fail("features",
         std::string("must be \"") + kFeaturesVersion + "\" (the only feature set this build reads)");
  }
  const json& names = root["feature_names"];
  if (!names.is_array())
  {
    fail("feature_names", "must be an array");
  }
  if (names.size() != kFeatureCount)
  {
    fail("feature_names", "must hold exactly " + std::to_string(kFeatureCount) + " names (it has " +
                              std::to_string(names.size()) + ")");
  }
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    const std::string where = at("feature_names", i);
    if (string_at(names[i], where) != kFeatureNames[i])
    {
      fail(where, std::string("must be \"") + kFeatureNames[i] + "\"");
    }
  }

  const json& gestures = root["gestures"];
  if (!gestures.is_array())
  {
    fail("gestures", "must be an array");
  }
  if (gestures.size() < 1)
  {
    fail("gestures", "must hold at least 1 gesture");
  }
  if (gestures.size() > kMaxGestures)
  {
    fail("gestures", "must hold at most " + std::to_string(kMaxGestures) + " gestures (it has " +
                         std::to_string(gestures.size()) + ")");
  }
  TaughtFile file;
  for (size_t i = 0; i < gestures.size(); ++i)
  {
    file.gestures.push_back(gesture_from(gestures[i], at("gestures", i)));
  }
  return file;
}

// ── Validating a TaughtFile (a loaded one, or one about to be saved) ──────

bool is_digit(char c)
{
  return c >= '0' && c <= '9';
}

void check_name(const std::string& name, const std::string& where)
{
  bool ok = name.size() >= 2 && name.size() <= kMaxNameLength && name[0] >= 'a' && name[0] <= 'z';
  for (size_t i = 1; ok && i < name.size(); ++i)
  {
    ok = (name[i] >= 'a' && name[i] <= 'z') || is_digit(name[i]) || name[i] == '_';
  }
  if (!ok)
  {
    fail(where, quoted(name) +
                    " is not a valid name: it must start with a lowercase letter, continue with lowercase "
                    "letters, digits or underscores, and be 2 to " +
                    std::to_string(kMaxNameLength) + " characters long");
  }
  for (const char* reserved : kReservedNames)
  {
    if (name == reserved)
    {
      fail(where, "'" + name + "' is reserved for the built-in gestures");
    }
  }
}

// "2026-12-02T14:03:11Z": a real calendar time, in UTC
void check_created_utc(const std::string& text, const std::string& where)
{
  const std::string how = "must be a UTC time like 2026-12-02T14:03:11Z";
  if (text.size() != 20)
  {
    fail(where, how + " (it is " + quoted(text) + ")");
  }
  const char* const pattern = "dddd-dd-ddTdd:dd:ddZ";
  for (size_t i = 0; i < text.size(); ++i)
  {
    const bool ok = pattern[i] == 'd' ? is_digit(text[i]) : text[i] == pattern[i];
    if (!ok)
    {
      fail(where, how + " (it is " + quoted(text) + ")");
    }
  }
  const auto field = [&](size_t from, size_t length)
  {
    int v = 0;
    for (size_t i = from; i < from + length; ++i)
    {
      v = v * 10 + (text[i] - '0');
    }
    return v;
  };
  const int year = field(0, 4);
  const int month = field(5, 2);
  const int day = field(8, 2);
  const bool leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
  const std::array<int, 12> days = {31, leap ? 29 : 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (year < 1970 || month < 1 || month > 12 || day < 1 || day > days[static_cast<size_t>(month - 1)] ||
      field(11, 2) > 23 || field(14, 2) > 59 || field(17, 2) > 59)
  {
    fail(where, how + " (it is " + quoted(text) + ", which is not a real time)");
  }
}

void check_setup(const Setup& setup, const std::string& where)
{
  const std::string& m = setup.pose_model;
  const bool printable = std::all_of(m.begin(), m.end(), [](char c) { return c >= 0x20 && c <= 0x7e; });
  if (m.empty() || m.size() > kMaxStringBytes || !printable)
  {
    fail(where + ".pose_model",
         "must be 1 to " + std::to_string(kMaxStringBytes) + " printable ASCII characters");
  }
  if (!(setup.frame_interval_s > 0.0 && setup.frame_interval_s <= kMaxFrameIntervalS))
  {
    fail(where + ".frame_interval_s",
         num(setup.frame_interval_s) + " is outside (0, " + num(kMaxFrameIntervalS) + "] seconds");
  }
}

// An angle in (-180, 180], a reach in [0, kMaxReachSw]
void check_feature_range(size_t i, double v, const std::string& where)
{
  if (!std::isfinite(v))
  {
    fail(where, "is not a finite number");
  }
  if (is_angle_feature(i) ? !(v > -180.0 && v <= 180.0) : !(v >= 0.0 && v <= kMaxReachSw))
  {
    fail(where,
         num(v) + " is outside " +
             (is_angle_feature(i) ? "(-180, 180] degrees" : "[0, " + num(kMaxReachSw) + "] shoulder widths"));
  }
}

double tolerance_floor(size_t i)
{
  return is_angle_feature(i) ? kAngleToleranceFloorDeg : kReachToleranceFloorSw;
}

double tolerance_cap(size_t i)
{
  return is_angle_feature(i) ? kAngleToleranceCapDeg : kReachToleranceCapSw;
}

// The median of angles on the circle: the circular mean as the origin, then the ordinary median of
// the differences from it (section 2.4)
double circular_median(const std::vector<double>& degrees)
{
  constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;
  constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;
  double sin_sum = 0.0;
  double cos_sum = 0.0;
  for (const double d : degrees)
  {
    sin_sum += std::sin(d * kDegreesToRadians);
    cos_sum += std::cos(d * kDegreesToRadians);
  }
  const double origin = std::atan2(sin_sum, cos_sum) * kRadiansToDegrees;
  std::vector<double> offsets;
  offsets.reserve(degrees.size());
  for (const double d : degrees)
  {
    offsets.push_back(wrap_degrees(d - origin));
  }
  return wrap_degrees(origin + median_of(std::move(offsets)));
}

struct Template
{
  std::array<double, kFeatureCount> centre{};
  std::array<double, kFeatureCount> tolerance{};
};

// Section 2.4, from the per-demonstration medians and jitters alone: centre = median of the
// medians; spread = the largest distance of a median from it; typical jitter = median of the
// jitters; raw = max(1.5 spread, 3 jitter); tolerance = clamp(raw, floor, cap); raw above the cap
// refuses the gesture. This is the same arithmetic teaching uses (B9.2); the file does not trust
// the stored result, it recomputes it.
Template recompute(const std::vector<Demonstration>& demonstrations, const std::string& where)
{
  Template t;
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    std::vector<double> medians;
    std::vector<double> jitters;
    for (const Demonstration& d : demonstrations)
    {
      medians.push_back(d.median[i]);
      jitters.push_back(d.jitter[i]);
    }
    const double centre = is_angle_feature(i) ? circular_median(medians) : median_of(medians);
    double spread = 0.0;
    for (const double m : medians)
    {
      spread = std::max(spread, std::fabs(feature_difference(i, m, centre)));
    }
    const double raw = std::max(kSpreadFactor * spread, kJitterFactor * median_of(jitters));
    if (raw > tolerance_cap(i))
    {
      fail(where, std::string(kFeatureNames[i]) + " varied by " + num(spread) + " " + unit_of(i) +
                      " between demonstrations: more than the limit of " +
                      num(tolerance_cap(i) / kSpreadFactor) + " (a tolerance above " + num(tolerance_cap(i)) +
                      " is refused)");
    }
    t.centre[i] = centre;
    t.tolerance[i] = std::clamp(raw, tolerance_floor(i), tolerance_cap(i));
  }
  return t;
}

void validate_gesture(const TaughtGesture& g, const std::string& where)
{
  check_created_utc(g.created_utc, where + ".created_utc");
  check_setup(g.setup, where + ".setup");

  const std::string demos_where = where + ".demonstrations";
  if (g.demonstrations.size() < static_cast<size_t>(kMinDemonstrations))
  {
    fail(demos_where, "must hold at least " + std::to_string(kMinDemonstrations) +
                          " demonstrations (it has " + std::to_string(g.demonstrations.size()) + ")");
  }
  if (g.demonstrations.size() > static_cast<size_t>(kMaxDemonstrations))
  {
    fail(demos_where, "must hold at most " + std::to_string(kMaxDemonstrations) + " demonstrations (it has " +
                          std::to_string(g.demonstrations.size()) + ")");
  }
  for (size_t j = 0; j < g.demonstrations.size(); ++j)
  {
    const Demonstration& d = g.demonstrations[j];
    const std::string dw = at(demos_where, j);
    if (d.frames < kMinFramesPerDemonstration || d.frames > kMaxFramesPerDemonstration)
    {
      fail(dw + ".frames", std::to_string(d.frames) + " is outside " +
                               std::to_string(kMinFramesPerDemonstration) + " to " +
                               std::to_string(kMaxFramesPerDemonstration));
    }
    for (size_t i = 0; i < kFeatureCount; ++i)
    {
      check_feature_range(i, d.median[i], at(dw + ".median", i));
    }
    for (size_t i = 0; i < kFeatureCount; ++i)
    {
      const std::string jw = at(dw + ".jitter", i);
      const double v = d.jitter[i];
      const double limit = is_angle_feature(i) ? 180.0 : kMaxReachSw;
      if (!std::isfinite(v) || v < 0.0 || v > limit)
      {
        fail(jw, num(v) + " is outside [0, " + num(limit) + "] " + unit_of(i));
      }
      // Section 2.4: a demonstration whose jitter is above a third of the cap is refused
      if (v > tolerance_cap(i) / kJitterFactor)
      {
        fail(jw, std::string(kFeatureNames[i]) + " moved during the demonstration: its jitter " + num(v) +
                     " " + unit_of(i) + " is above " + num(tolerance_cap(i) / kJitterFactor));
      }
    }
  }

  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    check_feature_range(i, g.centre[i], at(where + ".centre", i));
  }
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    const std::string tw = at(where + ".tolerance", i);
    const double v = g.tolerance[i];
    if (!std::isfinite(v))
    {
      fail(tw, "is not a finite number");
    }
    if (v < tolerance_floor(i))
    {
      fail(tw, num(v) + " is below the floor of " + num(tolerance_floor(i)) + " " + unit_of(i));
    }
    if (v > tolerance_cap(i))
    {
      fail(tw, num(v) + " is above the cap of " + num(tolerance_cap(i)) + " " + unit_of(i));
    }
  }

  // The stored template is not trusted: it must be what the demonstrations give
  const Template t = recompute(g.demonstrations, where);
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    if (std::fabs(feature_difference(i, g.centre[i], t.centre[i])) > kRecomputeAgreement)
    {
      fail(at(where + ".centre", i),
           num(g.centre[i]) + " does not match " + num(t.centre[i]) +
               " recomputed from the demonstrations: the file was edited or written by "
               "another version");
    }
  }
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    if (std::fabs(g.tolerance[i] - t.tolerance[i]) > kRecomputeAgreement)
    {
      fail(at(where + ".tolerance", i),
           num(g.tolerance[i]) + " does not match " + num(t.tolerance[i]) +
               " recomputed from the demonstrations: the file was edited or written "
               "by another version");
    }
  }
}

// Everything that can be checked without looking at the other gestures or at the setup
void validate_file(const TaughtFile& file)
{
  if (file.gestures.empty())
  {
    fail("gestures", "must hold at least 1 gesture");
  }
  if (file.gestures.size() > kMaxGestures)
  {
    fail("gestures", "must hold at most " + std::to_string(kMaxGestures) + " gestures (it has " +
                         std::to_string(file.gestures.size()) + ")");
  }
  std::map<std::string, size_t> seen;
  for (size_t i = 0; i < file.gestures.size(); ++i)
  {
    const std::string where = at("gestures", i);
    const TaughtGesture& g = file.gestures[i];
    check_name(g.name, where + ".name");
    const auto [it, fresh] = seen.emplace(g.name, i);
    if (!fresh)
    {
      fail(where + ".name",
           "duplicate name '" + g.name + "' (the same as " + at("gestures", it->second) + ")");
    }
    validate_gesture(g, where);
  }
}

// Section 3.7: every check of 2.6 again, so that a hand-written file that would overlap recall is
// refused. The "hands on hips" check only warns, and a load has no way to warn, so it is not run.
void check_separation(const TaughtFile& file)
{
  for (size_t i = 0; i < file.gestures.size(); ++i)
  {
    const TaughtGesture& g = file.gestures[i];
    const std::string where = at("gestures", i);
    if (const auto hit = overlap_with_fixed_gestures(g))
    {
      fail(where, "'" + g.name + "' " + hit->message);
    }
    if (const auto hit = overlap_with_arms_at_rest(g))
    {
      fail(where, "'" + g.name + "' " + hit->message);
    }
  }
  for (size_t j = 1; j < file.gestures.size(); ++j)
  {
    for (size_t i = 0; i < j; ++i)
    {
      if (const auto hit = overlap_with_taught(file.gestures[j], file.gestures[i]))
      {
        fail(at("gestures", j), "'" + file.gestures[j].name + "' " + hit->message);
      }
    }
  }
}

// A gesture taught under another pose model or input mirroring is refused (the status block of the
// plan overrides section 3.7, which only warned about mirroring)
void check_expected_setup(const TaughtFile& file, const Setup& expected)
{
  for (size_t i = 0; i < file.gestures.size(); ++i)
  {
    const TaughtGesture& g = file.gestures[i];
    const std::string where = at("gestures", i);
    if (g.setup.pose_model != expected.pose_model)
    {
      fail(where + ".setup.pose_model", "'" + g.name + "' was taught with the pose model " +
                                            quoted(g.setup.pose_model) + " but this run uses " +
                                            quoted(expected.pose_model) +
                                            "; teach it again, or turn the setup check off");
    }
    if (g.setup.input_mirrored != expected.input_mirrored)
    {
      fail(where + ".setup.input_mirrored", std::string("'") + g.name + "' was taught with the input " +
                                                (g.setup.input_mirrored ? "mirrored" : "not mirrored") +
                                                " but this run has it " +
                                                (expected.input_mirrored ? "mirrored" : "not mirrored") +
                                                "; teach it again, or turn the setup check off");
    }
  }
}

// ── Writing ───────────────────────────────────────────────────────────────

std::string text_of(const std::string& s)
{
  return json(s).dump();
}

std::string numbers_text(const std::array<double, kFeatureCount>& a)
{
  std::string out = "[";
  for (size_t i = 0; i < a.size(); ++i)
  {
    out += (i == 0 ? "" : ", ") + json(a[i]).dump();
  }
  return out + "]";
}

// The file as written: readable, one demonstration per line (a 6-number array per line keeps the
// largest legal file well under the size limit). Numbers are written with all the digits that
// are needed to read them back exactly.
std::string serialize(const TaughtFile& file)
{
  std::ostringstream out;
  out << "{\n";
  out << "  \"format\": " << text_of(kFormatName) << ",\n";
  out << "  \"version\": " << kFileVersion << ",\n";
  out << "  \"features\": " << text_of(kFeaturesVersion) << ",\n";
  out << "  \"feature_names\": [";
  for (size_t i = 0; i < kFeatureCount; ++i)
  {
    out << (i == 0 ? "" : ", ") << text_of(kFeatureNames[i]);
  }
  out << "],\n";
  out << "  \"gestures\": [\n";
  for (size_t gi = 0; gi < file.gestures.size(); ++gi)
  {
    const TaughtGesture& g = file.gestures[gi];
    out << "    {\n";
    out << "      \"name\": " << text_of(g.name) << ",\n";
    out << "      \"created_utc\": " << text_of(g.created_utc) << ",\n";
    out << "      \"setup\": {\"pose_model\": " << text_of(g.setup.pose_model)
        << ", \"input_mirrored\": " << (g.setup.input_mirrored ? "true" : "false")
        << ", \"frame_interval_s\": " << json(g.setup.frame_interval_s).dump() << "},\n";
    out << "      \"demonstrations\": [\n";
    for (size_t di = 0; di < g.demonstrations.size(); ++di)
    {
      const Demonstration& d = g.demonstrations[di];
      out << "        {\"frames\": " << d.frames << ", \"median\": " << numbers_text(d.median)
          << ", \"jitter\": " << numbers_text(d.jitter) << "}"
          << (di + 1 < g.demonstrations.size() ? "," : "") << "\n";
    }
    out << "      ],\n";
    out << "      \"centre\": " << numbers_text(g.centre) << ",\n";
    out << "      \"tolerance\": " << numbers_text(g.tolerance) << "\n";
    out << "    }" << (gi + 1 < file.gestures.size() ? "," : "") << "\n";
  }
  out << "  ]\n";
  out << "}\n";
  return out.str();
}

// Removes the temporary file unless it was renamed into place
class TempFile
{
public:
  explicit TempFile(fs::path path) : path_(std::move(path)) {}
  ~TempFile()
  {
    if (!committed_)
    {
      std::error_code ec;
      fs::remove(path_, ec);
    }
  }
  TempFile(const TempFile&) = delete;
  TempFile& operator=(const TempFile&) = delete;
  const fs::path& path() const { return path_; }
  void commit() { committed_ = true; }

private:
  fs::path path_;
  bool committed_{false};
};

// Writes `text` to a new file beside the target, under a name that nothing was using. A name that
// is taken, by a file or by a link somebody placed there, is skipped: it is never opened, written
// through or removed.
fs::path write_temporary_beside(const fs::path& target, const std::string& text)
{
  std::random_device rd;
  for (int attempt = 0; attempt < 16; ++attempt)
  {
    std::ostringstream suffix;
    suffix << ".tmp-" << std::hex << std::setw(8) << std::setfill('0') << rd();
    fs::path candidate = target;
    candidate += suffix.str();
    if (detail::write_new_file(candidate, text))
    {
      return candidate;
    }
  }
  throw std::runtime_error("cannot find an unused temporary file name beside the target");
}

// Whether anything is at `path`, without following a symbolic link: a dangling link counts. Any
// failure to look other than "nothing there" is an error, not a no.
bool name_is_taken(const fs::path& path, const std::string& prefix, fs::file_status* found = nullptr)
{
  std::error_code ec;
  const fs::file_status status = fs::symlink_status(path, ec);
  if (status.type() == fs::file_type::not_found)
  {
    return false;
  }
  if (ec)
  {
    throw std::runtime_error(prefix + "it cannot be examined (" + ec.message() + ")");
  }
  if (found != nullptr)
  {
    *found = status;
  }
  return true;
}

std::string environment(const char* name)
{
#ifdef _WIN32
  // The wide variant: a user folder with a non-ASCII name is not representable in the ANSI one
  const std::wstring wide(name, name + std::char_traits<char>::length(name));
  wchar_t* value = nullptr;
  size_t size = 0;
  if (_wdupenv_s(&value, &size, wide.c_str()) != 0 || value == nullptr)
  {
    return {};
  }
  const std::string utf8 = path_to_utf8(fs::path(value));
  std::free(value);
  return utf8;
#else
  const char* value = std::getenv(name);
  return value == nullptr ? std::string() : std::string(value);
#endif
}

// An environment variable that must name an absolute folder
fs::path folder_from_environment(const char* name)
{
  const std::string value = environment(name);
  if (value.empty())
  {
    throw std::runtime_error(std::string("cannot work out where the taught gestures live: ") + name +
                             " is not set; give the file's path explicitly");
  }
  const fs::path p = path_from_utf8(value, "default_taught_path");
  if (!p.is_absolute())
  {
    throw std::runtime_error(std::string("cannot work out where the taught gestures live: ") + name +
                             " is not an absolute path; give the file's path explicitly");
  }
  return p;
}

} // namespace

namespace detail
{

#ifdef _WIN32

bool write_new_file(const fs::path& path, const std::string& bytes)
{
  // CREATE_NEW fails if the name exists; FILE_FLAG_OPEN_REPARSE_POINT makes a symbolic link or a
  // junction at the name count as existing instead of being followed (a dangling one would
  // otherwise create the file it points to)
  const HANDLE handle = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
                                    FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
  if (handle == INVALID_HANDLE_VALUE)
  {
    const DWORD error = GetLastError();
    // Taken by a file, or by a folder or a link (which answer "access denied" rather than "exists")
    if (error == ERROR_FILE_EXISTS || error == ERROR_ALREADY_EXISTS ||
        GetFileAttributesW(path.c_str()) != INVALID_FILE_ATTRIBUTES)
    {
      return false;
    }
    throw std::runtime_error("the file cannot be created (" +
                             std::error_code(static_cast<int>(error), std::system_category()).message() +
                             ")");
  }
  bool written = true;
  size_t done = 0;
  while (written && done < bytes.size())
  {
    const DWORD chunk = static_cast<DWORD>(std::min<size_t>(bytes.size() - done, 1U << 20));
    DWORD put = 0;
    written = WriteFile(handle, bytes.data() + done, chunk, &put, nullptr) != 0 && put > 0;
    done += put;
  }
  const bool closed = CloseHandle(handle) != 0;
  if (!written || !closed)
  {
    std::error_code ec;
    fs::remove(path, ec);
    throw std::runtime_error("writing failed (is the disk full?)");
  }
  return true;
}

#else

bool write_new_file(const fs::path& path, const std::string& bytes)
{
  // O_EXCL fails if the name exists, and with O_CREAT it also fails on a symbolic link, dangling
  // or not; O_NOFOLLOW is the same rule for systems that look at the last part of the name alone
  const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0666);
  if (fd < 0)
  {
    const int error = errno;
    if (error == EEXIST || error == ELOOP)
    {
      return false;
    }
    throw std::runtime_error("the file cannot be created (" +
                             std::error_code(error, std::generic_category()).message() + ")");
  }
  bool written = true;
  size_t done = 0;
  while (written && done < bytes.size())
  {
    const ssize_t put = ::write(fd, bytes.data() + done, bytes.size() - done);
    if (put > 0)
    {
      done += static_cast<size_t>(put);
    }
    else
    {
      written = put < 0 && errno == EINTR;
    }
  }
  const bool closed = ::close(fd) == 0;
  if (!written || !closed)
  {
    std::error_code ec;
    fs::remove(path, ec);
    throw std::runtime_error("writing failed (is the disk full?)");
  }
  return true;
}

#endif

// Moving the finished file to a name nobody holds, as one step of the file system: of two
// processes saving to the same free name at once, one succeeds and the other gets false.
#ifdef _WIN32

bool move_to_free_name(const fs::path& from, const fs::path& to)
{
  // Without MOVEFILE_REPLACE_EXISTING a move fails when the destination exists
  if (::MoveFileExW(from.c_str(), to.c_str(), 0) != 0)
  {
    return true;
  }
  const DWORD error = ::GetLastError();
  if (error == ERROR_ALREADY_EXISTS || error == ERROR_FILE_EXISTS)
  {
    return false;
  }
  throw std::runtime_error(std::error_code(static_cast<int>(error), std::system_category()).message());
}

#else

bool move_to_free_name(const fs::path& from, const fs::path& to)
{
  // A hard link is refused when the new name exists, also when it is a symbolic link; rename
  // would replace it
  if (::link(from.c_str(), to.c_str()) == 0)
  {
    std::error_code ec;
    fs::remove(from, ec); // the caller removes it too if this did not
    return true;
  }
  const int error = errno;
  if (error == EEXIST)
  {
    return false;
  }
  if (error == EPERM || error == EOPNOTSUPP || error == ENOTSUP || error == EMLINK)
  {
    // A file system without hard links: look, then rename. Two saves at the same instant can
    // both get through here; nothing better is on offer.
    std::error_code ec;
    const fs::file_status status = fs::symlink_status(to, ec);
    if (fs::exists(status))
    {
      return false;
    }
    fs::rename(from, to, ec);
    if (ec)
    {
      throw std::runtime_error(ec.message());
    }
    return true;
  }
  throw std::runtime_error(std::error_code(error, std::generic_category()).message());
}

#endif

} // namespace detail

// ── Public functions ──────────────────────────────────────────────────────

TaughtFile load_taught_file(const std::string& path, const std::optional<Setup>& expected_setup)
{
  const fs::path file_path = path_from_utf8(path, "load_taught_file");
  const std::string prefix = "taught gestures file '" + path + "': ";
  try
  {
    const std::string text = read_limited(file_path);
    check_nesting(text);
    TaughtFile file = file_from(parse_strict(text));
    validate_file(file);
    if (expected_setup)
    {
      check_expected_setup(file, *expected_setup);
    }
    check_separation(file);
    return file;
  }
  catch (const FileError& e)
  {
    throw std::runtime_error(prefix + e.what());
  }
  catch (const json::exception& e)
  {
    throw std::runtime_error(prefix + "cannot be read (" + quoted(e.what()) + ")");
  }
  catch (const fs::filesystem_error& e)
  {
    throw std::runtime_error(prefix + "cannot be read (" + e.code().message() + ")");
  }
  catch (const std::invalid_argument& e)
  {
    // A check was given something it refuses although validation passed: the file is refused
    throw std::runtime_error(prefix + "cannot be checked (" + quoted(e.what()) + ")");
  }
}

std::string gesture_problem(const TaughtGesture& gesture)
{
  try
  {
    check_name(gesture.name, "gesture.name");
    validate_gesture(gesture, "gesture");
    return {};
  }
  catch (const FileError& e)
  {
    return e.what();
  }
}

void save_taught_file(const std::string& path, const TaughtFile& file, bool replace)
{
  const fs::path target = path_from_utf8(path, "save_taught_file");
  const std::string prefix = "cannot save the taught gestures file '" + path + "': ";

  // Nothing is written that would be refused on load
  std::string text;
  try
  {
    validate_file(file);
    check_separation(file);
    text = serialize(file);
  }
  catch (const FileError& e)
  {
    throw std::invalid_argument(prefix + e.what());
  }
  if (text.size() > kMaxFileBytes)
  {
    throw std::invalid_argument(prefix + "the file would be " + std::to_string(text.size()) +
                                " bytes, more than the " + std::to_string(kMaxFileBytes) + " a load accepts");
  }

  try
  {
    std::error_code ec;
    // The name itself, not what a link there points to: a dangling link is an existing file
    fs::file_status existing;
    const bool exists = name_is_taken(target, prefix, &existing);
    if (exists && existing.type() != fs::file_type::symlink && !fs::is_regular_file(existing))
    {
      throw std::runtime_error(prefix + "it exists and is not a regular file");
    }
    if (exists && !replace)
    {
      throw std::runtime_error(prefix + "it already exists; saving would replace it, so ask for replace to "
                                        "overwrite it");
    }

    const fs::path folder = target.parent_path();
    if (!folder.empty())
    {
      fs::create_directories(folder, ec);
      if (ec || !fs::is_directory(folder))
      {
        throw std::runtime_error(prefix + "the folder cannot be created" +
                                 (ec ? " (" + ec.message() + ")" : ""));
      }
    }

    // Write beside the target, then rename: a reader sees the old file or the new one, never half.
    // The temporary file is created, never opened: a link planted at its name cannot send the
    // write somewhere else.
    fs::path written;
    try
    {
      written = write_temporary_beside(target, text);
    }
    catch (const std::runtime_error& e)
    {
      throw std::runtime_error(prefix + "a temporary file cannot be created beside it: " + e.what());
    }
    TempFile temporary(std::move(written));

    if (!replace)
    {
      // Another process may have created the target since the look above, so the move itself
      // must refuse a name that is taken; a rename would replace it
      bool moved = false;
      try
      {
        moved = detail::move_to_free_name(temporary.path(), target);
      }
      catch (const std::runtime_error& e)
      {
        throw std::runtime_error(prefix + "the temporary file cannot be moved into place (" + e.what() + ")");
      }
      if (!moved)
      {
        throw std::runtime_error(prefix + "it already exists; saving would replace it, so ask for replace "
                                          "to overwrite it");
      }
    }
    else
    {
      fs::rename(temporary.path(), target, ec);
      if (ec)
      {
        throw std::runtime_error(prefix + "the temporary file cannot be renamed into place (" + ec.message() +
                                 ")");
      }
    }
    temporary.commit();
  }
  catch (const fs::filesystem_error& e)
  {
    throw std::runtime_error(prefix + e.code().message());
  }
}

std::string default_taught_path()
{
#if defined(_WIN32)
  return path_to_utf8(folder_from_environment("LOCALAPPDATA") / "Tiercel" / "taught_gestures.json");
#elif defined(__APPLE__)
  return path_to_utf8(folder_from_environment("HOME") / "Library" / "Application Support" / "Tiercel" /
                      "taught_gestures.json");
#else
  // The XDG base directory rule: a relative XDG_DATA_HOME is ignored
  const std::string xdg = environment("XDG_DATA_HOME");
  if (!xdg.empty())
  {
    const fs::path p = path_from_utf8(xdg, "default_taught_path");
    if (p.is_absolute())
    {
      return path_to_utf8(p / "tiercel" / "taught_gestures.json");
    }
  }
  return path_to_utf8(folder_from_environment("HOME") / ".local" / "share" / "tiercel" /
                      "taught_gestures.json");
#endif
}

} // namespace tc::taught
