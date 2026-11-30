// Keypoints replayed from a perception log instead of a model.
//
// Reads the JSON Lines that perception_json_line() writes and hands the keypoints of the
// n-th frame to the modules after it, so gestures can be run (and tested) with no pose
// model and no image. Only the people and the owner are replayed: counts and intents in the
// log are what other modules produced when it was recorded and are not replayed.
//
// The n-th call of update() gets the log's frame with index n. reset() does not change that
// (see reset() below). Every keypoint value in the log must be finite and at most 1e6 in size.

#include "aeroforge/perception.hpp"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace af
{
namespace
{

using json = nlohmann::json;

// Bounds that keep a bad or hostile file from using the machine's memory
constexpr std::uintmax_t kMaxFileBytes = 256ULL * 1024 * 1024; // 256 MB
constexpr size_t kMaxLineBytes = 1024 * 1024;                  // 1 MB

struct ReplayFrame
{
  std::map<int, Keypoints> people;
  std::optional<int> owner_id;
  Validity owner_validity{Validity::Unavailable};
};

Validity parse_validity(const json& value, const char* what)
{
  if (!value.is_string())
  {
    throw std::runtime_error(std::string(what) + " must be a string");
  }
  const std::string text = value.get<std::string>();
  for (Validity v :
       {Validity::Unavailable, Validity::Invalid, Validity::Stale, Validity::Predicted, Validity::Fresh})
  {
    if (text == to_string(v))
    {
      return v;
    }
  }
  throw std::runtime_error(std::string(what) + " '" + text +
                           "' is not one of unavailable, invalid, stale, predicted, fresh");
}

int parse_id(const json& value, const char* what)
{
  if (!value.is_number_integer() || value.get<long long>() < 0 || value.get<long long>() > 2147483647LL)
  {
    throw std::runtime_error(std::string(what) + " must be a whole number from 0");
  }
  return value.get<int>();
}

// Pixels and confidences are nowhere near this size; a value beyond it is a damaged file
constexpr double kMaxKeypointValue = 1e6;

bool in_range(double value)
{
  return std::isfinite(value) && std::fabs(value) <= kMaxKeypointValue;
}

Keypoints parse_person(const json& person)
{
  if (!person.is_object())
  {
    throw std::runtime_error("a person must be an object");
  }
  Keypoints kp;
  kp.validity = parse_validity(person.value("validity", json()), "person 'validity'");
  const auto points = person.find("keypoints");
  if (points == person.end() || !points->is_array())
  {
    throw std::runtime_error("a person needs a 'keypoints' list");
  }
  if (points->size() != kBodyKeypoints)
  {
    throw std::runtime_error("'keypoints' must hold exactly " + std::to_string(kBodyKeypoints) +
                             " points, found " + std::to_string(points->size()));
  }
  for (size_t i = 0; i < kBodyKeypoints; ++i)
  {
    const json& p = (*points)[i];
    if (!p.is_array() || p.size() != 3 || !p[0].is_number() || !p[1].is_number() || !p[2].is_number())
    {
      throw std::runtime_error("keypoint " + std::to_string(i) +
                               " must be [x, y, confidence], three numbers");
    }
    // Checked as doubles: converting a double that does not fit a float to float is undefined
    const double x = p[0].get<double>();
    const double y = p[1].get<double>();
    const double z = p[2].get<double>();
    if (!in_range(x) || !in_range(y) || !in_range(z))
    {
      throw std::runtime_error("keypoint " + std::to_string(i) +
                               " is out of range: x, y and confidence must be finite, at most 1e6 in size");
    }
    kp.points[i] = cv::Point3f(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
  }
  return kp;
}

// Returns the frame index and fills `frame`
uint64_t parse_frame(const json& j, ReplayFrame& frame)
{
  if (!j.is_object())
  {
    throw std::runtime_error("a line must be a JSON object");
  }
  const auto index = j.find("index");
  if (index == j.end() || !index->is_number_unsigned())
  {
    throw std::runtime_error("'index' must be a whole number from 0");
  }
  const auto people = j.find("people");
  if (people == j.end() || !people->is_array())
  {
    throw std::runtime_error("'people' must be a list");
  }
  for (const json& person : *people)
  {
    const int id = person.is_object() ? parse_id(person.value("id", json()), "person 'id'") : 0;
    if (frame.people.count(id) != 0)
    {
      throw std::runtime_error("person id " + std::to_string(id) + " appears twice in one frame");
    }
    frame.people[id] = parse_person(person);
  }
  const auto owner = j.find("owner");
  if (owner != j.end())
  {
    if (!owner->is_object())
    {
      throw std::runtime_error("'owner' must be an object");
    }
    frame.owner_id = parse_id(owner->value("id", json()), "owner 'id'");
    frame.owner_validity = parse_validity(owner->value("validity", json()), "owner 'validity'");
  }
  return index->get<uint64_t>();
}

std::map<uint64_t, ReplayFrame> load_log(const std::string& path)
{
  std::error_code ec;
  if (!std::filesystem::is_regular_file(path, ec))
  {
    throw std::runtime_error("cannot read '" + path + "': not a file that exists");
  }
  const std::uintmax_t size = std::filesystem::file_size(path, ec);
  if (ec)
  {
    throw std::runtime_error("cannot read '" + path + "': " + ec.message());
  }
  if (size > kMaxFileBytes)
  {
    throw std::runtime_error("'" + path + "' is " + std::to_string(size) + " bytes, over the 256 MB limit");
  }
  std::ifstream in(path, std::ios::binary);
  if (!in)
  {
    throw std::runtime_error("cannot open '" + path + "'");
  }

  std::map<uint64_t, ReplayFrame> frames;
  size_t line_no = 1;
  std::string line;

  const auto handle = [&](std::string& text)
  {
    if (!text.empty() && text.back() == '\r')
    {
      text.pop_back();
    }
    if (text.find_first_not_of(" \t") == std::string::npos)
    {
      return;
    }
    try
    {
      ReplayFrame frame;
      const uint64_t index = parse_frame(json::parse(text), frame);
      if (!frames.emplace(index, std::move(frame)).second)
      {
        throw std::runtime_error("duplicate frame index " + std::to_string(index));
      }
    }
    catch (const std::exception& e)
    {
      throw std::runtime_error("'" + path + "' line " + std::to_string(line_no) + ": " + e.what());
    }
  };

  // Read in blocks and cut lines ourselves, so that a line without an end cannot grow
  // without bound before it is looked at
  std::vector<char> block(64 * 1024);
  for (;;)
  {
    in.read(block.data(), static_cast<std::streamsize>(block.size()));
    const size_t got = static_cast<size_t>(in.gcount());
    if (got == 0)
    {
      break;
    }
    size_t pos = 0;
    while (pos < got)
    {
      const char* start = block.data() + pos;
      const char* newline = static_cast<const char*>(std::memchr(start, '\n', got - pos));
      const size_t take = newline != nullptr ? static_cast<size_t>(newline - start) : got - pos;
      if (line.size() + take > kMaxLineBytes)
      {
        throw std::runtime_error("'" + path + "' line " + std::to_string(line_no) +
                                 " is longer than the 1 MB limit");
      }
      line.append(start, take);
      pos += take;
      if (newline != nullptr)
      {
        handle(line);
        line.clear();
        ++line_no;
        ++pos;
      }
    }
    if (!in)
    {
      break;
    }
  }
  if (!line.empty())
  {
    handle(line);
  }

  if (frames.empty())
  {
    throw std::runtime_error("'" + path + "' contains no frames");
  }
  return frames;
}

class KeypointReplayModule : public IPerceptionModule
{
public:
  explicit KeypointReplayModule(const std::string& path) : frames_(load_log(path)) {}

  void update(const Frame& /*frame*/, const std::vector<Detection>& /*tracked*/,
              PerceptionOutput& out) override
  {
    const auto it = frames_.find(updates_);
    ++updates_;
    if (it == frames_.end())
    {
      return;
    }
    for (const auto& [id, kp] : it->second.people)
    {
      out.keypoints[id] = kp;
    }
    if (it->second.owner_id)
    {
      out.owner_id = it->second.owner_id;
      out.owner_validity = it->second.owner_validity;
    }
  }

  // A reset does NOT rewind the replay. The log's "index" is the run's frame index, and a
  // reset of the tracking in the middle of a run does not restart that index: frame N after
  // the reset must still get frame N's keypoints, not frame 0's. To replay a log again, build
  // the module again.
  void reset() override {}

  const char* name() const override { return "keypoint_replay"; }

private:
  std::map<uint64_t, ReplayFrame> frames_;
  uint64_t updates_{0};
};

} // namespace

std::unique_ptr<IPerceptionModule> make_keypoint_replay_module(const ModuleConfig& config)
{
  for (const auto& entry : config.params)
  {
    if (entry.first != "path")
    {
      throw std::runtime_error("unknown parameter '" + entry.first + "' (the only parameter is 'path')");
    }
  }
  const auto it = config.params.find("path");
  if (it == config.params.end())
  {
    throw std::runtime_error("needs a 'path' parameter: the perception log to replay");
  }
  const std::string* path = std::get_if<std::string>(&it->second);
  if (path == nullptr || path->empty())
  {
    throw std::runtime_error("parameter 'path' must be the file name of a perception log");
  }
  return std::make_unique<KeypointReplayModule>(*path);
}

} // namespace af
