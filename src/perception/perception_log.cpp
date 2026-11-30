#include "tiercel/perception.hpp"

#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

namespace tc
{

using json = nlohmann::json;

std::string perception_json_line(uint64_t frame_index, const PerceptionOutput& out)
{
  json j = {{"index", frame_index}};

  json people = json::array();
  for (const auto& [id, kp] : out.keypoints)
  {
    json points = json::array();
    for (const auto& p : kp.points)
    {
      points.push_back({p.x, p.y, p.z});
    }
    people.push_back({{"id", id}, {"validity", to_string(kp.validity)}, {"keypoints", std::move(points)}});
  }
  j["people"] = std::move(people);

  if (out.owner_id)
  {
    j["owner"] = {{"id", *out.owner_id}, {"validity", to_string(out.owner_validity)}};
  }
  if (out.count)
  {
    j["count"] = {
        {"low", out.count->low}, {"high", out.count->high}, {"validity", to_string(out.count->validity)}};
  }

  json intents = json::array();
  for (const auto& intent : out.intents)
  {
    json i = {{"kind", to_string(intent.kind)},
              {"id", intent.track_id},
              {"t", intent.timestamp_s},
              {"confidence", intent.confidence},
              {"validity", to_string(intent.validity)}};
    if (intent.bearing_deg)
    {
      i["bearing_deg"] = *intent.bearing_deg;
    }
    if (intent.kind == IntentKind::Taught)
    {
      i["name"] = intent.name;
      if (intent.match_distance)
      {
        i["distance"] = *intent.match_distance;
      }
    }
    intents.push_back(std::move(i));
  }
  j["intents"] = std::move(intents);

  return j.dump(-1, ' ', false, json::error_handler_t::replace);
}

struct PerceptionLog::Impl
{
  std::ofstream out;
  std::string path;
};

PerceptionLog::PerceptionLog() : impl_(std::make_unique<Impl>()) {}

PerceptionLog::~PerceptionLog()
{
  close();
}

bool PerceptionLog::open(const std::string& path)
{
  close();
  std::error_code ec;
  if (path.empty() || std::filesystem::exists(std::filesystem::symlink_status(path, ec)))
  {
    spdlog::error("Cannot write the perception log '{}': the path is empty or the file already exists", path);
    return false;
  }
  impl_->out.open(path);
  if (!impl_->out)
  {
    spdlog::error("Cannot create the perception log '{}'", path);
    return false;
  }
  impl_->path = path;
  return true;
}

void PerceptionLog::write(uint64_t frame_index, const PerceptionOutput& out)
{
  if (!impl_->out.is_open())
  {
    return;
  }
  impl_->out << perception_json_line(frame_index, out) << "\n";
  impl_->out.flush();
  if (!impl_->out)
  {
    spdlog::error("Writing the perception log '{}' failed: it stops here", impl_->path);
    impl_->out.close();
  }
}

void PerceptionLog::close()
{
  if (impl_->out.is_open())
  {
    impl_->out.close();
  }
}

bool PerceptionLog::is_open() const
{
  return impl_->out.is_open();
}

} // namespace tc
