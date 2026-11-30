#include "tiercel/recording.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <opencv2/videoio.hpp>
#include <spdlog/spdlog.h>
#include <stdexcept>

namespace tc
{
namespace
{

using nlohmann::json;
namespace fs = std::filesystem;

const char* kMetaFile = "meta.json";
const char* kVideoFile = "video.avi";
const char* kFramesFile = "frames.jsonl";
const char* kEventsFile = "events.jsonl";

// Limits on what a recording may contain. A recording can come from someone else, so a
// reader must not be made to allocate without bound.
constexpr std::uintmax_t kMaxMetaBytes = 1u << 20;
constexpr std::uintmax_t kMaxEventsBytes = 16u << 20;
constexpr std::uintmax_t kMaxFramesBytes = 1024u << 20;
constexpr size_t kMaxLineBytes = 1u << 20;
constexpr size_t kMaxTrackedPerFrame = 256;
constexpr int kMaxFrameSide = 16384;
constexpr int kMaxRoiCoordinate = 100000;

// JSON has no NaN or infinity: nlohmann writes them as null. Read null back as NaN so that
// a frame with an invalid measurement does not make the rest of the recording unreadable.
double number(const json& j)
{
  return j.is_null() ? std::numeric_limits<double>::quiet_NaN() : j.get<double>();
}

json vec3(const Eigen::Vector3d& v)
{
  return json::array({v.x(), v.y(), v.z()});
}

Eigen::Vector3d to_vec3(const json& j)
{
  return {number(j.at(0)), number(j.at(1)), number(j.at(2))};
}

// Text from paths and config files is not guaranteed to be UTF-8; never let that abort a run
std::string dump(const json& j, int indent = -1)
{
  return j.dump(indent, ' ', false, json::error_handler_t::replace);
}

int roi_value(const json& j)
{
  if (!j.is_number_integer())
  {
    throw std::runtime_error("roi values must be integers");
  }
  const auto v = j.get<int64_t>();
  if (v < -kMaxRoiCoordinate || v > kMaxRoiCoordinate)
  {
    throw std::runtime_error("roi value out of range");
  }
  return static_cast<int>(v);
}

cv::Rect roi_from(const json& b)
{
  const cv::Rect roi(roi_value(b.at(0)), roi_value(b.at(1)), roi_value(b.at(2)), roi_value(b.at(3)));
  if (roi.width <= 0 || roi.height <= 0)
  {
    throw std::runtime_error("roi width and height must be > 0");
  }
  return roi;
}

// A regular file (not a link, device or directory) no larger than `max_bytes`
void require_plain_file(const fs::path& path, std::uintmax_t max_bytes)
{
  std::error_code ec;
  const fs::file_status status = fs::symlink_status(path, ec);
  if (ec || !fs::is_regular_file(status))
  {
    throw std::runtime_error("recording: " + path.string() + " is missing or not a regular file");
  }
  const std::uintmax_t size = fs::file_size(path, ec);
  if (ec || size > max_bytes)
  {
    throw std::runtime_error("recording: " + path.string() + " is larger than this reader accepts");
  }
}

Validity validity_from(const std::string& text)
{
  for (Validity v :
       {Validity::Unavailable, Validity::Invalid, Validity::Stale, Validity::Predicted, Validity::Fresh})
  {
    if (text == to_string(v))
    {
      return v;
    }
  }
  throw std::runtime_error("unknown validity '" + text + "'");
}

json to_json(const FrameRecord& r)
{
  json tracked = json::array();
  for (const auto& d : r.tracked)
  {
    tracked.push_back({{"id", d.id},
                       {"bbox", {d.bbox.x, d.bbox.y, d.bbox.width, d.bbox.height}},
                       {"centroid", {d.centroid.x, d.centroid.y}},
                       {"score", d.score},
                       {"validity", to_string(d.validity)}});
  }

  json j = {{"index", r.index},
            {"seq", r.seq},
            {"t", r.timestamp_s},
            {"tracked", tracked},
            {"pose", nullptr},
            {"telemetry",
             {{"validity", to_string(r.telemetry.validity)},
              {"simulated", r.telemetry.simulated},
              {"t", r.telemetry.timestamp_s},
              {"position_m", vec3(r.telemetry.position_m)},
              {"velocity_mps", vec3(r.telemetry.velocity_mps)},
              {"altitude_m", r.telemetry.altitude_m},
              {"yaw_deg", r.telemetry.yaw_deg}}},
            {"cmd_ned", nullptr},
            {"safety", r.safety_state},
            {"detect_ms", r.detect_ms},
            {"total_ms", r.total_ms}};
  if (r.pose)
  {
    j["pose"] = {{"position_m", vec3(r.pose->position_m)},
                 {"t", r.pose->timestamp_s},
                 {"validity", to_string(r.pose->validity)}};
  }
  if (r.cmd_ned)
  {
    j["cmd_ned"] = vec3(*r.cmd_ned);
  }
  return j;
}

FrameRecord frame_from(const json& j)
{
  FrameRecord r;
  r.index = j.at("index").get<uint64_t>();
  r.seq = j.at("seq").get<uint64_t>();
  r.timestamp_s = j.at("t").get<double>();
  if (!std::isfinite(r.timestamp_s))
  {
    throw std::runtime_error("frame time must be finite");
  }
  if (j.at("tracked").size() > kMaxTrackedPerFrame)
  {
    throw std::runtime_error("too many detections in one frame");
  }
  for (const auto& d : j.at("tracked"))
  {
    Detection det;
    det.id = d.at("id").get<int>();
    const auto& b = d.at("bbox");
    det.bbox = cv::Rect(b.at(0).get<int>(), b.at(1).get<int>(), b.at(2).get<int>(), b.at(3).get<int>());
    det.centroid = cv::Point2f(static_cast<float>(number(d.at("centroid").at(0))),
                               static_cast<float>(number(d.at("centroid").at(1))));
    det.score = static_cast<float>(number(d.at("score")));
    det.validity = validity_from(d.at("validity").get<std::string>());
    r.tracked.push_back(det);
  }
  if (!j.at("pose").is_null())
  {
    Pose3D pose;
    pose.position_m = to_vec3(j.at("pose").at("position_m"));
    pose.timestamp_s = number(j.at("pose").at("t"));
    pose.validity = validity_from(j.at("pose").at("validity").get<std::string>());
    r.pose = pose;
  }
  const auto& tel = j.at("telemetry");
  r.telemetry.validity = validity_from(tel.at("validity").get<std::string>());
  r.telemetry.simulated = tel.at("simulated").get<bool>();
  r.telemetry.timestamp_s = number(tel.at("t"));
  r.telemetry.position_m = to_vec3(tel.at("position_m"));
  r.telemetry.velocity_mps = to_vec3(tel.at("velocity_mps"));
  r.telemetry.altitude_m = number(tel.at("altitude_m"));
  r.telemetry.yaw_deg = number(tel.at("yaw_deg"));
  if (!j.at("cmd_ned").is_null())
  {
    r.cmd_ned = to_vec3(j.at("cmd_ned"));
  }
  r.safety_state = j.at("safety").get<std::string>();
  r.detect_ms = number(j.at("detect_ms"));
  r.total_ms = number(j.at("total_ms"));
  return r;
}

RecordedEvent event_from(const json& j)
{
  RecordedEvent e;
  e.index = j.at("index").get<uint64_t>();
  const std::string type = j.at("type").get<std::string>();
  if (type == "select")
  {
    e.type = RecordedEvent::Type::Select;
    e.roi = roi_from(j.at("roi"));
  }
  else if (type == "reset")
  {
    e.type = RecordedEvent::Type::Reset;
  }
  else
  {
    throw std::runtime_error("unknown event type '" + type + "'");
  }
  return e;
}

// Reads a JSON Lines file. A last line that is not complete JSON is what a crash mid-write
// leaves behind and is dropped; any other malformed or invalid line is an error.
template <typename T, typename Parse>
std::vector<T> read_lines(const fs::path& path, Parse parse, bool required, std::uintmax_t max_bytes)
{
  std::vector<T> items;
  std::error_code ec;
  if (!required && !fs::exists(fs::symlink_status(path, ec)))
  {
    return items;
  }
  require_plain_file(path, max_bytes);
  std::ifstream in(path);
  if (!in)
  {
    throw std::runtime_error("recording: cannot open " + path.string());
  }
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);)
  {
    if (line.size() > kMaxLineBytes)
    {
      throw std::runtime_error("recording: " + path.string() + " line " + std::to_string(lines.size() + 1) +
                               " is too long");
    }
    if (!line.empty())
    {
      lines.push_back(std::move(line));
    }
  }
  for (size_t i = 0; i < lines.size(); ++i)
  {
    try
    {
      json row;
      try
      {
        row = json::parse(lines[i]);
      }
      catch (const json::parse_error&)
      {
        // Only text that is not JSON at all counts as cut short. A last line that is
        // complete JSON with wrong content is corruption and is reported below.
        if (i + 1 == lines.size())
        {
          spdlog::warn("recording: ignoring incomplete last line of {}", path.string());
          break;
        }
        throw;
      }
      items.push_back(parse(row));
    }
    catch (const std::exception& e)
    {
      throw std::runtime_error("recording: " + path.string() + " line " + std::to_string(i + 1) + ": " +
                               e.what());
    }
  }
  return items;
}

} // namespace

struct RecordingWriter::Impl
{
  bool open{false};
  std::string dir;
  cv::VideoWriter video;
  std::ofstream frames;
  std::ofstream events;
  cv::Size size;
  uint64_t count{0};

  void fail(const std::string& why)
  {
    spdlog::error("Recording to '{}' stopped after {} frames: {}", dir, count, why);
    close();
  }

  void close()
  {
    if (!open)
    {
      return;
    }
    open = false;
    video.release();
    frames.close();
    events.close();
  }
};

RecordingWriter::RecordingWriter() : impl_(std::make_unique<Impl>()) {}

RecordingWriter::~RecordingWriter()
{
  close();
}

bool RecordingWriter::open(const std::string& dir, const RecordingMeta& meta)
{
  close();
  if (dir.empty() || meta.width <= 0 || meta.height <= 0 || !(meta.fps > 0.0))
  {
    spdlog::error("Cannot record: need a directory, a frame size and a frame rate");
    return false;
  }

  std::error_code ec;
  const fs::path root(dir);
  // Never write over anything: not an earlier recording, and not a video that happens to
  // be called video.avi in a directory the user pointed at
  for (const char* name : {kMetaFile, kVideoFile, kFramesFile, kEventsFile})
  {
    if (fs::exists(fs::symlink_status(root / name, ec)))
    {
      spdlog::error("Cannot record to '{}': it already contains {}", dir, name);
      return false;
    }
  }
  fs::create_directories(root, ec);
  if (ec)
  {
    spdlog::error("Cannot create recording directory '{}': {}", dir, ec.message());
    return false;
  }

  json meta_json = {{"format", kRecordingFormat},
                    {"tiercel_version", meta.tiercel_version},
                    {"source", redact_url_credentials(meta.source)},
                    {"width", meta.width},
                    {"height", meta.height},
                    {"fps", meta.fps},
                    {"config", redact_url_credentials(meta.config_text)}};
  if (meta.people_consent)
  {
    meta_json["people_consent"] = true;
  }

  impl_->dir = dir;
  impl_->size = cv::Size(meta.width, meta.height);
  impl_->count = 0;
  impl_->frames.open(root / kFramesFile);
  impl_->events.open(root / kEventsFile);
  impl_->video.open((root / kVideoFile).string(), cv::CAP_OPENCV_MJPEG,
                    cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), meta.fps, impl_->size);
  // meta.json is what marks the directory as a recording, so it is written last: a failure
  // before this point leaves nothing that would be mistaken for one
  const bool files_ok = impl_->frames && impl_->events && impl_->video.isOpened();
  std::ofstream meta_out;
  if (files_ok)
  {
    meta_out.open(root / kMetaFile);
    meta_out << dump(meta_json, 2) << "\n";
    meta_out.close();
  }
  if (!files_ok || !meta_out)
  {
    spdlog::error("Cannot create the recording files in '{}'", dir);
    impl_->video.release();
    impl_->frames.close();
    impl_->events.close();
    return false;
  }

  impl_->open = true;
  spdlog::info("Recording to '{}' ({}x{} @ {:.1f} fps, Motion-JPEG)", dir, meta.width, meta.height, meta.fps);
  return true;
}

bool RecordingWriter::write(const Frame& frame, FrameRecord record)
{
  if (!impl_->open)
  {
    return false;
  }
  if (frame.img.empty() || frame.img.size() != impl_->size || frame.img.type() != CV_8UC3)
  {
    impl_->fail("frame is not an 8-bit colour image of the size the recording was opened with");
    return false;
  }

  record.index = impl_->count;
  try
  {
    impl_->video.write(frame.img);
    impl_->frames << dump(to_json(record)) << "\n";
    impl_->frames.flush();
  }
  catch (const std::exception& e)
  {
    impl_->fail(e.what());
    return false;
  }
  if (!impl_->frames)
  {
    impl_->fail("could not write frames.jsonl (disk full?)");
    return false;
  }
  ++impl_->count;
  return true;
}

void RecordingWriter::event(RecordedEvent::Type type, const cv::Rect& roi)
{
  if (!impl_->open)
  {
    return;
  }
  json j = {{"index", impl_->count}, {"type", type == RecordedEvent::Type::Select ? "select" : "reset"}};
  if (type == RecordedEvent::Type::Select)
  {
    j["roi"] = {roi.x, roi.y, roi.width, roi.height};
  }
  impl_->events << dump(j) << "\n";
  impl_->events.flush();
}

void RecordingWriter::close()
{
  if (impl_->open)
  {
    spdlog::info("Recording '{}' closed: {} frames", impl_->dir, impl_->count);
  }
  impl_->close();
}

bool RecordingWriter::is_open() const
{
  return impl_->open;
}

uint64_t RecordingWriter::frames_written() const
{
  return impl_->count;
}

std::string redact_url_credentials(const std::string& text)
{
  // scheme://user:password@host  ->  scheme://***@host
  std::string out;
  out.reserve(text.size());
  size_t pos = 0;
  while (pos < text.size())
  {
    const size_t scheme = text.find("://", pos);
    if (scheme == std::string::npos)
    {
      break;
    }
    const size_t start = scheme + 3;
    // The authority part ends at the first '/', whitespace or quote
    const size_t end = text.find_first_of("/ \t\r\n\"'", start);
    const size_t at = text.rfind('@', end == std::string::npos ? text.size() - 1 : end - 1);
    out.append(text, pos, start - pos);
    if (at != std::string::npos && at >= start && (end == std::string::npos || at < end))
    {
      out.append("***");
      pos = at;
    }
    else
    {
      pos = start;
    }
  }
  out.append(text, pos, std::string::npos);
  return out;
}

bool is_recording_dir(const std::string& path)
{
  std::error_code ec;
  return fs::is_directory(path, ec) && fs::exists(fs::path(path) / kMetaFile, ec);
}

Recording load_recording(const std::string& dir)
{
  const fs::path root(dir);
  std::error_code ec;
  if (!fs::exists(fs::symlink_status(root / kMetaFile, ec)))
  {
    throw std::runtime_error("recording: '" + dir + "' has no meta.json (not a recording directory)");
  }
  require_plain_file(root / kMetaFile, kMaxMetaBytes);
  std::ifstream meta_in(root / kMetaFile);
  if (!meta_in)
  {
    throw std::runtime_error("recording: cannot open " + (root / kMetaFile).string());
  }

  Recording rec;
  try
  {
    const json m = json::parse(meta_in);
    rec.meta.format = m.at("format").get<int>();
    if (rec.meta.format != kRecordingFormat)
    {
      throw std::runtime_error("format " + std::to_string(rec.meta.format) +
                               " is not supported (this build reads format " +
                               std::to_string(kRecordingFormat) + ")");
    }
    // Recordings made before the project was renamed carry the old key
    rec.meta.tiercel_version = m.value("tiercel_version", m.value("aeroforge_version", ""));
    rec.meta.source = m.value("source", "");
    rec.meta.width = m.at("width").get<int>();
    rec.meta.height = m.at("height").get<int>();
    rec.meta.fps = m.at("fps").get<double>();
    if (rec.meta.width <= 0 || rec.meta.height <= 0 || rec.meta.width > kMaxFrameSide ||
        rec.meta.height > kMaxFrameSide || !(rec.meta.fps > 0.0) || !std::isfinite(rec.meta.fps))
    {
      throw std::runtime_error("frame size or rate is out of range");
    }
    rec.meta.config_text = m.value("config", "");
    if (const auto it = m.find("people_consent"); it != m.end())
    {
      if (!it->is_boolean())
      {
        throw std::runtime_error("people_consent must be true or false");
      }
      rec.meta.people_consent = it->get<bool>();
    }
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("recording: " + (root / kMetaFile).string() + ": " + e.what());
  }

  rec.video_path = (root / kVideoFile).string();
  if (!fs::is_regular_file(fs::symlink_status(root / kVideoFile, ec)))
  {
    throw std::runtime_error("recording: '" + dir + "' has no video.avi");
  }
  rec.frames = read_lines<FrameRecord>(root / kFramesFile, frame_from, true, kMaxFramesBytes);
  rec.events = read_lines<RecordedEvent>(root / kEventsFile, event_from, false, kMaxEventsBytes);
  return rec;
}

} // namespace tc
