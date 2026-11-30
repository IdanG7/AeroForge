#include "tiercel/io.hpp"
#include "tiercel/recording.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <string>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
namespace fs = std::filesystem;

namespace
{

const cv::Size kSize(160, 120);

// A fresh, empty directory path under the system temp directory
std::string temp_dir(const char* name)
{
  const fs::path dir = fs::temp_directory_path() / "tiercel_tests" / name;
  std::error_code ec;
  fs::remove_all(dir, ec);
  return dir.string();
}

tc::Frame frame(int i)
{
  tc::Frame f;
  f.seq = static_cast<uint64_t>(100 + 2 * i);       // source numbering with gaps
  f.timestamp_s = 5.0 + 0.04 * i + (i % 2) * 0.007; // uneven, as from a live camera
  f.img = cv::Mat(kSize, CV_8UC3, cv::Scalar(40, 80, 120));
  cv::circle(f.img, cv::Point(20 + 10 * i, 60), 12, cv::Scalar(0, 220, 0), cv::FILLED);
  return f;
}

tc::FrameRecord record_for(const tc::Frame& f, int i)
{
  tc::FrameRecord r;
  r.seq = f.seq;
  r.timestamp_s = f.timestamp_s;
  tc::Detection det;
  det.id = 3;
  det.bbox = cv::Rect(8 + 10 * i, 48, 24, 24);
  det.centroid = cv::Point2f(20.5f + 10 * i, 60.25f);
  det.score = 0.75f;
  det.validity = i == 2 ? tc::Validity::Predicted : tc::Validity::Fresh;
  r.tracked.push_back(det);
  if (i != 1)
  {
    tc::Pose3D pose;
    pose.position_m = Eigen::Vector3d(0.1 * i, -0.2, 3.5);
    pose.timestamp_s = f.timestamp_s;
    r.pose = pose;
  }
  r.telemetry.validity = tc::Validity::Fresh;
  r.telemetry.simulated = true;
  r.telemetry.position_m = Eigen::Vector3d(1, 2, -10);
  r.telemetry.altitude_m = 10.0;
  r.telemetry.yaw_deg = 12.5;
  if (i == 3)
  {
    r.cmd_ned = Eigen::Vector3d(0.5, -0.25, 0.0);
  }
  r.safety_state = "DISABLED";
  r.detect_ms = 1.5;
  r.total_ms = 2.25;
  return r;
}

tc::RecordingMeta meta()
{
  tc::RecordingMeta m;
  m.tiercel_version = "test";
  m.source = "unit test";
  m.width = kSize.width;
  m.height = kSize.height;
  m.fps = 25.0;
  m.config_text = "pipeline:\n  modules: []\n";
  return m;
}

// Writes a five-frame recording with one selection and one reset
void write_recording(const std::string& dir)
{
  tc::RecordingWriter writer;
  REQUIRE(writer.open(dir, meta()));
  writer.event(tc::RecordedEvent::Type::Select, cv::Rect(8, 48, 24, 24));
  for (int i = 0; i < 5; ++i)
  {
    if (i == 4)
    {
      writer.event(tc::RecordedEvent::Type::Reset);
    }
    const tc::Frame f = frame(i);
    REQUIRE(writer.write(f, record_for(f, i)));
  }
  REQUIRE(writer.frames_written() == 5);
  writer.close();
  REQUIRE_FALSE(writer.is_open());
}

void append(const std::string& path, const std::string& text)
{
  std::ofstream out(path, std::ios::app);
  out << text;
}

} // namespace

TEST_CASE("A recording round-trips its per-frame results and events", "[recording]")
{
  const std::string dir = temp_dir("roundtrip");
  write_recording(dir);

  REQUIRE(tc::is_recording_dir(dir));
  const tc::Recording rec = tc::load_recording(dir);

  REQUIRE(rec.meta.format == tc::kRecordingFormat);
  REQUIRE(rec.meta.width == kSize.width);
  REQUIRE(rec.meta.fps == Approx(25.0));
  REQUIRE(rec.meta.config_text == meta().config_text);

  REQUIRE(rec.frames.size() == 5);
  for (int i = 0; i < 5; ++i)
  {
    const tc::FrameRecord expected = record_for(frame(i), i);
    const tc::FrameRecord& got = rec.frames[static_cast<size_t>(i)];
    REQUIRE(got.index == static_cast<uint64_t>(i));
    REQUIRE(got.seq == expected.seq);
    REQUIRE(got.timestamp_s == Approx(expected.timestamp_s).epsilon(1e-12));
    REQUIRE(got.tracked.size() == 1);
    REQUIRE(got.tracked[0].bbox == expected.tracked[0].bbox);
    REQUIRE(got.tracked[0].centroid.x == Approx(expected.tracked[0].centroid.x));
    REQUIRE(got.tracked[0].validity == expected.tracked[0].validity);
    REQUIRE(got.pose.has_value() == expected.pose.has_value());
    REQUIRE(got.cmd_ned.has_value() == expected.cmd_ned.has_value());
    REQUIRE(got.telemetry.simulated);
    REQUIRE(got.telemetry.yaw_deg == Approx(12.5));
  }
  REQUIRE(rec.frames[0].pose->position_m.z() == Approx(3.5));
  REQUIRE(rec.frames[3].cmd_ned->y() == Approx(-0.25));

  REQUIRE(rec.events.size() == 2);
  REQUIRE(rec.events[0].type == tc::RecordedEvent::Type::Select);
  REQUIRE(rec.events[0].index == 0);
  REQUIRE(rec.events[0].roi == cv::Rect(8, 48, 24, 24));
  REQUIRE(rec.events[1].type == tc::RecordedEvent::Type::Reset);
  REQUIRE(rec.events[1].index == 4);
}

TEST_CASE("A recording made before the rename, with aeroforge_version in meta.json, still loads",
          "[recording]")
{
  const std::string dir = temp_dir("old_version_key");
  write_recording(dir);

  const fs::path meta_path = fs::path(dir) / "meta.json";
  std::string text;
  {
    std::ifstream in(meta_path, std::ios::binary);
    text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  const std::string new_key = "\"tiercel_version\"";
  const size_t at = text.find(new_key);
  REQUIRE(at != std::string::npos);
  text.replace(at, new_key.size(), "\"aeroforge_version\"");
  {
    std::ofstream out(meta_path, std::ios::binary | std::ios::trunc);
    out << text;
  }

  const tc::Recording rec = tc::load_recording(dir);
  REQUIRE(rec.meta.tiercel_version == "test");
  REQUIRE(rec.frames.size() == 5);
}

namespace
{

std::string read_text(const fs::path& path)
{
  std::ifstream in(path, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

} // namespace

TEST_CASE("The people-consent note in meta.json round-trips", "[recording]")
{
  const std::string dir = temp_dir("consent_true");
  tc::RecordingMeta m = meta();
  m.people_consent = true;
  tc::RecordingWriter writer;
  REQUIRE(writer.open(dir, m));
  writer.close();

  REQUIRE(read_text(fs::path(dir) / "meta.json").find("\"people_consent\": true") != std::string::npos);
  REQUIRE(tc::load_recording(dir).meta.people_consent);
}

TEST_CASE("Without consent the key is not written and the reader says false", "[recording]")
{
  const std::string dir = temp_dir("consent_absent");
  write_recording(dir);

  REQUIRE(read_text(fs::path(dir) / "meta.json").find("people_consent") == std::string::npos);
  REQUIRE_FALSE(tc::load_recording(dir).meta.people_consent);
}

TEST_CASE("A people_consent that is not a boolean is rejected", "[recording]")
{
  const std::string dir = temp_dir("consent_bad");
  tc::RecordingMeta m = meta();
  m.people_consent = true;
  tc::RecordingWriter writer;
  REQUIRE(writer.open(dir, m));
  writer.close();

  const fs::path meta_path = fs::path(dir) / "meta.json";
  std::string text = read_text(meta_path);
  const std::string good = "\"people_consent\": true";
  const size_t at = text.find(good);
  REQUIRE(at != std::string::npos);
  text.replace(at, good.size(), "\"people_consent\": \"yes\"");
  {
    std::ofstream out(meta_path, std::ios::binary | std::ios::trunc);
    out << text;
  }

  REQUIRE_THROWS_WITH(tc::load_recording(dir), ContainsSubstring("people_consent"));
}

TEST_CASE("Invalid measurements do not make a recording unreadable", "[recording]")
{
  // JSON cannot hold NaN: it is written as null and must come back as NaN
  const std::string dir = temp_dir("non_finite");
  tc::RecordingWriter writer;
  REQUIRE(writer.open(dir, meta()));
  const tc::Frame f = frame(0);
  tc::FrameRecord r = record_for(f, 0);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  r.pose->position_m = Eigen::Vector3d(nan, 1.0, nan);
  r.telemetry.altitude_m = nan;
  r.tracked[0].score = std::numeric_limits<float>::infinity();
  REQUIRE(writer.write(f, r));
  const tc::Frame g = frame(1);
  REQUIRE(writer.write(g, record_for(g, 1)));
  writer.close();

  const tc::Recording rec = tc::load_recording(dir);
  REQUIRE(rec.frames.size() == 2);
  REQUIRE(std::isnan(rec.frames[0].pose->position_m.x()));
  REQUIRE(rec.frames[0].pose->position_m.y() == Approx(1.0));
  REQUIRE(std::isnan(rec.frames[0].telemetry.altitude_m));
  REQUIRE(std::isnan(rec.frames[0].tracked[0].score));
  REQUIRE(rec.frames[1].telemetry.altitude_m == Approx(10.0));
}

TEST_CASE("Passwords in stream addresses are not stored or shown", "[recording][security]")
{
  REQUIRE(tc::redact_url_credentials("rtsp://user:secret@10.0.0.5:554/live") ==
          "rtsp://***@10.0.0.5:554/live");
  REQUIRE(tc::redact_url_credentials("rtsp://10.0.0.5:554/live") == "rtsp://10.0.0.5:554/live");
  REQUIRE(tc::redact_url_credentials("http://host/path?mail=a@b.c") == "http://host/path?mail=a@b.c");
  REQUIRE(tc::redact_url_credentials("webcam 0") == "webcam 0");
  REQUIRE(tc::redact_url_credentials("") == "");
  REQUIRE(tc::redact_url_credentials("a: \"rtsp://u:p@h/x\"\nb: http://k:q@j") ==
          "a: \"rtsp://***@h/x\"\nb: http://***@j");

  const std::string dir = temp_dir("redacted");
  tc::RecordingMeta m = meta();
  m.source = "stream rtsp://admin:hunter2@camera.local/stream";
  m.config_text = "input:\n  path: rtsp://admin:hunter2@camera.local/stream\n";
  tc::RecordingWriter writer;
  REQUIRE(writer.open(dir, m));
  const tc::Frame f = frame(0);
  REQUIRE(writer.write(f, record_for(f, 0)));
  writer.close();

  std::ifstream in(fs::path(dir) / "meta.json");
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  REQUIRE_THAT(text, !ContainsSubstring("hunter2"));
  REQUIRE_THAT(text, ContainsSubstring("***@camera.local"));
}

TEST_CASE("Replaying a recording gives the recorded frames and timestamps", "[recording][io]")
{
  const std::string dir = temp_dir("replay");
  write_recording(dir);

  tc::InputConfig input;
  input.type = "file";
  input.path = dir;
  input.loop = true;   // ignored for recordings
  input.mirror = true; // ignored: frames are stored as the pipeline saw them
  auto source = tc::make_frame_source(input);
  REQUIRE(source->open());
  REQUIRE_FALSE(source->is_live());

  for (int i = 0; i < 5; ++i)
  {
    tc::Frame f;
    REQUIRE(source->read(f));
    // Recorded spacing, counted from the first frame (the recorded clock's origin is arbitrary)
    REQUIRE(f.timestamp_s == Approx(frame(i).timestamp_s - frame(0).timestamp_s).margin(1e-9));
    REQUIRE(f.img.size() == kSize);
    // Motion-JPEG is lossy: the disc is where it was, to within compression error
    const cv::Vec3b px = f.img.at<cv::Vec3b>(60, 20 + 10 * i);
    REQUIRE(px[1] > 180);
    REQUIRE(px[0] < 60);
  }
  tc::Frame extra;
  REQUIRE_FALSE(source->read(extra));
  REQUIRE(source->at_end());
}

TEST_CASE("Recording failures are reported, not thrown", "[recording][failure]")
{
  SECTION("an existing recording is never overwritten")
  {
    const std::string dir = temp_dir("no_overwrite");
    write_recording(dir);
    tc::RecordingWriter writer;
    REQUIRE_FALSE(writer.open(dir, meta()));
    REQUIRE(tc::load_recording(dir).frames.size() == 5);
  }

  SECTION("a video already in the directory is never overwritten")
  {
    // The directory is not a recording, but it holds a file with a name the writer uses
    const std::string dir = temp_dir("foreign_video");
    fs::create_directories(dir);
    const fs::path video = fs::path(dir) / "video.avi";
    append(video.string(), "someone else's video");
    tc::RecordingWriter writer;
    REQUIRE_FALSE(writer.open(dir, meta()));
    REQUIRE(fs::file_size(video) == 20);
    REQUIRE_FALSE(tc::is_recording_dir(dir)); // and nothing was left that looks like one
  }

  SECTION("unusable parameters")
  {
    tc::RecordingWriter writer;
    tc::RecordingMeta m = meta();
    m.width = 0;
    REQUIRE_FALSE(writer.open(temp_dir("bad_meta"), m));
    REQUIRE_FALSE(writer.open("", meta()));
  }

  SECTION("a frame of the wrong size stops the recording and nothing else")
  {
    const std::string dir = temp_dir("wrong_size");
    tc::RecordingWriter writer;
    REQUIRE(writer.open(dir, meta()));
    const tc::Frame good = frame(0);
    REQUIRE(writer.write(good, record_for(good, 0)));

    tc::Frame bad = frame(1);
    cv::resize(bad.img, bad.img, cv::Size(80, 60));
    REQUIRE_FALSE(writer.write(bad, record_for(bad, 1)));
    REQUIRE_FALSE(writer.is_open());
    REQUIRE_FALSE(writer.write(good, record_for(good, 0))); // stays stopped, still no throw

    REQUIRE(tc::load_recording(dir).frames.size() == 1);
  }

  SECTION("writing without opening")
  {
    tc::RecordingWriter writer;
    const tc::Frame f = frame(0);
    REQUIRE_FALSE(writer.write(f, record_for(f, 0)));
    writer.event(tc::RecordedEvent::Type::Reset);
    writer.close();
  }
}

TEST_CASE("Damaged recordings are rejected with a clear message", "[recording][failure]")
{
  SECTION("not a recording")
  {
    REQUIRE_FALSE(tc::is_recording_dir(temp_dir("missing")));
    REQUIRE_THROWS_WITH(tc::load_recording(temp_dir("missing")), ContainsSubstring("meta.json"));
  }

  SECTION("a last line cut short by a crash is ignored")
  {
    const std::string dir = temp_dir("truncated");
    write_recording(dir);
    append((fs::path(dir) / "frames.jsonl").string(), "{\"index\": 5, \"seq\": 110, \"t\": 5.2, \"trac");
    REQUIRE(tc::load_recording(dir).frames.size() == 5);
  }

  SECTION("a complete last line with invalid content is an error, not a crash leftover")
  {
    const std::string dir = temp_dir("bad_last_row");
    write_recording(dir);
    // Valid JSON, but not a frame: the time is missing
    append((fs::path(dir) / "frames.jsonl").string(), "{\"index\": 5, \"seq\": 110}\n");
    REQUIRE_THROWS_WITH(tc::load_recording(dir), ContainsSubstring("line 6"));

    const std::string dir2 = temp_dir("bad_last_event");
    write_recording(dir2);
    append((fs::path(dir2) / "events.jsonl").string(),
           "{\"index\": 4, \"type\": \"select\", \"roi\": [0, 0, -5, 10]}\n");
    REQUIRE_THROWS_WITH(tc::load_recording(dir2), ContainsSubstring("line 3"));
  }

  SECTION("a malformed line in the middle is an error naming the line")
  {
    const std::string dir = temp_dir("corrupt");
    write_recording(dir);
    const fs::path frames = fs::path(dir) / "frames.jsonl";
    std::ifstream in(frames);
    std::string first;
    std::string rest;
    std::getline(in, first);
    for (std::string line; std::getline(in, line);)
    {
      rest += line + "\n";
    }
    in.close();
    std::ofstream out(frames, std::ios::trunc);
    out << first << "\nnot json\n" << rest;
    out.close();
    REQUIRE_THROWS_WITH(tc::load_recording(dir), ContainsSubstring("line 2"));
  }

  SECTION("a selection with an absurd region is refused")
  {
    const std::string dir = temp_dir("bad_roi");
    write_recording(dir);
    std::ofstream out(fs::path(dir) / "events.jsonl", std::ios::trunc);
    out << "{\"index\": 0, \"type\": \"select\", \"roi\": [0, 0, 2147483647, 10]}\n"
        << "{\"index\": 1, \"type\": \"reset\"}\n";
    out.close();
    REQUIRE_THROWS_WITH(tc::load_recording(dir), ContainsSubstring("line 1"));
  }

  SECTION("a frame size no camera has is refused")
  {
    const std::string dir = temp_dir("huge_frame");
    write_recording(dir);
    std::ofstream out(fs::path(dir) / "meta.json", std::ios::trunc);
    out << "{\"format\": 1, \"width\": 1000000, \"height\": 120, \"fps\": 25.0}\n";
    out.close();
    REQUIRE_THROWS_WITH(tc::load_recording(dir), ContainsSubstring("out of range"));
  }

  SECTION("an unknown format version is refused")
  {
    const std::string dir = temp_dir("future_format");
    write_recording(dir);
    std::ofstream out(fs::path(dir) / "meta.json", std::ios::trunc);
    out << "{\"format\": 99, \"width\": 160, \"height\": 120, \"fps\": 25.0}\n";
    out.close();
    REQUIRE_THROWS_WITH(tc::load_recording(dir), ContainsSubstring("format 99"));
  }

  SECTION("missing video")
  {
    const std::string dir = temp_dir("no_video");
    write_recording(dir);
    fs::remove(fs::path(dir) / "video.avi");
    REQUIRE_THROWS_WITH(tc::load_recording(dir), ContainsSubstring("video.avi"));

    tc::InputConfig input;
    input.type = "file";
    input.path = dir;
    REQUIRE_THROWS_AS(tc::make_frame_source(input), std::runtime_error);
  }
}
