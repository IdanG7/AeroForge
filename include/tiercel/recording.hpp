#pragma once

// Recording of a run: the frames the pipeline saw plus what it concluded about each one.
//
// A recording is a directory of plain files:
//   meta.json     format version, source, frame size, nominal fps, the config text
//   video.avi     frames exactly as the pipeline received them, Motion-JPEG
//   frames.jsonl  one JSON object per frame (see FrameRecord)
//   events.jsonl  one JSON object per user action (see RecordedEvent)
//
// Motion-JPEG is lossy: a replayed frame is close to, not identical with, the live frame.
// Replaying the same recording twice gives identical frames and timestamps. Replayed
// timestamps keep the recorded spacing and start at 0.
//
// What is kept per frame is listed in FrameRecord; fields of Detection, Pose3D and Telemetry
// that are not listed there (marker poses, velocities, GPS status) are not recorded.
// frames.jsonl and events.jsonl are flushed after every frame. video.avi is only complete
// once the writer is closed: after a crash the video may not open.
//
// A recording holds the full video of whatever the camera saw. Passwords inside stream URLs
// are removed from the stored source and config text.

#include "core.hpp"
#include "plugin.hpp"
#include "telemetry.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tc
{

inline constexpr int kRecordingFormat = 1;

struct RecordingMeta
{
  int format{kRecordingFormat};
  std::string tiercel_version;
  std::string source; // IFrameSource::describe() of the original source
  int width{0};
  int height{0};
  double fps{30.0};
  std::string config_text; // the pipeline YAML used for the run, verbatim
  // The run looked for people and --record-consent was given. Written to meta.json only
  // when true; a recording without the key reads as false.
  bool people_consent{false};
};

// Everything recorded about one frame. `index` counts frames written, from 0; it is the
// key that events and ground truth refer to (source sequence numbers may have gaps).
struct FrameRecord
{
  uint64_t index{0};
  uint64_t seq{0};
  double timestamp_s{0.0};
  std::vector<Detection> tracked;
  std::optional<Pose3D> pose;
  Telemetry telemetry;
  std::optional<Eigen::Vector3d> cmd_ned; // command sent to the simulator, if any
  std::string safety_state;
  double detect_ms{0.0};
  double total_ms{0.0};
};

// A user action, applied just before frame `index` was processed.
struct RecordedEvent
{
  enum class Type
  {
    Select, // target selected: `roi` is the region
    Reset,  // all targets dropped
  };
  uint64_t index{0};
  Type type{Type::Select};
  cv::Rect roi;
};

class RecordingWriter
{
public:
  RecordingWriter();
  ~RecordingWriter();

  RecordingWriter(const RecordingWriter&) = delete;
  RecordingWriter& operator=(const RecordingWriter&) = delete;

  // Creates `dir` and its files. Refuses, without touching anything, if any of the four
  // file names already exists there. Returns false and logs the reason on failure.
  bool open(const std::string& dir, const RecordingMeta& meta);

  // Appends one frame; `record.index` is assigned by the writer. Returns false once the
  // recording has stopped. A write error stops the recording and is logged once: the
  // caller keeps running.
  bool write(const Frame& frame, FrameRecord record);

  // Records an action that applies to the next frame written.
  void event(RecordedEvent::Type type, const cv::Rect& roi = {});

  void close();
  bool is_open() const;
  uint64_t frames_written() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

struct Recording
{
  RecordingMeta meta;
  std::string video_path;
  std::vector<FrameRecord> frames;
  std::vector<RecordedEvent> events;
};

// Replaces the `user:password@` part of every URL in `text` with `***@`.
std::string redact_url_credentials(const std::string& text);

// True when `path` is a directory containing meta.json.
bool is_recording_dir(const std::string& path);

// Loads meta.json, frames.jsonl and events.jsonl. Throws std::runtime_error with the file
// and line when something is missing, malformed or of an unknown format version. A final
// line cut short by a crash is ignored.
Recording load_recording(const std::string& dir);

} // namespace tc
