#pragma once

// Perception beyond the single-target chain: things that need the frame and *all* tracks
// (body pose, owner lock, people count, gestures) and that feed no estimator or controller.
//
// Perception modules run after the pipeline's tracker, in the order they are listed under
// `pipeline.perception:` in the config. Each one reads the frame, the tracks and what
// earlier modules wrote into PerceptionOutput, and adds its own results.
//
// Gestures (and later voice) produce Intents. An Intent is a record of what was asked for.
// In this stage nothing connects an Intent to a control output: see
// require_intents_isolated().

#include "config.hpp"
#include "core.hpp"
#include "plugin.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tc
{

// Body keypoints of one person, COCO order: nose, eyes, ears, shoulders, elbows, wrists,
// hips, knees, ankles (left before right). x and y are pixels in the frame, z is the
// model's confidence in that point (0 to 1).
inline constexpr size_t kBodyKeypoints = 17;

struct Keypoints
{
  std::array<cv::Point3f, kBodyKeypoints> points{};
  Validity validity{Validity::Unavailable};
};

enum class IntentKind
{
  Recall, // come back / stop: always wins over anything pending
  Confirm,
  PointLeft,
  PointRight,
  Taught, // a pose the owner taught (see taught_gestures.hpp); appended last so values above keep
};

const char* to_string(IntentKind kind);

struct Intent
{
  IntentKind kind{IntentKind::Recall};
  int track_id{-1}; // who gave it
  double timestamp_s{0.0};
  float confidence{0.0f};
  Validity validity{Validity::Unavailable};
  std::optional<double> bearing_deg;   // pointing gestures only
  std::string name;                    // Taught only: the name the owner gave the pose; empty otherwise
  std::optional<float> match_distance; // Taught only: mean distance in tolerance units over the hold
};

struct PeopleCount
{
  // The number of different people seen so far lies between low and high: a track that
  // broke and came back may have been counted twice.
  int low{0};
  int high{0};
  Validity validity{Validity::Unavailable};
};

struct PerceptionOutput
{
  std::map<int, Keypoints> keypoints; // by track id
  std::optional<int> owner_id;        // track id of the owner, when locked
  Validity owner_validity{Validity::Unavailable};
  std::optional<PeopleCount> count;
  std::vector<Intent> intents; // issued on this frame
};

class IPerceptionModule
{
public:
  virtual ~IPerceptionModule() = default;

  // `tracked` is the pipeline's tracker output for this frame. Entries with an id below 0
  // are detections that have no track (first frame, or after a long gap) and must be
  // ignored by anything that keeps state per id.
  virtual void update(const Frame& frame, const std::vector<Detection>& tracked, PerceptionOutput& out) = 0;
  virtual void reset() = 0;
  virtual const char* name() const = 0;
};

// One entry per perception module type this build knows.
struct PerceptionType
{
  const char* type;
  bool produces_intents;
};
const std::vector<PerceptionType>& perception_types();

// True for module types that produce Intents: those marked so in perception_types(), and
// any type named `gesture_*` or `voice_*`.
bool produces_intents(const std::string& perception_type);

// Throws std::runtime_error when the config has an intent-producing perception module and
// the pipeline has a controller. Intents are not connected to control in this stage; a
// config that has both is refused rather than trusted not to connect them.
void require_intents_isolated(const PipelineConfig& config, bool pipeline_has_controller);

// Modules run in the order they are listed, and some read what earlier ones wrote. Throws
// std::runtime_error naming the module when the order cannot work: gestures before their
// keypoints or their owner, the owner lock after the pose model, or two keypoint sources.
// A wrong order would otherwise run without error and silently do nothing.
void require_perception_order(const PipelineConfig& config);

// The perception modules of one config, run in order.
class Perception
{
public:
  // `pipeline_has_controller`: whether the pipeline these modules run beside has a
  // controller. Checked with require_intents_isolated() before any module is built, so
  // no caller can run an intent source beside a controller by forgetting the check.
  // require_perception_order() is checked next.
  // Throws std::runtime_error naming the module on an unknown type or unusable parameters.
  Perception(const PipelineConfig& config, bool pipeline_has_controller);
  ~Perception();

  Perception(const Perception&) = delete;
  Perception& operator=(const Perception&) = delete;

  PerceptionOutput update(const Frame& frame, const std::vector<Detection>& tracked);
  void reset();

  bool empty() const;
  std::vector<std::string> module_names() const;

private:
  std::vector<std::unique_ptr<IPerceptionModule>> modules_;
};

// One line of JSON for one frame's perception results: boxes' ids, keypoints, owner, count
// and intents. Never any image data.
std::string perception_json_line(uint64_t frame_index, const PerceptionOutput& out);

// Appends perception_json_line() per frame to a file. Like the recording writer it never
// overwrites: open() fails if the file exists.
class PerceptionLog
{
public:
  PerceptionLog();
  ~PerceptionLog();

  PerceptionLog(const PerceptionLog&) = delete;
  PerceptionLog& operator=(const PerceptionLog&) = delete;

  bool open(const std::string& path);
  void write(uint64_t frame_index, const PerceptionOutput& out);
  void close();
  bool is_open() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// ── Factories ─────────────────────────────────────────────────────────────
// Each takes its own config entry and reads its parameters itself, so adding a parameter
// touches only that module's file.

// Body keypoints for tracked people (config type `pose_rtmpose`).
std::unique_ptr<IPerceptionModule> make_pose_module(const ModuleConfig& config);

// Owner lock by a worn ArUco tag (`owner_aruco`).
std::unique_ptr<IPerceptionModule> make_owner_aruco_module(const ModuleConfig& config);

// People count as a range (`people_count`).
std::unique_ptr<IPerceptionModule> make_people_count_module(const ModuleConfig& config);

// Whole-arm gestures from keypoints (`gesture_arm`).
std::unique_ptr<IPerceptionModule> make_gesture_arm_module(const ModuleConfig& config);

// What a taught-gestures file must have been taught under, worked out from the whole pipeline
// config (perception_setup()): a taught pose is only as good as the camera and the model that
// measured it, so a file is refused when the run differs (unless `setup_check: false`).
//
// - pose_model: the `model` parameter of the `pose_rtmpose` module ("mediapipe_pose" when not
//   given), or "keypoint_replay" when the keypoints are replayed from a log (the log's own pose
//   model is not known here, so a file taught on a live camera needs `setup_check: false` to run
//   on a replayed log). Empty when the config has no keypoint source.
// - input_mirrored: pipeline.input.mirror, or true for a webcam and false otherwise.
// - keypoints_replayed: the keypoints come from `keypoint_replay`.
struct PerceptionSetup
{
  std::string pose_model;
  bool input_mirrored{false};
  bool keypoints_replayed{false};
};
PerceptionSetup perception_setup(const PipelineConfig& config);

// The owner's taught arm poses (`gesture_taught`). Reads and validates the taught-gestures file
// named by the `file` parameter, and refuses (throws std::runtime_error naming the file and the
// fault) a file that is missing, malformed, or taught under another setup than `setup`: the
// module never starts with no gestures.
std::unique_ptr<IPerceptionModule> make_gesture_taught_module(const ModuleConfig& config,
                                                              const PerceptionSetup& setup);

// Keypoints replayed from a perception log instead of a model (`keypoint_replay`).
std::unique_ptr<IPerceptionModule> make_keypoint_replay_module(const ModuleConfig& config);

} // namespace tc
