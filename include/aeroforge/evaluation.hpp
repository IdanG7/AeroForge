#pragma once

// Scoring of a single-target tracker against per-frame ground truth.

#include "core.hpp"
#include "perception.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace af
{

// What is really in one frame: the target's box, or nothing (occluded / out of view).
struct GroundTruth
{
  bool absent{false};
  cv::Rect2f box;
};

// Reads a JSON Lines file, one object per annotated frame:
//   {"index": 12, "box": [x, y, w, h]}     target visible
//   {"index": 13, "absent": true}          target not visible
// `index` is the frame index within the recording. Frames without a line are not scored.
// Throws std::runtime_error naming the file and line on malformed input.
std::map<uint64_t, GroundTruth> load_ground_truth(const std::string& path);

struct TrackingScore
{
  uint64_t frames_scored{0};
  uint64_t frames_present{0}; // target visible in the ground truth
  uint64_t frames_absent{0};

  // Over frames where the target is visible. A frame without a measured ("fresh")
  // detection counts as overlap 0.
  double tracked_fraction{0.0}; // measured detection that overlaps the truth at all
  double mean_iou{0.0};
  // Area under the success plot: share of frames whose overlap exceeds each of 21 IoU
  // thresholds from 0 to 1, averaged. A perfect tracker scores 20/21 = 0.952, not 1.
  double success_auc{0.0};
  double precision_20px{0.0}; // measured centre within 20 px of the true centre

  // Over frames with a measured detection that overlaps the truth
  double mean_center_error_px{0.0};
  double p95_center_error_px{0.0};

  uint64_t losses{0};            // times the tracker went from following to not following a visible target
  uint64_t false_when_absent{0}; // measured detections reported while the target is not visible

  std::string json() const;

  // Every number above by name, for gates (see aeroforge-track --gate).
  std::map<std::string, double> metrics() const;
  static std::set<std::string> metric_names();
};

class TrackingEvaluator
{
public:
  // `measured` is the tracker's measured detection for this frame, or nullptr when it
  // reported nothing or only a prediction.
  void add(const GroundTruth& truth, const Detection* measured);

  TrackingScore score() const;

private:
  std::vector<double> ious_;          // one per frame with a visible target
  std::vector<double> center_errors_; // same frames; negative when nothing was measured
  uint64_t frames_absent_{0};
  uint64_t false_when_absent_{0};
  uint64_t losses_{0};
  bool following_{false};
};

// ──────────────────────────────────────────────────────────────────────────
// Several people: tracker output against per-frame people, the owner and the count
// ──────────────────────────────────────────────────────────────────────────

struct PersonTruth
{
  int id{0}; // the person's id in the ground truth (not a tracker's track id)
  cv::Rect2f box;
};

// Everyone who is really in one frame. An empty list means nobody is visible.
struct PeopleTruth
{
  std::vector<PersonTruth> people;
  std::optional<int> owner; // id (in `people`) of the owner; unset when the owner is not visible
};

using PeopleTruthMap = std::map<uint64_t, PeopleTruth>; // by frame index

// Reads a JSON Lines file, one object per annotated frame:
//   {"index": 12, "people": [{"id": 1, "box": [x, y, w, h]}], "owner": 1}
// "owner" is optional (null or absent: the owner is not visible) and must name an id in
// "people". An empty "people" list is valid. Frames without a line are not scored.
// Throws std::runtime_error naming the file and line on malformed input, a repeated frame
// index or a repeated id within a frame.
PeopleTruthMap load_people_truth(const std::string& path);

// Writes the same format, replacing `path` only when the whole file was written.
// Throws std::runtime_error on failure.
void save_people_truth(const PeopleTruthMap& truth, const std::string& path);

// Editing helpers for the annotation tool; they work on the map only.

// The nearest annotated frame before `frame` that has at least one person.
std::optional<uint64_t> previous_people_frame(const PeopleTruthMap& truth, uint64_t frame);
// Copies every person (and the owner) from `from` to `frame`, replacing what `frame` had.
// Throws std::invalid_argument when `from` is not annotated.
void copy_people_frame(PeopleTruthMap& truth, uint64_t from, uint64_t frame);
// Removes person `id` from `frame`; clears the owner there when it was that person.
// Returns false when the frame had no such person.
bool remove_person(PeopleTruthMap& truth, int id, uint64_t frame);
// Sets (or replaces) person `id`'s box on `frame`, creating the frame entry if needed.
void set_person_box(PeopleTruthMap& truth, int id, uint64_t frame, const cv::Rect2f& box);
// From `frame` to the last annotated frame, makes `id` the owner on frames where that person
// is present and clears the owner on the others.
void set_owner_from(PeopleTruthMap& truth, int id, uint64_t frame);
// The nearest frame before `frame` that has person `id`.
std::optional<uint64_t> previous_frame_with_person(const PeopleTruthMap& truth, int id, uint64_t frame);
// Fills the frames strictly between `from` and `to` with person `id`'s box interpolated
// linearly (rounded to whole pixels) between those two frames, which must both have that
// person. Frames in between that were not annotated are created with only this person.
// Returns the number of frames written. Throws std::invalid_argument when from >= to or a
// keyframe lacks the person.
size_t interpolate_person(PeopleTruthMap& truth, int id, uint64_t from, uint64_t to);
// One more than the largest id used anywhere in the map (1 for an empty map).
int next_free_person_id(const PeopleTruthMap& truth);

struct MultiTrackScore
{
  uint64_t frames{0};
  uint64_t true_positives{0};
  uint64_t false_positives{0};
  uint64_t false_negatives{0};
  double precision{0.0};      // TP / (TP + FP); 0 when there is nothing to divide
  double recall{0.0};         // TP / (TP + FN); 0 when there is nothing to divide
  uint64_t id_switches{0};    // a true person matched to a different track id than the last time
  uint64_t fragmentations{0}; // a true person went from matched to unmatched while still visible
  uint64_t unique_true{0};    // distinct true ids over all frames

  // Count: only when MultiTrackEvaluator::set_count() was called
  bool count_reported{false};
  int count_low{0};
  int count_high{0};
  bool count_in_range{false};
  int count_error{0}; // distance from unique_true to [low, high]; 0 inside

  // Owner: only when the truth names an owner on some frame or a track was reported as owner
  bool owner_scored{false};
  uint64_t owner_correct_frames{0};
  // Wrong: the reported owner is a different true person, a track that matches nobody, or
  // an owner is reported while the true owner is not visible.
  uint64_t owner_wrong_frames{0};
  // The true owner is visible, was correctly locked earlier in the run, and no owner is reported.
  uint64_t owner_missing_frames{0};
  uint64_t owner_acquire_frames{0}; // frames from the owner first visible until first correct
  bool owner_acquired{false};       // false: never correct (acquire frames then run to the end)

  std::string json() const;
  // Only what was measured: count_* and owner_* are left out when not scored.
  std::map<std::string, double> metrics() const;
  static std::set<std::string> metric_names();
};

class MultiTrackEvaluator
{
public:
  // `tracked` is the tracker's output for this frame; only entries with id >= 0 and
  // Validity::Fresh are used. A true person and a track are matched by optimal assignment
  // on 1 - IoU, and only when the IoU is at least 0.5.
  // `reported_owner` is the track id the owner module reports for this frame, if any. It is
  // matched against every output with id >= 0 that is Fresh or Predicted (a lock on a
  // coasting track is still a lock); precision, recall and identity use Fresh outputs only.
  void add(const PeopleTruth& truth, const std::vector<Detection>& tracked,
           std::optional<int> reported_owner = std::nullopt);

  // The count range reported at the end of the run, scored against unique_true.
  void set_count(const PeopleCount& reported);

  MultiTrackScore score() const;

private:
  struct PersonState
  {
    std::optional<int> last_track; // track id at the last match
    bool matched_last_frame{false};
  };

  MultiTrackScore totals_;
  std::map<int, PersonState> people_;
  std::optional<PeopleCount> count_;
  bool owner_ever_visible_{false};
  bool owner_reported_{false};
  uint64_t owner_first_visible_{0};
  std::optional<uint64_t> owner_first_correct_;
};

// ──────────────────────────────────────────────────────────────────────────
// Gestures: intents issued against windows of frames in which a gesture was made
// ──────────────────────────────────────────────────────────────────────────

struct GestureWindow
{
  uint64_t start{0}; // frame indices, both inclusive
  uint64_t end{0};
  IntentKind kind{IntentKind::Recall};
};

// The names used in gesture files: the same strings as to_string(IntentKind). Kept here
// (not by calling to_string) so the evaluation code needs nothing from af_perception; a
// unit test checks the two agree.
const char* gesture_name(IntentKind kind);
std::optional<IntentKind> gesture_from_name(const std::string& name);

// Reads a JSON Lines file, one object per window:
//   {"start": 100, "end": 140, "gesture": "recall"}
// Frames outside every window are negatives, so a file without windows is valid. Throws
// std::runtime_error naming the file and line on malformed input (unknown gesture name,
// start after end, missing key). Windows are returned sorted by start.
std::vector<GestureWindow> load_gesture_truth(const std::string& path);

// Writes the same format, replacing `path` only when the whole file was written.
void save_gesture_truth(const std::vector<GestureWindow>& windows, const std::string& path);

// Inserts a window keeping the list sorted by start. Throws std::invalid_argument when
// start > end.
void add_gesture_window(std::vector<GestureWindow>& windows, const GestureWindow& window);
// Removes every window that contains `frame`; returns how many.
size_t remove_gesture_windows_at(std::vector<GestureWindow>& windows, uint64_t frame);

struct GestureKindScore
{
  uint64_t events{0};
  uint64_t detected{0};
  double recall{0.0};
};

struct GestureScore
{
  uint64_t frames{0};
  double duration_s{0.0};
  std::map<std::string, GestureKindScore> by_kind; // by gesture name; only kinds with events
  uint64_t events{0};
  uint64_t detected_events{0};
  double gesture_recall{0.0};
  // Intents outside every window, merged per run: false intents of the same kind from the
  // same track id that start within 1 s of the first intent of the run count once.
  uint64_t false_triggers{0}; // all kinds: false_recall + false_confirm + false_point
  uint64_t false_recall{0};
  uint64_t false_confirm{0};
  uint64_t false_point{0}; // point_left and point_right together
  double false_triggers_per_min{0.0};
  uint64_t missed_recall{0};       // events of kind recall that were not detected
  double mean_latency_frames{0.0}; // detected events: first matching intent minus window start

  std::string json() const;
  std::map<std::string, double> metrics() const;
  static std::set<std::string> metric_names();
};

class GestureEvaluator
{
public:
  // `fps` converts frame indices to seconds (for the 1 s merging and the per-minute rate).
  // An intent of the window's kind issued from the window's start up to `grace_frames`
  // after its end detects that event.
  GestureEvaluator(std::vector<GestureWindow> windows, double fps, uint64_t grace_frames = 15);

  // Call once per frame, in order, with the intents issued on that frame (possibly none).
  void add(uint64_t frame_index, const std::vector<Intent>& intents);

  GestureScore score() const;

private:
  struct Event
  {
    GestureWindow window;
    std::optional<uint64_t> first_hit; // frame of the first matching intent
  };

  double fps_;
  uint64_t grace_frames_;
  std::vector<Event> events_;
  uint64_t frames_{0};
  uint64_t last_frame_{0};
  uint64_t false_recall_{0};
  uint64_t false_confirm_{0};
  uint64_t false_point_{0};
  // Frame of the first intent of the current false run, by (kind, track id)
  std::map<std::pair<int, int>, uint64_t> false_run_start_;
};

} // namespace af
