#pragma once

// Teaching a gesture without a window (B9.6): the fixed schedule of section 3.2 of
// plans/stage-b9-taught-gestures.md, as a state machine with no input or output and no clock.
// It is fed the time of each frame and what perception found on it, drives a TeachSession,
// and says what to tell the person (the app prints it). Two runs over the same frames at the
// same times give the same prompts and the same session, whatever the speed of the machine, so
// a replayed log teaches the same gesture every time.
//
// Like the rest of perception it reads keypoints and nothing else: no frames, no files, no control.

#include "config.hpp"
#include "perception.hpp"
#include "taught_gestures.hpp"
#include "taught_measure.hpp"

#include <memory>
#include <string>
#include <vector>

namespace tc::taught
{

// The schedule, in seconds of frame time. The defaults are the design's: from the first frame
// that has the owner's keypoints, a lead of 2 s; then for each demonstration 3 s to get into the
// pose (frames ignored), 2 s of capture and 2 s of rest. Five demonstrations take 37 s.
struct ScheduleParams
{
  double lead_s{2.0};
  double prepare_s{3.0};
  double capture_s{2.0};
  double rest_s{2.0};
  int demonstrations{kDefaultDemonstrations};
  // A demonstration that was not usable (owner lost, too few frames, moved) is repeated after the
  // planned ones, at most this many times in all
  int max_extra{3};
  // Give up when no frame has had the owner's keypoints this long after the first frame
  double owner_wait_s{60.0};
};

enum class SchedulePhase
{
  WaitingForOwner, // no frame with the owner's keypoints yet
  Lead,
  Prepare,
  Capture,
  Rest,
  Done,
};

const char* to_string(SchedulePhase phase);

class TeachDriver
{
public:
  // `session` must outlive the driver. Throws std::invalid_argument for parameters that are not
  // usable (a count of demonstrations outside kMinDemonstrations..kMaxDemonstrations, a time that
  // is negative or not finite, a capture of no length).
  TeachDriver(TeachSession& session, const ScheduleParams& params = {});
  ~TeachDriver();

  TeachDriver(const TeachDriver&) = delete;
  TeachDriver& operator=(const TeachDriver&) = delete;

  // One frame: its time and what perception found on it. Returns what to tell the person on
  // this frame, in order, possibly nothing. Frames are given to the session only while a
  // capture runs (from its start up to, not including, its end). A time that is not finite is
  // ignored, and a time that goes back or repeats cannot move the schedule backwards.
  std::vector<std::string> update(double t_s, const PerceptionOutput& out);

  SchedulePhase phase() const;
  bool done() const;
  // Empty when the schedule ran to its planned end with every demonstration kept. Otherwise why
  // it stopped or what went wrong on the way, in a sentence.
  std::string note() const;
  // Demonstrations tried so far (kept or not)
  int attempts() const;
  // What each demonstration tried so far measured, kept or not, in the order tried (B9.7): frames
  // that came, frames that were usable, frames expected, the median and the jitter of every
  // feature. Reading it changes nothing in the schedule or the session.
  const std::vector<DemonstrationStats>& measurements() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// ── The file a teaching run adds to ───────────────────────────────────────

// What a teaching run starts from: the gestures already in the file (without the one being
// taught again, when it is replaced). Paths are UTF-8 strings, as in the store.
struct TeachTarget
{
  std::string path;
  TaughtFile existing;
  bool file_exists{false}; // something is at `path`: saving then has to replace it
};

// Reads the file at `path` when there is one (load_taught_file under `expected_setup`: a file
// taught under another pose model or mirroring is refused, and so is any other fault, with the
// store's message). Throws std::runtime_error, saying what to do, when a gesture called `name`
// is already in it and `replace` is false; with `replace` that gesture is left out of `existing`
// so that the new one takes its place. A path with nothing at it is not an error: the file is
// made when the gesture is saved. Throws std::invalid_argument for an empty path.
TeachTarget open_teach_target(const std::string& path, const std::string& name, bool replace,
                              const Setup& expected_setup);

// Writes the file: the gestures in `target.existing` and then `gesture`, validated by the store
// like any file (save_taught_file). Replaces the file only when there was one at open time.
void save_teach_target(const TeachTarget& target, const TaughtGesture& gesture);

// Throws std::runtime_error, saying what is wrong, unless a gesture can be saved at `path`. Meant
// to be called before the first frame is read, so that a file that cannot be written is found in
// a second and not after the whole schedule. It makes the folder of the file, and creates and
// removes a probe file beside the target under a name nothing was using (never opening a name that
// is taken, and never leaving the probe behind). The target itself is not opened, written or
// removed, whether it exists or not. Throws std::runtime_error when the folder cannot be made or
// used, when something that is not a regular file is at `path`, or when the probe cannot be
// created; std::invalid_argument for an empty path or a path that is not valid UTF-8.
void check_teach_target_writable(const std::string& path);

// ── What the run prints ───────────────────────────────────────────────────

// A teaching run saves a gesture only when every demonstration asked for was kept: a run that was
// cut short (the frames ended, a frame limit was reached, the extra demonstrations ran out) has
// fewer, and what it would teach is not what was asked for. Returns `report` unchanged when
// `kept` equals `wanted`. Otherwise the verdict is refused: `ok` is false, there is no gesture,
// and the first refusal says how many demonstrations were kept of how many were asked for.
TeachReport require_all_demonstrations(TeachReport report, int kept, int wanted);

struct TeachSummary
{
  std::string name;
  std::string file;  // where the gesture was or would have been saved
  int wanted{0};     // the demonstrations asked for
  int kept{0};       // the demonstrations that were usable
  int attempts{0};   // the demonstrations tried
  bool saved{false}; // the file was written
  std::string note;  // TeachDriver::note()
  // What every demonstration tried measured (TeachDriver::measurements(), LiveTeach::measurements())
  std::vector<DemonstrationStats> demonstrations;
};

// The teach report as JSON text: the verdict ("ok" or "refused"), whether the file was written,
// the counts, the agreement between demonstrations, every refusal and warning, and for an ok
// verdict the template and tolerance of the gesture. For the numbers a real session has to bring
// back it also has, whatever the verdict: "demonstrations", one entry per demonstration tried
// (kept or not, why not, frames arrived, usable and expected, the median and the jitter of each
// feature, null when no frame was usable). That includes the ones the owner threw away with
// Backspace: "discarded" is true for them, "kept" is false, and they are not in "measured". And
// "measured", what the kept demonstrations give
// together: centre, spread, typical jitter, the raw tolerance before the floor and the cap, and
// the tolerance (null when none was kept). For an ok verdict the tolerance is the gesture's.
// No frame, keypoint or other gesture of the file is in it.
std::string teach_report_json(const TeachSummary& summary, const TeachReport& report);

// Why a config cannot be used for teaching, or an empty string when it can. Teaching needs the
// owner's keypoints and nothing that could command an aircraft: the pipeline must have no
// controller, and perception must have a keypoint source (pose_rtmpose or keypoint_replay) and
// an owner source (owner_aruco, or keypoint_replay, whose log carries the owner). The order of
// the modules is checked by Perception itself.
std::string teach_config_problem(const PipelineConfig& config);

} // namespace tc::taught
