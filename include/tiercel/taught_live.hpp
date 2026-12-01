#pragma once

// Teaching a gesture in the live window (B9.7): the logic behind the keys and the overlay of
// section 3.3 of plans/stage-b9-taught-gestures.md, with no window, no files and no clock. It is
// given the time and the perception output of each frame and the keys that were pressed, and
// says what to show (a TeachView) and what to do (save, quit). Two runs over the same frames
// and the same keys at the same frame times give the same views, whatever the speed of the
// machine, so it is tested without a camera or a display.
//
// The keys: T starts the next demonstration (3 s to get ready, 2 s of capture, then it waits
// for T again), Backspace throws away the last demonstration, Enter saves, Esc quits. Enter
// saves only when every demonstration asked for is kept and the verdict is ok, and the logic
// never writes anything itself: it hands Save to the app, which does. Esc never saves.
//
// Like the rest of perception it reads keypoints and nothing else: no frames, no control.

#include "perception.hpp"
#include "taught_gestures.hpp"
#include "taught_measure.hpp"

#include <memory>
#include <string>
#include <vector>

namespace tc::taught
{

enum class TeachKey
{
  Start,   // T
  Discard, // Backspace
  Save,    // Enter
  Quit,    // Esc
};

const char* to_string(TeachKey key);

// What the app has to do after a key
enum class TeachAction
{
  None,
  Save, // write the gesture (`LiveTeach::report()`), then call saved() or save_failed()
  Quit, // leave without writing anything
};

enum class TeachState
{
  Ready,   // waiting for T
  Prepare, // the countdown: get into the pose
  Capture, // hold it
  Saved,   // the app wrote the file
};

const char* to_string(TeachState state);

// What can be said about the owner's arms on the latest frame
enum class ArmsStatus
{
  AllSeen,     // all six points seen and the arms readable: the frame is usable
  Missing,     // one or more of the six arm points is not seen (or nobody to look at)
  TooShort,    // all six seen, but an arm points at the camera: its angle means nothing
  NotReadable, // all six seen, but the body does not give a scale or a direction (turned away)
};

const char* to_string(ArmsStatus status);

struct LiveParams
{
  std::string name; // the gesture being taught, for the view (the session keeps its own)
  double prepare_s{3.0};
  double capture_s{2.0};
  int demonstrations{kDefaultDemonstrations};
};

// A plain description of what to show. Nothing in it is a frame, a keypoint or a file.
struct TeachView
{
  TeachState state{TeachState::Ready};
  std::string name;     // the gesture being taught
  int wanted{0};        // demonstrations asked for (the K of "k of K")
  int kept{0};          // demonstrations kept so far (the k)
  int attempts{0};      // demonstrations tried, kept or not, and not thrown away (the ones the session has)
  int demonstration{0}; // the one being run, or the next one: kept + 1
  int countdown_s{0};   // Prepare: whole seconds left, 3, 2, 1; otherwise 0
  double capture_left_s{0.0}; // Capture: seconds left; otherwise 0
  double capture_s{0.0};      // length of a capture, for a progress bar
  bool frames_seen{false};    // a frame has arrived
  double frame_rate_hz{0.0};  // measured from the frame times; 0 until two frames have come
  bool tag_seen{false};       // the owner is known and fresh on the latest frame
  bool owner_found{false};    // ... and the owner's keypoints are in it
  ArmsStatus arms{ArmsStatus::Missing};
  int arm_points_seen{0};    // of the six
  std::string arms_missing;  // "left wrist, right elbow"; empty when none is missing
  bool owner_lost{false};    // Capture: the owner was lost, this demonstration will not count
  std::string last_result;   // the last demonstration finished: kept, or what was wrong with it
  std::string notice;        // what the last key did, or why it did nothing
  std::string clock_notice;  // frame times have stopped advancing: teaching is paused; else empty
  bool verdict_known{false}; // enough demonstrations are kept to judge the gesture
  bool verdict_ok{false};
  std::vector<std::string> reasons;  // why it is refused
  std::vector<std::string> warnings; // not refusals
  std::vector<double> agreement;     // per kept demonstration
  bool can_save{false};              // Enter would save now
  std::string save_blocker;          // when it would not: why
};

// Key given as text: "T", "Backspace", "Enter" and "Esc" in any case (also "BS", "Escape",
// "Return")
struct ScriptedKey
{
  double t_s{0.0};
  TeachKey key{TeachKey::Start};
};

// "<time>:<key>,<time>:<key>,...", for example "2:T,9:T,36:Enter". Times are seconds of frame
// time (finite, not negative) and must not go back. A test aid: the keys of a person at the
// window, written down. Throws std::invalid_argument saying which entry is wrong.
std::vector<ScriptedKey> parse_key_script(const std::string& text);

class LiveTeach
{
public:
  // `session` must outlive this. Throws std::invalid_argument for parameters that are not usable
  // (a count of demonstrations outside kMinDemonstrations..kMaxDemonstrations, a prepare time that
  // is negative, not finite or above 60 s, a capture of no length or above 600 s).
  LiveTeach(TeachSession& session, const LiveParams& params = {});
  ~LiveTeach();

  LiveTeach(const LiveTeach&) = delete;
  LiveTeach& operator=(const LiveTeach&) = delete;

  // A frame: its time and what perception found on it. A time that is not finite, or that does
  // not come after the last frame, is ignored whole. After 30 such frames in a row the view
  // carries `clock_notice` ("frame times are not advancing; teaching is paused") until a time
  // comes that does advance.
  void frame(double t_s, const PerceptionOutput& out);

  // A key, taken to be pressed at the time of the latest frame (so that the owner it needs is
  // the owner on that frame). Never throws. T is ignored while a demonstration runs, and refused
  // with the reason when there is no owner in view; Backspace stops a running demonstration, or
  // throws away the last finished one; Enter is refused with the reason until the verdict is ok
  // and every demonstration asked for is kept.
  TeachAction press(TeachKey key);

  // The app wrote the file / could not
  void saved();
  void save_failed(const std::string& why);

  TeachView view() const;

  // The verdict as a teaching run reports it: the session's, and refused unless every
  // demonstration asked for is kept (require_all_demonstrations). For Save, this is the gesture.
  TeachReport report() const;

  // Every demonstration tried, kept or not, with what was measured, in the order they were made.
  // The ones thrown away with Backspace (after they finished, or while they ran) are in it too,
  // flagged `discarded` with the reason they were not used, if any: they count for nothing, and a
  // refused one the owner discards is exactly the data a real session has to bring back. At most
  // as many as a session allows attempts (60); when it is full the oldest discarded one leaves.
  const std::vector<DemonstrationStats>& measurements() const;

  // Lines for a console, in the order they happened, taken out as they are read: the prompts
  // ("Demonstration 2 of 5: get into the pose", "3", "HOLD", "relax") and what the keys did
  std::vector<std::string> take_log();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace tc::taught
