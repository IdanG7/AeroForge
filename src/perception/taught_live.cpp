// Teaching in the live window (B9.7): the logic behind the keys and the overlay. No window, no
// files, no clock; everything is worked out from the frame times it is given. See
// include/tiercel/taught_live.hpp and plans/stage-b9-taught-gestures.md, section 3.3.

#include "tiercel/taught_live.hpp"

#include "taught_internal.hpp"
#include "tiercel/taught_schedule.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace tc::taught
{
namespace
{

// The six arm points, in the order of the pose model's keypoints (COCO 5 to 10)
struct ArmPoint
{
  size_t index;
  const char* name;
};
constexpr ArmPoint kArmPoints[] = {{5, "left shoulder"}, {6, "right shoulder"}, {7, "left elbow"},
                                   {8, "right elbow"},   {9, "left wrist"},     {10, "right wrist"}};

constexpr double kMaxPrepareS = 60.0;
constexpr double kMaxCaptureS = 600.0;
constexpr size_t kRateWindow = 16; // frame times the frame rate is measured over
// A session keeps at most this many attempts (taught_internal.hpp), and so does the list of what
// was measured: attempts that were thrown away stay in it, the oldest of them leaving first
constexpr int kMaxAttempts = static_cast<int>(detail::kMaxAttempts);
// This many frames in a row whose time does not come after the last one: the clock has stopped
constexpr int kStalledFrames = 30;

bool point_seen(const Keypoints& kp, size_t index)
{
  const cv::Point3f& p = kp.points[index];
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         static_cast<double>(p.z) >= kDefaultMinKeypointConfidence;
}

void require_seconds(double value, const char* name, double largest, bool zero_allowed)
{
  if (!std::isfinite(value) || value < 0.0 || value > largest || (!zero_allowed && value == 0.0))
  {
    throw std::invalid_argument(std::string("tc::taught::LiveTeach: ") + name + " must be " +
                                (zero_allowed ? "from 0" : "above 0") + " to " +
                                std::to_string(static_cast<int>(largest)) + " seconds");
  }
}

std::string trimmed(const std::string& text)
{
  size_t first = 0;
  size_t last = text.size();
  while (first < last && std::isspace(static_cast<unsigned char>(text[first])))
  {
    ++first;
  }
  while (last > first && std::isspace(static_cast<unsigned char>(text[last - 1])))
  {
    --last;
  }
  return text.substr(first, last - first);
}

std::string lower(std::string text)
{
  for (char& c : text)
  {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

} // namespace

const char* to_string(TeachKey key)
{
  switch (key)
  {
    case TeachKey::Start:
      return "T";
    case TeachKey::Discard:
      return "Backspace";
    case TeachKey::Save:
      return "Enter";
    case TeachKey::Quit:
      return "Esc";
  }
  return "?";
}

const char* to_string(TeachState state)
{
  switch (state)
  {
    case TeachState::Ready:
      return "ready";
    case TeachState::Prepare:
      return "prepare";
    case TeachState::Capture:
      return "capture";
    case TeachState::Saved:
      return "saved";
  }
  return "?";
}

const char* to_string(ArmsStatus status)
{
  switch (status)
  {
    case ArmsStatus::AllSeen:
      return "all six points seen";
    case ArmsStatus::Missing:
      return "points missing";
    case ArmsStatus::TooShort:
      return "an arm points at the camera";
    case ArmsStatus::NotReadable:
      return "body not readable";
  }
  return "?";
}

std::vector<ScriptedKey> parse_key_script(const std::string& text)
{
  std::vector<ScriptedKey> keys;
  if (trimmed(text).empty())
  {
    return keys;
  }
  size_t begin = 0;
  while (true)
  {
    const size_t comma = text.find(',', begin);
    const std::string entry = trimmed(text.substr(begin, comma == std::string::npos ? comma : comma - begin));
    const auto bad = [&](const std::string& why)
    { return std::invalid_argument("the key script entry " + detail::quoted(entry) + " " + why); };

    const size_t colon = entry.find(':');
    if (colon == std::string::npos || colon == 0 || colon + 1 >= entry.size())
    {
      throw bad("is not <time>:<key>, for example 2:T");
    }
    const std::string time_text = trimmed(entry.substr(0, colon));
    const std::string key_text = lower(trimmed(entry.substr(colon + 1)));

    char* end = nullptr;
    const double t = std::strtod(time_text.c_str(), &end);
    if (time_text.empty() || end != time_text.c_str() + time_text.size() || !std::isfinite(t) || t < 0.0)
    {
      throw bad("has a time that is not a number of seconds from 0");
    }
    if (!keys.empty() && t < keys.back().t_s)
    {
      throw bad("goes back in time: the keys must be in order");
    }

    TeachKey key{};
    if (key_text == "t")
    {
      key = TeachKey::Start;
    }
    else if (key_text == "backspace" || key_text == "bs")
    {
      key = TeachKey::Discard;
    }
    else if (key_text == "enter" || key_text == "return")
    {
      key = TeachKey::Save;
    }
    else if (key_text == "esc" || key_text == "escape")
    {
      key = TeachKey::Quit;
    }
    else
    {
      throw bad("names a key that is not T, Backspace, Enter or Esc");
    }
    keys.push_back(ScriptedKey{t, key});

    if (comma == std::string::npos)
    {
      break;
    }
    begin = comma + 1;
  }
  return keys;
}

struct LiveTeach::Impl
{
  Impl(TeachSession& s, const LiveParams& p)
      : session(s), params(p), ticks(static_cast<int>(std::floor(p.prepare_s)))
  {
  }

  TeachSession& session;
  LiveParams params;
  const int ticks; // the seconds counted down: 3, 2, 1

  TeachState state{TeachState::Ready};
  std::optional<double> last_t;
  std::deque<double> times; // the latest frame times, for the frame rate

  // The owner on the latest frame
  bool tag_seen{false};
  bool owner_found{false};
  ArmsStatus arms{ArmsStatus::Missing};
  int arm_points_seen{0};
  std::string arms_missing;

  // The demonstration being run
  double capture_start{0.0};
  double capture_end{0.0};
  int next_tick{0};
  DemonstrationMeter meter;
  // Every attempt, in the order it was made: the ones the owner threw away stay, flagged
  // `discarded`, and count for nothing. At most kMaxAttempts.
  std::vector<DemonstrationStats> stats;
  int orders{0}; // attempts made so far, thrown away or not: the next one is orders + 1

  std::string last_result;
  std::string notice;
  std::string clock_notice; // frame times are not advancing
  int stalled_frames{0};    // frames in a row whose time did not come after the last one
  std::vector<std::string> log;

  // The verdict of the session, worked out when the demonstrations change and not on every frame
  bool verdict_known{false};
  bool verdict_ok{false};
  std::vector<std::string> reasons;
  std::vector<std::string> warnings;
  std::vector<double> agreement;

  int kept() const { return session.kept_demonstrations(); }
  // The attempts that were not thrown away: those the session still has
  int attempts() const
  {
    return static_cast<int>(
        std::count_if(stats.begin(), stats.end(), [](const DemonstrationStats& s) { return !s.discarded; }));
  }
  bool running() const { return state == TeachState::Prepare || state == TeachState::Capture; }

  void say(const std::string& text)
  {
    notice = text;
    log.push_back(text);
  }

  // Adds an attempt to the measurements, keeping them to the limit of the session's attempts. There
  // is always a discarded one to make room: a session starts no new demonstration while it holds
  // the limit of attempts that were not thrown away.
  void record(DemonstrationStats s)
  {
    if (stats.size() >= static_cast<size_t>(kMaxAttempts))
    {
      const auto oldest = std::find_if(stats.begin(), stats.end(),
                                       [](const DemonstrationStats& old) { return old.discarded; });
      stats.erase(oldest != stats.end() ? oldest : stats.begin());
    }
    stats.push_back(std::move(s));
  }

  // ── Frame times that do not advance ──

  void time_stalled()
  {
    if (stalled_frames < kStalledFrames)
    {
      ++stalled_frames;
    }
    if (stalled_frames == kStalledFrames && clock_notice.empty())
    {
      clock_notice = "Frame times are not advancing; teaching is paused.";
      log.push_back(clock_notice);
    }
  }

  void time_advanced()
  {
    stalled_frames = 0;
    if (!clock_notice.empty())
    {
      clock_notice.clear();
      log.emplace_back("Frame times advance again.");
    }
  }

  std::string label() const
  {
    return "Demonstration " + std::to_string(std::min(kept() + 1, params.demonstrations)) + " of " +
           std::to_string(params.demonstrations);
  }

  // ── What the latest frame shows of the owner ──

  void look_at_owner(const PerceptionOutput& out)
  {
    tag_seen = out.owner_id && out.owner_validity == Validity::Fresh;
    const Keypoints* kp = nullptr;
    if (tag_seen)
    {
      const auto it = out.keypoints.find(*out.owner_id);
      if (it != out.keypoints.end() && it->second.validity == Validity::Fresh)
      {
        kp = &it->second;
      }
    }
    owner_found = kp != nullptr;
    arm_points_seen = 0;
    arms_missing.clear();
    if (!owner_found)
    {
      arms = ArmsStatus::Missing;
      return;
    }
    for (const ArmPoint& point : kArmPoints)
    {
      if (point_seen(*kp, point.index))
      {
        ++arm_points_seen;
      }
      else
      {
        arms_missing += (arms_missing.empty() ? "" : ", ") + std::string(point.name);
      }
    }
    if (arm_points_seen < static_cast<int>(std::size(kArmPoints)))
    {
      arms = ArmsStatus::Missing;
    }
    else if (features(*kp, kDefaultMinKeypointConfidence))
    {
      arms = ArmsStatus::AllSeen;
    }
    else if (arms_seen_but_too_short(*kp, kDefaultMinKeypointConfidence))
    {
      arms = ArmsStatus::TooShort;
    }
    else
    {
      arms = ArmsStatus::NotReadable;
    }
  }

  // ── The verdict ──

  void judge()
  {
    verdict_known = false;
    verdict_ok = false;
    reasons.clear();
    warnings.clear();
    agreement.clear();
    if (kept() < kMinDemonstrations)
    {
      return;
    }
    const TeachReport r = session.report();
    verdict_known = true;
    verdict_ok = r.ok;
    reasons = r.refusals;
    warnings = r.warnings;
    agreement = r.agreement;
  }

  // Why Enter would not save now; empty when it would
  std::string save_blocker() const
  {
    if (state == TeachState::Saved)
    {
      return "The gesture is saved already.";
    }
    if (running())
    {
      return "Enter is ignored while a demonstration runs.";
    }
    if (kept() < params.demonstrations)
    {
      return "Enter saves only when all " + std::to_string(params.demonstrations) +
             " demonstrations are kept (" + std::to_string(kept()) + " so far).";
    }
    if (!verdict_known)
    {
      return "The gesture has not been judged yet.";
    }
    if (!verdict_ok)
    {
      return "The gesture is refused: " +
             (reasons.empty() ? std::string("see the verdict") : reasons.front());
    }
    return {};
  }

  // ── The schedule of one demonstration ──

  bool advance(double t)
  {
    switch (state)
    {
      case TeachState::Prepare:
        if (next_tick < ticks && t >= capture_start - static_cast<double>(ticks - next_tick))
        {
          log.push_back(std::to_string(ticks - next_tick));
          ++next_tick;
          return true;
        }
        if (t < capture_start)
        {
          return false;
        }
        try
        {
          session.start_demonstration(capture_start);
          meter.start(capture_start);
        }
        catch (const std::exception& e)
        {
          meter.cancel();
          state = TeachState::Ready;
          say(std::string("A demonstration cannot be started: ") + e.what());
          return false;
        }
        log.emplace_back("HOLD");
        state = TeachState::Capture;
        return true;

      case TeachState::Capture:
        if (t < capture_end)
        {
          return false;
        }
        end_capture();
        return false;

      case TeachState::Ready:
      case TeachState::Saved:
        return false;
    }
    return false;
  }

  void end_capture()
  {
    state = TeachState::Ready;
    log.emplace_back("relax");
    try
    {
      const int kept_before = kept();
      session.end_demonstration(capture_end);
      DemonstrationStats measured = meter.finish(capture_end);
      measured.number = attempts() + 1;
      measured.order = ++orders;
      measured.kept = kept() > kept_before;
      measured.problem = session.last_demonstration_problem();
      if (!measured.kept && measured.frames_arrived == 0)
      {
        // A gap in the frames, longer than the countdown and the hold together, took one frame
        // straight through to the end of the demonstration: the session's "only 0 of about 0
        // frames" is true and says nothing of why
        measured.problem = "a gap in the frames skipped the capture, so no frame came while you held the "
                           "pose. Check the camera and repeat it";
      }
      last_result = measured.kept ? "That demonstration was kept (" + std::to_string(kept()) + " of " +
                                        std::to_string(params.demonstrations) + ")."
                                  : "That demonstration was not used: " + measured.problem + ".";
      record(std::move(measured));
    }
    catch (const std::exception& e)
    {
      meter.cancel();
      last_result = std::string("That demonstration could not be judged: ") + e.what();
    }
    log.push_back(last_result);
    judge();
  }

  // ── Keys ──

  TeachAction start()
  {
    if (state == TeachState::Saved)
    {
      say("The gesture is saved already.");
      return TeachAction::None;
    }
    if (running())
    {
      say("A demonstration is already running: T does nothing until it ends.");
      return TeachAction::None;
    }
    if (!last_t)
    {
      say("Waiting for the first frame from the camera.");
      return TeachAction::None;
    }
    if (!tag_seen)
    {
      say("The owner tag is not seen: stand in front of the camera with your tag in view, then press T.");
      return TeachAction::None;
    }
    if (!owner_found)
    {
      say("The owner's tag is seen but no body is found for it: step back until your arms are in view, "
          "then press T.");
      return TeachAction::None;
    }
    if (kept() >= params.demonstrations)
    {
      say("All " + std::to_string(params.demonstrations) +
          " demonstrations are kept. Enter saves, Backspace throws away the last one.");
      return TeachAction::None;
    }
    if (attempts() >= kMaxAttempts)
    {
      say("Too many attempts (" + std::to_string(kMaxAttempts) +
          "). Backspace throws away the last one, or Esc to quit and start again.");
      return TeachAction::None;
    }
    state = TeachState::Prepare;
    capture_start = *last_t + params.prepare_s;
    capture_end = capture_start + params.capture_s;
    next_tick = 0;
    notice.clear();
    log.push_back(label() + ": get into the pose");
    return TeachAction::None;
  }

  TeachAction discard()
  {
    if (state == TeachState::Saved)
    {
      say("The gesture is saved already.");
      return TeachAction::None;
    }
    if (state == TeachState::Prepare)
    {
      state = TeachState::Ready;
      say(label() + " cancelled.");
      return TeachAction::None;
    }
    if (state == TeachState::Capture)
    {
      // The session has a window open: close it just after its start and throw it away
      const double start_s = capture_start;
      const double end_s =
          std::max(*last_t, std::nextafter(start_s, std::numeric_limits<double>::infinity()));
      state = TeachState::Ready;
      // What the window had seen so far is kept in the measurements, flagged: it is data too
      std::optional<DemonstrationStats> stopped;
      try
      {
        stopped = meter.finish(end_s);
      }
      catch (const std::exception&)
      {
        meter.cancel();
      }
      try
      {
        session.end_demonstration(end_s);
        session.discard_last();
      }
      catch (const std::exception& e)
      {
        say(std::string("The demonstration could not be cancelled: ") + e.what());
        return TeachAction::None;
      }
      if (stopped)
      {
        stopped->number = attempts() + 1;
        stopped->order = ++orders;
        stopped->kept = false;
        stopped->discarded = true;
        stopped->problem = "it was stopped with Backspace before the hold was over";
        record(std::move(*stopped));
      }
      say(label() + " cancelled.");
      return TeachAction::None;
    }
    // The last one that was not thrown away already
    const auto last =
        std::find_if(stats.rbegin(), stats.rend(), [](const DemonstrationStats& s) { return !s.discarded; });
    if (last == stats.rend())
    {
      say("Nothing to discard.");
      return TeachAction::None;
    }
    const bool was_kept = last->kept;
    try
    {
      session.discard_last();
    }
    catch (const std::exception& e)
    {
      say(std::string("The last demonstration could not be thrown away: ") + e.what());
      return TeachAction::None;
    }
    // It stays in the measurements, with its numbers and why it was not used, if it was not
    last->kept = false;
    last->discarded = true;
    last_result.clear();
    judge();
    say(std::string("The last demonstration was thrown away (it ") +
        (was_kept ? "was kept" : "had not been used") + ").");
    return TeachAction::None;
  }

  TeachAction save()
  {
    const std::string blocker = save_blocker();
    if (!blocker.empty())
    {
      say(blocker);
      return TeachAction::None;
    }
    say("Saving the gesture.");
    return TeachAction::Save;
  }
};

LiveTeach::LiveTeach(TeachSession& session, const LiveParams& params)
{
  if (params.demonstrations < kMinDemonstrations || params.demonstrations > kMaxDemonstrations)
  {
    throw std::invalid_argument("tc::taught::LiveTeach: demonstrations must be " +
                                std::to_string(kMinDemonstrations) + " to " +
                                std::to_string(kMaxDemonstrations));
  }
  require_seconds(params.prepare_s, "prepare_s", kMaxPrepareS, true);
  require_seconds(params.capture_s, "capture_s", kMaxCaptureS, false);
  impl_ = std::make_unique<Impl>(session, params);
}

LiveTeach::~LiveTeach() = default;

void LiveTeach::frame(double t_s, const PerceptionOutput& out)
{
  Impl& d = *impl_;
  if (!std::isfinite(t_s) || (d.last_t && t_s <= *d.last_t))
  {
    // Ignored whole, as it always was; but a run of them means the clock of the source has
    // stopped (or was reset to the start), and every frame will be ignored until it passes the
    // last time: say so, so that a frozen window is not a mystery
    d.time_stalled();
    return;
  }
  d.time_advanced();
  d.last_t = t_s;
  d.times.push_back(t_s);
  if (d.times.size() > kRateWindow)
  {
    d.times.pop_front();
  }
  d.look_at_owner(out);

  while (d.advance(t_s))
  {
  }
  // The frames of a capture are the session's, from its start up to but not including its end
  if (d.state == TeachState::Capture)
  {
    d.session.add(t_s, out);
    d.meter.add(t_s, out);
  }
}

TeachAction LiveTeach::press(TeachKey key)
{
  Impl& d = *impl_;
  try
  {
    switch (key)
    {
      case TeachKey::Start:
        return d.start();
      case TeachKey::Discard:
        return d.discard();
      case TeachKey::Save:
        return d.save();
      case TeachKey::Quit:
        d.log.emplace_back("Quit: nothing is written.");
        return TeachAction::Quit;
    }
  }
  catch (const std::exception& e)
  {
    d.say(std::string("That key could not be handled: ") + e.what());
  }
  return TeachAction::None;
}

void LiveTeach::saved()
{
  impl_->state = TeachState::Saved;
  impl_->meter.cancel();
  impl_->say("Saved.");
}

void LiveTeach::save_failed(const std::string& why)
{
  impl_->say("NOT SAVED: " + why);
}

TeachView LiveTeach::view() const
{
  const Impl& d = *impl_;
  TeachView v;
  v.state = d.state;
  v.name = d.params.name;
  v.wanted = d.params.demonstrations;
  v.kept = d.kept();
  v.attempts = d.attempts();
  v.demonstration = std::min(v.kept + 1, v.wanted);
  v.capture_s = d.params.capture_s;
  v.frames_seen = d.last_t.has_value();
  if (d.times.size() >= 2 && d.times.back() > d.times.front())
  {
    v.frame_rate_hz = static_cast<double>(d.times.size() - 1) / (d.times.back() - d.times.front());
  }
  v.tag_seen = d.tag_seen;
  v.owner_found = d.owner_found;
  v.arms = d.arms;
  v.arm_points_seen = d.arm_points_seen;
  v.arms_missing = d.arms_missing;

  if (d.state == TeachState::Prepare && d.last_t && d.ticks > 0)
  {
    const double left = d.capture_start - *d.last_t;
    v.countdown_s = std::clamp(static_cast<int>(std::ceil(left)), 1, d.ticks);
  }
  if (d.state == TeachState::Capture && d.last_t)
  {
    v.capture_left_s = std::max(0.0, d.capture_end - *d.last_t);
    v.owner_lost = d.meter.owner_lost();
  }
  v.last_result = d.last_result;
  v.notice = d.notice;
  v.clock_notice = d.clock_notice;
  v.verdict_known = d.verdict_known;
  v.verdict_ok = d.verdict_ok;
  v.reasons = d.reasons;
  v.warnings = d.warnings;
  v.agreement = d.agreement;
  v.save_blocker = d.save_blocker();
  v.can_save = v.save_blocker.empty();
  return v;
}

TeachReport LiveTeach::report() const
{
  return require_all_demonstrations(impl_->session.report(), impl_->kept(), impl_->params.demonstrations);
}

const std::vector<DemonstrationStats>& LiveTeach::measurements() const
{
  return impl_->stats;
}

std::vector<std::string> LiveTeach::take_log()
{
  std::vector<std::string> out;
  out.swap(impl_->log);
  return out;
}

} // namespace tc::taught
