// The owner's taught arm poses, recognised from body keypoints. Produces intents; connects to
// nothing.
//
// The rules are documented in gesture_taught.hpp, and in gesture_arm.hpp for the hold, gap, owner
// grace and frame-rate rules that this module shares with confirm and point.

#include "gesture_taught.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace tc::taught
{
namespace
{

constexpr double kEps = 1e-6; // slack for times and durations built from 1/30 s steps
// No gap is longer than this in gesture::FrameTiming, so a floor above it is meaningless
constexpr double kMaxGapFloorS = 1.5;

// ── Parameters ────────────────────────────────────────────────────────────

[[noreturn]] void bad_value(const char* name, const std::string& rule, double value)
{
  throw std::runtime_error(std::string("parameter '") + name + "' must be " + rule + ", got " +
                           std::to_string(value));
}

void require_range(const char* name, double value, double lowest, double highest, bool lowest_allowed)
{
  const bool in_range =
      std::isfinite(value) && value <= highest && (lowest_allowed ? value >= lowest : value > lowest);
  if (!in_range)
  {
    bad_value(name,
              std::string(lowest_allowed ? "at least " : "more than ") + std::to_string(lowest) +
                  " and at most " + std::to_string(highest),
              value);
  }
}

} // namespace

void validate(const ModuleParams& p)
{
  require_range("hold_s", p.hold_s, 0.0, 60.0, false);
  require_range("refractory_s", p.refractory_s, 0.0, 600.0, true);
  require_range("confirm_timeout_s", p.confirm_timeout_s, 0.0, 600.0, false);
  require_range("max_gap_s", p.max_gap_s, 0.0, 10.0, true);
  require_range("after_recall_quiet_s", p.after_recall_quiet_s, 0.0, 600.0, true);
  require_range("hysteresis", p.hysteresis, 0.0, 0.5, true);
  require_range("release_s", p.release_s, 0.0, 10.0, true);
  require_range("track_drop_s", p.track_drop_s, 0.0, 600.0, false);
  // 0 would accept every keypoint, however unsure
  require_range("min_keypoint_confidence", static_cast<double>(p.min_keypoint_confidence), 0.0, 1.0, false);
  if (!std::isfinite(p.owner_fresh_grace_s) || p.owner_fresh_grace_s < 0.0 || p.owner_fresh_grace_s >= 1.0)
  {
    throw std::runtime_error(
        "parameter 'owner_fresh_grace_s' must be at least 0 and less than 1 second, got " +
        std::to_string(p.owner_fresh_grace_s));
  }
  if (p.max_missing_frames < 0 || p.max_missing_frames > 5)
  {
    throw std::runtime_error("parameter 'max_missing_frames' must be a whole number from 0 to 5, got " +
                             std::to_string(p.max_missing_frames));
  }
  // The grace and the gap bridge a hold, so they must be well short of the hold itself
  if (p.owner_fresh_grace_s > 0.5 * p.hold_s)
  {
    throw std::runtime_error("parameter 'owner_fresh_grace_s' (" + std::to_string(p.owner_fresh_grace_s) +
                             ") must be at most half of 'hold_s' (" + std::to_string(p.hold_s) + ")");
  }
  // The gap is a floor that the slow-stream rule only raises (gesture::FrameTiming), so a floor
  // above these limits would let a hold be made of two frames far apart
  if (p.max_gap_s > 0.5 * p.hold_s)
  {
    throw std::runtime_error("parameter 'max_gap_s' (" + std::to_string(p.max_gap_s) +
                             ") must be at most half of 'hold_s' (" + std::to_string(p.hold_s) + ")");
  }
  if (p.max_gap_s > kMaxGapFloorS)
  {
    throw std::runtime_error("parameter 'max_gap_s' (" + std::to_string(p.max_gap_s) + ") must be at most " +
                             std::to_string(kMaxGapFloorS) + " seconds");
  }
  if (p.max_not_in_pose_frames < 0 || !(p.min_pose_share >= 0.0 && p.min_pose_share <= 1.0))
  {
    throw std::runtime_error("parameters 'max_not_in_pose_frames' and 'min_pose_share' are out of range");
  }
}

ModuleParams read_params(const ModuleConfig& config)
{
  static const std::set<std::string> kKnown = {"file",
                                               "hold_s",
                                               "refractory_s",
                                               "require_confirm",
                                               "confirm_timeout_s",
                                               "min_keypoint_confidence",
                                               "max_gap_s",
                                               "max_missing_frames",
                                               "owner_fresh_grace_s",
                                               "after_recall_quiet_s",
                                               "hysteresis",
                                               "setup_check"};
  for (const auto& entry : config.params)
  {
    if (kKnown.count(entry.first) == 0)
    {
      throw std::runtime_error("unknown parameter '" + entry.first +
                               "' (known: file, hold_s, refractory_s, require_confirm, confirm_timeout_s, "
                               "min_keypoint_confidence, max_gap_s, max_missing_frames, "
                               "owner_fresh_grace_s, after_recall_quiet_s, hysteresis, setup_check)");
    }
  }

  ModuleParams p;
  const auto file = config.params.find("file");
  if (file == config.params.end())
  {
    throw std::runtime_error("parameter 'file' is required: the path of the taught-gestures file "
                             "(a run says which file it used)");
  }
  const std::string* path = std::get_if<std::string>(&file->second);
  if (path == nullptr || path->empty())
  {
    throw std::runtime_error("parameter 'file' must be the path of the taught-gestures file, not empty");
  }
  p.file = *path;

  const auto number = [&config](const char* key, double& target)
  {
    if (const auto value = get_number(config.params, key))
    {
      target = *value;
    }
  };
  number("hold_s", p.hold_s);
  number("refractory_s", p.refractory_s);
  number("confirm_timeout_s", p.confirm_timeout_s);
  number("max_gap_s", p.max_gap_s);
  number("owner_fresh_grace_s", p.owner_fresh_grace_s);
  number("after_recall_quiet_s", p.after_recall_quiet_s);
  number("hysteresis", p.hysteresis);
  double min_confidence = static_cast<double>(p.min_keypoint_confidence);
  number("min_keypoint_confidence", min_confidence);
  p.min_keypoint_confidence = static_cast<float>(min_confidence);
  require_range("min_keypoint_confidence", min_confidence, 0.0, 1.0, false);

  if (const auto missing = get_number(config.params, "max_missing_frames"))
  {
    // checked before the conversion: a value outside the range of int must not reach the cast
    if (!std::isfinite(*missing) || *missing != std::floor(*missing) || *missing < 0.0 || *missing > 5.0)
    {
      throw std::runtime_error("parameter 'max_missing_frames' must be a whole number from 0 to 5, got " +
                               std::to_string(*missing));
    }
    p.max_missing_frames = static_cast<int>(*missing);
  }

  for (const auto& [key, target] : {std::pair<const char*, bool*>{"require_confirm", &p.require_confirm},
                                    std::pair<const char*, bool*>{"setup_check", &p.setup_check}})
  {
    const auto it = config.params.find(key);
    if (it == config.params.end())
    {
      continue;
    }
    const bool* flag = std::get_if<bool>(&it->second);
    if (flag == nullptr)
    {
      throw std::runtime_error(std::string("parameter '") + key + "' must be true or false");
    }
    *target = *flag;
  }
  validate(p);
  return p;
}

// ── The state machine ─────────────────────────────────────────────────────

namespace
{

struct Person
{
  double last_track_s{0.0}; // last frame this id was present

  // The gesture being held (an index into the file), and since when
  std::optional<size_t> held;
  double hold_start_s{0.0};
  double last_pose_s{0.0}; // last frame that showed `held`
  double confidence_sum{0.0};
  double distance_sum{0.0};
  int pose_frame_count{0}; // frames that showed it, for the means
  // The frames since the hold began on which the arms were judged, how many of them showed the
  // pose, and the run of judged frames in a row that did not
  int judged_frames{0};
  int pose_frames{0};
  int not_in_pose_run{0};

  // After an intent
  std::optional<size_t> fired;
  bool needs_release{false};
  std::optional<double> away_since; // out of the fired pose since
  double quiet_until_s{0.0};        // no taught intent before this

  // The last frame on which owner_id was this track with owner_validity Fresh, kept only while
  // owner_id has stayed on this track on every frame since
  std::optional<double> owner_fresh_s;
  std::optional<uint64_t> owner_fresh_frame; // the frame count at that time
  bool owner_ok{false};                      // this frame: may continue a hold

  std::optional<double> confirm_s; // when this person's confirm was issued, until used or expired
};

// What one frame shows of one person's arms
struct Reading
{
  bool judged{false};            // the arms could be judged
  bool fixed{false};             // the fixed classifier reads a fixed pose
  std::optional<size_t> gesture; // the taught gesture matched
  double distance{0.0};          // its distance, in tolerance units
};

// Whether the fixed classifier reads recall, confirm or point on these keypoints, with its strict
// thresholds or with the ones it loosens for a pose already held (the ones the separation checks
// use): a taught gesture is never read on such a frame
bool fixed_pose_reads(const Keypoints& kp, const gesture::PoseParams& pose_params)
{
  if (gesture::classify_pose(kp, pose_params, std::nullopt))
  {
    return true;
  }
  for (const gesture::Pose held :
       {gesture::Pose::Recall, gesture::Pose::Confirm, gesture::Pose::PointLeft, gesture::Pose::PointRight})
  {
    if (gesture::classify_pose(kp, pose_params, held))
    {
      return true;
    }
  }
  return false;
}

void check_file(const TaughtFile& file)
{
  if (file.gestures.empty())
  {
    throw std::runtime_error("the taught-gestures file holds no gestures: nothing to recognise");
  }
  if (file.gestures.size() > kMaxGestures)
  {
    throw std::runtime_error("at most " + std::to_string(kMaxGestures) + " taught gestures may be used");
  }
  std::set<std::string> names;
  for (const TaughtGesture& g : file.gestures)
  {
    if (g.name.empty() || !names.insert(g.name).second)
    {
      throw std::runtime_error("taught gesture names must be non-empty and different from each other");
    }
    for (size_t i = 0; i < kFeatureCount; ++i)
    {
      if (!std::isfinite(g.centre[i]) || !std::isfinite(g.tolerance[i]) || !(g.tolerance[i] > 0.0))
      {
        throw std::runtime_error("taught gesture '" + g.name +
                                 "': the centre must be finite and the tolerance a positive number");
      }
    }
  }
}

} // namespace

struct TaughtMachine::Impl
{
  ModuleParams params;
  TaughtFile file;
  gesture::PoseParams pose_params; // for the fixed classifier
  std::map<int, Person> people;
  bool has_time{false};
  double last_time_s{0.0};
  uint64_t frame_count{0};       // frames seen since the machine was made or reset
  double quiet_all_until_s{0.0}; // no taught intent from anyone before this (after a recall)
  gesture::FrameTiming timing;
  bool slow_logged{false};

  Impl(const ModuleParams& p, TaughtFile f)
      : params(p), file(std::move(f)),
        timing(p.max_gap_s, p.max_missing_frames, p.hold_s, p.owner_fresh_grace_s)
  {
    // The fixed classifier is read with a confidence limit at most the default one, so that a
    // frame a gesture_arm with the default limit reads as a fixed pose is read as one here too
    pose_params.min_keypoint_confidence =
        std::min(p.min_keypoint_confidence, gesture::PoseParams{}.min_keypoint_confidence);
  }

  // Said once each time the rate is found too slow while the owner shows a taught pose
  void warn_if_too_slow()
  {
    if (!timing.rate_known())
    {
      return;
    }
    if (timing.allows_hold_poses())
    {
      slow_logged = false;
    }
    else if (!slow_logged)
    {
      slow_logged = true;
      spdlog::warn("gesture_taught: the frame rate is about {:.1f} frames per second, below {:.0f}: "
                   "taught gestures are not issued",
                   1.0 / timing.median_s(), gesture::kMinHoldPoseFps);
    }
  }

  // A clock step back or a time that is not finite: every hold and waiting confirm goes, the frame
  // rate estimate and the quiet time after a recall stay
  void clear() { people.clear(); }

  void forget_everything()
  {
    clear();
    quiet_all_until_s = 0.0;
    timing.clear();
    frame_count = 0;
    slow_logged = false;
  }

  Reading read(const Person& person, const Keypoints* kp, double t) const
  {
    Reading r;
    if (kp == nullptr || kp->validity != Validity::Fresh)
    {
      return r;
    }
    // A fixed gesture wins, whether or not the arms could also be judged for a taught one: a
    // recall with a lost elbow is a recall
    if (fixed_pose_reads(*kp, pose_params))
    {
      r.fixed = true;
      r.judged = true;
      return r;
    }
    const double min_confidence = static_cast<double>(params.min_keypoint_confidence);
    const auto x = features(*kp, min_confidence);
    if (!x)
    {
      // An arm pointing at the camera is seen and is in no pose (gesture_arm's arms_judgeable
      // counts it the same way), unlike arms that cannot be seen
      r.judged = arms_seen_but_too_short(*kp, min_confidence);
      return r;
    }
    r.judged = true;
    const bool recent = person.held && t - person.last_pose_s <= timing.gap_hold_s() + kEps;
    double best = std::numeric_limits<double>::infinity();
    for (size_t g = 0; g < file.gestures.size(); ++g)
    {
      const double d = distance(file.gestures[g], *x);
      const double limit = 1.0 + (recent && person.held == g ? params.hysteresis : 0.0);
      if (d <= limit && d < best)
      {
        best = d;
        r.gesture = g;
        r.distance = d;
      }
    }
    return r;
  }

  void start_hold(Person& p, size_t gesture, double t) const
  {
    p.held = gesture;
    p.hold_start_s = t;
    p.confidence_sum = 0.0;
    p.distance_sum = 0.0;
    p.pose_frame_count = 0;
    p.judged_frames = 0;
    p.pose_frames = 0;
    p.not_in_pose_run = 0;
  }

  // After an intent: out of the fired pose for release_s releases it. Runs on every frame of a
  // track, owner or not, as in gesture_arm: losing the owner does not release a pose.
  void track_release(Person& p, const Reading& reading, double t) const
  {
    if (!p.needs_release)
    {
      return;
    }
    if (reading.gesture && reading.gesture == p.fired)
    {
      p.away_since.reset();
      return;
    }
    if (!p.away_since)
    {
      p.away_since = t;
    }
    if (t - *p.away_since + kEps >= params.release_s)
    {
      p.needs_release = false;
    }
  }

  void see(Person& p, const Reading& reading, const Keypoints* kp, double t) const
  {
    track_release(p, reading, t);

    if (reading.fixed)
    {
      p.held.reset(); // a fixed gesture wins: nothing taught is held through it
      return;
    }

    if (!reading.gesture)
    {
      if (p.held)
      {
        // Arms that are seen and are not in the pose are not "lost", they are somewhere else
        if (reading.judged)
        {
          ++p.judged_frames;
          if (++p.not_in_pose_run > params.max_not_in_pose_frames)
          {
            p.held.reset();
            return;
          }
        }
        if (t - p.last_pose_s > timing.gap_hold_s() + kEps)
        {
          p.held.reset();
        }
      }
      return;
    }

    const size_t gesture = *reading.gesture;
    const bool continuing = p.held == gesture && t - p.last_pose_s <= timing.gap_hold_s() + kEps;
    if (!continuing)
    {
      start_hold(p, gesture, t);
    }
    p.not_in_pose_run = 0;
    ++p.judged_frames;
    ++p.pose_frames;
    p.last_pose_s = t;
    p.confidence_sum += static_cast<double>(gesture::arm_confidence(*kp));
    p.distance_sum += reading.distance;
    ++p.pose_frame_count;
  }

  Intent fire(int id, Person& p, size_t gesture, double t) const
  {
    Intent intent;
    intent.kind = IntentKind::Taught;
    intent.name = file.gestures[gesture].name;
    intent.track_id = id;
    intent.timestamp_s = t;
    intent.validity = Validity::Fresh;
    const double frames = static_cast<double>(std::max(1, p.pose_frame_count));
    intent.confidence = static_cast<float>(std::clamp(p.confidence_sum / frames, 0.0, 1.0));
    intent.match_distance = static_cast<float>(p.distance_sum / frames);
    p.fired = gesture;
    p.needs_release = true;
    p.away_since.reset();
    p.quiet_until_s = t + params.refractory_s;
    p.confirm_s.reset(); // a taught intent uses the confirm up
    return intent;
  }

  void update(double t, PerceptionOutput& out)
  {
    if (has_time && t == last_time_s)
    {
      // A repeated time carries no new time: nothing advances, nothing resets, nothing counts,
      // nothing is issued (as in gesture_arm)
      return;
    }
    if (!std::isfinite(t) || (has_time && t < last_time_s))
    {
      // The quiet time after a recall is kept: what was left of it on the last frame is left on
      // this one, so a step back in time cannot end it early
      const double quiet_left_s = has_time ? std::max(0.0, quiet_all_until_s - last_time_s) : 0.0;
      clear();
      if (std::isfinite(t))
      {
        quiet_all_until_s = t + quiet_left_s;
        last_time_s = t;
        has_time = true;
      }
      return;
    }
    if (has_time)
    {
      timing.note_interval(t - last_time_s);
    }
    last_time_s = t;
    has_time = true;
    ++frame_count;

    // What the fixed gestures did on this frame (gesture_arm runs before this module)
    bool recall_issued = false;
    std::set<int> confirmed;
    std::set<int> used_confirm; // a point (or any intent but a confirm) uses a person's confirm up
    std::set<int> issued;
    for (const Intent& intent : out.intents)
    {
      recall_issued = recall_issued || intent.kind == IntentKind::Recall;
      if (intent.kind == IntentKind::Confirm)
      {
        confirmed.insert(intent.track_id);
      }
      else if (intent.kind != IntentKind::Recall)
      {
        used_confirm.insert(intent.track_id);
      }
      issued.insert(intent.track_id);
    }

    // Who is here
    for (const auto& [id, kp] : out.keypoints)
    {
      (void)kp;
      if (id >= 0)
      {
        people[id].last_track_s = t;
      }
    }
    for (auto it = people.begin(); it != people.end();)
    {
      it = t - it->second.last_track_s > params.track_drop_s + kEps ? people.erase(it) : std::next(it);
    }

    // A recall from anyone clears every hold and every waiting confirm, and silences everyone
    if (recall_issued)
    {
      quiet_all_until_s = t + params.after_recall_quiet_s;
      for (auto& [id, person] : people)
      {
        (void)id;
        person.held.reset();
        person.confirm_s.reset();
      }
    }

    // What each person is doing
    for (auto& [id, person] : people)
    {
      if ((person.confirm_s && t - *person.confirm_s > params.confirm_timeout_s + kEps) ||
          used_confirm.count(id) != 0)
      {
        person.confirm_s.reset();
      }
      if (issued.count(id) != 0)
      {
        // a person who was issued an intent this frame, of any kind, is quiet for the refractory
        person.quiet_until_s = std::max(person.quiet_until_s, t + params.refractory_s);
      }

      // Only the track the owner's tag was seen on, recently, with the lock on it every frame
      // since. Otherwise the tracker could hand the owner's id to a bystander while the lock is
      // only being held.
      if (out.owner_id && *out.owner_id == id)
      {
        if (out.owner_validity == Validity::Fresh)
        {
          person.owner_fresh_s = t;
          person.owner_fresh_frame = frame_count;
        }
      }
      else
      {
        person.owner_fresh_s.reset();
        person.owner_fresh_frame.reset();
      }
      person.owner_ok = person.owner_fresh_s && t - *person.owner_fresh_s <= timing.owner_grace_s() + kEps;
      const auto found = out.keypoints.find(id);
      const Keypoints* kp = found == out.keypoints.end() ? nullptr : &found->second;
      if (!person.owner_ok)
      {
        // Not the owner: nothing is held and nothing waits for a taught pose. As in gesture_arm
        // that is all: the pose that was fired still has to be released before it fires again.
        person.held.reset();
        person.confirm_s.reset();
        if (person.needs_release)
        {
          track_release(person, read(person, kp, t), t);
        }
        continue;
      }
      if (confirmed.count(id) != 0)
      {
        person.confirm_s = t;
      }

      const Reading reading = read(person, kp, t);
      if (reading.gesture)
      {
        warn_if_too_slow();
      }
      see(person, reading, reading.gesture ? kp : nullptr, t);
    }

    // Who has held a pose long enough, and is allowed to
    for (auto& [id, person] : people)
    {
      if (!person.held || person.last_pose_s != t || !person.owner_ok)
      {
        continue;
      }
      const size_t gesture = *person.held;
      if (t - person.hold_start_s + kEps < params.hold_s)
      {
        continue;
      }
      if (person.needs_release && person.fired == gesture)
      {
        continue;
      }
      if (t + kEps < person.quiet_until_s || t + kEps < quiet_all_until_s)
      {
        continue;
      }
      if (params.require_confirm &&
          !(person.confirm_s && t - *person.confirm_s <= params.confirm_timeout_s + kEps))
      {
        continue;
      }
      // The tag must have been seen on this track on this frame or the one before: the grace lets
      // a hold go on, it never completes one for someone the tag was not seen on
      if (!(person.owner_fresh_frame && frame_count - *person.owner_fresh_frame <= 1))
      {
        continue;
      }
      // The pose must have been shown on enough of the frames on which the arms could be judged
      if (static_cast<double>(person.pose_frames) + kEps <
          params.min_pose_share * static_cast<double>(person.judged_frames))
      {
        continue;
      }
      if (!timing.allows_hold_poses())
      {
        continue; // too slow, or not yet known: see warn_if_too_slow
      }
      out.intents.push_back(fire(id, person, gesture, t));
    }
  }
};

TaughtMachine::TaughtMachine(const ModuleParams& params, TaughtFile file)
{
  validate(params);
  check_file(file);
  impl_ = std::make_unique<Impl>(params, std::move(file));
}

TaughtMachine::~TaughtMachine() = default;

void TaughtMachine::update(double timestamp_s, PerceptionOutput& out)
{
  impl_->update(timestamp_s, out);
}

void TaughtMachine::reset()
{
  impl_->forget_everything();
  impl_->has_time = false;
}

size_t TaughtMachine::tracked_people() const
{
  return impl_->people.size();
}

const ModuleParams& TaughtMachine::params() const
{
  return impl_->params;
}

} // namespace tc::taught

// ── The module ────────────────────────────────────────────────────────────

namespace tc
{
namespace
{

class GestureTaughtModule : public IPerceptionModule
{
public:
  GestureTaughtModule(const taught::ModuleParams& params, taught::TaughtFile file)
      : machine_(params, std::move(file))
  {
  }

  void update(const Frame& frame, const std::vector<Detection>& /*tracked*/, PerceptionOutput& out) override
  {
    machine_.update(frame.timestamp_s, out);
  }

  void reset() override { machine_.reset(); }

  const char* name() const override { return "gesture_taught"; }

private:
  taught::TaughtMachine machine_;
};

} // namespace

std::unique_ptr<IPerceptionModule> make_gesture_taught_module(const ModuleConfig& config,
                                                              const PerceptionSetup& setup)
{
  const taught::ModuleParams params = taught::read_params(config);
  // The file is untrusted input: the loader refuses it whole on any fault, and a file taught under
  // another pose model or mirroring unless the setup check is off. There is no fallback to "no
  // gestures": a module that cannot load its file does not start.
  std::optional<taught::Setup> expected;
  if (params.setup_check)
  {
    expected = taught::Setup{setup.pose_model, setup.input_mirrored, 0.0};
  }
  taught::TaughtFile file = taught::load_taught_file(params.file, expected);
  return std::make_unique<GestureTaughtModule>(params, std::move(file));
}

} // namespace tc
