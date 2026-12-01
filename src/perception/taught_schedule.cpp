// Teaching on a fixed schedule (B9.6): the state machine that tells a person when to get into a
// pose, when to hold it and when to relax, and gives a TeachSession the frames of the holds.
// Design: plans/stage-b9-taught-gestures.md, section 3.2.
//
// Everything is worked out from the times of the frames it is given. The boundaries of the
// schedule are fixed once, from the time of the first frame with the owner's keypoints, so a slow
// or a fast machine, and a replayed log, give the same prompts and the same demonstrations.

#include "tiercel/taught_schedule.hpp"

#include "taught_internal.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace tc::taught
{
namespace
{

namespace fs = std::filesystem;

// The path as the file system wants it. The text is UTF-8 on every platform (a Windows user
// folder may have a name that is not ASCII), and anything else is refused here, not guessed at.
fs::path path_of(const std::string& utf8)
{
  if (utf8.find('\0') != std::string::npos)
  {
    throw std::invalid_argument("the taught gestures file path has a null character in it");
  }
  try
  {
    return fs::path(std::u8string(reinterpret_cast<const char8_t*>(utf8.data()), utf8.size()));
  }
  catch (const std::exception& e)
  {
    throw std::invalid_argument(std::string("the taught gestures file path is not valid UTF-8 (") + e.what() +
                                ")");
  }
}

// A schedule is a few minutes at most; these keep a typo from making a run that never ends or a
// countdown of thousands of prompts
constexpr double kMaxPhaseS = 600.0;
constexpr double kMaxPrepareS = 60.0;
constexpr int kMaxExtra = 20;

void require_seconds(double value, const char* name, double largest, bool zero_allowed)
{
  if (!std::isfinite(value) || value < 0.0 || value > largest || (!zero_allowed && value == 0.0))
  {
    throw std::invalid_argument(std::string("tc::taught::TeachDriver: ") + name + " must be " +
                                (zero_allowed ? "from 0" : "above 0") + " to " +
                                std::to_string(static_cast<int>(largest)) + " seconds");
  }
}

void validate(const ScheduleParams& p)
{
  require_seconds(p.lead_s, "lead_s", kMaxPhaseS, true);
  require_seconds(p.prepare_s, "prepare_s", kMaxPrepareS, true);
  require_seconds(p.capture_s, "capture_s", kMaxPhaseS, false);
  require_seconds(p.rest_s, "rest_s", kMaxPhaseS, true);
  require_seconds(p.owner_wait_s, "owner_wait_s", kMaxPhaseS, false);
  if (p.demonstrations < kMinDemonstrations || p.demonstrations > kMaxDemonstrations)
  {
    throw std::invalid_argument("tc::taught::TeachDriver: demonstrations must be " +
                                std::to_string(kMinDemonstrations) + " to " +
                                std::to_string(kMaxDemonstrations));
  }
  if (p.max_extra < 0 || p.max_extra > kMaxExtra)
  {
    throw std::invalid_argument("tc::taught::TeachDriver: max_extra must be 0 to " +
                                std::to_string(kMaxExtra));
  }
}

// The owner is known, fresh, and has keypoints in this frame: the first frame of that kind
// starts the clock
bool has_owner_keypoints(const PerceptionOutput& out)
{
  return out.owner_id && out.owner_validity == Validity::Fresh && out.keypoints.count(*out.owner_id) != 0;
}

std::string whole_seconds(double seconds)
{
  return std::to_string(static_cast<long long>(std::llround(seconds)));
}

} // namespace

const char* to_string(SchedulePhase phase)
{
  switch (phase)
  {
    case SchedulePhase::WaitingForOwner:
      return "waiting_for_owner";
    case SchedulePhase::Lead:
      return "lead";
    case SchedulePhase::Prepare:
      return "prepare";
    case SchedulePhase::Capture:
      return "capture";
    case SchedulePhase::Rest:
      return "rest";
    case SchedulePhase::Done:
      return "done";
  }
  return "?";
}

struct TeachDriver::Impl
{
  Impl(TeachSession& s, const ScheduleParams& p)
      : session(s), params(p), ticks(static_cast<int>(std::floor(p.prepare_s)))
  {
  }

  TeachSession& session;
  ScheduleParams params;
  const int ticks; // the seconds counted down in a prepare phase: 3, 2, 1

  SchedulePhase phase{SchedulePhase::WaitingForOwner};
  std::optional<double> first_time; // the first frame of the run
  double start{0.0};                // the first frame with the owner's keypoints
  int slot{0}; // the demonstration being run, from 0; the first `demonstrations` are planned
  int next_tick{0};
  int started{0};
  std::string note;
  DemonstrationMeter meter;              // the same frames as the session, measured (B9.7)
  std::vector<DemonstrationStats> stats; // one per demonstration tried

  double period() const { return params.prepare_s + params.capture_s + params.rest_s; }
  double slot_start() const { return start + params.lead_s + static_cast<double>(slot) * period(); }
  double capture_start() const { return slot_start() + params.prepare_s; }
  double capture_end() const { return capture_start() + params.capture_s; }
  double slot_end() const { return capture_end() + params.rest_s; }

  std::string label() const
  {
    if (slot < params.demonstrations)
    {
      return "Demonstration " + std::to_string(slot + 1) + " of " + std::to_string(params.demonstrations);
    }
    return "Extra demonstration " + std::to_string(slot - params.demonstrations + 1) + " of " +
           std::to_string(params.max_extra);
  }

  // Does at most one step of the schedule that `t` has reached; true when it did one
  bool advance(double t, std::vector<std::string>& told)
  {
    switch (phase)
    {
      case SchedulePhase::WaitingForOwner:
      case SchedulePhase::Done:
        return false;

      case SchedulePhase::Lead:
        if (t < slot_start())
        {
          return false;
        }
        begin_prepare(told);
        return true;

      case SchedulePhase::Prepare:
        // The count runs to the start of the capture: 3 at three seconds before it, 2, 1
        if (next_tick < ticks && t >= capture_start() - static_cast<double>(ticks - next_tick))
        {
          told.push_back(std::to_string(ticks - next_tick));
          ++next_tick;
          return true;
        }
        if (t < capture_start())
        {
          return false;
        }
        session.start_demonstration(capture_start());
        meter.start(capture_start());
        ++started;
        told.emplace_back("HOLD");
        phase = SchedulePhase::Capture;
        return true;

      case SchedulePhase::Capture:
        if (t < capture_end())
        {
          return false;
        }
        end_capture();
        told.emplace_back("relax");
        if (const std::string problem = session.last_demonstration_problem(); !problem.empty())
        {
          told.push_back(label() + " was not used: " + problem);
        }
        phase = SchedulePhase::Rest;
        return true;

      case SchedulePhase::Rest:
        if (t < slot_end())
        {
          return false;
        }
        ++slot;
        if (slot < params.demonstrations)
        {
          begin_prepare(told);
          return true;
        }
        // The planned demonstrations are over. Unusable ones are repeated, up to the limit.
        if (session.kept_demonstrations() < params.demonstrations &&
            slot - params.demonstrations < params.max_extra)
        {
          begin_prepare(told);
          return true;
        }
        if (session.kept_demonstrations() < params.demonstrations)
        {
          note = "only " + std::to_string(session.kept_demonstrations()) + " of " +
                 std::to_string(params.demonstrations) + " demonstrations were usable after " +
                 std::to_string(started) + " attempts";
        }
        told.emplace_back("Teaching finished.");
        phase = SchedulePhase::Done;
        return true;
    }
    return false;
  }

  // The session and the meter close the same window; the meter's numbers are kept with whether
  // the session used the demonstration and what it said was wrong with it
  void end_capture()
  {
    const int kept_before = session.kept_demonstrations();
    session.end_demonstration(capture_end());
    DemonstrationStats measured = meter.finish(capture_end());
    measured.number = static_cast<int>(stats.size()) + 1;
    measured.order = measured.number; // nothing is thrown away in the fixed schedule
    measured.kept = session.kept_demonstrations() > kept_before;
    measured.problem = session.last_demonstration_problem();
    stats.push_back(std::move(measured));
  }

  void begin_prepare(std::vector<std::string>& told)
  {
    told.push_back(label() + ": get into the pose");
    next_tick = 0;
    phase = SchedulePhase::Prepare;
  }
};

TeachDriver::TeachDriver(TeachSession& session, const ScheduleParams& params)
{
  validate(params);
  impl_ = std::make_unique<Impl>(session, params);
}

TeachDriver::~TeachDriver() = default;

std::vector<std::string> TeachDriver::update(double t_s, const PerceptionOutput& out)
{
  std::vector<std::string> told;
  Impl& d = *impl_;
  if (d.phase == SchedulePhase::Done || !std::isfinite(t_s))
  {
    return told;
  }

  if (d.phase == SchedulePhase::WaitingForOwner)
  {
    if (!d.first_time)
    {
      d.first_time = t_s;
    }
    if (!has_owner_keypoints(out))
    {
      if (t_s - *d.first_time >= d.params.owner_wait_s)
      {
        d.note =
            "the owner was not seen on any frame in the first " + whole_seconds(d.params.owner_wait_s) + " s";
        d.phase = SchedulePhase::Done;
      }
      return told;
    }
    d.start = t_s;
    d.phase = SchedulePhase::Lead;
    told.emplace_back("Owner found.");
  }

  while (d.advance(t_s, told))
  {
  }

  // The frames of a capture are the session's, from its start up to but not including its end
  if (d.phase == SchedulePhase::Capture)
  {
    d.session.add(t_s, out);
    d.meter.add(t_s, out);
  }
  return told;
}

SchedulePhase TeachDriver::phase() const
{
  return impl_->phase;
}

bool TeachDriver::done() const
{
  return impl_->phase == SchedulePhase::Done;
}

std::string TeachDriver::note() const
{
  return impl_->note;
}

int TeachDriver::attempts() const
{
  return impl_->started;
}

const std::vector<DemonstrationStats>& TeachDriver::measurements() const
{
  return impl_->stats;
}

TeachTarget open_teach_target(const std::string& path, const std::string& name, bool replace,
                              const Setup& expected_setup)
{
  if (path.empty())
  {
    throw std::invalid_argument("the taught gestures file path is empty");
  }
  TeachTarget target;
  target.path = path;

  // Whether there is a file: the name itself, not what a link there points to. Any answer but
  // "nothing there" counts as a file, and the loader then says what is wrong with it.
  std::error_code ec;
  const fs::file_status status = fs::symlink_status(path_of(path), ec);
  target.file_exists = status.type() != fs::file_type::not_found;
  if (target.file_exists)
  {
    target.existing = load_taught_file(path, expected_setup);
  }

  const auto taken = std::find_if(target.existing.gestures.begin(), target.existing.gestures.end(),
                                  [&](const TaughtGesture& g) { return g.name == name; });
  if (taken != target.existing.gestures.end())
  {
    if (!replace)
    {
      throw std::runtime_error("a gesture named '" + name + "' is already in '" + path +
                               "'. Use --teach-replace to teach it again, or choose another name");
    }
    target.existing.gestures.erase(taken);
  }
  return target;
}

void save_teach_target(const TeachTarget& target, const TaughtGesture& gesture)
{
  TaughtFile file = target.existing;
  file.gestures.push_back(gesture);
  // Without a file at open time nothing may be replaced now: a file made since is somebody
  // else's and the store refuses to overwrite it
  save_taught_file(target.path, file, target.file_exists);
}

void check_teach_target_writable(const std::string& path)
{
  if (path.empty())
  {
    throw std::invalid_argument("the taught gestures file path is empty");
  }
  const fs::path target = path_of(path);
  const std::string prefix = "the taught gestures file '" + path + "' cannot be written: ";

  // The name itself, not what a link there points to. Whatever is there is left alone: the save
  // decides whether it may be replaced.
  std::error_code ec;
  const fs::file_status status = fs::symlink_status(target, ec);
  if (status.type() != fs::file_type::not_found && status.type() != fs::file_type::none &&
      status.type() != fs::file_type::regular && status.type() != fs::file_type::symlink)
  {
    throw std::runtime_error(prefix + "something that is not a file is at that name");
  }

  const fs::path folder = target.parent_path();
  if (!folder.empty())
  {
    fs::create_directories(folder, ec);
    if (ec || !fs::is_directory(folder, ec))
    {
      throw std::runtime_error(prefix + "its folder cannot be made or used" +
                               (ec ? " (" + ec.message() + ")" : ""));
    }
  }

  // A file created beside the target and removed again: the save writes beside the target too.
  // A name that is taken is skipped, never opened.
  std::random_device rd;
  for (int attempt = 0; attempt < 16; ++attempt)
  {
    std::ostringstream suffix;
    suffix << ".probe-" << std::hex << std::setw(8) << std::setfill('0') << rd();
    fs::path probe = target;
    probe += suffix.str();
    bool created = false;
    try
    {
      created = detail::write_new_file(probe, std::string());
    }
    catch (const std::runtime_error& e)
    {
      throw std::runtime_error(prefix + "a file cannot be created beside it: " + e.what());
    }
    if (created)
    {
      fs::remove(probe, ec);
      if (ec)
      {
        throw std::runtime_error(prefix + "the file made to try it cannot be removed (" + ec.message() + ")");
      }
      return;
    }
  }
  throw std::runtime_error(prefix + "no unused name was found for a file to try it with");
}

TeachReport require_all_demonstrations(TeachReport report, int kept, int wanted)
{
  if (kept == wanted)
  {
    return report;
  }
  report.ok = false;
  report.gesture.reset();
  report.refusals.insert(report.refusals.begin(),
                         "only " + std::to_string(kept) + " of " + std::to_string(wanted) +
                             " demonstrations were kept: a gesture is saved only when every one asked for "
                             "was kept");
  return report;
}

std::string teach_report_json(const TeachSummary& summary, const TeachReport& report)
{
  using Json = nlohmann::ordered_json; // keys in the order a person reads them
  Json j;
  j["name"] = summary.name;
  j["verdict"] = report.ok ? "ok" : "refused";
  j["saved"] = summary.saved;
  j["file"] = summary.file;
  j["demonstrations_wanted"] = summary.wanted;
  j["demonstrations_kept"] = summary.kept;
  j["attempts"] = summary.attempts;
  j["agreement"] = report.agreement;
  j["refusals"] = report.refusals;
  j["warnings"] = report.warnings;
  j["note"] = summary.note;
  if (report.ok && report.gesture)
  {
    Json names = Json::array();
    for (const char* feature : kFeatureNames)
    {
      names.push_back(feature);
    }
    j["gesture"] = {{"feature_names", names},
                    {"centre", report.gesture->centre},
                    {"tolerance", report.gesture->tolerance}};
  }

  // What was measured, kept or not: the numbers a real session has to bring back (B9.7)
  Json names = Json::array();
  for (const char* feature : kFeatureNames)
  {
    names.push_back(feature);
  }
  Json demos = Json::array();
  for (const DemonstrationStats& d : summary.demonstrations)
  {
    Json one;
    one["number"] = d.number;
    one["order"] = d.order;
    one["kept"] = d.kept;
    one["discarded"] = d.discarded;
    one["problem"] = d.problem;
    one["frames_arrived"] = d.frames_arrived;
    one["frames_usable"] = d.frames_usable;
    one["frames_expected"] = d.frames_expected;
    one["interval_s"] = d.interval_s;
    one["median"] = d.measured ? Json(d.median) : Json(nullptr);
    one["jitter"] = d.measured ? Json(d.jitter) : Json(nullptr);
    demos.push_back(std::move(one));
  }
  j["demonstrations"] = std::move(demos);
  if (const std::optional<TemplateMeasure> m = measure_template(summary.demonstrations))
  {
    j["measured"] = {{"from_demonstrations", m->demonstrations},
                     {"feature_names", names},
                     {"centre", m->centre},
                     {"spread", m->spread},
                     {"jitter", m->jitter},
                     {"raw_tolerance", m->raw_tolerance},
                     {"tolerance", m->tolerance}};
  }
  else
  {
    j["measured"] = nullptr;
  }
  // Text that is not UTF-8 (a path from the command line) is replaced, never an error
  return j.dump(2, ' ', false, Json::error_handler_t::replace);
}

std::string teach_config_problem(const PipelineConfig& config)
{
  // The one controller this build has. A controller is the only thing in a pipeline that can
  // command anything, so teaching never runs beside one; the app also asks the built pipeline.
  for (const ModuleConfig& mod : config.modules)
  {
    if (mod.type == "pid_velocity")
    {
      return "--teach cannot run with a controller in the pipeline ('" + mod.name + "', type " + mod.type +
             "): teaching reads the owner's keypoints and nothing it finds may share a pipeline with "
             "anything that can command an aircraft. Remove the controller from the config";
    }
  }
  bool keypoint_source = false;
  bool owner_source = false;
  for (const ModuleConfig& mod : config.perception)
  {
    if (mod.type == "pose_rtmpose")
    {
      keypoint_source = true;
    }
    else if (mod.type == "keypoint_replay")
    {
      keypoint_source = true;
      owner_source = true; // the log carries the owner
    }
    else if (mod.type == "owner_aruco")
    {
      owner_source = true;
    }
  }
  if (!keypoint_source)
  {
    return "--teach needs a source of keypoints under pipeline.perception: pose_rtmpose (a pose model) or "
           "keypoint_replay (a recorded log)";
  }
  if (!owner_source)
  {
    return "--teach needs an owner source under pipeline.perception: owner_aruco (a worn tag), or "
           "keypoint_replay with a log that carries the owner. Only the owner may teach a gesture";
  }
  return {};
}

} // namespace tc::taught
