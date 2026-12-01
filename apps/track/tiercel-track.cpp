// Tiercel-Track: webcam / recorded-video tracking with a simulated follow controller.
//
// Two front ends share one engine:
//   GUI      (default)    - ImGui window, click-and-drag target selection
//   headless (--headless) - no window, target from --roi, JSON report on stdout
//
// Velocity commands only ever reach the built-in simulator (see SafetyGate).

#include "tiercel/config.hpp"
#include "tiercel/core.hpp"
#include "tiercel/dji_iface.hpp"
#include "tiercel/evaluation.hpp"
#include "tiercel/io.hpp"
#include "tiercel/math.hpp"
#include "tiercel/perception.hpp"
#include "tiercel/pipeline.hpp"
#include "tiercel/recording.hpp"
#include "tiercel/safety.hpp"
#include "tiercel/taught_gestures.hpp"
#include "tiercel/taught_live.hpp"
#include "tiercel/taught_overlay.hpp"
#include "tiercel/taught_schedule.hpp"

#ifdef TIERCEL_WITH_IMGUI
#include "tiercel/ui.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <set>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
// Only to read one argument as UTF-8, see utf8_argument()
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
// clang-format off
#include <windows.h>
#include <shellapi.h> // after windows.h: sorting the two would break it
// clang-format on
#endif

namespace
{

// ──────────────────────────────────────────────────────────────────────────
// Command line
// ──────────────────────────────────────────────────────────────────────────

// A limit on one metric of an active evaluation: `--gate success_auc>=0.8`
struct Gate
{
  std::string metric;
  bool at_least{true}; // >= (true) or <= (false)
  double limit{0.0};
  std::string limit_text; // as typed, for messages
};

struct Options
{
  std::string config_path;
  std::string input_override; // video file replacing pipeline.input
  std::string report_path;    // headless: also write the JSON report here
  bool headless{false};
  uint64_t max_frames{0}; // 0 = until the source ends (headless) / window closes (GUI)
  std::optional<cv::Rect> roi;
  std::string record_dir;             // write a recording of this run here
  bool record_consent{false};         // the people who may be filmed agreed to be recorded
  bool replay_events{false};          // --input is a recording: re-apply its selections and resets
  std::string eval_path;              // ground truth to score the tracker against
  std::optional<double> eval_min_auc; // fail (exit 3) when the success AUC is below this
  std::string eval_people_path;       // several people (and owner, count) to score against
  std::string eval_gestures_path;     // gesture windows to score intents against
  std::vector<Gate> gates;            // exit 3 when a metric of an active evaluation breaks one
  bool teach_given{false};            // --teach was on the command line (its name is never empty then)
  std::string teach_name;             // --teach: teach this gesture instead of tracking
  std::string taught_file;            // --taught-file, UTF-8; empty = the default place
  int teach_demos{tc::taught::kDefaultDemonstrations};
  bool teach_replace{false};      // --teach-replace: the name may already be in the file
  bool teach_option_given{false}; // any of --taught-file, --teach-demos, --teach-replace, --teach-keys
  bool teach_keys_given{false};   // --teach-keys: the keys of a person at the window, written down
  std::vector<tc::taught::ScriptedKey> teach_keys; // ... parsed
};

// Exit codes (also in --help). 0: done, and for --teach the gesture was saved. 1: usage or setup
// error (bad arguments, config, file, refused config), or the --report file could not be written
// (with --teach the gesture may have been saved all the same, and the message says so). 2: no frame
// was processed. 3: the run finished but its result fails: a score below --eval-min-auc, a broken
// --gate, or, for --teach, a gesture that was refused (nothing is written then), which includes a
// run that kept fewer demonstrations than --teach-demos asked for. A run in the window (or with
// --teach-keys) that was quit with Esc, or whose window was closed, or whose frames ended, before
// Enter saved the gesture also exits with 3, and says that teaching was quit (or ended) before
// saving and that nothing was written, not that the gesture was refused.

void print_usage(const char* prog)
{
  std::printf("Tiercel-Track %s\n"
              "Usage: %s --config <file.yml> [options]\n"
              "\n"
              "  --config <path>     pipeline configuration (required)\n"
              "  --input <path>      replay this video file or recording directory instead of\n"
              "                      pipeline.input\n"
              "  --record <dir>      save this run (video, per-frame results, selections) to <dir>\n"
              "  --record-consent    required with --record when the config looks for people:\n"
              "                      confirms that those who may be filmed agreed to it\n"
              "  --replay-events     with a recording as --input: repeat its target selections\n"
              "  --eval <file>       score the tracker against this ground truth (JSON Lines);\n"
              "                      adds an \"evaluation\" block to the report\n"
              "  --eval-min-auc <x>  with --eval and --headless: exit with code 3 if the success AUC\n"
              "                      is below x (a perfect tracker scores 0.952, not 1)\n"
              "  --eval-people <file> score all tracks against the people in this ground truth\n"
              "                      (JSON Lines: index, people[id, box], owner); adds an\n"
              "                      \"evaluation_people\" block. Use this, not --eval, with a\n"
              "                      multi-person tracker (--eval refuses one)\n"
              "  --eval-gestures <file> score the intents of the perception modules against these\n"
              "                      gesture windows (JSON Lines: start, end, gesture); adds an\n"
              "                      \"evaluation_gestures\" block\n"
              "  --gate <m><=<x> | <m>>=<x>\n"
              "                      with --headless and an evaluation: exit 3 when metric m of the\n"
              "                      evaluation breaks the limit. Repeatable. An unknown metric is a\n"
              "                      usage error. Metrics are the names in the evaluation blocks\n"
              "                      (success_auc, id_switches, missed_recall, ...)\n"
              "  --teach <name>      teach the owner's pose <name> (2 to 32 characters: a-z, 0-9, _,\n"
              "                      starting with a letter) instead of tracking. Needs an owner and a\n"
              "                      keypoint source in the config and no controller. The prompts go to\n"
              "                      standard error and a JSON report to standard output when it ends.\n"
              "                      With --headless it follows a fixed schedule counted in frame time\n"
              "                      from the first frame with the owner's keypoints: 2 s lead, then\n"
              "                      for each demonstration 3 s to get ready, 2 s hold, 2 s rest. The\n"
              "                      file is written only when the gesture is accepted and every\n"
              "                      demonstration asked for was kept: a run cut short (the frames\n"
              "                      end, --max-frames) is refused. Without --headless it opens the\n"
              "                      window, with large text on the picture, and you give the keys:\n"
              "                      T starts the next demonstration (3 s to get ready, 2 s hold, then\n"
              "                      it waits), Backspace throws away the last one (or stops the one\n"
              "                      that is running), Enter saves (only when every demonstration is\n"
              "                      kept and the verdict is ok), Esc quits and writes nothing. The\n"
              "                      window mode has not been tried on a live camera. A demonstration\n"
              "                      thrown away is still in the report, flagged \"discarded\"\n"
              "  --taught-file <path> with --teach: the taught-gestures file to add to (UTF-8; made if\n"
              "                      it is not there). Default: the per-user data folder\n"
              "  --teach-demos <n>   with --teach: how many demonstrations, 3 to 20 (default 5). One\n"
              "                      that is not usable is repeated after the others, up to 3 times;\n"
              "                      fewer than n kept in the end is a refused gesture\n"
              "  --teach-replace     with --teach: teach again a name that is in the file already\n"
              "  --teach-keys <script> TEST AID, with --teach and --headless: run the window's logic\n"
              "                      without a window, with these keys instead of a person's:\n"
              "                      \"<time>:<key>,...\", the time in seconds of frame time and the key\n"
              "                      T, Backspace, Enter or Esc, for example \"2:T,9:T,36:Enter\". A key\n"
              "                      is pressed at the first frame at or after its time. At least one\n"
              "                      key is needed. Never opens a window, and refused without\n"
              "                      --headless\n"
              "  --headless          run without a window and print a JSON report\n"
              "  --roi x,y,w,h       select this region as the target on the first frame\n"
              "  --max-frames <n>    stop after n frames\n"
              "  --report <path>     headless: also write the JSON report to this file\n"
              "  --help              show this text\n"
              "\n"
              "Exit codes: 0 done (with --teach: the gesture was saved); 1 usage or setup error, or\n"
              "            the --report file could not be written (a taught gesture may have\n"
              "            been saved: the message says); 2 no frame was processed; 3 the result\n"
              "            fails (a score or --gate, or with --teach a gesture that was refused,\n"
              "            also for fewer demonstrations than asked, or a teaching run quit or\n"
              "            ended before Enter saved it: nothing is written)\n",
              TIERCEL_VERSION, prog);
}

std::optional<cv::Rect> parse_roi(const std::string& text)
{
  // Exactly four comma-separated integers
  long v[4] = {0, 0, 0, 0};
  const char* p = text.c_str();
  for (int i = 0; i < 4; ++i)
  {
    char* end = nullptr;
    v[i] = std::strtol(p, &end, 10);
    if (end == p || v[i] < -100000 || v[i] > 100000)
    {
      return std::nullopt;
    }
    p = end;
    if (i < 3)
    {
      if (*p != ',')
      {
        return std::nullopt;
      }
      ++p;
    }
  }
  if (*p != '\0' || v[2] <= 0 || v[3] <= 0)
  {
    return std::nullopt;
  }
  return cv::Rect(static_cast<int>(v[0]), static_cast<int>(v[1]), static_cast<int>(v[2]),
                  static_cast<int>(v[3]));
}

// "metric<=x" or "metric>=x". Returns false (after printing why) for anything else.
bool parse_gate(const std::string& text, Gate& gate)
{
  const size_t op = text.find_first_of("<>");
  if (op == std::string::npos || op == 0 || op + 1 >= text.size() || text[op + 1] != '=')
  {
    spdlog::error("--gate must be <metric><=<x> or <metric>>=<x>, got '{}'", text);
    return false;
  }
  gate.metric = text.substr(0, op);
  gate.at_least = text[op] == '>';
  gate.limit_text = text.substr(op + 2);
  char* end = nullptr;
  gate.limit = std::strtod(gate.limit_text.c_str(), &end);
  if (gate.limit_text.empty() || end == gate.limit_text.c_str() || *end != '\0' || !std::isfinite(gate.limit))
  {
    spdlog::error("--gate needs a number after the comparison, got '{}'", text);
    return false;
  }
  return true;
}

// Empty when the metrics satisfy the gate, otherwise the message to print.
std::string check_gate(const Gate& gate, const std::map<std::string, double>& metrics)
{
  const auto found = metrics.find(gate.metric);
  if (found == metrics.end())
  {
    return fmt::format("gate failed: {} was not measured in this run", gate.metric);
  }
  const bool ok = gate.at_least ? found->second >= gate.limit : found->second <= gate.limit;
  if (ok)
  {
    return {};
  }
  return fmt::format("gate failed: {} = {:.4g}, required {} {}", gate.metric, found->second,
                     gate.at_least ? ">=" : "<=", gate.limit_text);
}

// Config module types that track several people at once. Single-target scoring (--eval)
// follows `tracked.front()`, which with these would be an arbitrary person.
const char* multi_person_tracker(const tc::PipelineConfig& config)
{
  for (const auto& module : config.modules)
  {
    if (module.type == "bytetrack")
    {
      return "bytetrack";
    }
  }
  return nullptr;
}

// Argument `index` of the command line as UTF-8, which the taught-gestures file functions take
// for paths. On Windows argv is in the system code page, so a user folder with a name that is not
// ASCII would arrive damaged: the argument is read again from the wide command line. Elsewhere
// argv already is UTF-8.
std::string utf8_argument(int argc, int index, const char* narrow)
{
#ifdef _WIN32
  std::string result = narrow;
  int count = 0;
  wchar_t** wide = CommandLineToArgvW(GetCommandLineW(), &count);
  if (wide != nullptr)
  {
    if (count == argc && index < count)
    {
      const int size =
          WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wide[index], -1, nullptr, 0, nullptr, nullptr);
      if (size > 1)
      {
        std::string utf8(static_cast<size_t>(size), '\0');
        WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, wide[index], -1, utf8.data(), size, nullptr,
                            nullptr);
        utf8.resize(static_cast<size_t>(size) - 1); // the terminating null
        result = std::move(utf8);
      }
    }
    LocalFree(wide);
  }
  return result;
#else
  (void)argc;
  (void)index;
  return narrow;
#endif
}

// Returns false (after printing why) when the arguments are unusable.
bool parse_args(int argc, char** argv, Options& opt, bool& show_help)
{
  show_help = false;
  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    auto value = [&](const char* name) -> const char*
    {
      if (i + 1 >= argc)
      {
        spdlog::error("{} needs a value", name);
        return nullptr;
      }
      return argv[++i];
    };

    if (arg == "--help" || arg == "-h")
    {
      show_help = true;
      return true;
    }
    else if (arg == "--headless")
    {
      opt.headless = true;
    }
    else if (arg == "--config")
    {
      const char* v = value("--config");
      if (!v)
        return false;
      opt.config_path = v;
    }
    else if (arg == "--input")
    {
      const char* v = value("--input");
      if (!v)
        return false;
      opt.input_override = v;
    }
    else if (arg == "--record")
    {
      const char* v = value("--record");
      if (!v)
        return false;
      opt.record_dir = v;
    }
    else if (arg == "--record-consent")
    {
      opt.record_consent = true;
    }
    else if (arg == "--replay-events")
    {
      opt.replay_events = true;
    }
    else if (arg == "--eval")
    {
      const char* v = value("--eval");
      if (!v)
        return false;
      opt.eval_path = v;
    }
    else if (arg == "--eval-min-auc")
    {
      const char* v = value("--eval-min-auc");
      if (!v)
        return false;
      char* end = nullptr;
      const double x = std::strtod(v, &end);
      if (end == v || *end != '\0' || !(x >= 0.0 && x <= 1.0))
      {
        spdlog::error("--eval-min-auc must be a number between 0 and 1, got '{}'", v);
        return false;
      }
      opt.eval_min_auc = x;
    }
    else if (arg == "--eval-people")
    {
      const char* v = value("--eval-people");
      if (!v)
        return false;
      opt.eval_people_path = v;
    }
    else if (arg == "--eval-gestures")
    {
      const char* v = value("--eval-gestures");
      if (!v)
        return false;
      opt.eval_gestures_path = v;
    }
    else if (arg == "--gate")
    {
      const char* v = value("--gate");
      if (!v)
        return false;
      Gate gate;
      if (!parse_gate(v, gate))
      {
        return false;
      }
      opt.gates.push_back(std::move(gate));
    }
    else if (arg == "--teach")
    {
      const char* v = value("--teach");
      if (!v)
        return false;
      if (*v == '\0')
      {
        spdlog::error("--teach needs a gesture name, got an empty one");
        return false;
      }
      opt.teach_given = true;
      opt.teach_name = v;
    }
    else if (arg == "--taught-file")
    {
      const char* v = value("--taught-file");
      if (!v)
        return false;
      if (*v == '\0')
      {
        // an empty path is not "no --taught-file": it must not fall back to the default place
        spdlog::error("--taught-file needs a path, got an empty one");
        return false;
      }
      opt.taught_file = utf8_argument(argc, i, v);
      opt.teach_option_given = true;
    }
    else if (arg == "--teach-demos")
    {
      const char* v = value("--teach-demos");
      if (!v)
        return false;
      char* end = nullptr;
      const long long n = std::strtoll(v, &end, 10);
      if (end == v || *end != '\0' || n < tc::taught::kMinDemonstrations ||
          n > tc::taught::kMaxDemonstrations)
      {
        spdlog::error("--teach-demos must be a whole number from {} to {}, got '{}'",
                      tc::taught::kMinDemonstrations, tc::taught::kMaxDemonstrations, v);
        return false;
      }
      opt.teach_demos = static_cast<int>(n);
      opt.teach_option_given = true;
    }
    else if (arg == "--teach-replace")
    {
      opt.teach_replace = true;
      opt.teach_option_given = true;
    }
    else if (arg == "--teach-keys")
    {
      const char* v = value("--teach-keys");
      if (!v)
        return false;
      try
      {
        opt.teach_keys = tc::taught::parse_key_script(v);
      }
      catch (const std::invalid_argument& e)
      {
        spdlog::error("--teach-keys: {}", e.what());
        return false;
      }
      if (opt.teach_keys.empty())
      {
        // No keys can only end unsaved, as a run that quits at once: not "no --teach-keys"
        spdlog::error(
            "--teach-keys needs at least one key, for example 2:T,9:T,36:Enter, got an empty script");
        return false;
      }
      opt.teach_keys_given = true;
      opt.teach_option_given = true;
    }
    else if (arg == "--report")
    {
      const char* v = value("--report");
      if (!v)
        return false;
      opt.report_path = v;
    }
    else if (arg == "--max-frames")
    {
      const char* v = value("--max-frames");
      if (!v)
        return false;
      char* end = nullptr;
      const long long n = std::strtoll(v, &end, 10);
      if (end == v || *end != '\0' || n <= 0)
      {
        spdlog::error("--max-frames must be a positive integer, got '{}'", v);
        return false;
      }
      opt.max_frames = static_cast<uint64_t>(n);
    }
    else if (arg == "--roi")
    {
      const char* v = value("--roi");
      if (!v)
        return false;
      opt.roi = parse_roi(v);
      if (!opt.roi)
      {
        spdlog::error("--roi must be x,y,w,h with w and h > 0, got '{}'", v);
        return false;
      }
    }
    else
    {
      spdlog::error("Unknown argument '{}'", arg);
      return false;
    }
  }

  if (opt.config_path.empty())
  {
    spdlog::error("No config file specified. Use --config <path>");
    return false;
  }
  if (!opt.teach_given && opt.teach_option_given)
  {
    spdlog::error("--taught-file, --teach-demos, --teach-replace and --teach-keys need --teach <name>");
    return false;
  }
  return true;
}

// Usage errors of --teach that need no config. Returns false after printing why.
bool check_teach_options(const Options& opt)
{
  if (!opt.teach_given)
  {
    return true;
  }
  if (opt.teach_keys_given && !opt.headless)
  {
    // The keys of a person at a window are a person's: scripted ones run only where no window opens
    spdlog::error("--teach-keys needs --headless: it runs the window's logic without a window, for tests");
    return false;
  }
  if (!opt.eval_path.empty() || !opt.eval_people_path.empty() || !opt.eval_gestures_path.empty() ||
      opt.eval_min_auc || !opt.gates.empty() || opt.replay_events)
  {
    spdlog::error("--teach cannot be combined with --eval, --eval-people, --eval-gestures, --eval-min-auc, "
                  "--gate or --replay-events: a teaching run scores nothing and tracks nothing");
    return false;
  }
  return true;
}

// ──────────────────────────────────────────────────────────────────────────
// Latency statistics
// ──────────────────────────────────────────────────────────────────────────

class LatencyStats
{
public:
  void add(double ms) { samples_.push_back(ms); }

  // Nearest-rank percentile, p in [0, 100]. 0 when empty.
  double percentile(double p) const
  {
    if (samples_.empty())
    {
      return 0.0;
    }
    std::vector<double> sorted = samples_;
    std::sort(sorted.begin(), sorted.end());
    const double rank = std::ceil(p / 100.0 * static_cast<double>(sorted.size()));
    const size_t idx = static_cast<size_t>(std::max(1.0, rank)) - 1;
    return sorted[std::min(idx, sorted.size() - 1)];
  }

  std::string json() const
  {
    return fmt::format("{{\"p50\": {:.3f}, \"p95\": {:.3f}, \"p99\": {:.3f}, \"max\": {:.3f}}}",
                       percentile(50), percentile(95), percentile(99), percentile(100));
  }

private:
  std::vector<double> samples_;
};

// ──────────────────────────────────────────────────────────────────────────
// Engine: everything except the user interface
// ──────────────────────────────────────────────────────────────────────────

struct Counters
{
  uint64_t frames{0};
  uint64_t frames_with_target{0};  // any tracked detection
  uint64_t frames_fresh_target{0}; // measured this frame
  uint64_t frames_predicted{0};    // tracker coasting
  uint64_t frames_with_pose{0};
  uint64_t commands_sent{0};
};

struct Tick
{
  tc::Frame frame;
  tc::Telemetry telemetry;
  tc::PipelineOutput out;
  tc::PerceptionOutput perception;
  tc::SafetyGate::Result gate;
  std::optional<Eigen::Vector3d> cmd_ned;
  double frame_age_ms{0.0};
};

class Engine
{
public:
  explicit Engine(const tc::PipelineConfig& config)
      : pipeline_(config), perception_(config, pipeline_.has_controller()),
        source_(tc::make_frame_source(config.input)), drone_(tc::make_mock_drone()), gate_(config.safety),
        fallback_fps_(config.input.fps > 0 ? static_cast<double>(config.input.fps) : 30.0)
  {
  }

  bool start()
  {
    if (!source_->open())
    {
      return false;
    }
    drone_->connect();
    if (gesture_truth_)
    {
      const double fps = source_->nominal_fps() > 0.0 ? source_->nominal_fps() : fallback_fps_;
      gesture_eval_.emplace(*gesture_truth_, fps);
    }
    return true;
  }

  void stop()
  {
    recorder_.close();
    perception_log_.close();
    drone_->hold();
    drone_->disconnect();
    source_->close();
  }

  // Reads and processes one frame. Returns false when no frame was available.
  bool tick(Tick& t, bool enable_key_down, bool estop_key_down, const std::optional<cv::Rect>& select_roi)
  {
    const tc::SafetyGate::State before = gate_.state();
    gate_.update(enable_key_down, estop_key_down);
    if (gate_.state() != tc::SafetyGate::State::Enabled && before == tc::SafetyGate::State::Enabled)
    {
      drone_->hold(); // control was just withdrawn: brake now, don't wait for the watchdog
    }

    if (!source_->read(t.frame))
    {
      return false;
    }

    // Advance the simulator by the time between frames
    if (have_last_frame_)
    {
      drone_->step(t.frame.timestamp_s - last_frame_time_s_);
    }
    last_frame_time_s_ = t.frame.timestamp_s;
    have_last_frame_ = true;

    t.telemetry = drone_->read_telemetry();

    if (select_roi)
    {
      recorder_.event(tc::RecordedEvent::Type::Select, *select_roi);
      if (!pipeline_.select_target(*select_roi, t.frame))
      {
        spdlog::warn("Target selection {}x{} at ({}, {}) was rejected", select_roi->width, select_roi->height,
                     select_roi->x, select_roi->y);
      }
    }

    const bool control_enabled = gate_.state() == tc::SafetyGate::State::Enabled;
    t.out = pipeline_.step(t.frame, t.telemetry, control_enabled);

    // Perception sees the tracks and adds to them; nothing it produces goes back into the
    // pipeline or to the gate below
    t.perception = perception_.update(t.frame, t.out.tracked);
    intents_seen_ += t.perception.intents.size();
    perception_log_.write(counters_.frames, t.perception);
    if (t.perception.count)
    {
      last_count_ = *t.perception.count;
    }
    if (const auto people = people_truth_.find(counters_.frames); people != people_truth_.end())
    {
      people_eval_.add(people->second, t.out.tracked, t.perception.owner_id);
    }
    if (gesture_eval_)
    {
      gesture_eval_->add(counters_.frames, t.perception.intents);
    }

    t.gate = gate_.evaluate(t.out.velocity_cmd_body, t.out.pose, t.telemetry, drone_->capabilities(),
                            source_->now_s());
    t.cmd_ned.reset();
    if (t.gate.cmd)
    {
      t.cmd_ned = tc::body_to_ned(*t.gate.cmd, t.telemetry.yaw_deg);
      if (drone_->send_velocity_cmd(*t.cmd_ned))
      {
        ++counters_.commands_sent;
      }
    }

    t.frame_age_ms = (source_->now_s() - t.frame.timestamp_s) * 1000.0;

    const tc::Detection* measured =
        (!t.out.tracked.empty() && t.out.tracked.front().validity == tc::Validity::Fresh)
            ? &t.out.tracked.front()
            : nullptr;
    if (const auto truth = ground_truth_.find(counters_.frames); truth != ground_truth_.end())
    {
      evaluator_.add(truth->second, measured);
    }
    if (recorder_.is_open())
    {
      tc::FrameRecord rec;
      rec.seq = t.frame.seq;
      rec.timestamp_s = t.frame.timestamp_s;
      rec.tracked = t.out.tracked;
      rec.pose = t.out.pose;
      rec.telemetry = t.telemetry;
      rec.cmd_ned = t.cmd_ned;
      rec.safety_state = tc::to_string(gate_.state());
      rec.detect_ms = t.out.timings.detect_ms;
      rec.total_ms = t.out.timings.total_ms();
      recorder_.write(t.frame, std::move(rec));
    }

    ++counters_.frames;
    if (!t.out.tracked.empty())
    {
      ++counters_.frames_with_target;
      ++(measured ? counters_.frames_fresh_target : counters_.frames_predicted);
    }
    if (t.out.pose)
    {
      ++counters_.frames_with_pose;
    }
    detect_ms_.add(t.out.timings.detect_ms);
    total_ms_.add(t.out.timings.total_ms());
    return true;
  }

  void reset_tracking()
  {
    recorder_.event(tc::RecordedEvent::Type::Reset);
    pipeline_.reset();
    perception_.reset();
  }

  // Starts saving the run. Call it after start() (the frame size and rate come from the
  // opened source) and before the first tick.
  bool start_recording(const std::string& dir, const std::string& config_text, bool people_consent)
  {
    tc::RecordingMeta meta;
    meta.tiercel_version = TIERCEL_VERSION;
    meta.people_consent = people_consent;
    meta.source = source_->describe();
    const cv::Size size = source_->frame_size();
    meta.width = size.width;
    meta.height = size.height;
    meta.fps = source_->nominal_fps();
    meta.config_text = config_text;
    // Checked before the recording is created, so a leftover log cannot leave a new, empty
    // recording behind
    const std::string perception_path = (std::filesystem::path(dir) / "perception.jsonl").string();
    std::error_code ec;
    if (!perception_.empty() && std::filesystem::exists(std::filesystem::symlink_status(perception_path, ec)))
    {
      spdlog::error("Cannot record to '{}': it already contains perception.jsonl", dir);
      return false;
    }
    if (!recorder_.open(dir, meta))
    {
      return false;
    }
    // Boxes, keypoints and intents per frame, next to the recording. No image data.
    return perception_.empty() || perception_log_.open(perception_path);
  }

  void set_ground_truth(std::map<uint64_t, tc::GroundTruth> truth) { ground_truth_ = std::move(truth); }
  bool has_ground_truth() const { return !ground_truth_.empty(); }
  tc::TrackingScore score() const { return evaluator_.score(); }

  // Several people. Call before start().
  void set_people_truth(tc::PeopleTruthMap truth) { people_truth_ = std::move(truth); }
  bool has_people_truth() const { return !people_truth_.empty(); }
  // The count range is the last one the perception modules reported, scored at the end
  tc::MultiTrackScore people_score() const
  {
    tc::MultiTrackEvaluator copy = people_eval_;
    if (last_count_)
    {
      copy.set_count(*last_count_);
    }
    return copy.score();
  }

  // Gestures. Call before start(): the frame rate comes from the opened source.
  void set_gesture_truth(std::vector<tc::GestureWindow> windows) { gesture_truth_ = std::move(windows); }
  bool has_gesture_truth() const { return gesture_truth_.has_value(); }
  tc::GestureScore gesture_score() const
  {
    return gesture_eval_ ? gesture_eval_->score() : tc::GestureScore();
  }

  const tc::RecordingWriter& recorder() const { return recorder_; }

  tc::Pipeline& pipeline() { return pipeline_; }
  const tc::Perception& perception() const { return perception_; }
  uint64_t intents_seen() const { return intents_seen_; }
  tc::IFrameSource& source() { return *source_; }
  tc::IDrone& drone() { return *drone_; }
  const tc::SafetyGate& gate() const { return gate_; }
  const Counters& counters() const { return counters_; }
  const LatencyStats& detect_ms() const { return detect_ms_; }
  const LatencyStats& total_ms() const { return total_ms_; }

private:
  tc::Pipeline pipeline_;
  tc::Perception perception_; // built from pipeline_.has_controller(): keep it after pipeline_
  tc::PerceptionLog perception_log_;
  uint64_t intents_seen_{0};
  std::unique_ptr<tc::IFrameSource> source_;
  std::unique_ptr<tc::IDrone> drone_;
  tc::SafetyGate gate_;
  tc::RecordingWriter recorder_;
  std::map<uint64_t, tc::GroundTruth> ground_truth_; // by frame index; empty = no scoring
  tc::TrackingEvaluator evaluator_;
  double fallback_fps_{30.0};
  tc::PeopleTruthMap people_truth_; // empty = no scoring
  tc::MultiTrackEvaluator people_eval_;
  std::optional<tc::PeopleCount> last_count_;
  std::optional<std::vector<tc::GestureWindow>> gesture_truth_;
  std::optional<tc::GestureEvaluator> gesture_eval_;
  Counters counters_;
  LatencyStats detect_ms_;
  LatencyStats total_ms_;
  bool have_last_frame_{false};
  double last_frame_time_s_{0.0};
};

std::string json_escape(const std::string& in)
{
  std::string out;
  for (char c : in)
  {
    if (c == '"' || c == '\\')
    {
      out += '\\';
      out += c;
    }
    else if (static_cast<unsigned char>(c) < 0x20)
    {
      out += ' ';
    }
    else
    {
      out += c;
    }
  }
  return out;
}

// Empty when no perception module is configured. "intents_to_control" is a constant: in
// this version no intent is connected to a control output.
std::string perception_report(const Engine& engine)
{
  if (engine.perception().empty())
  {
    return {};
  }
  std::string names;
  for (const auto& name : engine.perception().module_names())
  {
    names += (names.empty() ? "\"" : ", \"") + json_escape(name) + "\"";
  }
  return fmt::format(",\n  \"perception\": {{\"modules\": [{}], \"intents\": {}, \"intents_to_control\": 0}}",
                     names, engine.intents_seen());
}

// The score blocks of every active evaluation, each starting with ",\n"
std::string evaluation_report(const Engine& engine)
{
  std::string out;
  if (engine.has_ground_truth())
  {
    out += ",\n  \"evaluation\": " + engine.score().json();
  }
  if (engine.has_people_truth())
  {
    out += ",\n  \"evaluation_people\": " + engine.people_score().json();
  }
  if (engine.has_gesture_truth())
  {
    out += ",\n  \"evaluation_gestures\": " + engine.gesture_score().json();
  }
  return out;
}

// The metrics of every active evaluation, by name (the names --gate accepts). Names are
// unique across evaluations (checked by a unit test).
std::map<std::string, double> evaluation_metrics(const Engine& engine)
{
  std::map<std::string, double> metrics;
  if (engine.has_ground_truth())
  {
    metrics.merge(engine.score().metrics());
  }
  if (engine.has_people_truth())
  {
    metrics.merge(engine.people_score().metrics());
  }
  if (engine.has_gesture_truth())
  {
    metrics.merge(engine.gesture_score().metrics());
  }
  return metrics;
}

// Every metric name a gate may use with the evaluations these options turn on
std::set<std::string> gateable_metrics(const Options& opt)
{
  std::set<std::string> names;
  if (!opt.eval_path.empty())
  {
    names.merge(tc::TrackingScore::metric_names());
  }
  if (!opt.eval_people_path.empty())
  {
    names.merge(tc::MultiTrackScore::metric_names());
  }
  if (!opt.eval_gestures_path.empty())
  {
    names.merge(tc::GestureScore::metric_names());
  }
  return names;
}

std::string build_report(Engine& engine, double wall_s)
{
  const Counters& c = engine.counters();
  const double fps = wall_s > 0.0 ? static_cast<double>(c.frames) / wall_s : 0.0;
  return fmt::format("{{\n"
                     "  \"version\": \"{}\",\n"
                     "  \"source\": \"{}\",\n"
                     "  \"detector\": \"{}\",\n"
                     "  \"frames\": {},\n"
                     "  \"frames_with_target\": {},\n"
                     "  \"frames_fresh_target\": {},\n"
                     "  \"frames_predicted\": {},\n"
                     "  \"frames_with_pose\": {},\n"
                     "  \"commands_sent_to_simulator\": {},\n"
                     "  \"failed_reads\": {},\n"
                     "  \"wall_time_s\": {:.3f},\n"
                     "  \"throughput_fps\": {:.2f},\n"
                     "  \"detect_ms\": {},\n"
                     "  \"pipeline_ms\": {}{}{}\n"
                     "}}",
                     TIERCEL_VERSION, json_escape(engine.source().describe()),
                     engine.pipeline().detector_name(), c.frames, c.frames_with_target, c.frames_fresh_target,
                     c.frames_predicted, c.frames_with_pose, c.commands_sent, engine.source().failed_reads(),
                     wall_s, fps, engine.detect_ms().json(), engine.total_ms().json(),
                     evaluation_report(engine), perception_report(engine));
}

// ──────────────────────────────────────────────────────────────────────────
// Headless front end
// ──────────────────────────────────────────────────────────────────────────

int run_headless(Engine& engine, const Options& opt, const std::vector<tc::RecordedEvent>& events)
{
  if (opt.roi && !engine.pipeline().target_tracker())
  {
    spdlog::warn("--roi ignored: detector {} does not take a selected region",
                 engine.pipeline().detector_name());
  }
  if (!opt.roi && events.empty() && engine.pipeline().target_tracker())
  {
    spdlog::warn("No --roi given: the interactive tracker has nothing to follow");
  }

  const double start = tc::now_seconds();
  double last_frame_wall = start;
  std::optional<cv::Rect> pending_roi = opt.roi;
  size_t next_event = 0;

  while (opt.max_frames == 0 || engine.counters().frames < opt.max_frames)
  {
    // Recorded actions apply just before the frame they were recorded against
    while (next_event < events.size() && events[next_event].index <= engine.counters().frames)
    {
      const tc::RecordedEvent& e = events[next_event++];
      if (e.type == tc::RecordedEvent::Type::Reset)
      {
        engine.reset_tracking();
        pending_roi.reset();
      }
      else
      {
        pending_roi = e.roi;
      }
    }

    Tick t;
    if (engine.tick(t, false, false, pending_roi))
    {
      pending_roi.reset();
      last_frame_wall = tc::now_seconds();
      continue;
    }
    if (engine.source().at_end())
    {
      break;
    }
    // Live source without a frame: wait briefly, give up after 5 s of silence
    if (tc::now_seconds() - last_frame_wall > 5.0)
    {
      spdlog::error("No frames from {} for 5 s, giving up", engine.source().describe());
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  const std::string report = build_report(engine, tc::now_seconds() - start);
  std::printf("%s\n", report.c_str());
  // Written out now, not at process exit: in Debug builds the report was sometimes lost
  // (empty stdout, exit code 0) when it was left in the buffer until shutdown
  std::fflush(stdout);
  if (!opt.report_path.empty())
  {
    std::ofstream f(opt.report_path, std::ios::out | std::ios::trunc);
    if (!f)
    {
      spdlog::error("Cannot write report to '{}'", opt.report_path);
      return 1;
    }
    f << report << "\n";
  }

  if (engine.counters().frames == 0)
  {
    spdlog::error("No frames were processed");
    return 2;
  }
  if (engine.has_ground_truth())
  {
    const tc::TrackingScore score = engine.score();
    if (score.frames_scored == 0)
    {
      // A score of nothing must not look like a pass
      spdlog::error("None of the processed frames has ground truth in '{}': nothing was scored",
                    opt.eval_path);
      return 3;
    }
    if (opt.eval_min_auc && score.success_auc < *opt.eval_min_auc)
    {
      spdlog::error("Tracker success AUC {:.3f} is below the required {:.3f}", score.success_auc,
                    *opt.eval_min_auc);
      return 3;
    }
  }
  if (engine.has_people_truth() && engine.people_score().frames == 0)
  {
    spdlog::error("None of the processed frames has ground truth in '{}': nothing was scored",
                  opt.eval_people_path);
    return 3;
  }

  if (!opt.gates.empty())
  {
    const std::map<std::string, double> metrics = evaluation_metrics(engine);
    bool failed = false;
    for (const Gate& gate : opt.gates)
    {
      const std::string message = check_gate(gate, metrics);
      if (!message.empty())
      {
        spdlog::error("{}", message);
        failed = true;
      }
    }
    if (failed)
    {
      return 3;
    }
  }
  return 0;
}

// ──────────────────────────────────────────────────────────────────────────
// Teaching a gesture (--teach), headless
// ──────────────────────────────────────────────────────────────────────────

// What a teaching run needs before the first frame, so that a name, a file or a config that
// cannot work is refused before a model is loaded or a camera is opened
struct TeachRun
{
  tc::taught::TeachTarget target;
  tc::taught::Setup setup;
  std::unique_ptr<tc::taught::TeachSession> session;
  std::unique_ptr<tc::taught::TeachDriver> driver; // headless: the fixed schedule
  std::unique_ptr<tc::taught::LiveTeach> live;     // the window's logic: keys given by a person or a script
};

// Throws (and main prints why, exit 1) for a file that cannot be read or written, a name that is
// taken, not allowed or built in, or a file taught under another pose model or mirroring
std::unique_ptr<TeachRun> prepare_teach(const Options& opt, const tc::PipelineConfig& config)
{
  auto run = std::make_unique<TeachRun>();
  const tc::PerceptionSetup found = tc::perception_setup(config);
  run->setup.pose_model = found.pose_model;
  run->setup.input_mirrored = found.input_mirrored;
  const std::string path = opt.taught_file.empty() ? tc::taught::default_taught_path() : opt.taught_file;
  run->target = tc::taught::open_teach_target(path, opt.teach_name, opt.teach_replace, run->setup);
  // A file that cannot be written is found now, not after the 37 s of demonstrations
  tc::taught::check_teach_target_writable(path);
  run->session = std::make_unique<tc::taught::TeachSession>(opt.teach_name, run->setup, run->target.existing);
  if (opt.headless && !opt.teach_keys_given)
  {
    tc::taught::ScheduleParams schedule;
    schedule.demonstrations = opt.teach_demos;
    run->driver = std::make_unique<tc::taught::TeachDriver>(*run->session, schedule);
  }
  else
  {
    tc::taught::LiveParams live;
    live.name = opt.teach_name;
    live.demonstrations = opt.teach_demos;
    run->live = std::make_unique<tc::taught::LiveTeach>(*run->session, live);
  }
  return run;
}

// How a run with keys ended when Enter did not save the gesture. A person leaving (Esc, the window
// closed) is a quit, and the frames or the frame limit running out is an end: neither is a refusal
// of the gesture, whatever its verdict was, and the message must not say so.
enum class KeyedEnd
{
  None, // a run with the fixed schedule, or one that saved
  Quit, // Esc, or the window was closed
  Ended // the source ended, the frame limit was reached, or no frame came
};

// What a teaching run ended with, for the report and the exit code
struct TeachOutcome
{
  tc::taught::TeachSummary summary; // everything but `saved`
  tc::taught::TeachReport report;
  bool save_at_end{false}; // write the gesture now when the verdict is ok (the fixed schedule)
  bool saved{false};       // the file was written during the run (Enter)
  bool save_failed{false}; // a save during the run failed and none worked after it
  KeyedEnd end{KeyedEnd::None};
  std::string end_how; // for `end`: "quit with Esc", "the window was closed", "the source ended", ...
};

int finish_teach(Engine& engine, const Options& opt, TeachRun& teach, TeachOutcome& outcome);

// Steps the frames through the fixed schedule, prints the prompts to standard error and the report
// to standard output. The gesture is written only when the verdict is ok, which needs every
// demonstration asked for to have been kept. Exit code: 0 saved; 1 saving failed, or the --report
// file could not be written (as in a tracking run, and then too the gesture may have been saved:
// the message says whether it was); 2 no frames; 3 the gesture was refused.
int run_teach(Engine& engine, const Options& opt, TeachRun& teach)
{
  double last_frame_wall = tc::now_seconds();
  std::string stopped; // why the frames ended before the schedule did
  while (!teach.driver->done() && (opt.max_frames == 0 || engine.counters().frames < opt.max_frames))
  {
    Tick t;
    if (engine.tick(t, false, false, std::nullopt))
    {
      last_frame_wall = tc::now_seconds();
      for (const std::string& line : teach.driver->update(t.frame.timestamp_s, t.perception))
      {
        std::fprintf(stderr, "%s\n", line.c_str());
      }
      continue;
    }
    if (engine.source().at_end())
    {
      stopped = "the source ended";
      break;
    }
    if (tc::now_seconds() - last_frame_wall > 5.0)
    {
      spdlog::error("No frames from {} for 5 s, giving up", engine.source().describe());
      stopped = "no frame came for 5 s";
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!teach.driver->done() && stopped.empty())
  {
    stopped = "--max-frames was reached"; // the only other way out of the loop
  }

  TeachOutcome outcome;
  tc::taught::TeachSummary& summary = outcome.summary;
  summary.name = opt.teach_name;
  summary.file = teach.target.path;
  summary.wanted = opt.teach_demos;
  summary.kept = teach.session->kept_demonstrations();
  summary.attempts = teach.driver->attempts();
  summary.note = teach.driver->note();
  summary.demonstrations = teach.driver->measurements();
  // A run that was cut short, or whose extra demonstrations ran out, has fewer demonstrations than
  // were asked for: that is refused, not saved
  tc::taught::TeachReport& report = outcome.report;
  report = tc::taught::require_all_demonstrations(teach.session->report(), summary.kept, summary.wanted);
  if (!teach.driver->done())
  {
    // Also when every demonstration was kept and only the last rest is missing: a run that
    // stops before its schedule is refused, so that one rule covers every early end
    if (report.ok)
    {
      report.ok = false;
      report.refusals.push_back("the schedule did not finish");
    }
    const bool owner_seen = teach.driver->phase() != tc::taught::SchedulePhase::WaitingForOwner;
    summary.note +=
        std::string(summary.note.empty() ? "" : "; ") +
        (owner_seen ? "the schedule did not finish" : "the owner's keypoints were not seen on any frame") +
        " (" + stopped + ")";
  }
  outcome.save_at_end = true;
  return finish_teach(engine, opt, teach, outcome);
}

int finish_teach(Engine& engine, const Options& opt, TeachRun& teach, TeachOutcome& outcome)
{
  tc::taught::TeachSummary& summary = outcome.summary;
  const tc::taught::TeachReport& report = outcome.report;
  summary.saved = outcome.saved;
  bool save_failed = outcome.save_failed;
  if (outcome.save_at_end && report.ok && report.gesture && engine.counters().frames > 0)
  {
    try
    {
      tc::taught::save_teach_target(teach.target, *report.gesture);
      summary.saved = true;
    }
    catch (const std::exception& e)
    {
      spdlog::error("{}", e.what());
      summary.note += std::string(summary.note.empty() ? "" : "; ") + "the file was not written";
      save_failed = true;
    }
  }

  std::string teach_json;
  for (const char c : tc::taught::teach_report_json(summary, report))
  {
    teach_json += c;
    if (c == '\n')
    {
      teach_json += "  "; // inside the object below
    }
  }
  const std::string text = fmt::format(
      "{{\n  \"version\": \"{}\",\n  \"source\": \"{}\",\n  \"frames\": {},\n  \"teach\": {}\n}}",
      TIERCEL_VERSION, json_escape(engine.source().describe()), engine.counters().frames, teach_json);
  std::printf("%s\n", text.c_str());
  std::fflush(stdout);
  bool report_failed = false;
  if (!opt.report_path.empty())
  {
    std::ofstream f(opt.report_path, std::ios::out | std::ios::trunc);
    if (!f)
    {
      spdlog::error("Cannot write report to '{}'", opt.report_path);
      report_failed = true;
    }
    else
    {
      f << text << "\n";
    }
  }

  for (const std::string& line : report.refusals)
  {
    spdlog::error("{}", line);
  }
  for (const std::string& line : report.warnings)
  {
    spdlog::warn("{}", line);
  }
  if (!summary.note.empty())
  {
    spdlog::warn("{}", summary.note);
  }
  if (report_failed)
  {
    // Before any other verdict, as in a tracking run. The gesture is a different matter from the
    // report: say whether it was saved.
    if (summary.saved)
    {
      spdlog::error("Gesture '{}' was saved to {}, but the report could not be written to '{}'",
                    opt.teach_name, summary.file, opt.report_path);
    }
    return 1;
  }
  if (engine.counters().frames == 0)
  {
    spdlog::error("No frames were processed");
    return 2;
  }
  if (save_failed)
  {
    return 1;
  }
  if (outcome.end != KeyedEnd::None && !summary.saved)
  {
    // The person left, or the frames ran out, before Enter: that is not the gesture being refused,
    // and it is said as what it was. The refusals above, if any, are the verdict of what was done.
    spdlog::error("Teaching of '{}' {} before saving; nothing was written{}", opt.teach_name,
                  outcome.end == KeyedEnd::Quit ? "was quit" : "ended",
                  report.ok ? " (the gesture was accepted but not saved)" : "");
    return 3;
  }
  if (!report.ok)
  {
    spdlog::error("Gesture '{}' was refused and nothing was written", opt.teach_name);
    return 3;
  }
  if (!summary.saved)
  {
    // Accepted, but not saved: the fixed schedule always saves an accepted gesture, so this is
    // a run that never got to write it
    spdlog::error("Gesture '{}' was accepted but not saved: nothing was written", opt.teach_name);
    return 3;
  }
  spdlog::info("Gesture '{}' saved to {}", opt.teach_name, summary.file);
  return 0;
}

// ──────────────────────────────────────────────────────────────────────────
// Teaching with keys (--teach without --headless, or with --teach-keys): the logic is
// tc::taught::LiveTeach, which has no window; the window front end and the scripted one below
// give it frames and keys and do what it says
// ──────────────────────────────────────────────────────────────────────────

void print_log(tc::taught::LiveTeach& live)
{
  for (const std::string& line : live.take_log())
  {
    std::fprintf(stderr, "%s\n", line.c_str());
  }
}

// Writes the gesture that Enter asked for and tells the logic how it went. Enter is only passed on
// by the logic when the verdict is ok and every demonstration asked for is kept.
void save_from_keys(TeachRun& teach, TeachOutcome& outcome)
{
  tc::taught::LiveTeach& live = *teach.live;
  const tc::taught::TeachReport report = live.report();
  if (!report.ok || !report.gesture)
  {
    live.save_failed("the verdict is not ok");
    return;
  }
  try
  {
    tc::taught::save_teach_target(teach.target, *report.gesture);
    outcome.saved = true;
    outcome.save_failed = false;
    live.saved();
  }
  catch (const std::exception& e)
  {
    spdlog::error("{}", e.what());
    outcome.save_failed = true;
    live.save_failed(e.what());
  }
}

// One key. False when the run is over: Esc, or the gesture was saved.
bool apply_key(TeachRun& teach, TeachOutcome& outcome, tc::taught::TeachKey key)
{
  switch (teach.live->press(key))
  {
    case tc::taught::TeachAction::Save:
      save_from_keys(teach, outcome);
      return !outcome.saved;
    case tc::taught::TeachAction::Quit:
      return false;
    case tc::taught::TeachAction::None:
      break;
  }
  return true;
}

// Ends a keyed run: the report from what the logic knows, and the common end of every teaching run.
// Nothing is written here: only Enter saves. `extra` is what else the note should say.
int finish_keyed_teach(Engine& engine, const Options& opt, TeachRun& teach, TeachOutcome& outcome,
                       std::string extra)
{
  const tc::taught::LiveTeach& live = *teach.live;
  tc::taught::TeachSummary& summary = outcome.summary;
  summary.name = opt.teach_name;
  summary.file = teach.target.path;
  summary.wanted = opt.teach_demos;
  const tc::taught::TeachView view = live.view();
  summary.kept = view.kept;
  summary.attempts = view.attempts;
  summary.demonstrations = live.measurements();
  outcome.report = live.report();

  // The note says how the run ended, in the words of the message: a run that was quit is not
  // a gesture that was refused
  const auto add = [&](const std::string& text)
  { summary.note += (summary.note.empty() ? "" : "; ") + text; };
  if (!outcome.saved && outcome.end != KeyedEnd::None)
  {
    add(std::string(outcome.end == KeyedEnd::Quit ? "teaching was quit" : "teaching ended") +
        " before saving; nothing was written (" + outcome.end_how + ")");
    if (outcome.report.ok)
    {
      add("the gesture would have been accepted");
    }
  }
  if (!extra.empty())
  {
    add(extra);
  }
  if (outcome.save_failed)
  {
    add("the file was not written");
  }
  return finish_teach(engine, opt, teach, outcome);
}

// The window's logic without a window: the keys come from --teach-keys, each pressed at the first
// frame at or after its time. A test aid; it never opens a window.
int run_teach_scripted(Engine& engine, const Options& opt, TeachRun& teach)
{
  TeachOutcome outcome;
  tc::taught::LiveTeach& live = *teach.live;
  size_t next_key = 0;
  bool over = false;
  std::string stopped;
  double last_frame_wall = tc::now_seconds();
  while (!over && (opt.max_frames == 0 || engine.counters().frames < opt.max_frames))
  {
    Tick t;
    if (engine.tick(t, false, false, std::nullopt))
    {
      last_frame_wall = tc::now_seconds();
      live.frame(t.frame.timestamp_s, t.perception);
      while (!over && next_key < opt.teach_keys.size() && opt.teach_keys[next_key].t_s <= t.frame.timestamp_s)
      {
        over = !apply_key(teach, outcome, opt.teach_keys[next_key++].key);
      }
      print_log(live);
      continue;
    }
    if (engine.source().at_end())
    {
      stopped = "the source ended";
      break;
    }
    if (tc::now_seconds() - last_frame_wall > 5.0)
    {
      spdlog::error("No frames from {} for 5 s, giving up", engine.source().describe());
      stopped = "no frame came for 5 s";
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  print_log(live);

  if (!outcome.saved)
  {
    if (over)
    {
      outcome.end = KeyedEnd::Quit;
      outcome.end_how = "quit with Esc";
    }
    else
    {
      outcome.end = KeyedEnd::Ended;
      outcome.end_how = stopped.empty() ? std::string("--max-frames was reached") : stopped;
    }
  }
  std::string note;
  if (next_key < opt.teach_keys.size())
  {
    note = std::to_string(opt.teach_keys.size() - next_key) + " of " + std::to_string(opt.teach_keys.size()) +
           " scripted keys were never pressed";
  }
  return finish_keyed_teach(engine, opt, teach, outcome, note);
}

#ifdef TIERCEL_WITH_IMGUI

// The window: the camera picture with the teaching overlay on it, and the keys T, Backspace,
// Enter and Esc. Not tried on a live camera by anyone yet.
int run_teach_gui(Engine& engine, const Options& opt, const tc::PipelineConfig& config, TeachRun& teach)
{
  cv::Size view = engine.source().frame_size();
  if (view.width <= 0 || view.height <= 0)
  {
    view = cv::Size(config.input.width, config.input.height);
  }
  tc::HUDConfig hud_config;
  tc::HUD hud(hud_config);
  if (!hud.init(view.width + 40, view.height + 90, "Tiercel-Track: teaching a gesture [no aircraft]"))
  {
    spdlog::error("Failed to initialize HUD");
    return 1;
  }
  spdlog::info("Teaching '{}'. Keys: T = start the next demonstration, Backspace = throw away the last one, "
               "Enter = save (when the verdict is ok), ESC = quit without saving",
               opt.teach_name);

  tc::taught::LiveTeach& live = *teach.live;
  TeachOutcome outcome;
  Tick t;
  bool have_tick = false;
  bool source_ended = false;
  bool quit = false;
  bool pressed_esc = false;
  int consecutive_failures = 0;
  const double wall_start = tc::now_seconds();
  double saved_at = 0.0; // wall time of the save, to leave "SAVED" on the screen for a moment

  while (!hud.should_close())
  {
    hud.begin_frame();

    // The keys of this iteration. They are read before the wait for a frame, which can take a
    // while at the frame rate of the pose model, and acted on after it, so that a key sees the
    // newest frame.
    const bool key_quit = ImGui::IsKeyPressed(ImGuiKey_Escape, false);
    const bool key_discard = ImGui::IsKeyPressed(ImGuiKey_Backspace, false);
    const bool key_start = ImGui::IsKeyPressed(ImGuiKey_T, false);
    const bool key_save =
        ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false);

    if (!source_ended && (opt.max_frames == 0 || engine.counters().frames < opt.max_frames))
    {
      // Recorded sources are paced to their own frame rate
      if (!engine.source().is_live() && have_tick)
      {
        const double due = wall_start + t.frame.timestamp_s + 1.0 / engine.source().nominal_fps();
        const double wait = due - tc::now_seconds();
        if (wait > 0.0)
        {
          std::this_thread::sleep_for(std::chrono::duration<double>(std::min(wait, 0.1)));
        }
      }
      Tick next;
      if (engine.tick(next, false, false, std::nullopt))
      {
        t = std::move(next);
        have_tick = true;
        consecutive_failures = 0;
        live.frame(t.frame.timestamp_s, t.perception);
      }
      else if (engine.source().at_end())
      {
        source_ended = true;
        spdlog::info("End of {}", engine.source().describe());
      }
      else
      {
        ++consecutive_failures;
      }
    }
    else if (opt.max_frames != 0 && engine.counters().frames >= opt.max_frames)
    {
      quit = true; // the frame limit; Esc sets it below, with `pressed_esc`
    }

    // Esc first, so that it can never be overtaken by a save pressed in the same moment
    if (key_quit)
    {
      quit = true;
      pressed_esc = true;
    }
    // Once the source has ended only Esc is left: a run that ends before Enter saves nothing, as
    // in a scripted run, even though the window stays open to show what happened
    const bool keys_open = !quit && !source_ended;
    if (keys_open && key_discard)
    {
      apply_key(teach, outcome, tc::taught::TeachKey::Discard);
    }
    if (keys_open && key_start)
    {
      apply_key(teach, outcome, tc::taught::TeachKey::Start);
    }
    if (keys_open && key_save && !apply_key(teach, outcome, tc::taught::TeachKey::Save) && outcome.saved &&
        saved_at == 0.0)
    {
      saved_at = tc::now_seconds();
    }
    print_log(live);
    if (quit || (saved_at != 0.0 && tc::now_seconds() - saved_at > 1.5))
    {
      break;
    }

    // The picture with the overlay on it; the frame the tracker saw is never drawn on
    tc::Frame shown;
    shown.seq = t.frame.seq;
    shown.timestamp_s = t.frame.timestamp_s;
    shown.img =
        have_tick ? t.frame.img.clone() : cv::Mat(view.height, view.width, CV_8UC3, cv::Scalar(30, 30, 30));
    tc::taught::draw_teach_overlay(shown.img, live.view());

    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
    ImGui::SetNextWindowSize(
        ImVec2(static_cast<float>(shown.img.cols) + 20.0f, static_cast<float>(shown.img.rows) + 70.0f),
        ImGuiCond_Always);
    ImGui::Begin("Camera Feed", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    hud.render_frame(shown);
    if (consecutive_failures > 0)
    {
      ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "NO FRAMES from %s (%d failed reads)",
                         engine.source().describe().c_str(), consecutive_failures);
    }
    else if (source_ended)
    {
      ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "End of %s: nothing more can be saved, Esc to quit",
                         engine.source().describe().c_str());
    }
    ImGui::End();
    hud.end_frame();
  }
  hud.shutdown();
  print_log(live);

  std::string note;
  if (!outcome.saved)
  {
    if (pressed_esc)
    {
      outcome.end = KeyedEnd::Quit;
      outcome.end_how = "quit with Esc";
    }
    else if (quit)
    {
      // `quit` without Esc is only the frame limit
      outcome.end = KeyedEnd::Ended;
      outcome.end_how = "--max-frames was reached";
    }
    else
    {
      outcome.end = KeyedEnd::Quit;
      outcome.end_how = "the window was closed";
      if (source_ended)
      {
        note = "the source had ended";
      }
    }
  }
  return finish_keyed_teach(engine, opt, teach, outcome, note);
}

#endif // TIERCEL_WITH_IMGUI

// ──────────────────────────────────────────────────────────────────────────
// GUI front end
// ──────────────────────────────────────────────────────────────────────────

#ifdef TIERCEL_WITH_IMGUI

struct MouseSelection
{
  bool is_selecting{false};
  cv::Point start_point;
  cv::Point end_point;
};

cv::Scalar color_for(tc::Validity v)
{
  return v == tc::Validity::Fresh ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255);
}

void draw_overlays(cv::Mat& img, const std::vector<tc::Detection>& tracked, const MouseSelection& mouse)
{
  for (const auto& det : tracked)
  {
    const cv::Scalar color = color_for(det.validity);
    const int thickness = det.score > 0.7f ? 3 : (det.score > 0.4f ? 2 : 1);
    cv::rectangle(img, det.bbox, color, thickness);

    const int cx = static_cast<int>(det.centroid.x);
    const int cy = static_cast<int>(det.centroid.y);
    cv::line(img, cv::Point(cx - 20, cy), cv::Point(cx + 20, cy), color, 2);
    cv::line(img, cv::Point(cx, cy - 20), cv::Point(cx, cy + 20), color, 2);

    char label[64];
    std::snprintf(label, sizeof(label), "ID:%d %.0f%% %s", det.id, det.score * 100.0f,
                  tc::to_string(det.validity));
    int baseline = 0;
    const cv::Size text = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
    const cv::Point pos(det.bbox.x, det.bbox.y - 12);
    cv::rectangle(img, cv::Point(pos.x - 2, pos.y - text.height - 4),
                  cv::Point(pos.x + text.width + 2, pos.y + 4), cv::Scalar(0, 0, 0), -1);
    cv::putText(img, label, pos, cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
  }

  if (mouse.is_selecting)
  {
    cv::rectangle(img, mouse.start_point, mouse.end_point, cv::Scalar(0, 255, 0), 2);
  }
}

int run_gui(Engine& engine, const Options& opt, const tc::PipelineConfig& config)
{
  cv::Size view = engine.source().frame_size();
  if (view.width <= 0 || view.height <= 0)
  {
    view = cv::Size(config.input.width, config.input.height);
  }

  const float side_w = 370.0f;
  tc::HUDConfig hud_config;
  tc::HUD hud(hud_config);
  if (!hud.init(view.width + 40 + static_cast<int>(side_w), view.height + 230, "Tiercel-Track [SIMULATION]"))
  {
    spdlog::error("Failed to initialize HUD");
    return 1;
  }

  spdlog::info("Controls: drag on the image = select target, R = reset tracking, "
               "F = {} simulated control, SPACE = e-stop, ESC = exit",
               engine.gate().hold_to_enable() ? "hold to enable" : "toggle");

  MouseSelection mouse;
  std::optional<cv::Rect> pending_roi = opt.roi;
  bool prev_reset_down = false;
  int consecutive_failures = 0;

  double fps = 0.0;
  int fps_frames = 0;
  double fps_window_start = tc::now_seconds();
  const double wall_start = tc::now_seconds();

  Tick t; // last successfully processed frame (kept for display)
  bool have_tick = false;
  bool finished = false; // recorded source reached its end

  while (!hud.should_close())
  {
    hud.begin_frame();

    if (hud.is_key_down(GLFW_KEY_ESCAPE))
    {
      break;
    }
    const bool reset_down = hud.is_key_down(GLFW_KEY_R);
    if (reset_down && !prev_reset_down)
    {
      engine.reset_tracking();
      mouse = MouseSelection();
      spdlog::info("Tracking reset");
    }
    prev_reset_down = reset_down;

    if (!finished && (opt.max_frames == 0 || engine.counters().frames < opt.max_frames))
    {
      // Recorded sources are paced to their own frame rate
      if (!engine.source().is_live() && have_tick)
      {
        const double due = wall_start + t.frame.timestamp_s + 1.0 / engine.source().nominal_fps();
        const double wait = due - tc::now_seconds();
        if (wait > 0.0)
        {
          std::this_thread::sleep_for(std::chrono::duration<double>(std::min(wait, 0.1)));
        }
      }

      Tick next;
      if (engine.tick(next, hud.is_key_down(GLFW_KEY_F), hud.is_key_down(GLFW_KEY_SPACE), pending_roi))
      {
        pending_roi.reset();
        t = std::move(next);
        have_tick = true;
        consecutive_failures = 0;
        ++fps_frames;
      }
      else if (engine.source().at_end())
      {
        finished = true;
        spdlog::info("End of {}", engine.source().describe());
      }
      else
      {
        ++consecutive_failures;
      }
    }
    else if (opt.max_frames != 0 && engine.counters().frames >= opt.max_frames)
    {
      break;
    }

    const double now = tc::now_seconds();
    if (now - fps_window_start >= 1.0)
    {
      fps = fps_frames / (now - fps_window_start);
      fps_frames = 0;
      fps_window_start = now;
    }

    // ── Camera feed ──
    const float img_w = static_cast<float>(have_tick ? t.frame.img.cols : view.width);
    const float img_h = static_cast<float>(have_tick ? t.frame.img.rows : view.height);
    const float right_x = img_w + 30.0f;

    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(img_w + 20.0f, img_h + 90.0f), ImGuiCond_Always);
    ImGui::Begin("Camera Feed", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);

    const ImVec2 img_pos = ImGui::GetCursorScreenPos();
    if (have_tick)
    {
      tc::Frame shown;
      shown.seq = t.frame.seq;
      shown.timestamp_s = t.frame.timestamp_s;
      shown.img = t.frame.img.clone(); // overlays never touch the frame the tracker saw
      draw_overlays(shown.img, t.out.tracked, mouse);
      hud.render_frame(shown);
    }

    const bool selectable = engine.pipeline().target_tracker() != nullptr;
    if (selectable && have_tick && ImGui::IsWindowHovered())
    {
      const ImVec2 m = ImGui::GetMousePos();
      const cv::Point p(static_cast<int>(m.x - img_pos.x), static_cast<int>(m.y - img_pos.y));
      if (ImGui::IsMouseClicked(0))
      {
        mouse.start_point = p;
        mouse.end_point = p;
        mouse.is_selecting = true;
      }
      else if (mouse.is_selecting && ImGui::IsMouseDown(0))
      {
        mouse.end_point = p;
      }
    }
    if (mouse.is_selecting && ImGui::IsMouseReleased(0))
    {
      mouse.is_selecting = false;
      const cv::Rect roi(std::min(mouse.start_point.x, mouse.end_point.x),
                         std::min(mouse.start_point.y, mouse.end_point.y),
                         std::abs(mouse.end_point.x - mouse.start_point.x),
                         std::abs(mouse.end_point.y - mouse.start_point.y));
      if (roi.area() > 0)
      {
        pending_roi = roi;
      }
    }

    if (finished)
    {
      ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "End of recording");
    }
    else if (consecutive_failures > 0)
    {
      ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "NO FRAMES from %s (%d failed reads)",
                         engine.source().describe().c_str(), consecutive_failures);
    }
    else if (!selectable)
    {
      ImGui::Text("Detector: %s (automatic)", engine.pipeline().detector_name());
    }
    else if (engine.pipeline().target_tracker()->is_tracking())
    {
      ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "Tracking active (%s) - R to reset",
                         engine.pipeline().detector_name());
    }
    else
    {
      ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "Click and drag to select target");
    }
    ImGui::End();

    // ── Performance ──
    ImGui::SetNextWindowPos(ImVec2(right_x, 10.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(side_w, 150.0f), ImGuiCond_Always);
    ImGui::Begin("Performance", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "FPS: %.1f", fps);
    ImGui::Text("Source: %s", engine.source().describe().c_str());
    if (have_tick)
    {
      ImGui::Text("Frame %llu, age %.1f ms", static_cast<unsigned long long>(t.frame.seq), t.frame_age_ms);
      ImGui::Text("Detect %.2f  Track %.2f ms", t.out.timings.detect_ms, t.out.timings.track_ms);
      ImGui::Text("Estimate %.2f  Control %.2f ms", t.out.timings.estimate_ms, t.out.timings.control_ms);
    }
    ImGui::Text("Failed reads: %llu", static_cast<unsigned long long>(engine.source().failed_reads()));
    ImGui::End();

    // ── Safety ──
    const tc::SafetyGate::State state = engine.gate().state();
    ImGui::SetNextWindowPos(ImVec2(right_x, 170.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(side_w, 110.0f), ImGuiCond_Always);
    ImGui::Begin("Safety", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "SIMULATION ONLY - no aircraft");
    const ImVec4 state_color = state == tc::SafetyGate::State::Enabled ? ImVec4(0.0f, 1.0f, 0.0f, 1.0f)
                                                                       : ImVec4(1.0f, 0.0f, 0.0f, 1.0f);
    ImGui::TextColored(state_color, "CONTROL: %s", tc::to_string(state));
    ImGui::TextUnformatted(engine.gate().hold_to_enable() ? "Hold F to enable, SPACE = e-stop"
                                                          : "Press F to toggle, SPACE = e-stop");
    if (have_tick && t.gate.reason[0] != '\0')
    {
      ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), "No command: %s", t.gate.reason);
    }
    ImGui::End();

    // ── Telemetry ──
    ImGui::SetNextWindowPos(ImVec2(right_x, 290.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(side_w, 230.0f), ImGuiCond_Always);
    ImGui::Begin("Telemetry (simulated)", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    if (have_tick)
    {
      const tc::Telemetry& tel = t.telemetry;
      ImGui::Text("State:     %s%s", tc::to_string(tel.validity), tel.simulated ? " (sim)" : "");
      ImGui::Text("Altitude:  %.2f m", tel.altitude_m);
      ImGui::Text("Speed:     %.2f m/s", tel.speed_mps);
      ImGui::Text("Yaw:       %.1f deg", tel.yaw_deg);
      ImGui::Separator();
      ImGui::Text("Position NED: %6.2f %6.2f %6.2f m", tel.position_m.x(), tel.position_m.y(),
                  tel.position_m.z());
      ImGui::Text("Velocity NED: %6.2f %6.2f %6.2f m/s", tel.velocity_mps.x(), tel.velocity_mps.y(),
                  tel.velocity_mps.z());
      ImGui::Separator();
      ImGui::Text("Geofence: %s", engine.gate().geofence_ok(tel) ? "inside" : "OUTSIDE");
    }
    ImGui::End();

    // ── Tracking pipeline ──
    ImGui::SetNextWindowPos(ImVec2(right_x, 530.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(side_w, 260.0f), ImGuiCond_Always);
    ImGui::Begin("Tracking Pipeline", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    if (have_tick)
    {
      ImGui::Text("Detections: %zu  Tracked: %zu", t.out.detections.size(), t.out.tracked.size());
      if (!t.out.tracked.empty())
      {
        const tc::Detection& d = t.out.tracked.front();
        ImGui::Text("Target: %s, confidence %.0f%%", tc::to_string(d.validity), d.score * 100.0f);
      }
      else
      {
        ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), "No target");
      }

      ImGui::Separator();
      if (t.out.pose)
      {
        const tc::Pose3D& pose = *t.out.pose;
        ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f),
                           "Target (camera frame, %s):", tc::to_string(pose.validity));
        ImGui::Text("  X: %7.2f m (right)", pose.position_m.x());
        ImGui::Text("  Y: %7.2f m (down)", pose.position_m.y());
        ImGui::Text("  Z: %7.2f m (forward)", pose.position_m.z());
        ImGui::Text("  Range: %.2f m", pose.position_m.norm());
      }
      else if (!engine.pipeline().has_estimator())
      {
        ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), "No estimator configured");
      }
      else
      {
        ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), "No position estimate");
      }

      ImGui::Separator();
      if (t.gate.cmd)
      {
        const Eigen::Vector3d& cmd = *t.gate.cmd;
        ImGui::TextColored(ImVec4(0.0f, 1.0f, 1.0f, 1.0f), "Simulated velocity command (body):");
        ImGui::Text("  fwd %5.2f  right %5.2f  down %5.2f m/s", cmd.x(), cmd.y(), cmd.z());
        ImGui::Text("  |v| = %.2f m/s", cmd.norm());
      }
      else
      {
        ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), "No command");
      }
    }
    ImGui::End();

    // ── Controls help ──
    ImGui::SetNextWindowPos(ImVec2(10.0f, img_h + 110.0f), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(img_w + 20.0f, 100.0f), ImGuiCond_Always);
    ImGui::Begin("Controls", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    ImGui::Columns(2, nullptr, false);
    ImGui::Text("Drag on image");
    ImGui::NextColumn();
    ImGui::Text("Select target");
    ImGui::NextColumn();
    ImGui::Text("R");
    ImGui::NextColumn();
    ImGui::Text("Reset tracking");
    ImGui::NextColumn();
    ImGui::Text("F / SPACE");
    ImGui::NextColumn();
    ImGui::Text("Enable simulated control / e-stop");
    ImGui::NextColumn();
    ImGui::Text("ESC");
    ImGui::NextColumn();
    ImGui::Text("Exit");
    ImGui::NextColumn();
    ImGui::Columns(1);
    ImGui::End();

    hud.end_frame();
  }

  hud.shutdown();
  return 0;
}

#endif // TIERCEL_WITH_IMGUI

} // namespace

// True when the config has a person detector or any perception module (pose, owner lock,
// people count, gestures all work on people).
bool config_looks_for_people(const tc::PipelineConfig& config)
{
  if (!config.perception.empty())
  {
    return true;
  }
  for (const auto& mod : config.modules)
  {
    if (mod.type == "person_yolox")
    {
      return true;
    }
  }
  return false;
}

int main(int argc, char** argv)
{
  // Logs go to stderr so that stdout carries only the headless JSON report
  spdlog::set_default_logger(spdlog::stderr_color_mt("tiercel"));
  spdlog::set_level(spdlog::level::info);

  Options opt;
  bool show_help = false;
  if (!parse_args(argc, argv, opt, show_help))
  {
    print_usage(argv[0]);
    return 1;
  }
  if (show_help)
  {
    print_usage(argv[0]);
    return 0;
  }

  spdlog::info("Tiercel-Track v{}", TIERCEL_VERSION);

  int exit_code = 1;
  try
  {
    if (!check_teach_options(opt))
    {
      return 1;
    }
    tc::PipelineConfig config = tc::load_config(opt.config_path);
    if (!opt.input_override.empty())
    {
      config.input.type = "file";
      config.input.path = opt.input_override;
    }

    if (opt.eval_min_auc && (opt.eval_path.empty() || !opt.headless))
    {
      spdlog::error("--eval-min-auc needs --eval <file> and --headless");
      return 1;
    }

    if (!opt.gates.empty())
    {
      if (!opt.headless)
      {
        spdlog::error("--gate needs --headless");
        return 1;
      }
      const std::set<std::string> known = gateable_metrics(opt);
      if (known.empty())
      {
        spdlog::error("--gate needs --eval, --eval-people or --eval-gestures");
        return 1;
      }
      for (const Gate& gate : opt.gates)
      {
        if (known.count(gate.metric) == 0)
        {
          std::string names;
          for (const std::string& name : known)
          {
            names += (names.empty() ? "" : ", ") + name;
          }
          spdlog::error("--gate: unknown metric '{}'. Known metrics: {}", gate.metric, names);
          return 1;
        }
      }
    }

    if (!opt.eval_path.empty())
    {
      if (const char* tracker = multi_person_tracker(config))
      {
        spdlog::error("--eval scores one target, but this config has the multi-person tracker '{}': it would "
                      "score an arbitrary person. Use --eval-people instead",
                      tracker);
        return 1;
      }
    }

    std::vector<tc::RecordedEvent> events;
    if (opt.replay_events)
    {
      if (!opt.headless || !tc::is_recording_dir(config.input.path))
      {
        spdlog::error("--replay-events needs --headless and a recording directory as --input");
        return 1;
      }
      events = tc::load_recording(config.input.path).events;
    }

    // Teaching reads the owner's keypoints and nothing else: a config that could command an
    // aircraft, that has no owner or no keypoints, a name that cannot be taught and a file that
    // cannot be added to are all refused here, before anything is loaded
    std::unique_ptr<TeachRun> teach;
    if (opt.teach_given)
    {
      if (const std::string problem = tc::taught::teach_config_problem(config); !problem.empty())
      {
        spdlog::error("{}", problem);
        return 1;
      }
      teach = prepare_teach(opt, config);
    }

    Engine engine(config);
    if (teach && engine.pipeline().has_controller())
    {
      spdlog::error("--teach cannot run with a controller in the pipeline");
      return 1;
    }
    if (!opt.eval_path.empty())
    {
      engine.set_ground_truth(tc::load_ground_truth(opt.eval_path));
    }
    if (!opt.eval_people_path.empty())
    {
      engine.set_people_truth(tc::load_people_truth(opt.eval_people_path));
    }
    if (!opt.eval_gestures_path.empty())
    {
      engine.set_gesture_truth(tc::load_gesture_truth(opt.eval_gestures_path));
    }
    // A config that looks for people records people. Saving that video is the user's
    // decision to state, not a default.
    if (!opt.record_dir.empty() && !opt.record_consent && config_looks_for_people(config))
    {
      spdlog::error("--record with a config that detects or analyses people needs --record-consent: "
                    "the recording keeps the full video of everyone in view");
      return 1;
    }
    if (!engine.start())
    {
      return 1;
    }
    if (!opt.record_dir.empty())
    {
      std::ifstream config_file(opt.config_path);
      std::stringstream config_text;
      config_text << config_file.rdbuf();
      if (!engine.start_recording(opt.record_dir, config_text.str(),
                                  opt.record_consent && config_looks_for_people(config)))
      {
        engine.stop();
        return 1;
      }
    }

    if (opt.headless)
    {
      // Teaching headless is the fixed schedule, or the window's logic with scripted keys
      if (teach && teach->live)
      {
        exit_code = run_teach_scripted(engine, opt, *teach);
      }
      else
      {
        exit_code = teach ? run_teach(engine, opt, *teach) : run_headless(engine, opt, events);
      }
    }
    else
    {
#ifdef TIERCEL_WITH_IMGUI
      exit_code = teach ? run_teach_gui(engine, opt, config, *teach) : run_gui(engine, opt, config);
#else
      spdlog::error("This build has no GUI (TIERCEL_WITH_IMGUI=OFF). Use --headless.");
      exit_code = 1;
#endif
    }

    engine.stop();
  }
  catch (const std::exception& e)
  {
    spdlog::error("{}", e.what());
    return 1;
  }

  return exit_code;
}
