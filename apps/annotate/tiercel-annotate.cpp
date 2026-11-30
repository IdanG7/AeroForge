// Tiercel-Annotate: draw ground-truth boxes on a recorded clip so a tracker can be scored.
//
//   tiercel-annotate <recording-dir | video-file> [--out <groundtruth.jsonl>]
//
// Output is the JSON Lines format read by tc::load_ground_truth, one line per annotated frame:
//   {"index": 12, "box": [x, y, w, h]}
//   {"index": 13, "absent": true}
//
// Keys: Right/D next, Left/A previous, Shift = 10 frames, drag = set box, X = target absent,
//       Delete = clear, C = copy previous box and advance, S = save, Esc = save and quit.
//
//   tiercel-annotate --people <recording-dir | video-file> [--out <people.jsonl>]
//
// Several people per frame, each with an id (format of tc::load_people_truth). Default output:
// <recording-dir>/people.jsonl, or <video-file>.people.jsonl.
// Keys: navigation as above. N = new id (becomes active), 1-9 or Tab = choose the active id,
//       drag = draw the active id's box on this frame, C = copy all boxes from the previous
//       annotated frame and advance, Delete = remove the active id's box from this frame,
//       X = nobody visible on this frame, Backspace = clear this frame's annotation,
//       O = the active id is the owner from this frame onward, I = interpolate the active id
//       between its previous box and this one, S = save, Esc = save and quit.
//
//   tiercel-annotate --gestures <recording-dir | video-file> [--out <gestures.jsonl>]
//                    [--taught-name <name> ...]
//
// Windows of frames in which a gesture is made (format of tc::load_gesture_truth). Default
// output: <recording-dir>/gestures.jsonl, or <video-file>.gestures.jsonl.
// Keys: navigation as above. 1-4 = gesture label (recall, confirm, point_left, point_right),
//       5-9 = the taught gestures named with --taught-name, in the order given (up to five); a
//       window of one is saved as {"gesture": "taught", "name": <name>},
//       [ = window starts at this frame, ] = window ends at this frame (and is added),
//       Backspace = delete the window(s) under this frame, S = save, Esc = save and quit.
// A taught name follows the rule of the taught-gesture file (a-z, 0-9 and _, starting with a
// letter, 2 to 32 characters, not a reserved word) and is refused at the command line otherwise.

#include "tiercel/core.hpp"
#include "tiercel/evaluation.hpp"
#include "tiercel/recording.hpp"
#include "tiercel/ui.hpp"

#include <GLFW/glfw3.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <imgui.h>
#include <map>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <optional>
#include <set>
#include <string>
#include <system_error>
#include <vector>

namespace fs = std::filesystem;

namespace
{

using Annotations = std::map<uint64_t, tc::GroundTruth>;

constexpr int kMinBoxSide = 4;       // drags smaller than this on either side are ignored
constexpr int kJumpFrames = 10;      // Shift + arrow
constexpr double kRepeatDelay = 0.4; // seconds a navigation key is held before it repeats
constexpr double kRepeatEvery = 0.04;

// ──────────────────────────────────────────────────────────────────────────
// Command line and input
// ──────────────────────────────────────────────────────────────────────────

enum class Mode
{
  Box,      // one target box per frame (the original mode)
  People,   // several boxes with ids, and the owner
  Gestures, // windows of frames with a gesture label
};

constexpr size_t kMaxTaughtKeys = 5; // keys 5 to 9

struct Options
{
  std::string input;
  std::string out;
  Mode mode{Mode::Box};
  std::vector<std::string> taught_names; // --taught-name, in key order
};

void print_usage()
{
  std::fprintf(stderr,
               "Usage: tiercel-annotate [--people | --gestures] <recording-dir | video-file> "
               "[--out <file.jsonl>] [--taught-name <name> ...]\n"
               "  Default output: <recording-dir>/groundtruth.jsonl, or <video-file>.groundtruth.jsonl\n"
               "  --people:   several people with ids and the owner; <recording-dir>/people.jsonl, or "
               "<video-file>.people.jsonl\n"
               "  --gestures: windows of frames with a gesture; <recording-dir>/gestures.jsonl, or "
               "<video-file>.gestures.jsonl\n"
               "  --taught-name <name>: with --gestures, a taught gesture to mark (repeat the option for up "
               "to %zu, keys 5 to 9)\n",
               kMaxTaughtKeys);
}

bool parse_args(int argc, char** argv, Options& opt)
{
  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "--out")
    {
      if (i + 1 >= argc)
      {
        std::fprintf(stderr, "error: --out needs a path\n");
        return false;
      }
      opt.out = argv[++i];
    }
    else if (arg == "--taught-name")
    {
      if (i + 1 >= argc)
      {
        std::fprintf(stderr, "error: --taught-name needs a name\n");
        return false;
      }
      const std::string name = argv[++i];
      const std::string problem = tc::taught_name_problem(name);
      if (!problem.empty())
      {
        std::fprintf(stderr, "error: --taught-name: %s\n", problem.c_str());
        return false;
      }
      if (std::find(opt.taught_names.begin(), opt.taught_names.end(), name) != opt.taught_names.end())
      {
        std::fprintf(stderr, "error: --taught-name '%s' given twice\n", name.c_str());
        return false;
      }
      if (opt.taught_names.size() >= kMaxTaughtKeys)
      {
        std::fprintf(stderr, "error: at most %zu --taught-name (keys 5 to 9)\n", kMaxTaughtKeys);
        return false;
      }
      opt.taught_names.push_back(name);
    }
    else if (arg == "--people" || arg == "--gestures")
    {
      const Mode wanted = arg == "--people" ? Mode::People : Mode::Gestures;
      if (opt.mode != Mode::Box && opt.mode != wanted)
      {
        std::fprintf(stderr, "error: --people and --gestures cannot be used together\n");
        return false;
      }
      opt.mode = wanted;
    }
    else if (arg == "-h" || arg == "--help")
    {
      return false;
    }
    else if (!arg.empty() && arg[0] == '-')
    {
      std::fprintf(stderr, "error: unknown option '%s'\n", arg.c_str());
      return false;
    }
    else if (opt.input.empty())
    {
      opt.input = arg;
    }
    else
    {
      std::fprintf(stderr, "error: more than one input given ('%s')\n", arg.c_str());
      return false;
    }
  }
  if (!opt.taught_names.empty() && opt.mode != Mode::Gestures)
  {
    std::fprintf(stderr, "error: --taught-name is only for --gestures\n");
    return false;
  }
  return !opt.input.empty();
}

struct Input
{
  std::string video_path;
  fs::path default_out;
  fs::path default_people_out;
  fs::path default_gestures_out;
  int recorded_frames{0}; // frames.jsonl entries; 0 for a plain video
};

bool resolve_input(const std::string& path, Input& in, std::string& error)
{
  std::error_code ec;
  if (fs::is_directory(path, ec))
  {
    if (!tc::is_recording_dir(path))
    {
      error = "'" + path + "' is a directory but not a recording (no meta.json)";
      return false;
    }
    try
    {
      const tc::Recording rec = tc::load_recording(path);
      in.video_path = rec.video_path;
      in.recorded_frames = static_cast<int>(rec.frames.size());
    }
    catch (const std::exception& e)
    {
      error = e.what();
      return false;
    }
    in.default_out = fs::path(path) / "groundtruth.jsonl";
    in.default_people_out = fs::path(path) / "people.jsonl";
    in.default_gestures_out = fs::path(path) / "gestures.jsonl";
    return true;
  }
  if (fs::is_regular_file(path, ec))
  {
    in.video_path = path;
    in.default_out = fs::path(path + ".groundtruth.jsonl");
    in.default_people_out = fs::path(path + ".people.jsonl");
    in.default_gestures_out = fs::path(path + ".gestures.jsonl");
    return true;
  }
  error = "'" + path + "' does not exist";
  return false;
}

// ──────────────────────────────────────────────────────────────────────────
// Frame access: sequential reads are cheap, anything else seeks
// ──────────────────────────────────────────────────────────────────────────

class FrameReader
{
public:
  bool open(const std::string& path)
  {
    next_ = 0;
    return cap_.open(path) && cap_.isOpened();
  }

  int frame_count() const { return cvRound(cap_.get(cv::CAP_PROP_FRAME_COUNT)); }

  bool read(int index, cv::Mat& out)
  {
    if (index != next_)
    {
      cap_.set(cv::CAP_PROP_POS_FRAMES, static_cast<double>(index));
    }
    cv::Mat img;
    if (!cap_.read(img) || img.empty())
    {
      next_ = -1; // position unknown: seek on the next read
      return false;
    }
    next_ = index + 1;
    if (img.channels() == 1)
    {
      cv::cvtColor(img, out, cv::COLOR_GRAY2BGR);
    }
    else
    {
      out = img;
    }
    return true;
  }

private:
  cv::VideoCapture cap_;
  int next_{0};
};

// ──────────────────────────────────────────────────────────────────────────
// Annotation file
// ──────────────────────────────────────────────────────────────────────────

// Writes to <out>.tmp in the same directory, then renames over <out>.
bool save_annotations(const Annotations& ann, const fs::path& out, std::string& error)
{
  std::error_code ec;
  if (out.has_parent_path())
  {
    fs::create_directories(out.parent_path(), ec);
  }

  fs::path tmp = out;
  tmp += ".tmp";
  {
    std::ofstream file(tmp, std::ios::binary | std::ios::trunc);
    if (!file)
    {
      error = "cannot write " + tmp.string();
      return false;
    }
    for (const auto& [index, truth] : ann)
    {
      if (truth.absent)
      {
        file << "{\"index\": " << index << ", \"absent\": true}\n";
      }
      else
      {
        file << "{\"index\": " << index << ", \"box\": [" << cvRound(truth.box.x) << ", "
             << cvRound(truth.box.y) << ", " << cvRound(truth.box.width) << ", " << cvRound(truth.box.height)
             << "]}\n";
      }
    }
    file.flush();
    if (!file)
    {
      error = "write error on " + tmp.string();
      fs::remove(tmp, ec);
      return false;
    }
  }

  fs::rename(tmp, out, ec);
  if (ec)
  {
    error = "cannot rename " + tmp.string() + " to " + out.string() + ": " + ec.message();
    fs::remove(tmp, ec);
    return false;
  }
  return true;
}

// Index of the nearest frame before `index` that has a box (absent marks are skipped).
std::optional<uint64_t> previous_box_index(const Annotations& ann, uint64_t index)
{
  auto it = ann.lower_bound(index);
  while (it != ann.begin())
  {
    --it;
    if (!it->second.absent)
    {
      return it->first;
    }
  }
  return std::nullopt;
}

cv::Rect to_rect(const cv::Rect2f& r)
{
  return cv::Rect(cvRound(r.x), cvRound(r.y), cvRound(r.width), cvRound(r.height));
}

// ──────────────────────────────────────────────────────────────────────────
// Input helpers
// ──────────────────────────────────────────────────────────────────────────

// Level-triggered key state (HUD::is_key_down) turned into key-press events.
class KeyEvents
{
public:
  explicit KeyEvents(const tc::HUD& hud) : hud_(hud) {}

  // True once when the key goes down.
  bool pressed(int key) { return fire(key, false); }

  // True when the key goes down, then again at a steady rate while it stays down.
  bool repeated(int key) { return fire(key, true); }

private:
  struct Held
  {
    double since{0.0};
    double last{0.0};
  };

  bool fire(int key, bool repeat)
  {
    if (!hud_.is_key_down(key))
    {
      held_.erase(key);
      return false;
    }
    const double now = glfwGetTime();
    const auto it = held_.find(key);
    if (it == held_.end())
    {
      held_.emplace(key, Held{now, now});
      return true;
    }
    if (repeat && now - it->second.since >= kRepeatDelay && now - it->second.last >= kRepeatEvery)
    {
      it->second.last = now;
      return true;
    }
    return false;
  }

  const tc::HUD& hud_;
  std::map<int, Held> held_;
};

struct Drag
{
  bool active{false};
  cv::Point start;
  cv::Point end;
};

// Pixel position of the mouse in image coordinates, clamped to the image. `inside` tells
// whether the raw position was over the image.
bool mouse_in_image(const ImVec2& origin, const cv::Size& size, cv::Point& clamped, bool& inside)
{
  ImVec2 m = ImGui::GetMousePos();
  if (!ImGui::IsMousePosValid(&m))
  {
    return false;
  }
  const float fx = m.x - origin.x;
  const float fy = m.y - origin.y;
  const float max_x = static_cast<float>(size.width - 1);
  const float max_y = static_cast<float>(size.height - 1);
  inside = fx >= 0.0f && fy >= 0.0f && fx <= max_x && fy <= max_y;
  clamped =
      cv::Point(static_cast<int>(std::clamp(fx, 0.0f, max_x)), static_cast<int>(std::clamp(fy, 0.0f, max_y)));
  return true;
}

// ──────────────────────────────────────────────────────────────────────────
// Drawing
// ──────────────────────────────────────────────────────────────────────────

void draw_overlay(cv::Mat& img, const Annotations& ann, uint64_t index, const Drag& drag)
{
  const auto current = ann.find(index);
  if (current == ann.end())
  {
    if (const auto prev = previous_box_index(ann, index))
    {
      const cv::Scalar grey(160, 160, 160);
      cv::rectangle(img, to_rect(ann.at(*prev).box), grey, 1);
      cv::putText(img, "from #" + std::to_string(*prev), cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                  grey, 1, cv::LINE_AA);
    }
  }
  else if (current->second.absent)
  {
    cv::putText(img, "ABSENT", cv::Point(20, 56), cv::FONT_HERSHEY_SIMPLEX, 1.4, cv::Scalar(0, 0, 255), 3,
                cv::LINE_AA);
  }
  else
  {
    cv::rectangle(img, to_rect(current->second.box), cv::Scalar(0, 255, 0), 2);
  }

  if (drag.active)
  {
    cv::rectangle(img, drag.start, drag.end, cv::Scalar(0, 255, 255), 1);
  }
}

std::string describe_frame(const Annotations& ann, uint64_t index)
{
  const auto it = ann.find(index);
  if (it == ann.end())
  {
    return "no annotation";
  }
  if (it->second.absent)
  {
    return "target ABSENT";
  }
  const cv::Rect r = to_rect(it->second.box);
  return "box [" + std::to_string(r.x) + ", " + std::to_string(r.y) + ", " + std::to_string(r.width) + ", " +
         std::to_string(r.height) + "]";
}

// ──────────────────────────────────────────────────────────────────────────
// Session
// ──────────────────────────────────────────────────────────────────────────

int run(const Options& opt)
{
  Input input;
  std::string error;
  if (!resolve_input(opt.input, input, error))
  {
    std::fprintf(stderr, "error: %s\n", error.c_str());
    return 1;
  }

  FrameReader reader;
  if (!reader.open(input.video_path))
  {
    std::fprintf(stderr, "error: cannot open video '%s'\n", input.video_path.c_str());
    return 1;
  }

  int total = reader.frame_count();
  if (input.recorded_frames > 0)
  {
    total = total > 0 ? std::min(total, input.recorded_frames) : input.recorded_frames;
  }
  cv::Mat current;
  if (total <= 0 || !reader.read(0, current))
  {
    std::fprintf(stderr, "error: '%s' has no frames\n", input.video_path.c_str());
    return 1;
  }

  const fs::path out_path = opt.out.empty() ? input.default_out : fs::path(opt.out);
  Annotations ann;
  std::error_code ec;
  if (fs::exists(out_path, ec))
  {
    try
    {
      ann = tc::load_ground_truth(out_path.string());
    }
    catch (const std::exception& e)
    {
      std::fprintf(stderr, "error: cannot continue from %s: %s\n", out_path.string().c_str(), e.what());
      return 1;
    }
    std::printf("Continuing %s (%zu annotated frames)\n", out_path.string().c_str(), ann.size());
  }

  const cv::Size image_size = current.size();
  const float img_w = static_cast<float>(image_size.width);
  const float img_h = static_cast<float>(image_size.height);

  tc::HUD hud{tc::HUDConfig{}};
  if (!hud.init(image_size.width + 40, image_size.height + 210, "Tiercel-Annotate"))
  {
    std::fprintf(stderr, "error: cannot open a window\n");
    return 1;
  }

  KeyEvents keys(hud);
  Drag drag;
  int index = 0;
  bool dirty = false;
  std::string status = "Drag on the image to draw the target box";

  const auto save = [&]() -> bool
  {
    std::string save_error;
    if (save_annotations(ann, out_path, save_error))
    {
      dirty = false;
      status = "Saved " + std::to_string(ann.size()) + " frames";
      return true;
    }
    status = "SAVE FAILED: " + save_error;
    std::fprintf(stderr, "error: %s\n", save_error.c_str());
    return false;
  };

  const auto go_to = [&](int target)
  {
    target = std::clamp(target, 0, total - 1);
    if (target == index)
    {
      return;
    }
    if (reader.read(target, current))
    {
      index = target;
    }
    else
    {
      status = "Cannot read frame " + std::to_string(target);
    }
  };

  while (!hud.should_close())
  {
    hud.begin_frame();

    if (hud.is_key_down(GLFW_KEY_ESCAPE))
    {
      break;
    }

    // Navigation
    const bool shift = hud.is_key_down(GLFW_KEY_LEFT_SHIFT) || hud.is_key_down(GLFW_KEY_RIGHT_SHIFT);
    const int step = shift ? kJumpFrames : 1;
    if (keys.repeated(GLFW_KEY_RIGHT) || keys.repeated(GLFW_KEY_D))
    {
      go_to(index + step);
    }
    else if (keys.repeated(GLFW_KEY_LEFT) || keys.repeated(GLFW_KEY_A))
    {
      go_to(index - step);
    }

    // Annotation edits
    const uint64_t key_index = static_cast<uint64_t>(index);
    if (keys.pressed(GLFW_KEY_X))
    {
      tc::GroundTruth truth;
      truth.absent = true;
      ann[key_index] = truth;
      dirty = true;
      status = "Marked absent";
    }
    if (keys.pressed(GLFW_KEY_DELETE) && ann.erase(key_index) > 0)
    {
      dirty = true;
      status = "Cleared";
    }
    if (keys.pressed(GLFW_KEY_C))
    {
      if (const auto prev = previous_box_index(ann, key_index))
      {
        ann[key_index] = ann.at(*prev);
        dirty = true;
        status = "Copied box from frame " + std::to_string(*prev);
        go_to(index + 1);
      }
      else
      {
        status = "No earlier box to copy";
      }
    }
    if (keys.pressed(GLFW_KEY_S))
    {
      save();
    }

    // ── Frame view ──
    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(img_w + 20.0f, img_h + 190.0f), ImGuiCond_Always);
    ImGui::Begin("Camera Feed", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);

    const ImVec2 img_pos = ImGui::GetCursorScreenPos();
    {
      tc::Frame shown;
      shown.img = current.clone(); // overlays never touch the cached frame
      draw_overlay(shown.img, ann, static_cast<uint64_t>(index), drag);
      hud.render_frame(shown);
    }

    // Mouse drag sets this frame's box
    cv::Point mouse;
    bool inside = false;
    if (mouse_in_image(img_pos, image_size, mouse, inside))
    {
      if (inside && ImGui::IsWindowHovered() && ImGui::IsMouseClicked(0))
      {
        drag.active = true;
        drag.start = mouse;
        drag.end = mouse;
      }
      else if (drag.active && ImGui::IsMouseDown(0))
      {
        drag.end = mouse;
      }
      if (drag.active && ImGui::IsMouseReleased(0))
      {
        drag.active = false;
        drag.end = mouse;
        const int x0 = std::min(drag.start.x, drag.end.x);
        const int y0 = std::min(drag.start.y, drag.end.y);
        const int w = std::abs(drag.end.x - drag.start.x);
        const int h = std::abs(drag.end.y - drag.start.y);
        if (w >= kMinBoxSide && h >= kMinBoxSide)
        {
          tc::GroundTruth truth;
          truth.box = cv::Rect2f(static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(w),
                                 static_cast<float>(h));
          ann[static_cast<uint64_t>(index)] = truth;
          dirty = true;
          status = "Box set";
        }
        else
        {
          status = "Drag ignored (smaller than 4 px)";
        }
      }
    }
    else if (drag.active && !ImGui::IsMouseDown(0))
    {
      drag.active = false;
    }

    ImGui::Text("Frame %d / %d   (index %d of 0..%d)", index + 1, total, index, total - 1);
    ImGui::Text("This frame: %s", describe_frame(ann, static_cast<uint64_t>(index)).c_str());
    ImGui::Text("Annotated: %zu of %d frames%s", ann.size(), total, dirty ? "   [unsaved]" : "");
    ImGui::Text("File: %s", out_path.string().c_str());
    ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "%s", status.c_str());
    ImGui::Text("Left/Right or A/D: step (Shift: 10)   Drag: set box   X: absent   Delete: clear");
    ImGui::Text("C: copy previous box and advance   S: save   Esc: save and quit");
    ImGui::End();

    hud.end_frame();
  }

  if (dirty && !save())
  {
    return 1;
  }
  std::printf("%zu annotated frames in %s\n", ann.size(), out_path.string().c_str());
  return 0;
}

// ──────────────────────────────────────────────────────────────────────────
// Shared by --people and --gestures
// ──────────────────────────────────────────────────────────────────────────

// The clip behind a session: frame access plus the frame the cursor is on
struct Clip
{
  Input input;
  FrameReader reader;
  int total{0};
  int index{0};
  cv::Mat current;
};

bool open_clip(const std::string& path, Clip& clip, std::string& error)
{
  if (!resolve_input(path, clip.input, error))
  {
    return false;
  }
  if (!clip.reader.open(clip.input.video_path))
  {
    error = "cannot open video '" + clip.input.video_path + "'";
    return false;
  }
  clip.total = clip.reader.frame_count();
  if (clip.input.recorded_frames > 0)
  {
    clip.total =
        clip.total > 0 ? std::min(clip.total, clip.input.recorded_frames) : clip.input.recorded_frames;
  }
  if (clip.total <= 0 || !clip.reader.read(0, clip.current))
  {
    error = "'" + clip.input.video_path + "' has no frames";
    return false;
  }
  clip.index = 0;
  return true;
}

void go_to(Clip& clip, int target, std::string& status)
{
  target = std::clamp(target, 0, clip.total - 1);
  if (target == clip.index)
  {
    return;
  }
  if (clip.reader.read(target, clip.current))
  {
    clip.index = target;
  }
  else
  {
    status = "Cannot read frame " + std::to_string(target);
  }
}

// Left/Right or A/D, Shift = 10 frames, held keys repeat
void navigate(Clip& clip, KeyEvents& keys, const tc::HUD& hud, std::string& status)
{
  const bool shift = hud.is_key_down(GLFW_KEY_LEFT_SHIFT) || hud.is_key_down(GLFW_KEY_RIGHT_SHIFT);
  const int step = shift ? kJumpFrames : 1;
  if (keys.repeated(GLFW_KEY_RIGHT) || keys.repeated(GLFW_KEY_D))
  {
    go_to(clip, clip.index + step, status);
  }
  else if (keys.repeated(GLFW_KEY_LEFT) || keys.repeated(GLFW_KEY_A))
  {
    go_to(clip, clip.index - step, status);
  }
}

// Follows a mouse drag over the image; returns the box when a drag of a usable size ends
std::optional<cv::Rect> poll_drag(Drag& drag, const ImVec2& origin, const cv::Size& size, std::string& status)
{
  cv::Point mouse;
  bool inside = false;
  if (!mouse_in_image(origin, size, mouse, inside))
  {
    if (drag.active && !ImGui::IsMouseDown(0))
    {
      drag.active = false;
    }
    return std::nullopt;
  }
  if (inside && ImGui::IsWindowHovered() && ImGui::IsMouseClicked(0))
  {
    drag.active = true;
    drag.start = mouse;
    drag.end = mouse;
  }
  else if (drag.active && ImGui::IsMouseDown(0))
  {
    drag.end = mouse;
  }
  if (drag.active && ImGui::IsMouseReleased(0))
  {
    drag.active = false;
    drag.end = mouse;
    const cv::Rect box(std::min(drag.start.x, drag.end.x), std::min(drag.start.y, drag.end.y),
                       std::abs(drag.end.x - drag.start.x), std::abs(drag.end.y - drag.start.y));
    if (box.width >= kMinBoxSide && box.height >= kMinBoxSide)
    {
      return box;
    }
    status = "Drag ignored (smaller than 4 px)";
  }
  return std::nullopt;
}

// ──────────────────────────────────────────────────────────────────────────
// --people: several boxes with ids per frame
// ──────────────────────────────────────────────────────────────────────────

cv::Scalar color_for_id(int id)
{
  static const std::array<cv::Scalar, 8> palette = {
      cv::Scalar(0, 255, 0),   cv::Scalar(255, 128, 0), cv::Scalar(0, 128, 255),   cv::Scalar(255, 0, 255),
      cv::Scalar(255, 255, 0), cv::Scalar(0, 0, 255),   cv::Scalar(128, 255, 128), cv::Scalar(255, 128, 255)};
  return palette[static_cast<size_t>(id) % palette.size()];
}

void draw_people_overlay(cv::Mat& img, const tc::PeopleTruthMap& ann, uint64_t index, int active_id,
                         const Drag& drag)
{
  const auto current = ann.find(index);
  if (current == ann.end())
  {
    if (const auto prev = tc::previous_people_frame(ann, index))
    {
      const cv::Scalar grey(160, 160, 160);
      for (const tc::PersonTruth& p : ann.at(*prev).people)
      {
        cv::rectangle(img, to_rect(p.box), grey, 1);
      }
      cv::putText(img, "from #" + std::to_string(*prev), cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                  grey, 1, cv::LINE_AA);
    }
  }
  else
  {
    if (current->second.people.empty())
    {
      cv::putText(img, "NOBODY", cv::Point(20, 56), cv::FONT_HERSHEY_SIMPLEX, 1.4, cv::Scalar(0, 0, 255), 3,
                  cv::LINE_AA);
    }
    for (const tc::PersonTruth& p : current->second.people)
    {
      const cv::Rect box = to_rect(p.box);
      const cv::Scalar color = color_for_id(p.id);
      cv::rectangle(img, box, color, p.id == active_id ? 3 : 1);
      const bool owner = current->second.owner == p.id;
      cv::putText(img, "id " + std::to_string(p.id) + (owner ? " OWNER" : ""),
                  cv::Point(box.x, std::max(14, box.y - 4)), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
                  cv::LINE_AA);
    }
  }
  if (drag.active)
  {
    cv::rectangle(img, drag.start, drag.end, color_for_id(active_id), 1);
  }
}

std::string describe_people(const tc::PeopleTruthMap& ann, uint64_t index)
{
  const auto it = ann.find(index);
  if (it == ann.end())
  {
    return "no annotation";
  }
  if (it->second.people.empty())
  {
    return "nobody visible";
  }
  std::string text = "ids";
  for (const tc::PersonTruth& p : it->second.people)
  {
    text += " " + std::to_string(p.id);
  }
  text += it->second.owner ? ", owner " + std::to_string(*it->second.owner) : ", owner not visible";
  return text;
}

// The ids in the file plus `active`, so Tab can reach an id that has no box yet
int next_id_after(const tc::PeopleTruthMap& ann, int active)
{
  std::set<int> ids = {active};
  for (const auto& entry : ann)
  {
    for (const tc::PersonTruth& p : entry.second.people)
    {
      ids.insert(p.id);
    }
  }
  const auto next = ids.upper_bound(active);
  return next != ids.end() ? *next : *ids.begin();
}

int run_people(const Options& opt)
{
  Clip clip;
  std::string error;
  if (!open_clip(opt.input, clip, error))
  {
    std::fprintf(stderr, "error: %s\n", error.c_str());
    return 1;
  }

  const fs::path out_path = opt.out.empty() ? clip.input.default_people_out : fs::path(opt.out);
  tc::PeopleTruthMap ann;
  std::error_code ec;
  if (fs::exists(out_path, ec))
  {
    try
    {
      ann = tc::load_people_truth(out_path.string());
    }
    catch (const std::exception& e)
    {
      std::fprintf(stderr, "error: cannot continue from %s: %s\n", out_path.string().c_str(), e.what());
      return 1;
    }
    std::printf("Continuing %s (%zu annotated frames)\n", out_path.string().c_str(), ann.size());
  }

  const cv::Size image_size = clip.current.size();
  const float img_w = static_cast<float>(image_size.width);
  const float img_h = static_cast<float>(image_size.height);

  tc::HUD hud{tc::HUDConfig{}};
  if (!hud.init(image_size.width + 40, image_size.height + 290, "Tiercel-Annotate (people)"))
  {
    std::fprintf(stderr, "error: cannot open a window\n");
    return 1;
  }

  KeyEvents keys(hud);
  Drag drag;
  int active_id = tc::next_free_person_id(ann) - 1; // the highest id in the file, or 0 for an empty one
  if (active_id < 1)
  {
    active_id = 1;
  }
  int next_new_id = tc::next_free_person_id(ann);
  bool dirty = false;
  std::string status = "Drag on the image to draw the active id's box. N = new id";

  const auto save = [&]() -> bool
  {
    try
    {
      tc::save_people_truth(ann, out_path.string());
    }
    catch (const std::exception& e)
    {
      status = std::string("SAVE FAILED: ") + e.what();
      std::fprintf(stderr, "error: %s\n", e.what());
      return false;
    }
    dirty = false;
    status = "Saved " + std::to_string(ann.size()) + " frames";
    return true;
  };

  const auto active_boxed_on = [&](uint64_t frame)
  {
    const auto it = ann.find(frame);
    return it != ann.end() && std::any_of(it->second.people.begin(), it->second.people.end(),
                                          [&](const tc::PersonTruth& p) { return p.id == active_id; });
  };

  while (!hud.should_close())
  {
    hud.begin_frame();

    if (hud.is_key_down(GLFW_KEY_ESCAPE))
    {
      break;
    }
    navigate(clip, keys, hud, status);

    const uint64_t index = static_cast<uint64_t>(clip.index);

    // Choosing the active id
    if (keys.pressed(GLFW_KEY_N))
    {
      next_new_id = std::max(next_new_id, tc::next_free_person_id(ann));
      active_id = next_new_id++;
      status = "New id " + std::to_string(active_id) + ": drag to draw its box";
    }
    if (keys.pressed(GLFW_KEY_TAB))
    {
      active_id = next_id_after(ann, active_id);
    }
    for (int digit = 1; digit <= 9; ++digit)
    {
      if (keys.pressed(GLFW_KEY_0 + digit))
      {
        active_id = digit;
        next_new_id = std::max(next_new_id, digit + 1);
      }
    }

    // Edits to this frame
    if (keys.pressed(GLFW_KEY_X))
    {
      ann[index] = tc::PeopleTruth();
      dirty = true;
      status = "Marked: nobody visible";
    }
    if (keys.pressed(GLFW_KEY_BACKSPACE) && ann.erase(index) > 0)
    {
      dirty = true;
      status = "Cleared this frame";
    }
    if (keys.pressed(GLFW_KEY_DELETE))
    {
      if (tc::remove_person(ann, active_id, index))
      {
        dirty = true;
        status = "Removed id " + std::to_string(active_id) + " from this frame";
      }
      else
      {
        status = "Id " + std::to_string(active_id) + " has no box on this frame";
      }
    }
    if (keys.pressed(GLFW_KEY_C))
    {
      if (const auto prev = tc::previous_people_frame(ann, index))
      {
        tc::copy_people_frame(ann, *prev, index);
        dirty = true;
        status = "Copied all boxes from frame " + std::to_string(*prev);
        go_to(clip, clip.index + 1, status);
      }
      else
      {
        status = "No earlier frame with people to copy";
      }
    }
    if (keys.pressed(GLFW_KEY_O))
    {
      if (active_boxed_on(index))
      {
        tc::set_owner_from(ann, active_id, index);
        dirty = true;
        status =
            "Id " + std::to_string(active_id) + " is the owner from frame " + std::to_string(index) + " on";
      }
      else
      {
        status = "Draw id " + std::to_string(active_id) + "'s box on this frame before marking the owner";
      }
    }
    if (keys.pressed(GLFW_KEY_I))
    {
      const auto prev = tc::previous_frame_with_person(ann, active_id, index);
      if (!active_boxed_on(index) || !prev)
      {
        status = "Interpolation needs id " + std::to_string(active_id) +
                 " boxed on an earlier frame and on this one";
      }
      else if (index - *prev < 2)
      {
        status = "Nothing between frame " + std::to_string(*prev) + " and this one";
      }
      else
      {
        const size_t filled = tc::interpolate_person(ann, active_id, *prev, index);
        dirty = true;
        status =
            "Interpolated id " + std::to_string(active_id) + " over " + std::to_string(filled) + " frames";
      }
    }
    if (keys.pressed(GLFW_KEY_S))
    {
      save();
    }

    // ── Frame view ──
    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(img_w + 20.0f, img_h + 270.0f), ImGuiCond_Always);
    ImGui::Begin("Camera Feed", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);

    const ImVec2 img_pos = ImGui::GetCursorScreenPos();
    {
      tc::Frame shown;
      shown.img = clip.current.clone();
      draw_people_overlay(shown.img, ann, static_cast<uint64_t>(clip.index), active_id, drag);
      hud.render_frame(shown);
    }

    if (const auto box = poll_drag(drag, img_pos, image_size, status))
    {
      tc::set_person_box(ann, active_id, static_cast<uint64_t>(clip.index), cv::Rect2f(*box));
      dirty = true;
      status = "Box set for id " + std::to_string(active_id);
    }

    ImGui::Text("Frame %d / %d   (index %d of 0..%d)", clip.index + 1, clip.total, clip.index,
                clip.total - 1);
    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "Active id: %d", active_id);
    ImGui::Text("This frame: %s", describe_people(ann, static_cast<uint64_t>(clip.index)).c_str());
    ImGui::Text("Annotated: %zu of %d frames%s", ann.size(), clip.total, dirty ? "   [unsaved]" : "");
    ImGui::Text("File: %s", out_path.string().c_str());
    ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "%s", status.c_str());
    ImGui::Text("Left/Right or A/D: step (Shift: 10)   Drag: draw active id's box");
    ImGui::Text("N: new id   1-9 or Tab: choose id   Delete: remove active id here");
    ImGui::Text(
        "C: copy all boxes from previous frame and advance   X: nobody visible   Backspace: clear frame");
    ImGui::Text("O: active id is owner from here on   I: interpolate active id from its previous box");
    ImGui::Text("S: save   Esc: save and quit");
    ImGui::End();

    hud.end_frame();
  }

  if (dirty && !save())
  {
    return 1;
  }
  std::printf("%zu annotated frames in %s\n", ann.size(), out_path.string().c_str());
  return 0;
}

// ──────────────────────────────────────────────────────────────────────────
// --gestures: windows of frames with a gesture label
// ──────────────────────────────────────────────────────────────────────────

constexpr std::array<tc::IntentKind, 4> kGestureKeys = {
    tc::IntentKind::Recall, tc::IntentKind::Confirm, tc::IntentKind::PointLeft, tc::IntentKind::PointRight};

cv::Scalar color_for_gesture(tc::IntentKind kind)
{
  switch (kind)
  {
    case tc::IntentKind::Recall:
      return cv::Scalar(0, 0, 255);
    case tc::IntentKind::Confirm:
      return cv::Scalar(0, 200, 0);
    case tc::IntentKind::PointLeft:
      return cv::Scalar(255, 160, 0);
    case tc::IntentKind::PointRight:
      return cv::Scalar(255, 0, 200);
    case tc::IntentKind::Taught:
      return cv::Scalar(255, 255, 255); // see color_for_label: a taught gesture has a colour per name
  }
  return cv::Scalar(255, 255, 255);
}

// What a window is marked with: a fixed gesture, or a taught one with its name
struct Label
{
  tc::IntentKind kind{tc::IntentKind::Recall};
  std::string name; // taught only
};

std::string label_text(const Label& label)
{
  tc::GestureWindow w;
  w.kind = label.kind;
  w.name = label.name;
  return tc::gesture_label(w);
}

// One colour per taught name, in the order of --taught-name (white for a name that is in the
// file but was not given on the command line)
cv::Scalar color_for_label(const Label& label, const std::vector<std::string>& taught_names)
{
  static const std::array<cv::Scalar, kMaxTaughtKeys> kTaughtColors = {
      cv::Scalar(255, 255, 0), cv::Scalar(0, 165, 255), cv::Scalar(180, 105, 255), cv::Scalar(128, 255, 128),
      cv::Scalar(0, 255, 255)};
  if (label.kind != tc::IntentKind::Taught)
  {
    return color_for_gesture(label.kind);
  }
  const auto at = std::find(taught_names.begin(), taught_names.end(), label.name);
  return at == taught_names.end()
             ? color_for_gesture(label.kind)
             : kTaughtColors[static_cast<size_t>(at - taught_names.begin()) % kMaxTaughtKeys];
}

Label label_of(const tc::GestureWindow& window)
{
  return Label{window.kind, window.name};
}

// A strip along the bottom of the picture: every window, the cursor and a pending start
void draw_gesture_overlay(cv::Mat& img, const std::vector<tc::GestureWindow>& windows, int total, int index,
                          std::optional<uint64_t> pending_start, const Label& label,
                          const std::vector<std::string>& taught_names)
{
  const int strip = 16;
  const int y0 = img.rows - strip;
  const auto x_of = [&](uint64_t frame)
  { return static_cast<int>(static_cast<double>(frame) * img.cols / std::max(1, total)); };

  cv::rectangle(img, cv::Rect(0, y0, img.cols, strip), cv::Scalar(40, 40, 40), cv::FILLED);
  for (const tc::GestureWindow& w : windows)
  {
    cv::rectangle(img, cv::Rect(x_of(w.start), y0, std::max(2, x_of(w.end + 1) - x_of(w.start)), strip),
                  color_for_label(label_of(w), taught_names), cv::FILLED);
  }
  if (pending_start)
  {
    cv::line(img, cv::Point(x_of(*pending_start), y0 - 6), cv::Point(x_of(*pending_start), img.rows),
             cv::Scalar(0, 255, 255), 2);
  }
  cv::line(img, cv::Point(x_of(static_cast<uint64_t>(index)), y0 - 6),
           cv::Point(x_of(static_cast<uint64_t>(index)), img.rows), cv::Scalar(255, 255, 255), 2);

  cv::putText(img, "label: " + label_text(label), cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.6,
              color_for_label(label, taught_names), 2, cv::LINE_AA);
  int line = 0;
  for (const tc::GestureWindow& w : windows)
  {
    if (w.start <= static_cast<uint64_t>(index) && static_cast<uint64_t>(index) <= w.end)
    {
      cv::putText(img, "IN WINDOW: " + tc::gesture_label(w), cv::Point(10, 56 + 30 * line),
                  cv::FONT_HERSHEY_SIMPLEX, 0.9, color_for_label(label_of(w), taught_names), 2, cv::LINE_AA);
      ++line;
    }
  }
}

int run_gestures(const Options& opt)
{
  Clip clip;
  std::string error;
  if (!open_clip(opt.input, clip, error))
  {
    std::fprintf(stderr, "error: %s\n", error.c_str());
    return 1;
  }

  const fs::path out_path = opt.out.empty() ? clip.input.default_gestures_out : fs::path(opt.out);
  std::vector<tc::GestureWindow> windows;
  std::error_code ec;
  if (fs::exists(out_path, ec))
  {
    try
    {
      windows = tc::load_gesture_truth(out_path.string());
    }
    catch (const std::exception& e)
    {
      std::fprintf(stderr, "error: cannot continue from %s: %s\n", out_path.string().c_str(), e.what());
      return 1;
    }
    std::printf("Continuing %s (%zu windows)\n", out_path.string().c_str(), windows.size());
  }

  const cv::Size image_size = clip.current.size();
  const float img_w = static_cast<float>(image_size.width);
  const float img_h = static_cast<float>(image_size.height);

  tc::HUD hud{tc::HUDConfig{}};
  if (!hud.init(image_size.width + 40, image_size.height + 250, "Tiercel-Annotate (gestures)"))
  {
    std::fprintf(stderr, "error: cannot open a window\n");
    return 1;
  }

  KeyEvents keys(hud);
  Label label{tc::IntentKind::Recall, ""};
  std::optional<uint64_t> pending_start;
  bool dirty = false;
  std::string status = "[ marks the start of a gesture, ] its end. 1-4 choose the label";
  std::string taught_help; // "5 wing_up_left   6 out_and_up", for the key list
  for (size_t k = 0; k < opt.taught_names.size(); ++k)
  {
    taught_help += (k == 0 ? "" : "   ") + std::to_string(5 + k) + " " + opt.taught_names[k];
  }
  if (!opt.taught_names.empty())
  {
    status += ", 5-" + std::to_string(4 + opt.taught_names.size()) + " a taught gesture";
  }

  const auto save = [&]() -> bool
  {
    try
    {
      tc::save_gesture_truth(windows, out_path.string());
    }
    catch (const std::exception& e)
    {
      status = std::string("SAVE FAILED: ") + e.what();
      std::fprintf(stderr, "error: %s\n", e.what());
      return false;
    }
    dirty = false;
    status = "Saved " + std::to_string(windows.size()) + " windows";
    return true;
  };

  while (!hud.should_close())
  {
    hud.begin_frame();

    if (hud.is_key_down(GLFW_KEY_ESCAPE))
    {
      break;
    }
    navigate(clip, keys, hud, status);
    const uint64_t index = static_cast<uint64_t>(clip.index);

    for (size_t k = 0; k < kGestureKeys.size(); ++k)
    {
      if (keys.pressed(GLFW_KEY_1 + static_cast<int>(k)))
      {
        label = Label{kGestureKeys[k], ""};
        status = "Label: " + label_text(label);
      }
    }
    for (size_t k = 0; k < kMaxTaughtKeys; ++k)
    {
      if (keys.pressed(GLFW_KEY_5 + static_cast<int>(k)))
      {
        if (k < opt.taught_names.size())
        {
          label = Label{tc::IntentKind::Taught, opt.taught_names[k]};
          status = "Label: " + label_text(label) + " (taught)";
        }
        else
        {
          status = "Key " + std::to_string(5 + k) + " has no taught gesture: name it with --taught-name";
        }
      }
    }
    if (keys.pressed(GLFW_KEY_LEFT_BRACKET))
    {
      pending_start = index;
      status = "Window starts at frame " + std::to_string(index) + ": go to its last frame and press ]";
    }
    if (keys.pressed(GLFW_KEY_RIGHT_BRACKET))
    {
      if (!pending_start)
      {
        status = "Press [ on the first frame of the gesture first";
      }
      else if (index < *pending_start)
      {
        status = "The end (frame " + std::to_string(index) + ") is before the start (frame " +
                 std::to_string(*pending_start) + ")";
      }
      else
      {
        tc::GestureWindow w;
        w.start = *pending_start;
        w.end = index;
        w.kind = label.kind;
        w.name = label.name;
        tc::add_gesture_window(windows, w);
        pending_start.reset();
        dirty = true;
        status =
            "Added " + tc::gesture_label(w) + " " + std::to_string(w.start) + " to " + std::to_string(w.end);
      }
    }
    if (keys.pressed(GLFW_KEY_BACKSPACE))
    {
      const size_t removed = tc::remove_gesture_windows_at(windows, index);
      if (removed > 0)
      {
        dirty = true;
        status = "Deleted " + std::to_string(removed) + " window(s) containing this frame";
      }
      else
      {
        status = "No window contains this frame";
      }
    }
    if (keys.pressed(GLFW_KEY_S))
    {
      save();
    }

    // ── Frame view ──
    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(img_w + 20.0f, img_h + 230.0f), ImGuiCond_Always);
    ImGui::Begin("Camera Feed", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    {
      tc::Frame shown;
      shown.img = clip.current.clone();
      draw_gesture_overlay(shown.img, windows, clip.total, clip.index, pending_start, label,
                           opt.taught_names);
      hud.render_frame(shown);
    }

    ImGui::Text("Frame %d / %d   (index %d of 0..%d)", clip.index + 1, clip.total, clip.index,
                clip.total - 1);
    ImGui::Text("Label: %s%s", label_text(label).c_str(),
                pending_start ? ("   window start: " + std::to_string(*pending_start)).c_str() : "");
    ImGui::Text("Windows: %zu%s", windows.size(), dirty ? "   [unsaved]" : "");
    ImGui::Text("File: %s", out_path.string().c_str());
    ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.0f, 1.0f), "%s", status.c_str());
    ImGui::Text("Left/Right or A/D: step (Shift: 10)");
    ImGui::Text("1 recall   2 confirm   3 point_left   4 point_right");
    if (!taught_help.empty())
    {
      ImGui::Text("Taught: %s", taught_help.c_str());
    }
    ImGui::Text(
        "[: window starts here   ]: window ends here (added)   Backspace: delete window under cursor");
    ImGui::Text("S: save   Esc: save and quit");
    ImGui::End();

    hud.end_frame();
  }

  if (dirty && !save())
  {
    return 1;
  }
  std::printf("%zu windows in %s\n", windows.size(), out_path.string().c_str());
  return 0;
}

int dispatch(const Options& opt)
{
  switch (opt.mode)
  {
    case Mode::People:
      return run_people(opt);
    case Mode::Gestures:
      return run_gestures(opt);
    case Mode::Box:
      break;
  }
  return run(opt);
}

} // namespace

int main(int argc, char** argv)
{
  Options opt;
  if (!parse_args(argc, argv, opt))
  {
    print_usage();
    return 2;
  }

  try
  {
    return dispatch(opt);
  }
  catch (const std::exception& e)
  {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
