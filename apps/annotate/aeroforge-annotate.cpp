// AeroForge-Annotate: draw ground-truth boxes on a recorded clip so a tracker can be scored.
//
//   aeroforge-annotate <recording-dir | video-file> [--out <groundtruth.jsonl>]
//
// Output is the JSON Lines format read by af::load_ground_truth, one line per annotated frame:
//   {"index": 12, "box": [x, y, w, h]}
//   {"index": 13, "absent": true}
//
// Keys: Right/D next, Left/A previous, Shift = 10 frames, drag = set box, X = target absent,
//       Delete = clear, C = copy previous box and advance, S = save, Esc = save and quit.

#include "aeroforge/core.hpp"
#include "aeroforge/evaluation.hpp"
#include "aeroforge/recording.hpp"
#include "aeroforge/ui.hpp"

#include <GLFW/glfw3.h>
#include <algorithm>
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
#include <string>
#include <system_error>

namespace fs = std::filesystem;

namespace
{

using Annotations = std::map<uint64_t, af::GroundTruth>;

constexpr int kMinBoxSide = 4;       // drags smaller than this on either side are ignored
constexpr int kJumpFrames = 10;      // Shift + arrow
constexpr double kRepeatDelay = 0.4; // seconds a navigation key is held before it repeats
constexpr double kRepeatEvery = 0.04;

// ──────────────────────────────────────────────────────────────────────────
// Command line and input
// ──────────────────────────────────────────────────────────────────────────

struct Options
{
  std::string input;
  std::string out;
};

void print_usage()
{
  std::fprintf(stderr, "Usage: aeroforge-annotate <recording-dir | video-file> [--out <groundtruth.jsonl>]\n"
                       "  Default output: <recording-dir>/groundtruth.jsonl, or "
                       "<video-file>.groundtruth.jsonl\n");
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
  return !opt.input.empty();
}

struct Input
{
  std::string video_path;
  fs::path default_out;
  int recorded_frames{0}; // frames.jsonl entries; 0 for a plain video
};

bool resolve_input(const std::string& path, Input& in, std::string& error)
{
  std::error_code ec;
  if (fs::is_directory(path, ec))
  {
    if (!af::is_recording_dir(path))
    {
      error = "'" + path + "' is a directory but not a recording (no meta.json)";
      return false;
    }
    try
    {
      const af::Recording rec = af::load_recording(path);
      in.video_path = rec.video_path;
      in.recorded_frames = static_cast<int>(rec.frames.size());
    }
    catch (const std::exception& e)
    {
      error = e.what();
      return false;
    }
    in.default_out = fs::path(path) / "groundtruth.jsonl";
    return true;
  }
  if (fs::is_regular_file(path, ec))
  {
    in.video_path = path;
    in.default_out = fs::path(path + ".groundtruth.jsonl");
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
  explicit KeyEvents(const af::HUD& hud) : hud_(hud) {}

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

  const af::HUD& hud_;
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
      ann = af::load_ground_truth(out_path.string());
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

  af::HUD hud{af::HUDConfig{}};
  if (!hud.init(image_size.width + 40, image_size.height + 210, "AeroForge-Annotate"))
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
      af::GroundTruth truth;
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
      af::Frame shown;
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
          af::GroundTruth truth;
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
    return run(opt);
  }
  catch (const std::exception& e)
  {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
