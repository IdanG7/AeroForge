#include "aeroforge/io.hpp"
#include "aeroforge/recording.hpp"

#include <cmath>
#include <cstdlib>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <spdlog/spdlog.h>
#include <stdexcept>

namespace af
{
namespace
{

// OpenCV's Media Foundation backend probes hardware transforms when it opens a camera.
// On the development machine that made the first frame arrive after about 50 s; with the
// probe disabled it arrives after 1.6 s at the same 30 FPS (measured 2026-11-26, OpenCV
// 4.11/4.12). An explicit setting in the environment is left alone.
void disable_slow_msmf_probe()
{
#ifdef _WIN32
  const char* name = "OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS";
  size_t required = 0;
  if (getenv_s(&required, nullptr, 0, name) == 0 && required == 0)
  {
    _putenv_s(name, "0");
  }
#endif
}

// ──────────────────────────────────────────────────────────────────────────
// Live source: webcam device or network stream URL
// ──────────────────────────────────────────────────────────────────────────

class LiveCapture : public IFrameSource
{
public:
  explicit LiveCapture(const InputConfig& cfg) : cfg_(cfg), mirror_(cfg.mirror.value_or(cfg.type == "webcam"))
  {
  }

  bool open() override
  {
    if (cfg_.type == "webcam")
    {
      disable_slow_msmf_probe();
      cap_.open(cfg_.device);
    }
    else
    {
      cap_.open(cfg_.path);
    }

    if (!cap_.isOpened())
    {
      spdlog::error("Failed to open {}", describe());
      return false;
    }

    if (cfg_.type == "webcam")
    {
      cap_.set(cv::CAP_PROP_FRAME_WIDTH, cfg_.width);
      cap_.set(cv::CAP_PROP_FRAME_HEIGHT, cfg_.height);
      cap_.set(cv::CAP_PROP_FPS, cfg_.fps);
    }

    const double fps = cap_.get(cv::CAP_PROP_FPS);
    fps_ = (std::isfinite(fps) && fps > 0.0) ? fps : static_cast<double>(cfg_.fps);
    size_ = cv::Size(static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH)),
                     static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT)));

    spdlog::info("Opened {}: {}x{} @ {:.1f} FPS (requested {}x{} @ {} FPS)", describe(),
                 static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH)),
                 static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT)), fps_, cfg_.width, cfg_.height,
                 cfg_.fps);
    return true;
  }

  void close() override { cap_.release(); }

  bool read(Frame& out) override
  {
    if (!cap_.isOpened() || !cap_.read(out.img) || out.img.empty())
    {
      ++failed_reads_;
      try_reopen();
      return false;
    }

    if (mirror_)
    {
      cv::flip(out.img, out.img, 1);
    }
    out.seq = seq_++;
    out.timestamp_s = now_seconds();
    return true;
  }

  bool at_end() const override { return false; }
  bool is_live() const override { return true; }
  double now_s() const override { return now_seconds(); }
  double nominal_fps() const override { return fps_; }
  cv::Size frame_size() const override { return size_; }
  uint64_t failed_reads() const override { return failed_reads_; }

  std::string describe() const override
  {
    return cfg_.type == "webcam" ? "webcam " + std::to_string(cfg_.device)
                                 : "stream " + redact_url_credentials(cfg_.path);
  }

private:
  void try_reopen()
  {
    const double now = now_seconds();
    if (now - last_reopen_s_ < 1.0)
    {
      return;
    }
    last_reopen_s_ = now;
    spdlog::warn("{}: read failed ({} total), trying to reopen", describe(), failed_reads_);
    cap_.release();
    open();
  }

  InputConfig cfg_;
  bool mirror_;
  cv::VideoCapture cap_;
  double fps_{30.0};
  cv::Size size_;
  uint64_t seq_{0};
  uint64_t failed_reads_{0};
  double last_reopen_s_{-1.0e9};
};

// ──────────────────────────────────────────────────────────────────────────
// Recorded source: video file (or image sequence pattern) replayed on media time
// ──────────────────────────────────────────────────────────────────────────

class FileCapture : public IFrameSource
{
public:
  // `timestamps`, when not empty, gives the time of each frame (a recording made by
  // RecordingWriter); the source then ends after that many frames and never loops.
  explicit FileCapture(const InputConfig& cfg, std::vector<double> timestamps = {},
                       std::string description = {})
      : cfg_(cfg), mirror_(cfg.mirror.value_or(false)), timestamps_(std::move(timestamps)),
        description_(std::move(description))
  {
    if (!timestamps_.empty())
    {
      cfg_.loop = false;
    }
  }

  bool open() override
  {
    // A recording is always Motion-JPEG AVI: decode it with OpenCV's built-in reader only,
    // so a file that merely claims to be one never reaches a system codec
    if (timestamps_.empty())
    {
      cap_.open(cfg_.path);
    }
    else
    {
      cap_.open(cfg_.path, cv::CAP_OPENCV_MJPEG);
    }
    if (!cap_.isOpened())
    {
      spdlog::error("Failed to open video file '{}' (check the path and that the codec is "
                    "supported by this OpenCV build)",
                    cfg_.path);
      return false;
    }
    const double fps = cap_.get(cv::CAP_PROP_FPS);
    fps_ = (std::isfinite(fps) && fps > 0.0 && fps < 1000.0) ? fps : static_cast<double>(cfg_.fps);
    at_end_ = false;
    size_ = cv::Size(static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH)),
                     static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT)));
    spdlog::info("Opened {}: {}x{} @ {:.2f} FPS, loop={}", describe(), size_.width, size_.height, fps_,
                 cfg_.loop);
    return true;
  }

  void close() override { cap_.release(); }

  bool read(Frame& out) override
  {
    if (!cap_.isOpened() || at_end_)
    {
      return false;
    }
    if (!timestamps_.empty() && seq_ >= timestamps_.size())
    {
      at_end_ = true;
      return false;
    }

    if (!cap_.read(out.img) || out.img.empty())
    {
      if (cfg_.loop && seq_ > 0)
      {
        // Restart the file; media time keeps increasing so downstream dt stays positive
        cap_.release();
        cap_.open(cfg_.path);
        if (cap_.isOpened() && cap_.read(out.img) && !out.img.empty())
        {
          return stamp(out);
        }
      }
      at_end_ = true;
      return false;
    }
    return stamp(out);
  }

  bool at_end() const override { return at_end_; }
  bool is_live() const override { return false; }
  double now_s() const override { return last_timestamp_s_; }
  double nominal_fps() const override { return fps_; }
  cv::Size frame_size() const override { return size_; }
  uint64_t failed_reads() const override { return 0; }
  std::string describe() const override { return description_.empty() ? "file " + cfg_.path : description_; }

private:
  bool stamp(Frame& out)
  {
    if (mirror_)
    {
      cv::flip(out.img, out.img, 1);
    }
    out.seq = seq_++;
    out.timestamp_s = timestamps_.empty() ? static_cast<double>(out.seq) / fps_ : timestamps_[out.seq];
    last_timestamp_s_ = out.timestamp_s;
    return true;
  }

  InputConfig cfg_;
  bool mirror_;
  std::vector<double> timestamps_;
  std::string description_;
  cv::VideoCapture cap_;
  double fps_{30.0};
  cv::Size size_;
  uint64_t seq_{0};
  double last_timestamp_s_{0.0};
  bool at_end_{false};
};

} // namespace

std::unique_ptr<IFrameSource> make_frame_source(const InputConfig& input)
{
  if (input.type == "webcam")
  {
    return std::make_unique<LiveCapture>(input);
  }
  if (input.type == "file" || input.type == "stream")
  {
    if (input.path.empty())
    {
      throw std::invalid_argument("pipeline.input.path is required when input.type is '" + input.type + "'");
    }
    if (input.type == "file")
    {
      if (is_recording_dir(input.path))
      {
        // Frames come from the recording's video, their times from what was recorded, so
        // the replay sees the same time steps as the original run
        const Recording rec = load_recording(input.path);
        if (rec.frames.empty())
        {
          throw std::invalid_argument("recording '" + input.path + "' contains no frames");
        }
        // Rebased to start at zero like any file source: a live recording carries the
        // clock of the machine that made it, and only the steps between frames matter
        const double origin_s = rec.frames.front().timestamp_s;
        std::vector<double> timestamps;
        timestamps.reserve(rec.frames.size());
        for (const auto& f : rec.frames)
        {
          timestamps.push_back(f.timestamp_s - origin_s);
        }
        InputConfig cfg = input;
        cfg.path = rec.video_path;
        cfg.mirror = false; // frames were recorded as the pipeline saw them
        return std::make_unique<FileCapture>(cfg, std::move(timestamps), "recording " + input.path);
      }
      return std::make_unique<FileCapture>(input);
    }
    return std::make_unique<LiveCapture>(input);
  }
  throw std::invalid_argument("pipeline.input.type '" + input.type +
                              "' is not supported (use webcam, file or stream)");
}

} // namespace af
