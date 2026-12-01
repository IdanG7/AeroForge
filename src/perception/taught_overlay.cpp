// Drawing the teaching view onto an image (B9.7). Large text with a black outline on a darkened
// backing, so that it reads on any background; every size scales with the height of the image;
// each region is drawn into its own piece of the image, so nothing can land outside it.
// See include/tiercel/taught_overlay.hpp and plans/stage-b9-taught-gestures.md, section 3.3.

#include "tiercel/taught_overlay.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <opencv2/imgproc.hpp>
#include <string>
#include <utility>
#include <vector>

namespace tc::taught
{
namespace
{

// BGR
const cv::Scalar kWhite(255, 255, 255, 255); // alpha stays opaque in a 4-channel image
const cv::Scalar kGreen(90, 230, 90, 255);
const cv::Scalar kRed(70, 70, 255, 255);
const cv::Scalar kAmber(0, 200, 255, 255);
const cv::Scalar kGrey(190, 190, 190, 255);
const cv::Scalar kBlack(0, 0, 0, 255);

constexpr int kFont = cv::FONT_HERSHEY_SIMPLEX;
constexpr double kBacking = 0.55;     // how much of the picture behind a region is taken away
constexpr double kMinScale = 0.12;    // below this the font is not drawn smaller
constexpr size_t kMaxTextBytes = 400; // longer text is cut before it is measured

// Printable ASCII only: the font has nothing else, and control characters have no business in it
std::string plain_text(const std::string& text)
{
  std::string out;
  out.reserve(std::min(text.size(), kMaxTextBytes));
  for (size_t i = 0; i < text.size() && i < kMaxTextBytes; ++i)
  {
    const auto c = static_cast<unsigned char>(text[i]);
    out += (c >= 0x20 && c <= 0x7e) ? static_cast<char>(c) : (c < 0x20 ? ' ' : '?');
  }
  return out;
}

int thickness_for(double scale)
{
  return std::max(1, static_cast<int>(std::lround(scale * 2.0)));
}

int margin_for(double s)
{
  return std::max(1, static_cast<int>(std::lround(8.0 * s)));
}

cv::Rect normalised(const cv::Rect& r)
{
  return r.area() > 0 ? r : cv::Rect();
}

// ── Text ──

struct Measure
{
  int width{0};
  int height{0}; // above the baseline
  int below{0};  // below it
};

Measure measure(const std::string& text, double scale)
{
  int baseline = 0;
  const cv::Size size = cv::getTextSize(text, kFont, scale, thickness_for(scale), &baseline);
  return Measure{size.width, size.height, baseline};
}

// The text and the scale at which it fits `max_width`: made smaller, but not below 60% of the
// scale asked for (text that small is not worth reading), then cut with "..."
std::pair<std::string, double> fitted(std::string text, double scale, int max_width)
{
  scale = std::max(scale, kMinScale);
  if (max_width <= 0)
  {
    return {std::string(), scale};
  }
  const int width = measure(text, scale).width;
  if (width > max_width)
  {
    scale = std::max(
        {kMinScale, 0.6 * scale, scale * static_cast<double>(max_width) / static_cast<double>(width)});
  }
  while (!text.empty() && measure(text, scale).width > max_width)
  {
    // cut from the end and mark the cut; once only the mark is left, nothing is drawn
    if (text.size() <= 3)
    {
      text.clear();
      break;
    }
    text.resize(text.size() - 1);
    std::string marked = text.substr(0, text.size() - 3) + "...";
    if (measure(marked, scale).width <= max_width)
    {
      text = std::move(marked);
      break;
    }
  }
  return {text, scale};
}

void put_outlined(cv::Mat& roi, const std::string& text, cv::Point origin, double scale,
                  const cv::Scalar& color)
{
  if (text.empty())
  {
    return;
  }
  const int thickness = thickness_for(scale);
  cv::putText(roi, text, origin, kFont, scale, kBlack, thickness + std::max(2, thickness), cv::LINE_AA);
  cv::putText(roi, text, origin, kFont, scale, color, thickness, cv::LINE_AA);
}

// Takes `kBacking` of the picture away inside the region, so that light text reads on a light picture
void darken(cv::Mat& roi, double amount)
{
  const double keep = 1.0 - amount;
  cv::multiply(roi, cv::Scalar(keep, keep, keep, 1.0), roi);
}

// Lines of text from the top of a region, one under the other
class Lines
{
public:
  Lines(cv::Mat& roi, int margin) : roi_(roi), margin_(margin), y_(margin) {}

  // False when the line does not fit in what is left of the region (nothing is drawn then)
  bool add(const std::string& text, double scale, const cv::Scalar& color)
  {
    const auto [shown, fit_scale] = fitted(plain_text(text), scale, roi_.cols - 2 * margin_);
    if (shown.empty())
    {
      return false;
    }
    const Measure m = measure("Ag", fit_scale);
    if (y_ + m.height + m.below > roi_.rows)
    {
      return false;
    }
    put_outlined(roi_, shown, cv::Point(margin_, y_ + m.height), fit_scale, color);
    y_ += m.height + m.below + std::max(1, m.height / 4);
    return true;
  }

private:
  cv::Mat& roi_;
  int margin_;
  int y_;
};

// ── What to say ──

struct Headline
{
  std::string text;
  cv::Scalar color;
};

Headline headline_of(const TeachView& v)
{
  switch (v.state)
  {
    case TeachState::Saved:
      return {"SAVED", kGreen};
    case TeachState::Prepare:
      return {"GET INTO THE POSE", kAmber};
    case TeachState::Capture:
      return v.owner_lost ? Headline{"OWNER LOST", kRed} : Headline{"HOLD THE POSE", kGreen};
    case TeachState::Ready:
      break;
  }
  if (!v.frames_seen)
  {
    return {"WAITING FOR CAMERA", kGrey};
  }
  if (!v.tag_seen)
  {
    return {"OWNER TAG NOT SEEN", kRed};
  }
  if (!v.owner_found)
  {
    return {"NO BODY FOUND", kRed};
  }
  if (v.wanted > 0 && v.kept >= v.wanted)
  {
    if (v.can_save)
    {
      return {"PRESS ENTER TO SAVE", kGreen};
    }
    return v.verdict_known && !v.verdict_ok ? Headline{"GESTURE REFUSED", kRed}
                                            : Headline{"ALL KEPT", kAmber};
  }
  return {"PRESS T WHEN READY", kWhite};
}

std::string count_line(const TeachView& v)
{
  std::string line = v.name.empty() ? std::string("gesture") : v.name;
  line += "   kept " + std::to_string(std::max(0, v.kept)) + " of " + std::to_string(std::max(0, v.wanted));
  if ((v.state == TeachState::Prepare || v.state == TeachState::Capture) && v.wanted > 0)
  {
    line += "   demonstration " + std::to_string(std::max(1, v.demonstration));
  }
  return line;
}

std::string rate_line(const TeachView& v)
{
  if (!(std::isfinite(v.frame_rate_hz) && v.frame_rate_hz > 0.0))
  {
    return "Frame rate: --";
  }
  char text[48];
  std::snprintf(text, sizeof(text), "Frame rate: %.1f fps", v.frame_rate_hz);
  return text;
}

// ── The regions ──

void draw_header(cv::Mat& roi, const TeachView& v, double s)
{
  darken(roi, kBacking);
  Lines lines(roi, margin_for(s));
  const Headline h = headline_of(v);
  lines.add(h.text, 1.15 * s, h.color);
  lines.add(count_line(v), 0.75 * s, kWhite);
}

void draw_status(cv::Mat& roi, const TeachView& v, double s)
{
  darken(roi, kBacking);
  Lines lines(roi, margin_for(s));
  const double scale = 0.72 * s;

  lines.add(v.tag_seen ? "Owner tag: seen" : "Owner tag: NOT SEEN", scale, v.tag_seen ? kGreen : kRed);

  std::string arms;
  cv::Scalar color = kGreen;
  if (!v.owner_found)
  {
    arms = "Arms: no body found for the owner";
    color = kRed;
  }
  else
  {
    switch (v.arms)
    {
      case ArmsStatus::AllSeen:
        arms = "Arms: all six points seen";
        break;
      case ArmsStatus::Missing:
        arms = "Arms: " + std::to_string(std::max(0, v.arm_points_seen)) + " of 6 points seen" +
               (v.arms_missing.empty() ? std::string() : ", missing " + v.arms_missing);
        color = kRed;
        break;
      case ArmsStatus::TooShort:
        arms = "Arms: an arm points at the camera";
        color = kAmber;
        break;
      case ArmsStatus::NotReadable:
        arms = "Arms: all seen, body not readable - face the camera";
        color = kAmber;
        break;
    }
  }
  lines.add(arms, scale, color);
  lines.add(rate_line(v), scale, kGrey);
}

// A text as large as fits in the box, centred, with its outline
void put_centred(cv::Mat& roi, const std::string& text, cv::Point2d centre, double max_width,
                 double max_height, const cv::Scalar& color)
{
  const std::string shown = plain_text(text);
  if (shown.empty() || max_width < 1.0 || max_height < 1.0)
  {
    return;
  }
  const Measure unit = measure(shown, 1.0);
  const double scale = std::max(
      kMinScale, std::min(max_width / std::max(1, unit.width), max_height / std::max(1, unit.height)));
  const Measure m = measure(shown, scale);
  const cv::Point origin(static_cast<int>(std::lround(centre.x - m.width / 2.0)),
                         static_cast<int>(std::lround(centre.y + m.height / 2.0)));
  put_outlined(roi, shown, origin, scale, color);
}

void draw_centre(cv::Mat& roi, const TeachView& v)
{
  const double w = roi.cols;
  const double h = roi.rows;
  if (v.state == TeachState::Prepare)
  {
    darken(roi, 0.45);
    const std::string text = v.countdown_s > 0 ? std::to_string(std::min(v.countdown_s, 99)) : "READY";
    put_centred(roi, text, cv::Point2d(w / 2.0, h / 2.0), 0.9 * w, 0.72 * h, kWhite);
  }
  else if (v.state == TeachState::Capture)
  {
    darken(roi, 0.45);
    const cv::Scalar color = v.owner_lost ? kRed : kGreen;
    put_centred(roi, v.owner_lost ? "LOST" : "HOLD", cv::Point2d(w / 2.0, h * 0.40), 0.9 * w, 0.52 * h,
                color);
    if (std::isfinite(v.capture_left_s) && v.capture_left_s >= 0.0)
    {
      char text[32];
      std::snprintf(text, sizeof(text), "%.1f s", v.capture_left_s);
      put_centred(roi, text, cv::Point2d(w / 2.0, h * 0.84), 0.6 * w, 0.2 * h, kWhite);
    }
  }
}

void draw_progress(cv::Mat& roi, const TeachView& v)
{
  if (v.state != TeachState::Capture)
  {
    return;
  }
  darken(roi, 0.7);
  const int border = std::max(1, roi.rows / 6);
  cv::rectangle(roi, cv::Rect(0, 0, roi.cols, roi.rows), kWhite, 1);
  double done = 0.0;
  if (std::isfinite(v.capture_s) && v.capture_s > 0.0 && std::isfinite(v.capture_left_s))
  {
    done = std::clamp(1.0 - v.capture_left_s / v.capture_s, 0.0, 1.0);
  }
  const int inner_w = roi.cols - 2 * border;
  const int fill = static_cast<int>(std::lround(done * inner_w));
  if (fill > 0 && roi.rows - 2 * border > 0)
  {
    cv::rectangle(roi, cv::Rect(border, border, fill, roi.rows - 2 * border), kGreen, cv::FILLED);
  }
}

void draw_verdict(cv::Mat& roi, const TeachView& v, double s)
{
  darken(roi, kBacking);
  Lines lines(roi, margin_for(s));
  const double scale = 0.5 * s;

  if (!v.clock_notice.empty())
  {
    lines.add(v.clock_notice, scale, kRed); // first: nothing below it is moving
  }
  if (!v.notice.empty())
  {
    lines.add(v.notice, scale, kAmber);
  }
  if (!v.last_result.empty())
  {
    lines.add(v.last_result, scale, kWhite);
  }
  if (v.verdict_known)
  {
    if (v.verdict_ok)
    {
      std::string text = "Verdict: OK";
      if (v.state == TeachState::Saved)
      {
        text += " - saved";
      }
      else if (v.can_save)
      {
        text += " - press Enter to save";
      }
      else if (v.kept < v.wanted)
      {
        text += " so far - keep going until all are kept";
      }
      lines.add(text, scale, kGreen);
    }
    else
    {
      lines.add("Verdict: REFUSED", scale, kRed);
      for (const std::string& reason : v.reasons)
      {
        if (!lines.add("- " + reason, scale, kRed))
        {
          break;
        }
      }
    }
    for (const std::string& warning : v.warnings)
    {
      if (!lines.add("- " + warning, scale, kAmber))
      {
        break;
      }
    }
  }
  else
  {
    lines.add("Verdict: needs " + std::to_string(kMinDemonstrations) + " kept demonstrations to judge", scale,
              kGrey);
  }
}

void draw_keys(cv::Mat& roi, const TeachView& v, double s)
{
  darken(roi, kBacking);
  struct Segment
  {
    std::string text;
    cv::Scalar color;
  };
  const std::vector<Segment> segments = {{"T: start", kWhite},
                                         {"Backspace: discard last", kWhite},
                                         {"Enter: save", v.can_save ? kGreen : kGrey},
                                         {"Esc: quit", kWhite}};
  const int margin = margin_for(s);
  const int gap = std::max(2, static_cast<int>(std::lround(24.0 * s)));
  const int available = roi.cols - 2 * margin;
  if (available <= 0)
  {
    return;
  }
  double scale = std::max(kMinScale, 0.6 * s);
  const auto total_width = [&](double sc)
  {
    int total = 0;
    for (const Segment& seg : segments)
    {
      total += measure(seg.text, sc).width;
    }
    return total + gap * static_cast<int>(segments.size() - 1);
  };
  if (total_width(scale) > available)
  {
    scale =
        std::max(kMinScale, scale * static_cast<double>(available) / static_cast<double>(total_width(scale)));
  }
  const Measure m = measure("Ag", scale);
  const int baseline = std::min(roi.rows - m.below - 1, (roi.rows + m.height) / 2);
  int x = margin;
  for (const Segment& seg : segments)
  {
    put_outlined(roi, seg.text, cv::Point(x, baseline), scale, seg.color);
    x += measure(seg.text, scale).width + gap;
  }
}

} // namespace

OverlayLayout overlay_layout(const cv::Size& size)
{
  OverlayLayout l;
  if (size.width <= 0 || size.height <= 0)
  {
    return l;
  }
  const int w = size.width;
  const int h = size.height;
  const auto of_height = [&](double fraction) { return static_cast<int>(std::lround(fraction * h)); };

  const int left_w = std::max(1, w * 62 / 100);
  const int keys_h = std::min(h, std::max(1, of_height(0.07)));
  const int keys_y = h - keys_h;

  // From the top down in bands that do not overlap; whatever does not fit above the keys is
  // cut off (and so is empty)
  int y = 0;
  const auto band = [&](int x, int width, int height)
  {
    const int top = std::min(y, keys_y);
    const int bottom = std::min(y + std::max(0, height), keys_y);
    y += std::max(0, height);
    return normalised(cv::Rect(x, top, std::min(width, w - x), bottom - top));
  };

  l.header = band(0, left_w, of_height(0.17));
  l.status = band(0, left_w, of_height(0.19));
  const int centre_w = std::max(1, w / 2);
  l.centre = band((w - centre_w) / 2, centre_w, of_height(0.32));
  y += std::max(1, of_height(0.015));
  l.progress = band(w / 4, std::max(1, w / 2), std::max(1, of_height(0.03)));
  y += std::max(1, of_height(0.015));
  l.verdict = band(0, std::max(1, w * 80 / 100), keys_y - std::min(y, keys_y));
  l.keys = normalised(cv::Rect(0, keys_y, w, keys_h));
  return l;
}

void draw_teach_overlay(cv::Mat& image, const TeachView& view)
{
  if (image.empty() || image.depth() != CV_8U ||
      (image.channels() != 1 && image.channels() != 3 && image.channels() != 4))
  {
    return;
  }
  const OverlayLayout layout = overlay_layout(image.size());
  const double s = std::max(0.05, static_cast<double>(image.rows) / 480.0);

  const auto draw_in = [&](const cv::Rect& r, auto draw)
  {
    if (r.area() > 0)
    {
      cv::Mat roi = image(r & cv::Rect(0, 0, image.cols, image.rows));
      draw(roi);
    }
  };
  draw_in(layout.header, [&](cv::Mat& roi) { draw_header(roi, view, s); });
  draw_in(layout.status, [&](cv::Mat& roi) { draw_status(roi, view, s); });
  draw_in(layout.centre, [&](cv::Mat& roi) { draw_centre(roi, view); });
  draw_in(layout.progress, [&](cv::Mat& roi) { draw_progress(roi, view); });
  draw_in(layout.verdict, [&](cv::Mat& roi) { draw_verdict(roi, view, s); });
  draw_in(layout.keys, [&](cv::Mat& roi) { draw_keys(roi, view, s); });
}

} // namespace tc::taught
