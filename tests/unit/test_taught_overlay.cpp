// B9.7: drawing what the teaching logic says onto an image (include/tiercel/taught_overlay.hpp).
// No window is opened and nothing is compared with a picture: the tests draw onto plain images
// and look at which pixels changed, where (inside the regions the layout names and nowhere
// else), and that the drawing is legible (light text and dark pixels both present, on a dark and
// on a light background), grows with the height of the image, and never throws, for tiny and
// large images, for long names and for text that is not ASCII.

#include "tiercel/taught_live.hpp"
#include "tiercel/taught_overlay.hpp"

#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <string>
#include <utility>
#include <vector>

namespace tt = tc::taught;

namespace
{

cv::Mat plain(int width, int height, int type, double value)
{
  return cv::Mat(height, width, type, cv::Scalar::all(value));
}

// A view with everything in it: what a person who has kept two demonstrations would see
tt::TeachView busy_view()
{
  tt::TeachView v;
  v.name = "wing_up_left";
  v.wanted = 5;
  v.kept = 2;
  v.attempts = 3;
  v.demonstration = 3;
  v.frames_seen = true;
  v.frame_rate_hz = 4.8;
  v.tag_seen = true;
  v.owner_found = true;
  v.arms = tt::ArmsStatus::AllSeen;
  v.arm_points_seen = 6;
  v.last_result = "That demonstration was kept (2 of 5).";
  v.notice = "Enter saves only when all 5 demonstrations are kept (2 so far).";
  return v;
}

tt::TeachView prepare_view()
{
  tt::TeachView v = busy_view();
  v.state = tt::TeachState::Prepare;
  v.countdown_s = 3;
  return v;
}

tt::TeachView capture_view(double left_s)
{
  tt::TeachView v = busy_view();
  v.state = tt::TeachState::Capture;
  v.capture_s = 2.0;
  v.capture_left_s = left_s;
  return v;
}

// Did any pixel of `image` inside `rect` differ from `value` (a plain background)?
int changed_in(const cv::Mat& image, const cv::Rect& rect, double value)
{
  int count = 0;
  const cv::Rect inside = rect & cv::Rect(0, 0, image.cols, image.rows);
  for (int y = inside.y; y < inside.y + inside.height; ++y)
  {
    for (int x = inside.x; x < inside.x + inside.width; ++x)
    {
      const cv::Vec3b p = image.at<cv::Vec3b>(y, x);
      if (p[0] != static_cast<uchar>(value) || p[1] != static_cast<uchar>(value) ||
          p[2] != static_cast<uchar>(value))
      {
        ++count;
      }
    }
  }
  return count;
}

// Pixels that differ from the background outside every region the overlay may draw in
int changed_outside_regions(const cv::Mat& image, const tt::OverlayLayout& layout, double value)
{
  cv::Mat mask(image.rows, image.cols, CV_8U, cv::Scalar(255));
  for (const cv::Rect& r :
       {layout.header, layout.status, layout.centre, layout.progress, layout.verdict, layout.keys})
  {
    const cv::Rect inside = r & cv::Rect(0, 0, image.cols, image.rows);
    if (inside.area() > 0)
    {
      mask(inside).setTo(0);
    }
  }
  int count = 0;
  for (int y = 0; y < image.rows; ++y)
  {
    for (int x = 0; x < image.cols; ++x)
    {
      if (mask.at<uchar>(y, x) == 0)
      {
        continue;
      }
      const cv::Vec3b p = image.at<cv::Vec3b>(y, x);
      if (p[0] != static_cast<uchar>(value) || p[1] != static_cast<uchar>(value) ||
          p[2] != static_cast<uchar>(value))
      {
        ++count;
      }
    }
  }
  return count;
}

// Pixels of the region that are light (all channels at least `lo`) / dark (all at most `hi`)
int count_light(const cv::Mat& image, const cv::Rect& rect, int lo)
{
  int count = 0;
  const cv::Rect inside = rect & cv::Rect(0, 0, image.cols, image.rows);
  for (int y = inside.y; y < inside.y + inside.height; ++y)
  {
    for (int x = inside.x; x < inside.x + inside.width; ++x)
    {
      const cv::Vec3b p = image.at<cv::Vec3b>(y, x);
      if (p[0] >= lo && p[1] >= lo && p[2] >= lo)
      {
        ++count;
      }
    }
  }
  return count;
}

int count_dark(const cv::Mat& image, const cv::Rect& rect, int hi)
{
  int count = 0;
  const cv::Rect inside = rect & cv::Rect(0, 0, image.cols, image.rows);
  for (int y = inside.y; y < inside.y + inside.height; ++y)
  {
    for (int x = inside.x; x < inside.x + inside.width; ++x)
    {
      const cv::Vec3b p = image.at<cv::Vec3b>(y, x);
      if (p[0] <= hi && p[1] <= hi && p[2] <= hi)
      {
        ++count;
      }
    }
  }
  return count;
}

// Pixels that are clearly green (the fill of the progress bar)
int count_green(const cv::Mat& image, const cv::Rect& rect)
{
  int count = 0;
  const cv::Rect inside = rect & cv::Rect(0, 0, image.cols, image.rows);
  for (int y = inside.y; y < inside.y + inside.height; ++y)
  {
    for (int x = inside.x; x < inside.x + inside.width; ++x)
    {
      const cv::Vec3b p = image.at<cv::Vec3b>(y, x);
      if (p[1] > 150 && p[0] < 120 && p[2] < 140)
      {
        ++count;
      }
    }
  }
  return count;
}

} // namespace

TEST_CASE("The layout puts every region inside the image and apart from the others",
          "[taught][overlay][layout]")
{
  for (const cv::Size size : {cv::Size(640, 480), cv::Size(1280, 720), cv::Size(1920, 1080),
                              cv::Size(320, 240), cv::Size(64, 48), cv::Size(3, 3)})
  {
    INFO("size " << size.width << "x" << size.height);
    const tt::OverlayLayout l = tt::overlay_layout(size);
    const std::vector<cv::Rect> regions = {l.header, l.status, l.centre, l.progress, l.verdict, l.keys};
    const cv::Rect image(0, 0, size.width, size.height);
    for (size_t i = 0; i < regions.size(); ++i)
    {
      CHECK((regions[i] & image) == regions[i]);
      for (size_t j = i + 1; j < regions.size(); ++j)
      {
        INFO("regions " << i << " and " << j);
        CHECK((regions[i] & regions[j]).area() == 0);
      }
    }
  }
}

TEST_CASE("The layout of an empty image is empty", "[taught][overlay][layout]")
{
  for (const cv::Size size : {cv::Size(0, 0), cv::Size(0, 480), cv::Size(640, 0), cv::Size(-5, -5)})
  {
    const tt::OverlayLayout l = tt::overlay_layout(size);
    CHECK(l.header.area() == 0);
    CHECK(l.status.area() == 0);
    CHECK(l.centre.area() == 0);
    CHECK(l.progress.area() == 0);
    CHECK(l.verdict.area() == 0);
    CHECK(l.keys.area() == 0);
  }
}

TEST_CASE("The regions grow with the height of the image", "[taught][overlay][layout]")
{
  const tt::OverlayLayout small = tt::overlay_layout(cv::Size(640, 480));
  const tt::OverlayLayout large = tt::overlay_layout(cv::Size(1280, 960));
  CHECK(large.header.height >= 2 * small.header.height - 2);
  CHECK(large.header.height <= 2 * small.header.height + 2);
  CHECK(large.centre.height >= 2 * small.centre.height - 2);
  CHECK(large.keys.height >= 2 * small.keys.height - 2);
  // The right of the picture is left to the camera view: the text regions stay on the left, apart
  // from the ones in the middle and along the bottom
  CHECK(small.header.x + small.header.width <= 640 * 7 / 10);
  CHECK(small.status.x + small.status.width <= 640 * 7 / 10);
}

TEST_CASE("Waiting for T draws the header, the status and the keys and leaves the middle alone",
          "[taught][overlay]")
{
  cv::Mat image = plain(640, 480, CV_8UC3, 100);
  const tt::OverlayLayout layout = tt::overlay_layout(image.size());
  tt::draw_teach_overlay(image, busy_view());

  CHECK(changed_in(image, layout.header, 100) > 200);
  CHECK(changed_in(image, layout.status, 100) > 200);
  CHECK(changed_in(image, layout.verdict, 100) > 100);
  CHECK(changed_in(image, layout.keys, 100) > 100);
  CHECK(changed_in(image, layout.centre, 100) == 0);
  CHECK(changed_in(image, layout.progress, 100) == 0);
  CHECK(changed_outside_regions(image, layout, 100) == 0);
}

TEST_CASE("The countdown is drawn large in the middle", "[taught][overlay]")
{
  cv::Mat image = plain(640, 480, CV_8UC3, 100);
  const tt::OverlayLayout layout = tt::overlay_layout(image.size());
  tt::draw_teach_overlay(image, prepare_view());
  CHECK(changed_in(image, layout.centre, 100) > 1000);
  CHECK(changed_in(image, layout.progress, 100) == 0);
  CHECK(changed_outside_regions(image, layout, 100) == 0);

  // a different number is a different drawing
  cv::Mat other = plain(640, 480, CV_8UC3, 100);
  tt::TeachView two = prepare_view();
  two.countdown_s = 2;
  tt::draw_teach_overlay(other, two);
  CHECK(cv::norm(image(layout.centre), other(layout.centre), cv::NORM_L1) > 0.0);

  // and its digit is much taller than the lines of text: at least a fifth of the image
  const cv::Mat grey = [&]
  {
    cv::Mat g;
    cv::extractChannel(image(layout.centre), g, 0);
    return g;
  }();
  cv::Mat bright;
  cv::threshold(grey, bright, 240, 255, cv::THRESH_BINARY);
  const cv::Rect box = cv::boundingRect(bright);
  CHECK(box.height >= 480 / 5);
}

TEST_CASE("HOLD is drawn in the middle and the bar fills as the capture goes on", "[taught][overlay]")
{
  const tt::OverlayLayout layout = tt::overlay_layout(cv::Size(640, 480));

  cv::Mat start = plain(640, 480, CV_8UC3, 100);
  tt::draw_teach_overlay(start, capture_view(2.0));
  CHECK(changed_in(start, layout.centre, 100) > 1000);
  CHECK(changed_in(start, layout.progress, 100) > 0); // the empty bar is there
  CHECK(count_green(start, layout.progress) == 0);
  CHECK(changed_outside_regions(start, layout, 100) == 0);

  cv::Mat half = plain(640, 480, CV_8UC3, 100);
  tt::draw_teach_overlay(half, capture_view(1.0));
  cv::Mat end = plain(640, 480, CV_8UC3, 100);
  tt::draw_teach_overlay(end, capture_view(0.0));
  const int green_half = count_green(half, layout.progress);
  const int green_end = count_green(end, layout.progress);
  CHECK(green_half > 0);
  CHECK(green_end > green_half);
  // half full is about half the area of full
  CHECK(green_half * 10 > green_end * 3);
  CHECK(green_half * 10 < green_end * 7);
}

TEST_CASE("A lost owner in a capture is drawn differently from a good one", "[taught][overlay]")
{
  const tt::OverlayLayout layout = tt::overlay_layout(cv::Size(640, 480));
  cv::Mat good = plain(640, 480, CV_8UC3, 100);
  tt::draw_teach_overlay(good, capture_view(1.0));
  cv::Mat lost = plain(640, 480, CV_8UC3, 100);
  tt::TeachView v = capture_view(1.0);
  v.owner_lost = true;
  tt::draw_teach_overlay(lost, v);
  CHECK(cv::norm(good(layout.centre), lost(layout.centre), cv::NORM_L1) > 0.0);
  CHECK(cv::norm(good(layout.header), lost(layout.header), cv::NORM_L1) > 0.0);
}

TEST_CASE("Each thing the person is told is a different drawing", "[taught][overlay]")
{
  const tt::OverlayLayout layout = tt::overlay_layout(cv::Size(640, 480));
  const auto draw = [](const tt::TeachView& v)
  {
    cv::Mat image = plain(640, 480, CV_8UC3, 100);
    tt::draw_teach_overlay(image, v);
    return image;
  };
  const cv::Mat base = draw(busy_view());

  SECTION("the owner tag")
  {
    tt::TeachView v = busy_view();
    v.tag_seen = false;
    v.owner_found = false;
    const cv::Mat m = draw(v);
    CHECK(cv::norm(base(layout.status), m(layout.status), cv::NORM_L1) > 0.0);
  }
  SECTION("the arms")
  {
    tt::TeachView v = busy_view();
    v.arms = tt::ArmsStatus::Missing;
    v.arm_points_seen = 4;
    v.arms_missing = "left wrist, right elbow";
    const cv::Mat missing = draw(v);
    CHECK(cv::norm(base(layout.status), missing(layout.status), cv::NORM_L1) > 0.0);
    v.arms = tt::ArmsStatus::TooShort;
    v.arm_points_seen = 6;
    const cv::Mat too_short = draw(v);
    CHECK(cv::norm(missing(layout.status), too_short(layout.status), cv::NORM_L1) > 0.0);
  }
  SECTION("k of K")
  {
    tt::TeachView v = busy_view();
    v.kept = 4;
    const cv::Mat m = draw(v);
    CHECK(cv::norm(base(layout.header), m(layout.header), cv::NORM_L1) > 0.0);
  }
  SECTION("the frame rate")
  {
    tt::TeachView v = busy_view();
    v.frame_rate_hz = 29.7;
    const cv::Mat m = draw(v);
    CHECK(cv::norm(base(layout.status), m(layout.status), cv::NORM_L1) > 0.0);
  }
  SECTION("the verdict and its reasons")
  {
    tt::TeachView ok = busy_view();
    ok.kept = 5;
    ok.verdict_known = true;
    ok.verdict_ok = true;
    ok.can_save = true;
    ok.notice.clear();
    ok.last_result.clear();
    tt::TeachView refused = ok;
    refused.verdict_ok = false;
    refused.can_save = false;
    refused.reasons = {"This pose overlaps the fixed gesture 'recall'.", "Your left forearm wobbled."};
    const cv::Mat a = draw(ok);
    const cv::Mat b = draw(refused);
    CHECK(cv::norm(a(layout.verdict), b(layout.verdict), cv::NORM_L1) > 0.0);
    CHECK(cv::norm(a(layout.header), b(layout.header), cv::NORM_L1) > 0.0); // the headline differs
    // Enter is highlighted on the keys line only when it would save
    CHECK(cv::norm(a(layout.keys), b(layout.keys), cv::NORM_L1) > 0.0);
  }
  SECTION("an ok verdict says so differently when it is saved, when it is waiting for Enter and when more is "
          "needed")
  {
    tt::TeachView few = busy_view();
    few.verdict_known = true;
    few.verdict_ok = true;
    few.notice.clear();
    few.last_result.clear();
    tt::TeachView saved = few;
    saved.kept = saved.wanted;
    saved.state = tt::TeachState::Saved;
    tt::TeachView waiting = saved;
    waiting.state = tt::TeachState::Ready;
    waiting.can_save = true;
    const cv::Mat a = draw(few);
    const cv::Mat b = draw(saved);
    const cv::Mat c = draw(waiting);
    CHECK(cv::norm(a(layout.verdict), b(layout.verdict), cv::NORM_L1) > 0.0);
    CHECK(cv::norm(b(layout.verdict), c(layout.verdict), cv::NORM_L1) > 0.0);
    CHECK(cv::norm(a(layout.verdict), c(layout.verdict), cv::NORM_L1) > 0.0);
  }
  SECTION("a notice")
  {
    tt::TeachView v = busy_view();
    v.notice.clear();
    const cv::Mat m = draw(v);
    CHECK(cv::norm(base(layout.verdict), m(layout.verdict), cv::NORM_L1) > 0.0);
  }
  SECTION("frame times that stopped advancing")
  {
    tt::TeachView v = busy_view();
    v.clock_notice = "Frame times are not advancing; teaching is paused.";
    const cv::Mat m = draw(v);
    CHECK(cv::norm(base(layout.verdict), m(layout.verdict), cv::NORM_L1) > 0.0);
    CHECK(changed_outside_regions(m, layout, 100) == 0);
    // it is drawn even when the verdict has a lot to say, and it is not the same picture as a notice
    tt::TeachView other = busy_view();
    other.notice = v.clock_notice;
    other.clock_notice.clear();
    CHECK(cv::norm(m(layout.verdict), draw(other)(layout.verdict), cv::NORM_L1) > 0.0);
  }
  SECTION("saved")
  {
    tt::TeachView v = busy_view();
    v.state = tt::TeachState::Saved;
    const cv::Mat m = draw(v);
    CHECK(cv::norm(base(layout.header), m(layout.header), cv::NORM_L1) > 0.0);
  }
}

TEST_CASE("The text reads on a dark and on a light background", "[taught][overlay][legible]")
{
  const tt::OverlayLayout layout = tt::overlay_layout(cv::Size(640, 480));
  for (const double background : {0.0, 255.0})
  {
    INFO("background " << background);
    cv::Mat image = plain(640, 480, CV_8UC3, background);
    tt::draw_teach_overlay(image, busy_view());
    // light text and dark pixels (backing and outline) are both in the header, whatever is behind it
    CHECK(count_light(image, layout.header, 230) > 100);
    CHECK(count_dark(image, layout.header, 130) > 1000);
    CHECK(count_light(image, layout.status, 150) > 100);
    CHECK(count_dark(image, layout.status, 130) > 1000);
    CHECK(count_light(image, layout.keys, 150) > 100);
    CHECK(count_dark(image, layout.keys, 130) > 500);
  }
}

TEST_CASE("The drawing grows with the height of the image", "[taught][overlay][scale]")
{
  // The height of the box round the light text of the header and the status: the letters are
  // twice as tall on an image twice as high
  const auto text_height = [](int height)
  {
    cv::Mat image = plain(height * 4 / 3, height, CV_8UC3, 0);
    tt::draw_teach_overlay(image, busy_view());
    const tt::OverlayLayout layout = tt::overlay_layout(image.size());
    cv::Mat grey;
    cv::extractChannel(image(layout.header | layout.status), grey, 0);
    cv::Mat light;
    cv::threshold(grey, light, 200, 255, cv::THRESH_BINARY);
    return cv::boundingRect(light).height;
  };
  const double at_240 = text_height(240);
  const double at_480 = text_height(480);
  const double at_960 = text_height(960);
  CHECK(at_240 > 0.0);
  CHECK(at_480 > 1.7 * at_240);
  CHECK(at_480 < 2.3 * at_240);
  CHECK(at_960 > 1.7 * at_480);
  CHECK(at_960 < 2.3 * at_480);
  // and the letters are tall enough to read from a distance: the headline is at least 4% of the
  // image height at 480 lines
  CHECK(at_480 > 0.1 * 480.0);
}

TEST_CASE("It does not throw, for any size, type or text", "[taught][overlay][robust]")
{
  SECTION("tiny images")
  {
    for (const cv::Size size : {cv::Size(64, 48), cv::Size(16, 12), cv::Size(1, 1), cv::Size(1, 100),
                                cv::Size(100, 1), cv::Size(7, 5)})
    {
      for (const tt::TeachView& v : {busy_view(), prepare_view(), capture_view(1.0)})
      {
        cv::Mat image = plain(size.width, size.height, CV_8UC3, 50);
        CHECK_NOTHROW(tt::draw_teach_overlay(image, v));
      }
    }
  }
  SECTION("a tiny image still shows something")
  {
    cv::Mat image = plain(64, 48, CV_8UC3, 100);
    tt::draw_teach_overlay(image, busy_view());
    CHECK(changed_in(image, cv::Rect(0, 0, 64, 48), 100) > 0);
    CHECK(changed_outside_regions(image, tt::overlay_layout(image.size()), 100) == 0);
  }
  SECTION("large images")
  {
    cv::Mat image = plain(3840, 2160, CV_8UC3, 30);
    CHECK_NOTHROW(tt::draw_teach_overlay(image, busy_view()));
    CHECK(changed_in(image, tt::overlay_layout(image.size()).header, 30) > 1000);
  }
  SECTION("empty images and types it does not draw on")
  {
    cv::Mat empty;
    CHECK_NOTHROW(tt::draw_teach_overlay(empty, busy_view()));
    cv::Mat zero(0, 640, CV_8UC3);
    CHECK_NOTHROW(tt::draw_teach_overlay(zero, busy_view()));
    cv::Mat floats(480, 640, CV_32FC3, cv::Scalar::all(0.5));
    CHECK_NOTHROW(tt::draw_teach_overlay(floats, busy_view()));
    CHECK(cv::countNonZero(floats.reshape(1) != 0.5) == 0); // untouched
    cv::Mat shorts(480, 640, CV_16UC3, cv::Scalar::all(7));
    CHECK_NOTHROW(tt::draw_teach_overlay(shorts, busy_view()));
  }
  SECTION("one and four channels")
  {
    cv::Mat grey = plain(640, 480, CV_8UC1, 100);
    CHECK_NOTHROW(tt::draw_teach_overlay(grey, busy_view()));
    CHECK(cv::countNonZero(grey != 100) > 500);
    cv::Mat bgra(480, 640, CV_8UC4, cv::Scalar(100, 100, 100, 255));
    CHECK_NOTHROW(tt::draw_teach_overlay(bgra, busy_view()));
    // the alpha channel is not darkened
    std::vector<cv::Mat> channels;
    cv::split(bgra, channels);
    CHECK(cv::countNonZero(channels[3] != 255) == 0);
    CHECK(cv::countNonZero(channels[0] != 100) > 500);
  }
  SECTION("long names and long text")
  {
    tt::TeachView v = busy_view();
    v.name = std::string(32, 'w');
    v.notice = std::string(5000, 'n');
    v.last_result = std::string(3000, 'l') + " " + std::string(3000, 'm');
    v.arms = tt::ArmsStatus::Missing;
    v.arms_missing = std::string(500, 'a');
    v.arm_points_seen = 1;
    v.verdict_known = true;
    for (int i = 0; i < 100; ++i)
    {
      v.reasons.push_back("reason number " + std::to_string(i) + " " + std::string(300, 'r'));
      v.warnings.push_back("warning " + std::to_string(i));
    }
    v.agreement.assign(20, 0.5);
    for (const cv::Size size : {cv::Size(640, 480), cv::Size(64, 48), cv::Size(1920, 1080)})
    {
      cv::Mat image = plain(size.width, size.height, CV_8UC3, 100);
      CHECK_NOTHROW(tt::draw_teach_overlay(image, v));
      CHECK(changed_outside_regions(image, tt::overlay_layout(size), 100) == 0);
    }
  }
  SECTION("text that is not ASCII, and control characters")
  {
    tt::TeachView v = busy_view();
    v.name = "d\xC3\xA9j\xC3\xA0_vu";
    v.notice = std::string("na\xC3\xAFve\t\n\x01 \xFF\xFE text");
    v.reasons = {"\xE2\x80\x9C"
                 "quoted\xE2\x80\x9D",
                 std::string("nul\0inside", 10)};
    v.verdict_known = true;
    cv::Mat image = plain(640, 480, CV_8UC3, 100);
    CHECK_NOTHROW(tt::draw_teach_overlay(image, v));
    CHECK(changed_outside_regions(image, tt::overlay_layout(image.size()), 100) == 0);
  }
  SECTION("values that are not sensible")
  {
    tt::TeachView v = capture_view(-5.0);
    v.capture_s = 0.0;
    v.frame_rate_hz = -1.0;
    v.kept = 100;
    v.wanted = 0;
    v.countdown_s = -3;
    cv::Mat image = plain(640, 480, CV_8UC3, 100);
    CHECK_NOTHROW(tt::draw_teach_overlay(image, v));
    v.capture_left_s = std::numeric_limits<double>::quiet_NaN();
    v.capture_s = std::numeric_limits<double>::infinity();
    v.frame_rate_hz = std::numeric_limits<double>::quiet_NaN();
    CHECK_NOTHROW(tt::draw_teach_overlay(image, v));
  }
}

// Not run with the others (the tag starts with a dot). For a person who wants to look at the
// drawing: TC_OVERLAY_DIR=<folder> test_taught_overlay "[.look]" writes one picture per state,
// over a mid-grey and over a bright background, as PNG files.
TEST_CASE("Writes pictures of the overlay for a person to look at", "[.look]")
{
  std::string dir;
#ifdef _WIN32
  char* value = nullptr;
  size_t length = 0;
  if (_dupenv_s(&value, &length, "TC_OVERLAY_DIR") == 0 && value != nullptr)
  {
    dir = value;
    std::free(value);
  }
#else
  if (const char* value = std::getenv("TC_OVERLAY_DIR"))
  {
    dir = value;
  }
#endif
  if (dir.empty())
  {
    SKIP("TC_OVERLAY_DIR is not set");
  }
  tt::TeachView refused = busy_view();
  refused.kept = 5;
  refused.verdict_known = true;
  refused.verdict_ok = false;
  refused.notice.clear();
  refused.reasons = {"This pose overlaps the fixed gesture 'recall': arms up and out.",
                     "Your left forearm wobbled by about 14 degrees within the demonstrations."};
  refused.warnings = {"Demonstration 2 agrees with the others on only 70% of its frames."};
  tt::TeachView ready_to_save = busy_view();
  ready_to_save.kept = 5;
  ready_to_save.verdict_known = true;
  ready_to_save.verdict_ok = true;
  ready_to_save.can_save = true;
  ready_to_save.notice.clear();
  ready_to_save.agreement = {1.0, 0.9, 1.0, 0.95, 1.0};
  tt::TeachView missing = busy_view();
  missing.arms = tt::ArmsStatus::Missing;
  missing.arm_points_seen = 4;
  missing.arms_missing = "left wrist, right elbow";
  missing.tag_seen = false;
  missing.owner_found = false;
  const std::vector<std::pair<std::string, tt::TeachView>> views = {
      {"ready", busy_view()}, {"prepare", prepare_view()},      {"capture", capture_view(1.0)},
      {"refused", refused},   {"ready_to_save", ready_to_save}, {"missing", missing}};
  for (const auto& [name, view] : views)
  {
    for (const int background : {110, 235})
    {
      cv::Mat image = plain(640, 480, CV_8UC3, background);
      tt::draw_teach_overlay(image, view);
      REQUIRE(cv::imwrite(dir + "/overlay_" + name + "_" + std::to_string(background) + ".png", image));
    }
  }
}

TEST_CASE("Drawing the same view twice gives the same picture", "[taught][overlay]")
{
  cv::Mat a = plain(640, 480, CV_8UC3, 100);
  cv::Mat b = plain(640, 480, CV_8UC3, 100);
  tt::draw_teach_overlay(a, prepare_view());
  tt::draw_teach_overlay(b, prepare_view());
  CHECK(cv::norm(a, b, cv::NORM_L1) == 0.0);
}
