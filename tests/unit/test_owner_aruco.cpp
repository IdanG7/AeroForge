// Owner lock by a worn ArUco tag (milestone B5): synthetic frames with two moving "people"
// and a tag drawn on the chest of person 1.

#include "aeroforge/perception.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;

namespace
{

constexpr double kFps = 30.0;
constexpr int kOwnerTag = 3;
constexpr int kTagPx = 40;

af::ModuleConfig make_config(int marker_id = kOwnerTag)
{
  af::ModuleConfig config;
  config.name = "owner";
  config.type = "owner_aruco";
  config.params["marker_id"] = marker_id;
  return config;
}

// A tag with a white quiet zone around it.
cv::Mat make_tag(int id, int px)
{
  cv::Mat tag;
  cv::aruco::generateImageMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), id, px, tag, 1);
  cv::Mat padded;
  cv::copyMakeBorder(tag, padded, 8, 8, 8, 8, cv::BORDER_CONSTANT, cv::Scalar(255));
  cv::Mat bgr;
  cv::cvtColor(padded, bgr, cv::COLOR_GRAY2BGR);
  return bgr;
}

struct Person
{
  cv::Rect box;
  cv::Scalar colour;
};

struct Tag
{
  int id{kOwnerTag};
  int px{kTagPx};
  const Person* on{nullptr};
};

// Person 1 walks left to right, person 2 right to left on a slightly different line, so
// the two cross and overlap around the middle of 150 frames. Person 2 is the larger box
// (nearer the camera), person 1 the smaller one in front of it.
Person person1(int frame)
{
  const int x = 60 + static_cast<int>(std::lround(frame * 3.0));
  return {cv::Rect(x, 120, 100, 260), cv::Scalar(40, 90, 200)};
}

Person person2(int frame)
{
  const int x = 480 - static_cast<int>(std::lround(frame * 3.0));
  return {cv::Rect(x - 10, 100, 120, 300), cv::Scalar(60, 160, 60)};
}

af::Frame render(int frame_index, const std::vector<Person>& people, const std::vector<Tag>& tags)
{
  af::Frame frame;
  frame.seq = static_cast<uint64_t>(frame_index);
  frame.timestamp_s = frame_index / kFps;
  frame.img = cv::Mat(480, 640, CV_8UC3, cv::Scalar(170, 170, 170));
  for (const Person& p : people)
  {
    cv::rectangle(frame.img, p.box, p.colour, cv::FILLED);
  }
  for (const Tag& t : tags)
  {
    if (t.on == nullptr)
    {
      continue;
    }
    const cv::Mat tag = make_tag(t.id, t.px);
    const int x = t.on->box.x + (t.on->box.width - tag.cols) / 2;
    const int y = t.on->box.y + 20;
    tag.copyTo(frame.img(cv::Rect(x, y, tag.cols, tag.rows)));
  }
  return frame;
}

af::Detection track(int id, const Person& p, af::Validity validity = af::Validity::Fresh)
{
  af::Detection d;
  d.id = id;
  d.bbox = p.box;
  d.centroid = cv::Point2f(p.box.x + p.box.width / 2.0f, p.box.y + p.box.height / 2.0f);
  d.validity = validity;
  return d;
}

af::PerceptionOutput step(af::IPerceptionModule& module, const af::Frame& frame,
                          const std::vector<af::Detection>& tracked)
{
  af::PerceptionOutput out;
  module.update(frame, tracked, out);
  return out;
}

// One frame of the standard two-person scene.
af::PerceptionOutput step_scene(af::IPerceptionModule& module, int i, bool tag_visible)
{
  const Person a = person1(i);
  const Person b = person2(i);
  const af::Frame frame = render(i, {b, a}, {Tag{kOwnerTag, kTagPx, tag_visible ? &a : nullptr}});
  return step(module, frame, {track(1, a), track(2, b)});
}

bool locked_on(const af::PerceptionOutput& out, int id, af::Validity validity)
{
  return out.owner_id.has_value() && *out.owner_id == id && out.owner_validity == validity;
}

bool released(const af::PerceptionOutput& out)
{
  return !out.owner_id.has_value() && out.owner_validity == af::Validity::Unavailable;
}

// Locks the module on person 1 with a few frames of tag; returns the next frame index.
int lock_first(af::IPerceptionModule& module, int frames = 5)
{
  for (int i = 0; i < frames; ++i)
  {
    step_scene(module, i, true);
  }
  return frames;
}

} // namespace

TEST_CASE("The owner module is built from its config and reports its name", "[owner_aruco]")
{
  const auto module = af::make_owner_aruco_module(make_config());
  REQUIRE(module != nullptr);
  REQUIRE(std::string(module->name()) == "owner_aruco");
}

TEST_CASE("The owner lock is acquired within 5 frames of the tag appearing", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  int first_lock = -1;
  for (int i = 0; i < 10 && first_lock < 0; ++i)
  {
    const af::PerceptionOutput out = step_scene(*module, i, true);
    if (locked_on(out, 1, af::Validity::Fresh))
    {
      first_lock = i;
    }
  }
  WARN("frames to lock (0 = on the first frame): " << first_lock);
  REQUIRE(first_lock >= 0);
  REQUIRE(first_lock < 5);
}

TEST_CASE("The lock is never on the wrong person while two people cross and overlap", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  int wrong = 0;
  int overlapping = 0;
  int locked_frames = 0;
  for (int i = 0; i < 150; ++i)
  {
    const af::PerceptionOutput out = step_scene(*module, i, true);
    if (out.owner_id.has_value())
    {
      ++locked_frames;
      if (*out.owner_id != 1)
      {
        ++wrong;
      }
    }
    if ((person1(i).box & person2(i).box).area() > 0)
    {
      ++overlapping;
    }
  }
  WARN("wrong-lock frames: " << wrong << ", locked frames: " << locked_frames
                             << " of 150, overlapping frames: " << overlapping);
  REQUIRE(overlapping > 20); // the scene really does make them overlap
  REQUIRE(wrong == 0);
  REQUIRE(locked_frames >= 145);
}

TEST_CASE("The lock holds as Predicted through a one second tag occlusion and returns to Fresh",
          "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  int i = lock_first(*module);
  for (int k = 0; k < 30; ++k, ++i)
  {
    REQUIRE(locked_on(step_scene(*module, i, false), 1, af::Validity::Predicted));
  }
  REQUIRE(locked_on(step_scene(*module, i, true), 1, af::Validity::Fresh));
}

TEST_CASE("The lock is released when the tag has not been seen for hold_s", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  const int last_seen = start - 1;
  // hold_s is 3 s: 3.0 s after the last sighting is still held, beyond it is released
  REQUIRE(locked_on(step_scene(*module, last_seen + 85, false), 1, af::Validity::Predicted));
  REQUIRE(locked_on(step_scene(*module, last_seen + 90, false), 1, af::Validity::Predicted));
  REQUIRE(released(step_scene(*module, last_seen + 91, false)));
  REQUIRE(released(step_scene(*module, last_seen + 92, false)));
}

TEST_CASE("A shorter hold_s releases sooner", "[owner_aruco]")
{
  af::ModuleConfig config = make_config();
  config.params["hold_s"] = 0.5;
  auto module = af::make_owner_aruco_module(config);
  const int start = lock_first(*module);
  REQUIRE(locked_on(step_scene(*module, start + 10, false), 1, af::Validity::Predicted));
  REQUIRE(released(step_scene(*module, start + 20, false)));
}

TEST_CASE("The lock is released when the track disappears and does not move to another person",
          "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);

  // Person 1 leaves the tracker's list (and the scene): person 2 is still tracked
  const Person b = person2(start);
  const af::Frame frame = render(start, {b}, {});
  REQUIRE(released(step(*module, frame, {track(2, b)})));

  // ... and stays released with person 2 around, also when person 1's track id is back
  // but the tag is not seen
  for (int i = start + 1; i < start + 20; ++i)
  {
    const Person a = person1(i);
    const Person b2 = person2(i);
    const af::Frame f = render(i, {b2, a}, {});
    const auto out = step(*module, f, {track(1, a), track(2, b2)});
    REQUIRE(released(out));
  }
  // seeing the tag again re-acquires
  REQUIRE(locked_on(step_scene(*module, start + 20, true), 1, af::Validity::Fresh));
}

TEST_CASE("The lock moves at once when the tag is seen on another person", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  const Person a = person1(start);
  const Person b = person2(start);
  const af::Frame frame = render(start, {b, a}, {Tag{kOwnerTag, kTagPx, &b}});
  REQUIRE((a.box & b.box).area() == 0); // the tag is on person 2 only
  REQUIRE(locked_on(step(*module, frame, {track(1, a), track(2, b)}), 2, af::Validity::Fresh));
}

TEST_CASE("A tag with another marker id is ignored", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  for (int i = 0; i < 20; ++i)
  {
    const Person a = person1(i);
    const Person b = person2(i);
    const af::Frame frame = render(i, {b, a}, {Tag{kOwnerTag + 1, kTagPx, &a}});
    REQUIRE(released(step(*module, frame, {track(1, a), track(2, b)})));
  }
}

TEST_CASE("Two owner tags on two people give no new lock", "[owner_aruco]")
{
  SECTION("with no lock held")
  {
    auto module = af::make_owner_aruco_module(make_config());
    for (int i = 0; i < 10; ++i)
    {
      const Person a = person1(i);
      const Person b = person2(i);
      const af::Frame frame = render(i, {b, a}, {Tag{kOwnerTag, kTagPx, &a}, Tag{kOwnerTag, kTagPx, &b}});
      REQUIRE(released(step(*module, frame, {track(1, a), track(2, b)})));
    }
  }

  SECTION("with a lock held it is kept as Predicted, not moved")
  {
    auto module = af::make_owner_aruco_module(make_config());
    const int start = lock_first(*module);
    const Person a = person1(start);
    const Person b = person2(start);
    const af::Frame frame = render(start, {b, a}, {Tag{kOwnerTag, kTagPx, &a}, Tag{kOwnerTag, kTagPx, &b}});
    REQUIRE(locked_on(step(*module, frame, {track(1, a), track(2, b)}), 1, af::Validity::Predicted));
  }
}

TEST_CASE("A tag smaller than min_marker_px is ignored", "[owner_aruco]")
{
  const Person a = person1(0);
  const Person b = person2(0);
  const af::Frame frame = render(0, {b, a}, {Tag{kOwnerTag, kTagPx, &a}});

  af::ModuleConfig strict = make_config();
  strict.params["min_marker_px"] = 60;
  REQUIRE(released(step(*af::make_owner_aruco_module(strict), frame, {track(1, a), track(2, b)})));

  af::ModuleConfig lenient = make_config();
  lenient.params["min_marker_px"] = 30;
  REQUIRE(locked_on(step(*af::make_owner_aruco_module(lenient), frame, {track(1, a), track(2, b)}), 1,
                    af::Validity::Fresh));
}

TEST_CASE("Detections without a track id are ignored", "[owner_aruco]")
{
  const Person a = person1(0);
  const Person b = person2(0);
  const af::Frame frame = render(0, {b, a}, {Tag{kOwnerTag, kTagPx, &a}});

  SECTION("when they are the only box around the tag")
  {
    auto module = af::make_owner_aruco_module(make_config());
    REQUIRE(released(step(*module, frame, {track(-1, a), track(2, b)})));
  }

  SECTION("and they do not win as the smallest enclosing box")
  {
    auto module = af::make_owner_aruco_module(make_config());
    Person small = a;
    small.box = cv::Rect(a.box.x + 10, a.box.y + 10, 80, 100);
    REQUIRE(locked_on(step(*module, frame, {track(-1, small), track(1, a), track(2, b)}), 1,
                      af::Validity::Fresh));
  }
}

TEST_CASE("The smallest box around the tag is the owner", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const Person a = person1(0);
  Person big = a;
  big.box = cv::Rect(0, 0, 640, 480);
  const af::Frame frame = render(0, {a}, {Tag{kOwnerTag, kTagPx, &a}});
  REQUIRE(locked_on(step(*module, frame, {track(7, big), track(1, a)}), 1, af::Validity::Fresh));
}

TEST_CASE("Tracks that are not Fresh or Predicted cannot be the owner", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const Person a = person1(0);
  const af::Frame frame = render(0, {a}, {Tag{kOwnerTag, kTagPx, &a}});
  REQUIRE(released(step(*module, frame, {track(1, a, af::Validity::Invalid)})));
  af::Frame next = frame; // a time that does not advance would release the lock
  next.timestamp_s = 1.0 / kFps;
  REQUIRE(locked_on(step(*module, next, {track(1, a, af::Validity::Predicted)}), 1, af::Validity::Fresh));
}

TEST_CASE("Empty and non-colour frames change the lock only by the timeout", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  const Person a = person1(start);
  const Person b = person2(start);

  af::Frame empty;
  empty.timestamp_s = start / kFps;
  REQUIRE(locked_on(step(*module, empty, {track(1, a), track(2, b)}), 1, af::Validity::Predicted));

  af::Frame grey;
  grey.timestamp_s = (start + 1) / kFps;
  grey.img = cv::Mat(480, 640, CV_8UC1, cv::Scalar(128));
  REQUIRE(locked_on(step(*module, grey, {track(1, a), track(2, b)}), 1, af::Validity::Predicted));

  empty.timestamp_s = start / kFps + 3.5;
  REQUIRE(released(step(*module, empty, {track(1, a), track(2, b)})));
}

// The scene at frame `i` with the given time written on the frame instead of i / fps. The tag is
// not drawn, so the lock can only be held by the timer.
af::PerceptionOutput step_scene_at(af::IPerceptionModule& module, int i, double timestamp_s)
{
  const Person a = person1(i);
  const Person b = person2(i);
  af::Frame frame = render(i, {b, a}, {});
  frame.timestamp_s = timestamp_s;
  return step(module, frame, {track(1, a), track(2, b)});
}

TEST_CASE("A timestamp that is not a number releases the lock", "[owner_aruco][timestamp]")
{
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()})
  {
    DYNAMIC_SECTION("timestamp " << bad)
    {
      auto module = af::make_owner_aruco_module(make_config());
      const int start = lock_first(*module);
      REQUIRE(released(step_scene_at(*module, start, bad)));
      // still released while the time stays bad, however long: the timer cannot be trusted
      for (int k = 1; k < 5; ++k)
      {
        REQUIRE(released(step_scene_at(*module, start + k, bad)));
      }
      // seen again on a frame with a good time: locked again, and the hold timer works again
      REQUIRE(locked_on(step_scene(*module, start + 5, true), 1, af::Validity::Fresh));
      REQUIRE(locked_on(step_scene(*module, start + 5 + 85, false), 1, af::Validity::Predicted));
      REQUIRE(released(step_scene(*module, start + 5 + 92, false)));
    }
  }
}

TEST_CASE("A timestamp that goes backwards or does not advance releases the lock", "[owner_aruco][timestamp]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const int start = lock_first(*module); // last sighting at (start - 1) / fps
  const double last = (start - 1) / kFps;

  SECTION("backwards")
  {
    REQUIRE(released(step_scene_at(*module, start, last - 100.0)));
    // a clock that now runs from the earlier time on does not bring the lock back by itself
    for (int k = 1; k < 5; ++k)
    {
      REQUIRE(released(step_scene_at(*module, start + k, last - 100.0 + k / kFps)));
    }
    REQUIRE(released(step_scene_at(*module, start + 5, last - 100.0 + 5 / kFps)));
  }

  SECTION("not advancing")
  {
    REQUIRE(released(step_scene_at(*module, start, last)));
  }

  SECTION("a small step back is enough")
  {
    REQUIRE(released(step_scene_at(*module, start, last - 1e-3)));
  }

  SECTION("advancing again afterwards, the tag brings the lock back")
  {
    REQUIRE(released(step_scene_at(*module, start, last - 1.0)));
    REQUIRE(locked_on(step_scene(*module, start + 1, true), 1, af::Validity::Fresh));
  }
}

TEST_CASE("reset releases the lock", "[owner_aruco]")
{
  auto module = af::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  module->reset();
  REQUIRE(released(step_scene(*module, start, false)));
}

TEST_CASE("Owner parameters are validated and the message names the parameter", "[owner_aruco][config]")
{
  SECTION("marker_id is required and not negative")
  {
    af::ModuleConfig none = make_config();
    none.params.clear();
    REQUIRE_THROWS_AS(af::make_owner_aruco_module(none), std::invalid_argument);
    REQUIRE_THROWS_WITH(af::make_owner_aruco_module(none), ContainsSubstring("marker_id"));
    REQUIRE_THROWS_WITH(af::make_owner_aruco_module(make_config(-1)), ContainsSubstring("marker_id"));
  }

  SECTION("marker_id must be an integer")
  {
    af::ModuleConfig config = make_config();
    config.params["marker_id"] = std::string("three");
    REQUIRE_THROWS_WITH(af::make_owner_aruco_module(config), ContainsSubstring("marker_id"));
  }

  SECTION("marker_id must exist in the dictionary")
  {
    REQUIRE_THROWS_WITH(af::make_owner_aruco_module(make_config(50)), ContainsSubstring("marker_id"));
  }

  SECTION("dict_id must be a predefined dictionary")
  {
    af::ModuleConfig config = make_config();
    config.params["dict_id"] = -1;
    REQUIRE_THROWS_WITH(af::make_owner_aruco_module(config), ContainsSubstring("dict_id"));
    config.params["dict_id"] = 1000;
    REQUIRE_THROWS_WITH(af::make_owner_aruco_module(config), ContainsSubstring("dict_id"));
  }

  SECTION("hold_s must be positive and finite")
  {
    for (const double bad : {0.0, -1.0, std::nan(""), HUGE_VAL})
    {
      af::ModuleConfig config = make_config();
      config.params["hold_s"] = bad;
      REQUIRE_THROWS_AS(af::make_owner_aruco_module(config), std::invalid_argument);
      REQUIRE_THROWS_WITH(af::make_owner_aruco_module(config), ContainsSubstring("hold_s"));
    }
  }

  SECTION("min_marker_px must be at least 1")
  {
    af::ModuleConfig config = make_config();
    config.params["min_marker_px"] = 0;
    REQUIRE_THROWS_AS(af::make_owner_aruco_module(config), std::invalid_argument);
    REQUIRE_THROWS_WITH(af::make_owner_aruco_module(config), ContainsSubstring("min_marker_px"));
  }

  SECTION("good values are accepted")
  {
    af::ModuleConfig config = make_config();
    config.params["dict_id"] = 0;
    config.params["hold_s"] = 2; // a whole number from YAML arrives as an int
    config.params["min_marker_px"] = 12;
    REQUIRE_NOTHROW(af::make_owner_aruco_module(config));
  }
}
