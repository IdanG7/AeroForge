// Owner lock by a worn ArUco tag (milestone B5): synthetic frames with two moving "people"
// and a tag drawn on the chest of person 1.

#include "tiercel/perception.hpp"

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

tc::ModuleConfig make_config(int marker_id = kOwnerTag)
{
  tc::ModuleConfig config;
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

tc::Frame render(int frame_index, const std::vector<Person>& people, const std::vector<Tag>& tags)
{
  tc::Frame frame;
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

tc::Detection track(int id, const Person& p, tc::Validity validity = tc::Validity::Fresh)
{
  tc::Detection d;
  d.id = id;
  d.bbox = p.box;
  d.centroid = cv::Point2f(p.box.x + p.box.width / 2.0f, p.box.y + p.box.height / 2.0f);
  d.validity = validity;
  return d;
}

tc::PerceptionOutput step(tc::IPerceptionModule& module, const tc::Frame& frame,
                          const std::vector<tc::Detection>& tracked)
{
  tc::PerceptionOutput out;
  module.update(frame, tracked, out);
  return out;
}

// One frame of the standard two-person scene.
tc::PerceptionOutput step_scene(tc::IPerceptionModule& module, int i, bool tag_visible)
{
  const Person a = person1(i);
  const Person b = person2(i);
  const tc::Frame frame = render(i, {b, a}, {Tag{kOwnerTag, kTagPx, tag_visible ? &a : nullptr}});
  return step(module, frame, {track(1, a), track(2, b)});
}

bool locked_on(const tc::PerceptionOutput& out, int id, tc::Validity validity)
{
  return out.owner_id.has_value() && *out.owner_id == id && out.owner_validity == validity;
}

bool released(const tc::PerceptionOutput& out)
{
  return !out.owner_id.has_value() && out.owner_validity == tc::Validity::Unavailable;
}

// Locks the module on person 1 with a few frames of tag; returns the next frame index.
int lock_first(tc::IPerceptionModule& module, int frames = 5)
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
  const auto module = tc::make_owner_aruco_module(make_config());
  REQUIRE(module != nullptr);
  REQUIRE(std::string(module->name()) == "owner_aruco");
}

TEST_CASE("The owner lock is acquired within 5 frames of the tag appearing", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  int first_lock = -1;
  for (int i = 0; i < 10 && first_lock < 0; ++i)
  {
    const tc::PerceptionOutput out = step_scene(*module, i, true);
    if (locked_on(out, 1, tc::Validity::Fresh))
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
  auto module = tc::make_owner_aruco_module(make_config());
  int wrong = 0;
  int overlapping = 0;
  int locked_frames = 0;
  for (int i = 0; i < 150; ++i)
  {
    const tc::PerceptionOutput out = step_scene(*module, i, true);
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
  auto module = tc::make_owner_aruco_module(make_config());
  int i = lock_first(*module);
  for (int k = 0; k < 30; ++k, ++i)
  {
    REQUIRE(locked_on(step_scene(*module, i, false), 1, tc::Validity::Predicted));
  }
  REQUIRE(locked_on(step_scene(*module, i, true), 1, tc::Validity::Fresh));
}

TEST_CASE("The lock is released when the tag has not been seen for hold_s", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  const int last_seen = start - 1;
  // hold_s is 3 s: 3.0 s after the last sighting is still held, beyond it is released
  REQUIRE(locked_on(step_scene(*module, last_seen + 85, false), 1, tc::Validity::Predicted));
  REQUIRE(locked_on(step_scene(*module, last_seen + 90, false), 1, tc::Validity::Predicted));
  REQUIRE(released(step_scene(*module, last_seen + 91, false)));
  REQUIRE(released(step_scene(*module, last_seen + 92, false)));
}

TEST_CASE("A shorter hold_s releases sooner", "[owner_aruco]")
{
  tc::ModuleConfig config = make_config();
  config.params["hold_s"] = 0.5;
  auto module = tc::make_owner_aruco_module(config);
  const int start = lock_first(*module);
  REQUIRE(locked_on(step_scene(*module, start + 10, false), 1, tc::Validity::Predicted));
  REQUIRE(released(step_scene(*module, start + 20, false)));
}

TEST_CASE("The lock is released when the track disappears and does not move to another person",
          "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);

  // Person 1 leaves the tracker's list (and the scene): person 2 is still tracked
  const Person b = person2(start);
  const tc::Frame frame = render(start, {b}, {});
  REQUIRE(released(step(*module, frame, {track(2, b)})));

  // ... and stays released with person 2 around, also when person 1's track id is back
  // but the tag is not seen
  for (int i = start + 1; i < start + 20; ++i)
  {
    const Person a = person1(i);
    const Person b2 = person2(i);
    const tc::Frame f = render(i, {b2, a}, {});
    const auto out = step(*module, f, {track(1, a), track(2, b2)});
    REQUIRE(released(out));
  }
  // seeing the tag again re-acquires
  REQUIRE(locked_on(step_scene(*module, start + 20, true), 1, tc::Validity::Fresh));
}

TEST_CASE("The lock moves at once when the tag is seen on another person", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  const Person a = person1(start);
  const Person b = person2(start);
  const tc::Frame frame = render(start, {b, a}, {Tag{kOwnerTag, kTagPx, &b}});
  REQUIRE((a.box & b.box).area() == 0); // the tag is on person 2 only
  REQUIRE(locked_on(step(*module, frame, {track(1, a), track(2, b)}), 2, tc::Validity::Fresh));
}

TEST_CASE("A tag with another marker id is ignored", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  for (int i = 0; i < 20; ++i)
  {
    const Person a = person1(i);
    const Person b = person2(i);
    const tc::Frame frame = render(i, {b, a}, {Tag{kOwnerTag + 1, kTagPx, &a}});
    REQUIRE(released(step(*module, frame, {track(1, a), track(2, b)})));
  }
}

TEST_CASE("Two owner tags on two people give no new lock", "[owner_aruco]")
{
  SECTION("with no lock held")
  {
    auto module = tc::make_owner_aruco_module(make_config());
    for (int i = 0; i < 10; ++i)
    {
      const Person a = person1(i);
      const Person b = person2(i);
      const tc::Frame frame = render(i, {b, a}, {Tag{kOwnerTag, kTagPx, &a}, Tag{kOwnerTag, kTagPx, &b}});
      REQUIRE(released(step(*module, frame, {track(1, a), track(2, b)})));
    }
  }

  SECTION("with a lock held it is kept as Predicted, not moved")
  {
    auto module = tc::make_owner_aruco_module(make_config());
    const int start = lock_first(*module);
    const Person a = person1(start);
    const Person b = person2(start);
    const tc::Frame frame = render(start, {b, a}, {Tag{kOwnerTag, kTagPx, &a}, Tag{kOwnerTag, kTagPx, &b}});
    REQUIRE(locked_on(step(*module, frame, {track(1, a), track(2, b)}), 1, tc::Validity::Predicted));
  }
}

TEST_CASE("A tag smaller than min_marker_px is ignored", "[owner_aruco]")
{
  const Person a = person1(0);
  const Person b = person2(0);
  const tc::Frame frame = render(0, {b, a}, {Tag{kOwnerTag, kTagPx, &a}});

  tc::ModuleConfig strict = make_config();
  strict.params["min_marker_px"] = 60;
  REQUIRE(released(step(*tc::make_owner_aruco_module(strict), frame, {track(1, a), track(2, b)})));

  tc::ModuleConfig lenient = make_config();
  lenient.params["min_marker_px"] = 30;
  REQUIRE(locked_on(step(*tc::make_owner_aruco_module(lenient), frame, {track(1, a), track(2, b)}), 1,
                    tc::Validity::Fresh));
}

TEST_CASE("Detections without a track id are ignored", "[owner_aruco]")
{
  const Person a = person1(0);
  const Person b = person2(0);
  const tc::Frame frame = render(0, {b, a}, {Tag{kOwnerTag, kTagPx, &a}});

  SECTION("when they are the only box around the tag")
  {
    auto module = tc::make_owner_aruco_module(make_config());
    REQUIRE(released(step(*module, frame, {track(-1, a), track(2, b)})));
  }

  SECTION("and they do not win as the smallest enclosing box")
  {
    auto module = tc::make_owner_aruco_module(make_config());
    Person small = a;
    small.box = cv::Rect(a.box.x + 10, a.box.y + 10, 80, 100);
    REQUIRE(locked_on(step(*module, frame, {track(-1, small), track(1, a), track(2, b)}), 1,
                      tc::Validity::Fresh));
  }
}

TEST_CASE("The smallest box around the tag is the owner", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const Person a = person1(0);
  Person big = a;
  big.box = cv::Rect(0, 0, 640, 480);
  const tc::Frame frame = render(0, {a}, {Tag{kOwnerTag, kTagPx, &a}});
  REQUIRE(locked_on(step(*module, frame, {track(7, big), track(1, a)}), 1, tc::Validity::Fresh));
}

namespace
{

// A frame with the people drawn and the owner's tag centred on `centre`, wherever that is.
tc::Frame render_tag_at(int frame_index, const std::vector<Person>& people, cv::Point centre,
                        int tag_px = kTagPx)
{
  tc::Frame frame = render(frame_index, people, {});
  const cv::Mat tag = make_tag(kOwnerTag, tag_px);
  tag.copyTo(frame.img(cv::Rect(centre.x - tag.cols / 2, centre.y - tag.rows / 2, tag.cols, tag.rows)));
  return frame;
}

const cv::Scalar kOtherColour(60, 160, 60);
const cv::Scalar kOwnerColour(40, 90, 200);

// The owner's box and tag for the choice-rule tests: a 100 x 260 box with the tag (40 px) on the
// chest, 0.18 of the box height from its top and centred across it.
const Person kOwnerBox{cv::Rect(200, 120, 100, 260), kOwnerColour};
const cv::Point kOwnerTagCentre(250, 168);

} // namespace

// Choice rule (technical debt 2.24): among the boxes around the tag, the one where the tag sits
// like a chest tag (torso height, near the middle across, a plausible size for the box) is the
// owner, not simply the smallest box.

TEST_CASE("A smaller person's box that overlaps the owner and holds the tag does not take the lock",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());

  SECTION("the tag is too big for the small box (a farther person)")
  {
    const Person far_person{cv::Rect(220, 100, 60, 130), kOtherColour};
    REQUIRE(far_person.box.contains(kOwnerTagCentre));
    REQUIRE(far_person.box.area() < kOwnerBox.box.area());
    const tc::Frame frame = render_tag_at(0, {kOwnerBox, far_person}, kOwnerTagCentre);
    REQUIRE(
        locked_on(step(*module, frame, {track(1, kOwnerBox), track(2, far_person)}), 1, tc::Validity::Fresh));
  }

  SECTION("the tag is far down in the small box, not at chest height")
  {
    const Person owner{cv::Rect(200, 200, 100, 260), kOwnerColour};
    const cv::Point tag_centre(250, 248);
    const Person shorter{cv::Rect(215, 40, 70, 240), kOtherColour};
    REQUIRE(shorter.box.contains(tag_centre));
    REQUIRE(shorter.box.area() < owner.box.area());
    const tc::Frame frame = render_tag_at(0, {owner, shorter}, tag_centre);
    REQUIRE(locked_on(step(*module, frame, {track(1, owner), track(2, shorter)}), 1, tc::Validity::Fresh));
  }
}

TEST_CASE("The lock stays on the owner while a smaller person crosses in front of the tag",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  int crossing = 0;
  for (int i = 0; i < 60; ++i)
  {
    const Person other{cv::Rect(100 + 3 * i, 100, 60, 130), kOtherColour};
    crossing += other.box.contains(kOwnerTagCentre) ? 1 : 0;
    const tc::Frame frame = render_tag_at(i, {kOwnerBox, other}, kOwnerTagCentre);
    REQUIRE(locked_on(step(*module, frame, {track(1, kOwnerBox), track(2, other)}), 1, tc::Validity::Fresh));
  }
  REQUIRE(crossing > 10); // the other person really does hold the tag's centre for a while
}

TEST_CASE("A smaller box that is the owner still gets the lock when a nearer person's box holds the tag too",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  // a small, distant owner: a 60 x 180 box with a 24 px tag centred on the chest ...
  const Person owner{cv::Rect(300, 200, 60, 180), kOwnerColour};
  const cv::Point tag_centre(330, 254);
  // ... and a nearer, larger person whose box also holds the tag centre, well off its centre line
  const Person nearer{cv::Rect(282, 150, 160, 330), kOtherColour};
  REQUIRE(owner.box.contains(tag_centre));
  REQUIRE(nearer.box.contains(tag_centre));
  const tc::Frame frame = render_tag_at(0, {nearer, owner}, tag_centre, 24);
  REQUIRE(locked_on(step(*module, frame, {track(2, nearer), track(1, owner)}), 1, tc::Validity::Fresh));
}

TEST_CASE("An existing lock does not jump to an overlapping box that is only slightly more plausible",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const Person bystander{cv::Rect(450, 120, 100, 260), kOtherColour};
  for (int i = 0; i < 5; ++i)
  {
    const tc::Frame frame = render_tag_at(i, {kOwnerBox, bystander}, kOwnerTagCentre);
    REQUIRE(
        locked_on(step(*module, frame, {track(1, kOwnerBox), track(2, bystander)}), 1, tc::Validity::Fresh));
  }

  // A 90 x 200 box holds the tag too; its tag is a little better placed than on the owner's box,
  // and it is the smaller box, but not by enough to take the lock.
  const Person rival{cv::Rect(205, 88, 90, 200), kOtherColour};
  REQUIRE(rival.box.contains(kOwnerTagCentre));
  REQUIRE(rival.box.area() < kOwnerBox.box.area());
  for (int i = 5; i < 20; ++i)
  {
    const tc::Frame frame = render_tag_at(i, {kOwnerBox, rival, bystander}, kOwnerTagCentre);
    // the lock stays, but the tag is not seen on the owner alone: Predicted, not Fresh
    REQUIRE(locked_on(step(*module, frame, {track(1, kOwnerBox), track(2, rival), track(3, bystander)}), 1,
                      tc::Validity::Predicted));
  }
}

TEST_CASE("An existing lock does not move while its own box still holds the tag, whoever else holds it",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  // the tag sits low on a 100 x 300 box (0.58 of its height: the edge of a chest tag)
  const Person low{cv::Rect(200, 6, 100, 300), kOwnerColour};
  const cv::Point tag_centre(250, 180);
  for (int i = 0; i < 5; ++i)
  {
    const tc::Frame frame = render_tag_at(i, {low}, tag_centre);
    REQUIRE(locked_on(step(*module, frame, {track(1, low)}), 1, tc::Validity::Fresh));
  }
  // a larger box appears around the same tag with the tag exactly at a chest's place: the better
  // fit, but a hand-off to a bystander is the wrong way to be wrong, so the lock stays
  const Person chest{cv::Rect(175, 40, 150, 400), kOtherColour};
  const tc::Frame frame = render_tag_at(5, {chest, low}, tag_centre);
  REQUIRE(low.box.area() < chest.box.area());
  REQUIRE(locked_on(step(*module, frame, {track(1, low), track(2, chest)}), 1, tc::Validity::Predicted));
}

TEST_CASE("A held owner that fits clearly better than an overlapping bystander stays Fresh",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  // a bystander walking behind the owner: a 120 x 300 box that holds the tag centre 36 px off its
  // own centre line, well outside what a worn tag looks like
  const Person bystander{cv::Rect(kOwnerTagCentre.x - 96, 100, 120, 300), kOtherColour};
  REQUIRE(bystander.box.contains(kOwnerTagCentre));
  for (int i = 0; i < 20; ++i)
  {
    const tc::Frame frame = render_tag_at(i, {bystander, kOwnerBox}, kOwnerTagCentre);
    const tc::PerceptionOutput out = step(*module, frame, {track(1, kOwnerBox), track(2, bystander)});
    // the first frame locks (the bystander's box is the clearly worse fit); the lock is then
    // refreshed every frame
    REQUIRE(locked_on(out, 1, tc::Validity::Fresh));
  }
}

TEST_CASE("When the tracker swaps two ids while the boxes overlap, the held id is not Fresh until the tag "
          "is alone on a box",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  // person 1 carries the tag (the owner) and is tracked as id 1 until frame 64. The tag's centre
  // is inside person 2's box from frame 60 to frame 79.
  constexpr int kSwapAt = 65;
  constexpr int kLastOverlap = 79;
  for (int i = 0; i < 150; ++i)
  {
    const Person owner = person1(i);
    const Person bystander = person2(i);
    const bool swapped = i >= kSwapAt;
    const tc::Frame frame = render(i, {bystander, owner}, {Tag{kOwnerTag, kTagPx, &owner}});
    // after the swap the owner is id 7 and the bystander has the held id 1
    const tc::PerceptionOutput out =
        step(*module, frame, {track(swapped ? 7 : 1, owner), track(swapped ? 1 : 2, bystander)});
    if (i >= kSwapAt && i <= kLastOverlap)
    {
      REQUIRE(owner.box.contains(cv::Point(owner.box.x + 50, owner.box.y + 48)));
      REQUIRE(bystander.box.contains(cv::Point(owner.box.x + 50, owner.box.y + 48)));
      // the lock is kept on id 1 (it never moves while its box holds the tag) but it is not
      // reported as seen: the tag is inside two boxes and neither is clearly the better fit
      REQUIRE(locked_on(out, 1, tc::Validity::Predicted));
    }
    else if (i == kLastOverlap + 3)
    {
      // the boxes have separated and the tag is alone in id 7's box: the lock moves to it at once
      REQUIRE(locked_on(out, 7, tc::Validity::Fresh));
    }
  }
}

TEST_CASE("A tag in an implausible place on the only box around it does not move an existing lock",
          "[owner_aruco][choice]")
{
  // person 2's box alone holds the tag, near the bottom of the box: not where a chest tag is
  const Person a = person1(5);
  const Person b = person2(5);
  const cv::Point low_on_b(b.box.x + b.box.width / 2, b.box.y + b.box.height * 9 / 10);
  REQUIRE_FALSE(a.box.contains(low_on_b));
  const tc::Frame frame = render_tag_at(5, {b, a}, low_on_b);

  SECTION("a lock on another track is kept, as Predicted (the tag was not seen on it)")
  {
    auto module = tc::make_owner_aruco_module(make_config());
    lock_first(*module);
    REQUIRE(locked_on(step(*module, frame, {track(1, a), track(2, b)}), 1, tc::Validity::Predicted));
  }

  SECTION("with no lock held it is taken, as before: a single box around the tag is not second-guessed")
  {
    auto module = tc::make_owner_aruco_module(make_config());
    REQUIRE(locked_on(step(*module, frame, {track(1, a), track(2, b)}), 2, tc::Validity::Fresh));
  }
}

TEST_CASE("A larger overlapping box that fits as well as the owner's does not get the lock",
          "[owner_aruco][choice]")
{
  // the bystander's 120 x 300 box has the tag at 0.23 of its height, 0.13 of its height in size and
  // `dx` pixels off its centre line: as good a chest-tag fit as the owner's box, or better
  for (const int dx : {0, 8, 20})
  {
    DYNAMIC_SECTION("bystander centre line " << dx << " px from the tag")
    {
      auto module = tc::make_owner_aruco_module(make_config());
      const Person bystander{cv::Rect(kOwnerTagCentre.x - 60 + dx, 100, 120, 300), kOtherColour};
      REQUIRE(bystander.box.contains(kOwnerTagCentre));
      const tc::Frame frame = render_tag_at(0, {bystander, kOwnerBox}, kOwnerTagCentre);
      const tc::PerceptionOutput out = step(*module, frame, {track(1, kOwnerBox), track(2, bystander)});
      REQUIRE_FALSE((out.owner_id.has_value() && *out.owner_id == 2));
    }
  }
}

TEST_CASE("A held lock whose own box is implausible this frame is not handed to a bystander",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  for (int i = 0; i < 5; ++i)
  {
    const tc::Frame frame = render_tag_at(i, {kOwnerBox}, kOwnerTagCentre);
    REQUIRE(locked_on(step(*module, frame, {track(1, kOwnerBox)}), 1, tc::Validity::Fresh));
  }
  // the owner's tracked box lags the person: the tag is now 0.4 of the box width off its centre
  // line, near its edge, so this box does not fit a chest tag. A bystander's box holds the tag
  // with a good fit.
  const cv::Point tag_centre(kOwnerBox.box.x + 90, 168);
  const Person bystander{cv::Rect(tag_centre.x - 45, 100, 90, 260), kOtherColour};
  REQUIRE(kOwnerBox.box.contains(tag_centre));
  REQUIRE(bystander.box.contains(tag_centre));
  const tc::Frame frame = render_tag_at(5, {kOwnerBox, bystander}, tag_centre);
  REQUIRE(locked_on(step(*module, frame, {track(1, kOwnerBox), track(2, bystander)}), 1,
                    tc::Validity::Predicted));
}

TEST_CASE("Two boxes that fit about equally give no lock until only one holds the tag",
          "[owner_aruco][choice]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const Person a = kOwnerBox;
  const Person b{cv::Rect(kOwnerBox.box.x + 5, kOwnerBox.box.y, 100, 260), kOtherColour};
  REQUIRE(a.box.contains(kOwnerTagCentre));
  REQUIRE(b.box.contains(kOwnerTagCentre));
  int i = 0;
  for (; i < 5; ++i)
  {
    const tc::Frame frame = render_tag_at(i, {b, a}, kOwnerTagCentre);
    REQUIRE(released(step(*module, frame, {track(1, a), track(2, b)})));
  }
  // the other person steps away: only one box holds the tag, and the lock is taken
  const Person away{cv::Rect(400, 120, 100, 260), kOtherColour};
  const tc::Frame frame = render_tag_at(i, {away, a}, kOwnerTagCentre);
  REQUIRE(locked_on(step(*module, frame, {track(1, a), track(2, away)}), 1, tc::Validity::Fresh));
}

TEST_CASE("Tracks that are not Fresh or Predicted cannot be the owner", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const Person a = person1(0);
  const tc::Frame frame = render(0, {a}, {Tag{kOwnerTag, kTagPx, &a}});
  REQUIRE(released(step(*module, frame, {track(1, a, tc::Validity::Invalid)})));
  tc::Frame next = frame; // a time that does not advance would release the lock
  next.timestamp_s = 1.0 / kFps;
  REQUIRE(locked_on(step(*module, next, {track(1, a, tc::Validity::Predicted)}), 1, tc::Validity::Fresh));
}

TEST_CASE("Empty and non-colour frames change the lock only by the timeout", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  const Person a = person1(start);
  const Person b = person2(start);

  tc::Frame empty;
  empty.timestamp_s = start / kFps;
  REQUIRE(locked_on(step(*module, empty, {track(1, a), track(2, b)}), 1, tc::Validity::Predicted));

  tc::Frame grey;
  grey.timestamp_s = (start + 1) / kFps;
  grey.img = cv::Mat(480, 640, CV_8UC1, cv::Scalar(128));
  REQUIRE(locked_on(step(*module, grey, {track(1, a), track(2, b)}), 1, tc::Validity::Predicted));

  empty.timestamp_s = start / kFps + 3.5;
  REQUIRE(released(step(*module, empty, {track(1, a), track(2, b)})));
}

// The scene at frame `i` with the given time written on the frame instead of i / fps. The tag is
// not drawn, so the lock can only be held by the timer.
tc::PerceptionOutput step_scene_at(tc::IPerceptionModule& module, int i, double timestamp_s)
{
  const Person a = person1(i);
  const Person b = person2(i);
  tc::Frame frame = render(i, {b, a}, {});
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
      auto module = tc::make_owner_aruco_module(make_config());
      const int start = lock_first(*module);
      REQUIRE(released(step_scene_at(*module, start, bad)));
      // still released while the time stays bad, however long: the timer cannot be trusted
      for (int k = 1; k < 5; ++k)
      {
        REQUIRE(released(step_scene_at(*module, start + k, bad)));
      }
      // seen again on a frame with a good time: locked again, and the hold timer works again
      REQUIRE(locked_on(step_scene(*module, start + 5, true), 1, tc::Validity::Fresh));
      REQUIRE(locked_on(step_scene(*module, start + 5 + 85, false), 1, tc::Validity::Predicted));
      REQUIRE(released(step_scene(*module, start + 5 + 92, false)));
    }
  }
}

TEST_CASE("A timestamp that goes backwards or does not advance releases the lock", "[owner_aruco][timestamp]")
{
  auto module = tc::make_owner_aruco_module(make_config());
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
    REQUIRE(locked_on(step_scene(*module, start + 1, true), 1, tc::Validity::Fresh));
  }
}

TEST_CASE("reset releases the lock", "[owner_aruco]")
{
  auto module = tc::make_owner_aruco_module(make_config());
  const int start = lock_first(*module);
  module->reset();
  REQUIRE(released(step_scene(*module, start, false)));
}

TEST_CASE("Owner parameters are validated and the message names the parameter", "[owner_aruco][config]")
{
  SECTION("marker_id is required and not negative")
  {
    tc::ModuleConfig none = make_config();
    none.params.clear();
    REQUIRE_THROWS_AS(tc::make_owner_aruco_module(none), std::invalid_argument);
    REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(none), ContainsSubstring("marker_id"));
    REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(make_config(-1)), ContainsSubstring("marker_id"));
  }

  SECTION("marker_id must be an integer")
  {
    tc::ModuleConfig config = make_config();
    config.params["marker_id"] = std::string("three");
    REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(config), ContainsSubstring("marker_id"));
  }

  SECTION("marker_id must exist in the dictionary")
  {
    REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(make_config(50)), ContainsSubstring("marker_id"));
  }

  SECTION("dict_id must be a predefined dictionary")
  {
    tc::ModuleConfig config = make_config();
    config.params["dict_id"] = -1;
    REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(config), ContainsSubstring("dict_id"));
    config.params["dict_id"] = 1000;
    REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(config), ContainsSubstring("dict_id"));
  }

  SECTION("hold_s must be positive and finite")
  {
    for (const double bad : {0.0, -1.0, std::nan(""), HUGE_VAL})
    {
      tc::ModuleConfig config = make_config();
      config.params["hold_s"] = bad;
      REQUIRE_THROWS_AS(tc::make_owner_aruco_module(config), std::invalid_argument);
      REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(config), ContainsSubstring("hold_s"));
    }
  }

  SECTION("min_marker_px must be at least 1")
  {
    tc::ModuleConfig config = make_config();
    config.params["min_marker_px"] = 0;
    REQUIRE_THROWS_AS(tc::make_owner_aruco_module(config), std::invalid_argument);
    REQUIRE_THROWS_WITH(tc::make_owner_aruco_module(config), ContainsSubstring("min_marker_px"));
  }

  SECTION("good values are accepted")
  {
    tc::ModuleConfig config = make_config();
    config.params["dict_id"] = 0;
    config.params["hold_s"] = 2; // a whole number from YAML arrives as an int
    config.params["min_marker_px"] = 12;
    REQUIRE_NOTHROW(tc::make_owner_aruco_module(config));
  }
}
