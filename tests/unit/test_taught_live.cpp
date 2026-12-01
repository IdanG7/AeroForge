// B9.7: the logic behind teaching in the live window (include/tiercel/taught_live.hpp). It has no
// window and no clock, so everything here is driven by frame times and key presses, the way the
// window would, and checked against the schedule worked out by hand: the keys are pressed at the
// time of the latest frame, then 3 s to get ready and 2 s of capture. Frames come at 8 per second
// (every time is a whole number of eighths, exact in a double), so a capture holds 16 frames.
// The figures are clean, so what a session makes of them is the same on every platform.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "tiercel/taught_gestures.hpp"
#include "tiercel/taught_live.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using synthpose::Body;
using synthpose::Posture;
namespace tt = tc::taught;

namespace
{

constexpr double kDt = 0.125; // 8 frames per second
constexpr double kT0 = 100.0;
constexpr int kOwnerId = 1;

tt::Setup test_setup()
{
  tt::Setup s;
  s.pose_model = "synthetic";
  return s;
}

// A session, the logic on top of it, and a camera that gives a frame every 0.125 s
struct Rig
{
  explicit Rig(tt::LiveParams params = {}) : live(session, named(std::move(params))) {}

  static tt::LiveParams named(tt::LiveParams params)
  {
    params.name = "wing_up_left";
    return params;
  }

  tt::TeachSession session{"wing_up_left", test_setup()};
  tt::LiveTeach live;
  double t{kT0}; // the time of the next frame
  Posture posture{synthtaught::wing_up_left()};
  bool tag{true};                            // the owner is known and fresh
  bool keypoints{true};                      // and has keypoints
  std::function<void(tc::Keypoints&)> tweak; // changes the owner's keypoints, when set

  tc::PerceptionOutput make() const
  {
    tc::PerceptionOutput out;
    if (tag)
    {
      out.owner_id = kOwnerId;
      out.owner_validity = tc::Validity::Fresh;
    }
    if (keypoints)
    {
      tc::Keypoints kp = synthpose::figure(Body{}, posture);
      if (tweak)
      {
        tweak(kp);
      }
      out.keypoints.insert_or_assign(kOwnerId, kp);
    }
    return out;
  }

  void tick(int frames = 1)
  {
    for (int i = 0; i < frames; ++i)
    {
      live.frame(t, make());
      t += kDt;
    }
  }
  void run(double seconds) { tick(static_cast<int>(std::lround(seconds / kDt))); }
  double last() const { return t - kDt; } // the time of the latest frame

  tt::TeachAction press(tt::TeachKey key) { return live.press(key); }
  tt::TeachView view() const { return live.view(); }

  // T, then everything up to and including the frame that ends the capture (5 s later)
  void demonstrate()
  {
    REQUIRE(press(tt::TeachKey::Start) == tt::TeachAction::None);
    run(5.0);
  }
};

tt::LiveParams three()
{
  tt::LiveParams p;
  p.demonstrations = 3;
  return p;
}

// A rig that has seen a frame and kept `n` demonstrations
void keep(Rig& rig, int n)
{
  rig.tick();
  for (int i = 0; i < n; ++i)
  {
    rig.demonstrate();
  }
  REQUIRE(rig.view().kept == n);
}

bool log_has(const std::vector<std::string>& log, const std::string& line)
{
  return std::find(log.begin(), log.end(), line) != log.end();
}

} // namespace

TEST_CASE("Before any frame there is nothing to start from", "[taught][live]")
{
  Rig rig;
  const tt::TeachView v = rig.view();
  CHECK(v.state == tt::TeachState::Ready);
  CHECK(v.name == "wing_up_left");
  CHECK(v.wanted == 5);
  CHECK(v.kept == 0);
  CHECK(v.attempts == 0);
  CHECK_FALSE(v.frames_seen);
  CHECK_FALSE(v.tag_seen);
  CHECK_FALSE(v.verdict_known);
  CHECK_FALSE(v.can_save);

  CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  CHECK(rig.view().state == tt::TeachState::Ready);
  CHECK_THAT(rig.view().notice, ContainsSubstring("first frame"));
  CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);
  CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
  CHECK_THAT(rig.view().notice, ContainsSubstring("Nothing to discard"));
}

TEST_CASE("The view says what the latest frame showed of the owner", "[taught][live][view]")
{
  Rig rig;

  SECTION("everything seen")
  {
    rig.tick(9);
    const tt::TeachView v = rig.view();
    CHECK(v.frames_seen);
    CHECK(v.tag_seen);
    CHECK(v.owner_found);
    CHECK(v.arms == tt::ArmsStatus::AllSeen);
    CHECK(v.arm_points_seen == 6);
    CHECK(v.arms_missing.empty());
    CHECK(v.frame_rate_hz == Approx(8.0));
  }
  SECTION("the tag is not seen")
  {
    rig.tag = false;
    rig.tick(2);
    const tt::TeachView v = rig.view();
    CHECK_FALSE(v.tag_seen);
    CHECK_FALSE(v.owner_found);
    CHECK(v.arms == tt::ArmsStatus::Missing);
    CHECK(v.arm_points_seen == 0);
  }
  SECTION("the tag is seen but there is no body for it")
  {
    rig.keypoints = false;
    rig.tick(2);
    const tt::TeachView v = rig.view();
    CHECK(v.tag_seen);
    CHECK_FALSE(v.owner_found);
    CHECK(v.arms == tt::ArmsStatus::Missing);
    CHECK(v.arm_points_seen == 0);
  }
  SECTION("keypoints of someone else are not the owner's")
  {
    rig.tick();
    tc::PerceptionOutput out = rig.make();
    out.owner_id = 7; // the owner is track 7 and only track 1 has keypoints
    rig.live.frame(rig.t, out);
    CHECK(rig.view().tag_seen);
    CHECK_FALSE(rig.view().owner_found);
  }
  SECTION("a stale lock is not a tag seen")
  {
    rig.tick();
    tc::PerceptionOutput out = rig.make();
    out.owner_validity = tc::Validity::Stale;
    rig.live.frame(rig.t, out);
    CHECK_FALSE(rig.view().tag_seen);
    CHECK_FALSE(rig.view().owner_found);
  }
  SECTION("a missing wrist is named")
  {
    rig.tweak = [](tc::Keypoints& kp) { kp.points[synthpose::LWrist].z = 0.05f; };
    rig.tick(2);
    const tt::TeachView v = rig.view();
    CHECK(v.arms == tt::ArmsStatus::Missing);
    CHECK(v.arm_points_seen == 5);
    CHECK(v.arms_missing == "left wrist");
  }
  SECTION("two missing points are named in a fixed order")
  {
    rig.tweak = [](tc::Keypoints& kp)
    {
      kp.points[synthpose::RElbow].z = 0.05f;
      kp.points[synthpose::LShoulder].z = 0.05f;
    };
    rig.tick(2);
    const tt::TeachView v = rig.view();
    CHECK(v.arm_points_seen == 4);
    CHECK(v.arms_missing == "left shoulder, right elbow");
  }
  SECTION("a point that is not a number is missing")
  {
    rig.tweak = [](tc::Keypoints& kp)
    { kp.points[synthpose::RWrist].x = std::numeric_limits<float>::quiet_NaN(); };
    rig.tick(2);
    CHECK(rig.view().arm_points_seen == 5);
    CHECK(rig.view().arms_missing == "right wrist");
  }
  SECTION("an arm pointing at the camera is too short, not missing")
  {
    rig.tweak = [](tc::Keypoints& kp) { kp.points[synthpose::LWrist] = kp.points[synthpose::LElbow]; };
    rig.tick(2);
    const tt::TeachView v = rig.view();
    CHECK(v.arms == tt::ArmsStatus::TooShort);
    CHECK(v.arm_points_seen == 6);
    CHECK(v.arms_missing.empty());
  }
  SECTION("six points on a body that gives no scale or direction are not readable")
  {
    // The shoulders pulled together over the hips: a person turned sideways
    rig.tweak = [](tc::Keypoints& kp)
    { kp.points[synthpose::LShoulder].x = kp.points[synthpose::RShoulder].x + 6.0f; };
    rig.tick(2);
    const tt::TeachView v = rig.view();
    CHECK(v.arm_points_seen == 6);
    CHECK(v.arms == tt::ArmsStatus::NotReadable);
  }
  SECTION("keypoints that are not fresh are not seen")
  {
    rig.tweak = [](tc::Keypoints& kp) { kp.validity = tc::Validity::Stale; };
    rig.tick(2);
    const tt::TeachView v = rig.view();
    CHECK(v.tag_seen);
    CHECK(v.arms == tt::ArmsStatus::Missing);
    CHECK_FALSE(v.owner_found);
  }
}

TEST_CASE("T starts a demonstration: a countdown, a capture, then it waits for T", "[taught][live][schedule]")
{
  Rig rig;
  rig.tick();
  const double pressed = rig.last();
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);

  tt::TeachView v = rig.view();
  CHECK(v.state == tt::TeachState::Prepare);
  CHECK(v.countdown_s == 3);
  CHECK(v.demonstration == 1);
  CHECK(v.capture_s == Approx(2.0));

  // The countdown is 3, 2, 1 by frame time from the key: 3 until a second has passed, and so on
  for (int i = 1; i <= 23; ++i)
  {
    rig.tick();
    const double elapsed = rig.last() - pressed;
    v = rig.view();
    INFO("elapsed " << elapsed);
    CHECK(v.state == tt::TeachState::Prepare);
    CHECK(v.countdown_s == static_cast<int>(std::ceil(3.0 - elapsed)));
  }
  CHECK(v.countdown_s == 1);

  // The capture starts at the frame 3 s after the key and has 2 s to run
  rig.tick();
  v = rig.view();
  CHECK(rig.last() - pressed == Approx(3.0));
  CHECK(v.state == tt::TeachState::Capture);
  CHECK(v.countdown_s == 0);
  CHECK(v.capture_left_s == Approx(2.0));
  rig.run(1.0);
  CHECK(rig.view().state == tt::TeachState::Capture);
  CHECK(rig.view().capture_left_s == Approx(1.0));

  // The frame 5 s after the key ends it; then the logic waits for the next T
  rig.run(1.0);
  v = rig.view();
  CHECK(rig.last() - pressed == Approx(5.0));
  CHECK(v.state == tt::TeachState::Ready);
  CHECK(v.kept == 1);
  CHECK(v.attempts == 1);
  CHECK(v.demonstration == 2);
  CHECK_THAT(v.last_result, ContainsSubstring("kept"));
  rig.run(10.0);
  CHECK(rig.view().state == tt::TeachState::Ready); // nothing starts by itself
  CHECK(rig.view().kept == 1);
}

TEST_CASE("The prompts go to the log in the order they happen", "[taught][live][log]")
{
  Rig rig;
  rig.tick();
  CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  rig.run(5.0);
  const std::vector<std::string> log = rig.live.take_log();
  REQUIRE(log.size() >= 6);
  const auto at = [&](const std::string& line)
  { return std::find(log.begin(), log.end(), line) - log.begin(); };
  CHECK(log_has(log, "Demonstration 1 of 5: get into the pose"));
  CHECK(at("Demonstration 1 of 5: get into the pose") < at("3"));
  CHECK(at("3") < at("2"));
  CHECK(at("2") < at("1"));
  CHECK(at("1") < at("HOLD"));
  CHECK(at("HOLD") < at("relax"));
  CHECK(rig.live.take_log().empty()); // taken out
}

TEST_CASE("T is ignored while a demonstration runs", "[taught][live][keys]")
{
  Rig rig;
  rig.tick();
  const double pressed = rig.last();
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);

  SECTION("in the countdown")
  {
    rig.run(1.0);
    CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    const tt::TeachView v = rig.view();
    CHECK(v.state == tt::TeachState::Prepare);
    CHECK_THAT(v.notice, ContainsSubstring("already running"));
    // the countdown went on as if nothing was pressed: the capture starts 3 s after the first T
    rig.run(2.0);
    CHECK(rig.last() - pressed == Approx(3.0));
    CHECK(rig.view().state == tt::TeachState::Capture);
  }
  SECTION("in the capture")
  {
    rig.run(3.5);
    REQUIRE(rig.view().state == tt::TeachState::Capture);
    CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    CHECK_THAT(rig.view().notice, ContainsSubstring("already running"));
    rig.run(1.5);
    // the one demonstration ended on schedule, and only one was made
    CHECK(rig.view().state == tt::TeachState::Ready);
    CHECK(rig.view().attempts == 1);
    CHECK(rig.view().kept == 1);
  }
}

TEST_CASE("Backspace stops a demonstration that is running and touches nothing before it",
          "[taught][live][keys]")
{
  Rig rig;
  keep(rig, 1);
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);

  SECTION("during the countdown")
  {
    rig.run(1.0);
    CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    const tt::TeachView v = rig.view();
    CHECK(v.state == tt::TeachState::Ready);
    CHECK(v.kept == 1);
    CHECK(v.attempts == 1);
    CHECK_THAT(v.notice, ContainsSubstring("cancelled"));
    rig.run(10.0);
    CHECK(rig.view().state == tt::TeachState::Ready); // the cancelled capture does not start
    CHECK(rig.view().kept == 1);
  }
  SECTION("during the capture")
  {
    rig.run(4.0);
    REQUIRE(rig.view().state == tt::TeachState::Capture);
    CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    const tt::TeachView v = rig.view();
    CHECK(v.state == tt::TeachState::Ready);
    CHECK(v.kept == 1);
    CHECK(v.attempts == 1); // the first one is still there, the abandoned one is not counted
    CHECK(rig.session.kept_demonstrations() == 1);
    // ... but it is in the measurements, flagged, and counts for nothing
    REQUIRE(rig.live.measurements().size() == 2);
    CHECK(rig.live.measurements()[0].kept);
    CHECK_FALSE(rig.live.measurements()[0].discarded);
    CHECK(rig.live.measurements()[1].discarded);
    CHECK_FALSE(rig.live.measurements()[1].kept);
    CHECK(rig.live.measurements()[1].frames_arrived > 0);
    rig.run(10.0);
    CHECK(rig.view().kept == 1);
  }

  // Either way the next one starts cleanly and is kept
  rig.run(0.5);
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  rig.run(5.0);
  CHECK(rig.view().kept == 2);
  CHECK(rig.view().attempts == 2);
}

TEST_CASE("Backspace between demonstrations throws away the last one, kept or not", "[taught][live][keys]")
{
  Rig rig;
  keep(rig, 2);

  SECTION("a kept one")
  {
    CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    tt::TeachView v = rig.view();
    CHECK(v.kept == 1);
    CHECK(v.attempts == 1);
    CHECK_THAT(v.notice, ContainsSubstring("was kept"));
    CHECK(rig.session.kept_demonstrations() == 1);
    CHECK(rig.live.measurements().size() == 2); // the thrown away one is still in the measurements
    CHECK(v.last_result.empty());               // it was about the demonstration that is gone

    CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    v = rig.view();
    CHECK(v.kept == 0);
    CHECK(v.attempts == 0);
    CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    CHECK_THAT(rig.view().notice, ContainsSubstring("Nothing to discard"));
    CHECK(rig.view().kept == 0);
  }
  SECTION("one that was not used")
  {
    // lose the tag in the middle of a capture: that one cannot be kept
    REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    rig.run(3.5);
    rig.tag = false;
    rig.tick();
    rig.tag = true;
    rig.run(1.5);
    REQUIRE(rig.view().attempts == 3);
    REQUIRE(rig.view().kept == 2);
    CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    const tt::TeachView v = rig.view();
    CHECK(v.kept == 2);
    CHECK(v.attempts == 2);
    CHECK_THAT(v.notice, ContainsSubstring("had not been used"));
  }
}

TEST_CASE("A number is not given twice to demonstrations that were thrown away", "[taught][live][keys]")
{
  Rig rig;
  keep(rig, 2);
  CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
  rig.demonstrate();
  // The one thrown away stays in the measurements, flagged; the kept ones are numbered 1, 2 as in
  // the session's messages, and every attempt has an order of its own
  const std::vector<tt::DemonstrationStats>& stats = rig.live.measurements();
  REQUIRE(stats.size() == 3);
  CHECK(stats[0].number == 1);
  CHECK(stats[0].order == 1);
  CHECK(stats[0].kept);
  CHECK(stats[1].discarded);
  CHECK(stats[1].order == 2);
  CHECK(stats[2].number == 2);
  CHECK(stats[2].order == 3);
  CHECK(stats[2].kept);
  CHECK_FALSE(stats[2].discarded);
}

TEST_CASE("A demonstration that was thrown away stays in the report, flagged, and counts for nothing",
          "[taught][live][keys][report]")
{
  Rig rig;
  keep(rig, 1);

  // an attempt the session refuses (the owner is lost in the middle), then thrown away
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  rig.run(3.5);
  rig.tag = false;
  rig.tick();
  rig.tag = true;
  rig.run(1.5);
  REQUIRE(rig.view().attempts == 2);
  REQUIRE(rig.live.measurements().size() == 2);
  CHECK_FALSE(rig.live.measurements()[1].kept);
  CHECK_FALSE(rig.live.measurements()[1].discarded);
  const std::string reason = rig.live.measurements()[1].problem;
  CHECK_THAT(reason, ContainsSubstring("lost track"));

  CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
  REQUIRE(rig.live.measurements().size() == 2);
  const tt::DemonstrationStats& gone = rig.live.measurements()[1];
  CHECK(gone.discarded);
  CHECK_FALSE(gone.kept);
  CHECK(gone.problem == reason); // why it was not used is not lost with it
  CHECK(gone.frames_arrived == 16);
  CHECK(gone.number == 2);
  CHECK(rig.view().attempts == 1);
  CHECK(rig.view().kept == 1);

  // Backspace again throws away the one before it, not the one already thrown away
  CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
  REQUIRE(rig.live.measurements().size() == 2);
  CHECK(rig.live.measurements()[0].discarded);
  CHECK_FALSE(rig.live.measurements()[0].kept);
  CHECK(rig.live.measurements()[0].problem.empty()); // it was fine: it was thrown away, not refused
  CHECK(rig.view().attempts == 0);
  CHECK(rig.view().kept == 0);
  CHECK(rig.session.kept_demonstrations() == 0);
  CHECK_FALSE(tt::measure_template(rig.live.measurements())); // nothing thrown away makes a template

  // and a new attempt takes the number the first one had, with an order of its own
  rig.demonstrate();
  REQUIRE(rig.live.measurements().size() == 3);
  CHECK(rig.live.measurements()[2].number == 1);
  CHECK(rig.live.measurements()[2].order == 3);
  CHECK(rig.live.measurements()[2].kept);
}

TEST_CASE("The measurements keep at most as many attempts as the session allows",
          "[taught][live][keys][report]")
{
  Rig rig;
  rig.tick();
  // every attempt loses the owner and is thrown away at once: 100 attempts in all
  for (int i = 0; i < 100; ++i)
  {
    REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    rig.run(3.5);
    rig.tag = false;
    rig.tick();
    rig.tag = true;
    rig.run(1.5);
    REQUIRE(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
  }
  const std::vector<tt::DemonstrationStats>& stats = rig.live.measurements();
  CHECK(stats.size() <= 60);
  CHECK(stats.size() >= 2);
  CHECK(rig.view().attempts == 0);
  bool increasing = true;
  bool all_flagged = true;
  for (size_t k = 0; k < stats.size(); ++k)
  {
    all_flagged = all_flagged && stats[k].discarded && !stats[k].kept;
    if (k > 0)
    {
      increasing = increasing && stats[k].order > stats[k - 1].order;
    }
  }
  CHECK(increasing);
  CHECK(all_flagged);
  CHECK(stats.back().order == 100); // the newest are the ones kept
}

TEST_CASE("Enter is refused with a reason until all demonstrations are kept and the verdict is ok",
          "[taught][live][keys][verdict]")
{
  SECTION("too few kept")
  {
    Rig rig;
    keep(rig, 2);
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);
    CHECK_THAT(rig.view().notice, ContainsSubstring("all 5 demonstrations"));
    CHECK_THAT(rig.view().notice, ContainsSubstring("2 so far"));
    CHECK_FALSE(rig.view().can_save);
    CHECK_FALSE(rig.view().save_blocker.empty());
    CHECK_FALSE(rig.view().verdict_known); // two are not enough to judge
  }
  SECTION("enough to judge, not enough to save")
  {
    Rig rig;
    keep(rig, 3);
    const tt::TeachView v = rig.view();
    CHECK(v.verdict_known);
    CHECK(v.verdict_ok); // the gesture would be fine, so far
    CHECK(v.reasons.empty());
    CHECK(v.agreement.size() == 3);
    CHECK_FALSE(v.can_save);
    CHECK_THAT(v.save_blocker, ContainsSubstring("3 so far"));
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);
  }
  SECTION("all kept but the verdict is refused")
  {
    Rig rig;
    rig.posture = synthtaught::y_pose(); // overlaps recall
    keep(rig, 5);
    const tt::TeachView v = rig.view();
    CHECK(v.verdict_known);
    CHECK_FALSE(v.verdict_ok);
    REQUIRE_FALSE(v.reasons.empty());
    CHECK_THAT(v.reasons[0], ContainsSubstring("recall"));
    CHECK_FALSE(v.can_save);
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);
    CHECK_THAT(rig.view().notice, ContainsSubstring("refused"));
    CHECK_THAT(rig.view().notice, ContainsSubstring("recall"));
    CHECK_FALSE(rig.live.report().ok);
    CHECK_FALSE(rig.live.report().gesture);
  }
  SECTION("all kept and ok: Enter asks the app to save, and nothing is written by the logic")
  {
    Rig rig;
    keep(rig, 5);
    const tt::TeachView v = rig.view();
    CHECK(v.verdict_ok);
    CHECK(v.can_save);
    CHECK(v.save_blocker.empty());
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::Save);
    CHECK(rig.view().state == tt::TeachState::Ready); // until the app says it saved
    const tt::TeachReport report = rig.live.report();
    CHECK(report.ok);
    REQUIRE(report.gesture);
    CHECK(report.gesture->name == "wing_up_left");

    rig.live.saved();
    CHECK(rig.view().state == tt::TeachState::Saved);
    CHECK_FALSE(rig.view().can_save);
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);  // not twice
    CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None); // nothing more to teach
    CHECK(rig.view().state == tt::TeachState::Saved);
  }
  SECTION("a save that failed is said and the logic stays ready")
  {
    Rig rig(three());
    keep(rig, 3);
    REQUIRE(rig.press(tt::TeachKey::Save) == tt::TeachAction::Save);
    rig.live.save_failed("the file is taken");
    CHECK(rig.view().state == tt::TeachState::Ready);
    CHECK_THAT(rig.view().notice, ContainsSubstring("NOT SAVED"));
    CHECK_THAT(rig.view().notice, ContainsSubstring("the file is taken"));
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::Save); // may try again
  }
  SECTION("not while a demonstration runs")
  {
    Rig rig(three());
    keep(rig, 3);
    // the verdict is ok and all are kept, but a new one is not possible: T is refused at K, so
    // discard one and start another
    REQUIRE(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);
    CHECK_THAT(rig.view().notice, ContainsSubstring("while a demonstration runs"));
    CHECK_FALSE(rig.view().can_save);
    rig.run(3.5);
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);
    CHECK(rig.view().state == tt::TeachState::Capture);
  }
}

TEST_CASE("Once all are kept T asks for Enter or Backspace instead of making a sixth", "[taught][live][keys]")
{
  Rig rig(three());
  keep(rig, 3);
  CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  CHECK(rig.view().state == tt::TeachState::Ready);
  CHECK_THAT(rig.view().notice, ContainsSubstring("All 3 demonstrations are kept"));
  rig.run(6.0);
  CHECK(rig.view().kept == 3);
  CHECK(rig.view().attempts == 3);
}

TEST_CASE("Esc quits from every state and never saves", "[taught][live][keys]")
{
  SECTION("before any frame")
  {
    Rig rig;
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
  SECTION("waiting for T, with nothing kept")
  {
    Rig rig;
    rig.tick();
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
  SECTION("in the countdown")
  {
    Rig rig;
    rig.tick();
    REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    rig.run(1.0);
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
  SECTION("in the capture")
  {
    Rig rig;
    rig.tick();
    REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    rig.run(4.0);
    REQUIRE(rig.view().state == tt::TeachState::Capture);
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
  SECTION("with every demonstration kept and the verdict ok")
  {
    Rig rig;
    keep(rig, 5);
    REQUIRE(rig.view().can_save);
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
  SECTION("after Enter, before the app has saved")
  {
    Rig rig;
    keep(rig, 5);
    REQUIRE(rig.press(tt::TeachKey::Save) == tt::TeachAction::Save);
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
  SECTION("after it was saved")
  {
    Rig rig(three());
    keep(rig, 3);
    REQUIRE(rig.press(tt::TeachKey::Save) == tt::TeachAction::Save);
    rig.live.saved();
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
}

TEST_CASE("Losing the owner in the middle of a capture spoils that demonstration only",
          "[taught][live][owner]")
{
  Rig rig;
  keep(rig, 1);
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  rig.run(3.5);
  REQUIRE(rig.view().state == tt::TeachState::Capture);
  CHECK_FALSE(rig.view().owner_lost);

  rig.tag = false;
  rig.tick();
  CHECK(rig.view().owner_lost); // said at once, not at the end
  CHECK_FALSE(rig.view().tag_seen);
  rig.tag = true;
  rig.run(1.0);
  CHECK(rig.view().owner_lost); // and it stays lost, however quickly the tag is back
  rig.run(1.0);

  const tt::TeachView v = rig.view();
  CHECK(v.state == tt::TeachState::Ready);
  CHECK_FALSE(v.owner_lost);
  CHECK(v.kept == 1);
  CHECK(v.attempts == 2);
  CHECK_THAT(v.last_result, ContainsSubstring("not used"));
  CHECK_THAT(v.last_result, ContainsSubstring("lost track"));
  REQUIRE(rig.live.measurements().size() == 2);
  CHECK_FALSE(rig.live.measurements()[1].kept);

  // the next one is fine
  rig.demonstrate();
  CHECK(rig.view().kept == 2);
  CHECK(rig.view().last_result.find("not used") == std::string::npos);
}

TEST_CASE("The owner leaving during the countdown costs nothing", "[taught][live][owner]")
{
  Rig rig;
  rig.tick();
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  rig.tag = false;
  rig.run(2.0);
  rig.tag = true;
  rig.run(3.0);
  CHECK(rig.view().state == tt::TeachState::Ready);
  CHECK(rig.view().kept == 1);
}

TEST_CASE("T needs the owner in view", "[taught][live][owner]")
{
  Rig rig;
  rig.tick(2);

  SECTION("the tag is not seen")
  {
    rig.tag = false;
    rig.tick();
    CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    CHECK(rig.view().state == tt::TeachState::Ready);
    CHECK(rig.view().attempts == 0);
    CHECK_THAT(rig.view().notice, ContainsSubstring("tag is not seen"));
    rig.run(10.0);
    CHECK(rig.view().state == tt::TeachState::Ready); // nothing was queued
    rig.tag = true;
    rig.tick();
    CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None); // and now it starts
    CHECK(rig.view().state == tt::TeachState::Prepare);
  }
  SECTION("the tag is seen but no body is found for it")
  {
    rig.keypoints = false;
    rig.tick();
    CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    CHECK(rig.view().state == tt::TeachState::Ready);
    CHECK_THAT(rig.view().notice, ContainsSubstring("no body"));
  }
  SECTION("the other keys do not need the owner")
  {
    keep(rig, 1);
    rig.tag = false;
    rig.tick();
    CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
    CHECK(rig.view().kept == 0);
    CHECK(rig.press(tt::TeachKey::Save) == tt::TeachAction::None);
    CHECK(rig.press(tt::TeachKey::Quit) == tt::TeachAction::Quit);
  }
}

TEST_CASE("Frame times that repeat, go back or are not numbers do not move the schedule",
          "[taught][live][time]")
{
  Rig rig;
  rig.tick();
  const double pressed = rig.last();
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  rig.run(2.0);
  REQUIRE(rig.view().countdown_s == 1);

  const tc::PerceptionOutput out = rig.make();
  const double now = rig.last();

  SECTION("the same time again")
  {
    rig.live.frame(now, out);
    rig.live.frame(now, out);
    CHECK(rig.view().countdown_s == 1);
  }
  SECTION("a time that went back")
  {
    rig.live.frame(now - 1.5, out); // would be a countdown of 3 again
    CHECK(rig.view().countdown_s == 1);
    CHECK(rig.view().state == tt::TeachState::Prepare);
  }
  SECTION("not numbers")
  {
    rig.live.frame(std::numeric_limits<double>::quiet_NaN(), out);
    rig.live.frame(std::numeric_limits<double>::infinity(), out);
    rig.live.frame(-std::numeric_limits<double>::infinity(), out);
    CHECK(rig.view().countdown_s == 1);
    CHECK(rig.view().state == tt::TeachState::Prepare);
  }

  // after any of them the capture starts on schedule and holds the right frames
  rig.run(1.0);
  CHECK(rig.last() - pressed == Approx(3.0));
  CHECK(rig.view().state == tt::TeachState::Capture);
  rig.live.frame(rig.last(), out); // the same frame again, inside the capture
  rig.run(2.0);
  REQUIRE(rig.view().state == tt::TeachState::Ready);
  REQUIRE(rig.live.measurements().size() == 1);
  CHECK(rig.live.measurements()[0].frames_arrived == 16);
  CHECK(rig.live.measurements()[0].kept);
}

TEST_CASE("A long gap in the frames spends a demonstration without throwing", "[taught][live][time]")
{
  Rig rig;
  rig.tick();
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  rig.run(0.5);
  rig.t += 30.0; // the camera stalled for half a minute
  REQUIRE_NOTHROW(rig.tick());
  const tt::TeachView v = rig.view();
  CHECK(v.state == tt::TeachState::Ready);
  CHECK(v.kept == 0);
  CHECK(v.attempts == 1);
  CHECK_THAT(v.last_result, ContainsSubstring("not used"));
  REQUIRE(rig.live.measurements().size() == 1);
  CHECK_FALSE(rig.live.measurements()[0].kept);
  CHECK(rig.live.measurements()[0].frames_arrived == 0);
  // the reason says what happened, not "only 0 of about 0 frames"
  CHECK_THAT(v.last_result, ContainsSubstring("a gap in the frames skipped the capture"));
  CHECK_THAT(rig.live.measurements()[0].problem,
             ContainsSubstring("a gap in the frames skipped the capture"));
  CHECK(v.last_result.find("0 of about 0") == std::string::npos);
  // and it recovers
  rig.demonstrate();
  CHECK(rig.view().kept == 1);
}

TEST_CASE("Frame times that stop advancing are said, and the notice goes when they advance again",
          "[taught][live][time]")
{
  Rig rig;
  rig.tick(3);
  const tc::PerceptionOutput out = rig.make();
  const double now = rig.last();
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  CHECK(rig.view().clock_notice.empty());
  (void)rig.live.take_log();

  // a camera whose clock was reset: every frame is at or before the last one
  for (int i = 0; i < 29; ++i)
  {
    rig.live.frame(now - 50.0 - static_cast<double>(i), out);
  }
  CHECK(rig.view().clock_notice.empty()); // not yet: a few repeated frames are normal
  rig.live.frame(now - 100.0, out);
  CHECK_THAT(rig.view().clock_notice, ContainsSubstring("times are not advancing; teaching is paused"));
  const std::vector<std::string> log = rig.live.take_log();
  CHECK(std::any_of(log.begin(), log.end(),
                    [](const std::string& line) { return line.find("not advancing") != std::string::npos; }));
  // nothing was used meanwhile
  CHECK(rig.view().state == tt::TeachState::Prepare);
  CHECK(rig.view().countdown_s == 3);

  // time advances again: the notice is gone and teaching goes on
  rig.tick();
  CHECK(rig.view().clock_notice.empty());
  rig.run(3.0);
  CHECK(rig.view().state == tt::TeachState::Capture);
}

TEST_CASE("Frame times that are not numbers also count as time that does not advance", "[taught][live][time]")
{
  Rig rig;
  rig.tick(2);
  const tc::PerceptionOutput out = rig.make();
  for (int i = 0; i < 30; ++i)
  {
    rig.live.frame(std::numeric_limits<double>::quiet_NaN(), out);
  }
  CHECK_FALSE(rig.view().clock_notice.empty());
  rig.tick();
  CHECK(rig.view().clock_notice.empty());
}

TEST_CASE("Interleaved good and repeated frames never raise the notice", "[taught][live][time]")
{
  Rig rig;
  rig.tick();
  const tc::PerceptionOutput out = rig.make();
  // a repeated frame between good ones, 100 times: never 30 in a row
  for (int i = 0; i < 100; ++i)
  {
    rig.live.frame(rig.last(), out);
    rig.tick();
  }
  CHECK(rig.view().clock_notice.empty());
}

TEST_CASE("The measured frame rate follows the frame times", "[taught][live][view]")
{
  Rig rig;
  CHECK(rig.view().frame_rate_hz == 0.0);
  rig.tick();
  CHECK(rig.view().frame_rate_hz == 0.0); // one frame has no rate
  rig.tick();
  CHECK(rig.view().frame_rate_hz == Approx(8.0));

  // 5 frames per second for a while: the rate follows, over the latest frames only
  for (int i = 0; i < 40; ++i)
  {
    rig.t += 0.2 - kDt;
    rig.tick();
  }
  CHECK(rig.view().frame_rate_hz == Approx(5.0).epsilon(0.02));
}

TEST_CASE("Only a demonstration that fills its window and is steady is kept", "[taught][live][verdict]")
{
  Rig rig;
  rig.tick();
  // a left upper arm that swings 15 degrees either way every frame is "moved during the hold"
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  int n = 0;
  for (int i = 0; i < 40; ++i)
  {
    rig.posture = synthtaught::wing_up_left();
    rig.posture.left.upper_deg += (n++ % 2 == 0) ? 15.0 : -15.0;
    rig.tick();
  }
  const tt::TeachView v = rig.view();
  CHECK(v.kept == 0);
  CHECK(v.attempts == 1);
  CHECK_THAT(v.last_result, ContainsSubstring("not used"));
  CHECK_THAT(v.last_result, ContainsSubstring("moved during the hold"));
  REQUIRE(rig.live.measurements().size() == 1);
  CHECK(rig.live.measurements()[0].jitter[0] == Approx(15.0 * 1.4826).margin(0.5));
}

TEST_CASE("At most 60 attempts are made", "[taught][live][keys]")
{
  Rig rig;
  rig.tick();
  // every attempt loses the owner, so none is kept and none can be discarded by the rule of K
  for (int i = 0; i < 60; ++i)
  {
    REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
    rig.run(3.5);
    rig.tag = false;
    rig.tick();
    rig.tag = true;
    rig.run(1.5);
    REQUIRE(rig.view().attempts == i + 1);
  }
  CHECK(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  CHECK(rig.view().state == tt::TeachState::Ready);
  CHECK_THAT(rig.view().notice, ContainsSubstring("Too many attempts"));
  CHECK(rig.press(tt::TeachKey::Discard) == tt::TeachAction::None);
  CHECK(rig.view().attempts == 59);
}

TEST_CASE("A different number of demonstrations and prepare time are followed", "[taught][live][params]")
{
  tt::LiveParams p;
  p.demonstrations = 4;
  p.prepare_s = 1.0;
  p.capture_s = 1.0;
  Rig rig(p);
  rig.tick();
  const double pressed = rig.last();
  REQUIRE(rig.press(tt::TeachKey::Start) == tt::TeachAction::None);
  CHECK(rig.view().wanted == 4);
  CHECK(rig.view().countdown_s == 1);
  rig.run(1.0);
  CHECK(rig.last() - pressed == Approx(1.0));
  CHECK(rig.view().state == tt::TeachState::Capture);
  CHECK(rig.view().capture_left_s == Approx(1.0));
  rig.run(1.0);
  CHECK(rig.view().state == tt::TeachState::Ready);
  CHECK(rig.view().kept == 1);
}

TEST_CASE("Parameters that cannot make a session are refused", "[taught][live][params]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  const auto make = [&](const tt::LiveParams& p) { tt::LiveTeach live(session, p); };
  const auto with = [](const std::function<void(tt::LiveParams&)>& f)
  {
    tt::LiveParams p;
    f(p);
    return p;
  };
  CHECK_NOTHROW(make(tt::LiveParams{}));
  CHECK_THROWS_AS(make(with([](tt::LiveParams& p) { p.demonstrations = 2; })), std::invalid_argument);
  CHECK_THROWS_AS(make(with([](tt::LiveParams& p) { p.demonstrations = 21; })), std::invalid_argument);
  CHECK_THROWS_AS(make(with([](tt::LiveParams& p) { p.prepare_s = -1.0; })), std::invalid_argument);
  CHECK_THROWS_AS(make(with([](tt::LiveParams& p) { p.prepare_s = 61.0; })), std::invalid_argument);
  CHECK_THROWS_AS(make(with([](tt::LiveParams& p) { p.capture_s = 0.0; })), std::invalid_argument);
  CHECK_THROWS_AS(
      make(with([](tt::LiveParams& p) { p.capture_s = std::numeric_limits<double>::quiet_NaN(); })),
      std::invalid_argument);
  CHECK_THROWS_AS(make(with([](tt::LiveParams& p) { p.capture_s = 601.0; })), std::invalid_argument);
}

TEST_CASE("Two runs over the same frames and keys give the same views", "[taught][live][determinism]")
{
  const auto run_once = [](std::vector<std::string>& texts)
  {
    Rig rig;
    rig.tick(3);
    rig.press(tt::TeachKey::Start);
    rig.run(2.0);
    rig.press(tt::TeachKey::Start); // refused
    rig.run(3.5);
    rig.press(tt::TeachKey::Discard);
    rig.demonstrate();
    rig.demonstrate();
    const tt::TeachView v = rig.view();
    texts = {std::to_string(v.kept), std::to_string(v.attempts), v.notice, v.last_result,
             std::to_string(v.frame_rate_hz)};
    for (const std::string& line : rig.live.take_log())
    {
      texts.push_back(line);
    }
    const tt::TeachReport report = rig.live.report();
    texts.push_back(std::to_string(report.ok));
    if (report.gesture)
    {
      texts.push_back(std::to_string(report.gesture->centre[0]));
      texts.push_back(std::to_string(report.gesture->tolerance[0]));
    }
  };
  std::vector<std::string> a;
  std::vector<std::string> b;
  run_once(a);
  run_once(b);
  CHECK(a == b);
  CHECK(a.size() > 8);
}

TEST_CASE("What was measured is handed on with the numbers of the session", "[taught][live][measure]")
{
  Rig rig;
  keep(rig, 5);
  const tt::TeachReport report = rig.live.report();
  REQUIRE(report.ok);
  REQUIRE(report.gesture);
  const std::vector<tt::DemonstrationStats>& stats = rig.live.measurements();
  REQUIRE(stats.size() == 5);
  for (size_t k = 0; k < stats.size(); ++k)
  {
    INFO("demonstration " << k);
    CHECK(stats[k].kept);
    CHECK(stats[k].number == static_cast<int>(k) + 1);
    CHECK(stats[k].frames_arrived == 16);
    CHECK(stats[k].frames_usable == 16);
    CHECK(stats[k].frames_expected == Approx(16.0));
    CHECK(stats[k].median == report.gesture->demonstrations[k].median);
    CHECK(stats[k].jitter == report.gesture->demonstrations[k].jitter);
  }
  const auto m = tt::measure_template(stats);
  REQUIRE(m);
  CHECK(m->tolerance == report.gesture->tolerance);
}

TEST_CASE("A key script is parsed into keys at frame times", "[taught][live][script]")
{
  SECTION("keys in any case and the names of the keys")
  {
    const std::vector<tt::ScriptedKey> keys =
        tt::parse_key_script("2:T, 9.5:t,12:Backspace,13:BS,36:Enter,37:return,40:Esc,41:ESCAPE");
    REQUIRE(keys.size() == 8);
    CHECK(keys[0].t_s == 2.0);
    CHECK(keys[0].key == tt::TeachKey::Start);
    CHECK(keys[1].t_s == 9.5);
    CHECK(keys[1].key == tt::TeachKey::Start);
    CHECK(keys[2].key == tt::TeachKey::Discard);
    CHECK(keys[3].key == tt::TeachKey::Discard);
    CHECK(keys[4].key == tt::TeachKey::Save);
    CHECK(keys[5].key == tt::TeachKey::Save);
    CHECK(keys[6].key == tt::TeachKey::Quit);
    CHECK(keys[7].key == tt::TeachKey::Quit);
  }
  SECTION("several keys at the same time stay in order")
  {
    const std::vector<tt::ScriptedKey> keys = tt::parse_key_script("5:T,5:Backspace,5:Enter");
    REQUIRE(keys.size() == 3);
    CHECK(keys[0].key == tt::TeachKey::Start);
    CHECK(keys[1].key == tt::TeachKey::Discard);
    CHECK(keys[2].key == tt::TeachKey::Save);
  }
  SECTION("no keys")
  {
    CHECK(tt::parse_key_script("").empty());
    CHECK(tt::parse_key_script("   ").empty());
  }
  SECTION("what cannot be a script")
  {
    CHECK_THROWS_AS(tt::parse_key_script("T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("2:"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script(":T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("2:X"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("2:T,,3:T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("2:T,"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("-1:T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("nan:T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("inf:T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("1e999:T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("2x:T"), std::invalid_argument);
    CHECK_THROWS_AS(tt::parse_key_script("9:T,2:T"), std::invalid_argument); // goes back
    CHECK_THROWS_AS(tt::parse_key_script("2:T:3"), std::invalid_argument);
  }
  SECTION("the message names the entry")
  {
    try
    {
      tt::parse_key_script("2:T,5:Q");
      FAIL("expected an exception");
    }
    catch (const std::invalid_argument& e)
    {
      CHECK_THAT(std::string(e.what()), ContainsSubstring("5:Q"));
    }
  }
}

TEST_CASE("The states and statuses have names", "[taught][live]")
{
  CHECK(std::string(tt::to_string(tt::TeachState::Ready)) == "ready");
  CHECK(std::string(tt::to_string(tt::TeachState::Prepare)) == "prepare");
  CHECK(std::string(tt::to_string(tt::TeachState::Capture)) == "capture");
  CHECK(std::string(tt::to_string(tt::TeachState::Saved)) == "saved");
  CHECK(std::string(tt::to_string(tt::ArmsStatus::AllSeen)) == "all six points seen");
  CHECK(std::string(tt::to_string(tt::TeachKey::Start)) == "T");
  CHECK(std::string(tt::to_string(tt::TeachKey::Discard)) == "Backspace");
  CHECK(std::string(tt::to_string(tt::TeachKey::Save)) == "Enter");
  CHECK(std::string(tt::to_string(tt::TeachKey::Quit)) == "Esc");
}
