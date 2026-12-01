// B9.4: the `gesture_taught` module (plans/stage-b9-taught-gestures.md, sections 2.5, 4.1 to 4.4
// and 5, with the status block at the top of the plan, which overrides the hold rules of 2.5).
//
// The rules are those gesture_arm applies to confirm and point (src/perception/gesture_arm.hpp),
// and the tests follow the owner, gap and frame-rate tests of test_gesture_arm.cpp. Everything is
// built from the synthetic stick figures of tests/support. Where random noise is used the checks
// are bounds, never exact counts, and every number printed by a [measure] test comes from these
// tests: nothing is tuned to make them pass.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "perception/gesture_arm.hpp"
#include "perception/gesture_taught.hpp"
#include "tiercel/config.hpp"
#include "tiercel/perception.hpp"
#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using synthpose::Activity;
using synthpose::Arm;
using synthpose::Body;
using synthpose::Noise;
using synthpose::Posture;
using synthpose::Rng;
namespace tt = tc::taught;
namespace gs = tc::gesture;
namespace fs = std::filesystem;

namespace
{

// ── Postures ──────────────────────────────────────────────────────────────

const Arm kHang{6.0, 6.0};
const Arm kUp{165.0, 168.0};
const Arm kOut{90.0, 90.0};

const Posture kIdle{kHang, kHang};
const Posture kWing = synthtaught::wing_up_left(); // left arm straight up, right arm down
const Posture kCross = synthtaught::fore_cross();  // upper arms down, forearms across the body
const Posture kRecall{kUp, kUp};
const Posture kConfirm{kOut, kOut};
const Posture kPointLeft{kOut, kHang};
const Posture kPointRight{kHang, kOut};

tc::Keypoints fig(const Posture& posture, const Body& body = Body{})
{
  return synthpose::figure(body, posture);
}

// ── Gestures and parameters ───────────────────────────────────────────────

tt::TaughtGesture wing_gesture()
{
  return synthtaught::gesture_for("wing_up_left", kWing);
}

tt::TaughtGesture cross_gesture()
{
  return synthtaught::gesture_for("fore_cross", kCross);
}

tt::TaughtFile file_of(const std::vector<tt::TaughtGesture>& gestures)
{
  tt::TaughtFile f;
  f.gestures = gestures;
  return f;
}

tt::TaughtFile two_gestures()
{
  return file_of({wing_gesture(), cross_gesture()});
}

// The parameters of most rule tests: no confirm needed first, which has its own tests
tt::ModuleParams plain()
{
  tt::ModuleParams p;
  p.file = "unused.json";
  p.require_confirm = false;
  return p;
}

tc::Intent earlier_intent(tc::IntentKind kind, int track, double t = 0.0)
{
  tc::Intent i;
  i.kind = kind;
  i.track_id = track;
  i.timestamp_s = t;
  i.validity = tc::Validity::Fresh;
  return i;
}

// ── A rig that feeds the state machine at a fixed frame rate (30 fps unless told) ──

using People = std::map<int, tc::Keypoints>;

class Rig
{
public:
  explicit Rig(const tt::ModuleParams& params = plain(), double fps = 30.0,
               const tt::TaughtFile& file = two_gestures())
      : machine(params, file), fps_(fps)
  {
  }

  // One frame at the next 1/fps tick. `earlier` are the intents the modules before this one
  // (gesture_arm) put into the output on this frame.
  void frame(const People& people, std::optional<int> owner = std::nullopt,
             tc::Validity owner_validity = tc::Validity::Fresh, const std::vector<tc::Intent>& earlier = {})
  {
    at(static_cast<double>(tick_) / fps_, people, owner, owner_validity, earlier);
    ++tick_;
  }

  // One frame at an explicit time (does not move the tick)
  void at(double t, const People& people, std::optional<int> owner = std::nullopt,
          tc::Validity owner_validity = tc::Validity::Fresh, const std::vector<tc::Intent>& earlier = {})
  {
    tc::PerceptionOutput out;
    out.keypoints = people;
    out.owner_id = owner;
    out.owner_validity = owner_validity;
    out.intents = earlier;
    machine.update(t, out);
    last_frame_intents = 0;
    for (size_t i = earlier.size(); i < out.intents.size(); ++i)
    {
      REQUIRE(out.intents[i].kind == tc::IntentKind::Taught);
      intents.push_back(out.intents[i]);
      ++last_frame_intents;
    }
  }

  // Frames covering `seconds`
  void hold(double seconds, const People& people, std::optional<int> owner = std::nullopt,
            tc::Validity owner_validity = tc::Validity::Fresh)
  {
    const int n = static_cast<int>(std::lround(seconds * fps_));
    for (int i = 0; i < n; ++i)
    {
      frame(people, owner, owner_validity);
    }
  }

  // The owner, track 1, tag seen, in `kp`
  void owner_holds(double seconds, const tc::Keypoints& kp) { hold(seconds, People{{1, kp}}, 1); }

  double now() const { return static_cast<double>(tick_) / fps_; }
  size_t count() const { return intents.size(); }

  tt::TaughtMachine machine;
  std::vector<tc::Intent> intents;
  size_t last_frame_intents{0};

private:
  double fps_;
  int tick_{0};
};

fs::path fresh_dir(const std::string& name)
{
  const fs::path dir = fs::temp_directory_path() / "tiercel_tests" / "gesture_taught" / name;
  std::error_code ec;
  fs::remove_all(dir, ec);
  fs::create_directories(dir);
  return dir;
}

} // namespace

// ═══════════════════════════════════════════════════════════════════════════
// The hold
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("A taught pose held by the owner is issued once its hold time has passed, not before",
          "[taught][gesture][rules]")
{
  Rig rig;
  rig.owner_holds(0.5, fig(kIdle));
  rig.owner_holds(0.95, fig(kWing)); // from 0.5 s; the hold is due at 1.5 s
  REQUIRE(rig.count() == 0);
  rig.owner_holds(0.3, fig(kWing));
  REQUIRE(rig.count() == 1);
  const tc::Intent& intent = rig.intents.front();
  REQUIRE(intent.kind == tc::IntentKind::Taught);
  REQUIRE(intent.name == "wing_up_left");
  REQUIRE(intent.track_id == 1);
  REQUIRE(intent.validity == tc::Validity::Fresh);
  REQUIRE(intent.timestamp_s == Approx(1.5).margin(1e-9));
}

TEST_CASE("The intent carries the name, the mean confidence and the mean match distance",
          "[taught][gesture][rules]")
{
  Rig rig;
  tc::Keypoints kp = fig(kWing);
  for (auto& p : kp.points)
  {
    p.z = 0.8f;
  }
  rig.owner_holds(2.0, kp);
  REQUIRE(rig.count() == 1);
  const tc::Intent& intent = rig.intents.front();
  REQUIRE(intent.name == "wing_up_left");
  REQUIRE(intent.confidence == Approx(0.8).margin(1e-6));
  // a clean figure of the pose is at the centre of the gesture
  REQUIRE(intent.match_distance.has_value());
  REQUIRE(*intent.match_distance >= 0.0f);
  REQUIRE(*intent.match_distance < 0.05f);

  // a figure a little off the centre has a distance that says so: one upper arm 6 degrees out is
  // half a tolerance (12 degrees) away
  Rig off;
  off.owner_holds(2.0, fig(Posture{Arm{175.0, 175.0}, Arm{12.0, 8.0}}));
  REQUIRE(off.count() == 1);
  REQUIRE(off.intents.front().match_distance.has_value());
  REQUIRE(*off.intents.front().match_distance == Approx(0.5).margin(0.02));
}

TEST_CASE("Each taught gesture is recognised under its own name, whatever the size, place and mirroring",
          "[taught][gesture][rules]")
{
  Rng rng(77);
  for (int k = 0; k < 6; ++k)
  {
    const Body body = synthpose::random_body(rng);
    for (const auto& [posture, name] : {std::make_pair(kWing, std::string("wing_up_left")),
                                        std::make_pair(kCross, std::string("fore_cross"))})
    {
      Rig rig;
      rig.owner_holds(0.5, fig(kIdle, body));
      rig.owner_holds(2.0, fig(posture, body));
      INFO("sw " << body.sw << " mirrored " << body.mirrored << " " << name);
      REQUIRE(rig.count() == 1);
      REQUIRE(rig.intents.front().name == name);
    }
  }
}

TEST_CASE("Holding a taught pose for ten seconds gives one intent", "[taught][gesture][rules]")
{
  Rig rig;
  rig.owner_holds(10.0, fig(kWing));
  REQUIRE(rig.count() == 1);
}

TEST_CASE("The same gesture issues again only after release and the refractory time; another may follow",
          "[taught][gesture][rules]")
{
  SECTION("the same gesture again: released for 0.5 s, then held, due when the refractory ends")
  {
    Rig rig;
    rig.owner_holds(1.5, fig(kWing)); // issued at 1.0 s
    REQUIRE(rig.count() == 1);
    rig.owner_holds(0.5, fig(kIdle)); // out of the pose longer than release_s
    rig.owner_holds(3.0, fig(kWing)); // held again from 2.0 s: the hold is due at 3.0 s
    REQUIRE(rig.count() == 2);
    // quiet for refractory_s (2 s) after the first one at 1.0 s: not before 3.0 s
    REQUIRE(rig.intents[1].timestamp_s == Approx(3.0).margin(1e-9));
  }

  SECTION("held through: never again, not even after the refractory")
  {
    Rig rig;
    rig.owner_holds(8.0, fig(kWing));
    REQUIRE(rig.count() == 1);
  }

  SECTION("a short dip out of the pose is not a release")
  {
    Rig rig;
    rig.owner_holds(1.5, fig(kWing));
    rig.owner_holds(0.1, fig(kIdle)); // 3 frames
    rig.owner_holds(5.0, fig(kWing));
    REQUIRE(rig.count() == 1);
  }

  SECTION("another gesture accumulates its hold and is issued when the refractory ends")
  {
    Rig rig;
    rig.owner_holds(1.5, fig(kWing)); // issued at 1.0 s
    rig.owner_holds(4.0, fig(kCross));
    REQUIRE(rig.count() == 2);
    REQUIRE(rig.intents[1].name == "fore_cross");
    REQUIRE(rig.intents[1].timestamp_s == Approx(3.0).margin(1e-9));
  }
}

TEST_CASE("Time that goes backwards or stops resets every hold and issues nothing",
          "[taught][gesture][rules]")
{
  Rig rig;
  rig.owner_holds(0.8, fig(kWing)); // 0.8 s into the hold
  rig.at(0.2, People{{1, fig(kWing)}}, 1);
  REQUIRE(rig.count() == 0);
  // the hold starts over from the new clock
  for (int i = 0; i < 25; ++i)
  {
    rig.at(0.2 + (i + 1) / 30.0, People{{1, fig(kWing)}}, 1);
  }
  REQUIRE(rig.count() == 0); // 0.83 s since the step back
  for (int i = 25; i < 40; ++i)
  {
    rig.at(0.2 + (i + 1) / 30.0, People{{1, fig(kWing)}}, 1);
  }
  REQUIRE(rig.count() == 1);

  Rig stopped;
  stopped.owner_holds(0.5, fig(kWing));
  stopped.at(stopped.now() - 1.0 / 30.0, People{{1, fig(kWing)}}, 1); // the same time again
  stopped.at(std::numeric_limits<double>::quiet_NaN(), People{{1, fig(kWing)}}, 1);
  REQUIRE(stopped.count() == 0);
}

TEST_CASE("A repeated timestamp does not let a taught gesture fire again without a release",
          "[taught][gesture][rules][timestamps]")
{
  Rig rig;
  for (int i = 0; i < 45; ++i) // issued at 1.0 s, held on to 1.467 s
  {
    rig.at(static_cast<double>(i) / 30.0, People{{1, fig(kWing)}}, 1);
  }
  rig.at(44.0 / 30.0, People{{1, fig(kWing)}}, 1); // the same time again
  for (int i = 45; i < 165; ++i)                   // still held, for 4 s more
  {
    rig.at(static_cast<double>(i) / 30.0, People{{1, fig(kWing)}}, 1);
  }
  REQUIRE(rig.count() == 1);
}

TEST_CASE("A repeated timestamp does not end the refractory after a taught gesture",
          "[taught][gesture][rules][timestamps]")
{
  // issued at 1.0 s; out of the pose from 1.2 s, released at 1.5 s; the time of the frame at
  // 1.567 s repeated; held again from 1.6 s, due at 2.6 s, inside the refractory
  Rig rig;
  const auto step = [&rig](int i, const tc::Keypoints& kp)
  { rig.at(static_cast<double>(i) / 30.0, People{{1, kp}}, 1); };
  for (int i = 0; i < 36; ++i)
  {
    step(i, fig(kWing));
  }
  for (int i = 36; i < 48; ++i)
  {
    step(i, fig(kIdle));
  }
  step(47, fig(kIdle)); // the same time again
  for (int i = 48; i < 150; ++i)
  {
    step(i, fig(kWing));
  }
  REQUIRE(rig.count() == 2);
  REQUIRE(rig.intents.back().timestamp_s == Approx(3.0).margin(1e-9)); // when the refractory ends
}

TEST_CASE("reset forgets every hold, the refractory and the frame rate", "[taught][gesture][rules]")
{
  Rig rig;
  rig.owner_holds(1.5, fig(kWing)); // issued
  REQUIRE(rig.count() == 1);
  rig.machine.reset();
  REQUIRE(rig.machine.tracked_people() == 0);
  // a new clock: the refractory and the held state are gone, so the pose issues again after its hold
  for (int i = 0; i < 40; ++i)
  {
    rig.at(static_cast<double>(i) / 30.0, People{{1, fig(kWing)}}, 1);
  }
  REQUIRE(rig.count() == 2);
}

TEST_CASE("The state of a track that disappears is dropped after a second", "[taught][gesture][rules]")
{
  Rig rig;
  rig.owner_holds(0.8, fig(kWing));
  rig.hold(0.5, People{{2, fig(kIdle)}}, 1); // the owner's track is not in the frame for 0.5 s
  REQUIRE(rig.machine.tracked_people() == 2);
  rig.hold(1.0, People{{2, fig(kIdle)}}, 1);
  REQUIRE(rig.machine.tracked_people() == 1);
}

// ═══════════════════════════════════════════════════════════════════════════
// The owner, and only the owner
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("A bystander holding the pose never triggers a taught intent", "[taught][gesture][owner][safety]")
{
  SECTION("someone else is the owner")
  {
    Rig rig;
    rig.hold(10.0, People{{1, fig(kIdle)}, {2, fig(kWing)}}, 1);
    REQUIRE(rig.count() == 0);
  }

  SECTION("there is no owner")
  {
    Rig rig;
    rig.hold(10.0, People{{2, fig(kWing)}});
    REQUIRE(rig.count() == 0);
  }

  SECTION("the lock is only held (never seen) on the person")
  {
    Rig rig;
    rig.hold(10.0, People{{1, fig(kWing)}}, 1, tc::Validity::Predicted);
    REQUIRE(rig.count() == 0);
  }

  SECTION("the owner lock is stale or invalid")
  {
    for (const tc::Validity v : {tc::Validity::Stale, tc::Validity::Invalid, tc::Validity::Unavailable})
    {
      Rig rig;
      rig.hold(5.0, People{{1, fig(kWing)}}, 1, v);
      REQUIRE(rig.count() == 0);
    }
  }

  SECTION("another bystander's confirm does not let the owner's lock, moved to them later, issue")
  {
    // the bystander (track 2) is confirmed while track 1 is the owner; then the owner lock goes
    // to track 2 and they hold the pose within the confirm's life
    tt::ModuleParams p = plain();
    p.require_confirm = true;
    Rig rig(p);
    rig.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 1);
    rig.frame(People{{1, fig(kIdle)}, {2, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 2)});
    rig.hold(4.0, People{{1, fig(kIdle)}, {2, fig(kWing)}}, 2);
    REQUIRE(rig.count() == 0);
  }

  SECTION("control: the same movements by the owner are issued")
  {
    Rig rig;
    rig.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 2);
    rig.hold(3.0, People{{1, fig(kIdle)}, {2, fig(kWing)}}, 2);
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().track_id == 2);
  }
}

namespace
{

// The scenario of the hand-over findings of gesture_arm (H1), for a taught pose, at `fps`.
// The owner shows the pose with the tag seen on track 1 on `tagged_frames` frames; the tracker
// then hands id 1 to a bystander while the lock is only held (owner_id stays 1, Predicted). The
// bystander either goes on with the pose or stands with the arms down until half a frame before
// the hold is due and then shows the pose. Returns the taught intents issued after the first frame
// without the tag; with `handover` false, all of them (the owner's own, the positive control).
size_t issued_after_handover(double fps, int tagged_frames, bool arms_down_first, bool handover = true,
                             const tt::ModuleParams& params = plain())
{
  Rig rig(params, fps);
  rig.owner_holds(1.0, fig(kIdle));
  const double pose_from_s = rig.now();
  const int total = static_cast<int>(std::lround(4.0 * fps));
  double handover_s = std::numeric_limits<double>::infinity();
  for (int i = 0; i < total; ++i)
  {
    const bool tagged = !handover || i < tagged_frames;
    if (!tagged && handover_s == std::numeric_limits<double>::infinity())
    {
      handover_s = rig.now();
    }
    const bool down = !tagged && arms_down_first && rig.now() < pose_from_s + params.hold_s - 0.5 / fps;
    rig.frame(People{{1, down ? fig(kIdle) : fig(kWing)}}, 1,
              tagged ? tc::Validity::Fresh : tc::Validity::Predicted);
  }
  return static_cast<size_t>(std::count_if(rig.intents.begin(), rig.intents.end(),
                                           [&](const tc::Intent& intent)
                                           { return intent.timestamp_s > handover_s + 1e-9; })) +
         (handover ? 0u : rig.count());
}

} // namespace

TEST_CASE("A bystander who takes over the owner's track id cannot finish the owner's hold",
          "[taught][gesture][owner][safety][lowfps]")
{
  for (const double fps : {5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0, 30.0})
  {
    INFO("fps " << fps);
    // the owner doing it properly is issued, so that the zeros below mean something
    REQUIRE(issued_after_handover(fps, 1, false, false) == 1);

    const int last = static_cast<int>(std::ceil((1.0 + 0.6) * fps));
    for (int tagged = 1; tagged <= last; ++tagged)
    {
      for (const bool arms_down_first : {false, true})
      {
        INFO("tag seen on " << tagged << " frames, "
                            << (arms_down_first ? "arms down then pose" : "continues"));
        REQUIRE(issued_after_handover(fps, tagged, arms_down_first) == 0);
      }
    }
  }
}

TEST_CASE("The owner's tag must have been seen on the track on the issuing frame or the one before",
          "[taught][gesture][owner][safety]")
{
  // The hold starts on frame 0 and is due on frame 30 (1.0 s). The tag is seen on frames 0 to
  // `last_seen`, and then only predicted; the grace (0.3 s at 30 fps) lets the hold go on.
  const auto issued = [](int last_seen)
  {
    Rig rig;
    for (int i = 0; i < 60; ++i)
    {
      rig.frame(People{{1, fig(kWing)}}, 1, i <= last_seen ? tc::Validity::Fresh : tc::Validity::Predicted);
    }
    return rig.count();
  };
  REQUIRE(issued(60) == 1); // seen all the time
  REQUIRE(issued(30) == 1); // seen on the issuing frame
  REQUIRE(issued(29) == 1); // seen on the frame before
  REQUIRE(issued(28) == 0); // two frames before: the grace lets the hold go on, never complete
  REQUIRE(issued(10) == 0);
  REQUIRE(issued(0) == 0);
}

TEST_CASE("A short dropout of the tag inside the grace does not break the hold", "[taught][gesture][owner]")
{
  Rig rig;
  rig.owner_holds(0.5, fig(kWing));
  rig.hold(0.2, People{{1, fig(kWing)}}, 1, tc::Validity::Predicted); // 6 frames without the tag
  rig.owner_holds(0.5, fig(kWing));
  REQUIRE(rig.count() == 1);
  REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));

  // longer than the grace (0.3 s at 30 fps): the hold starts again when the tag is seen
  Rig longer;
  longer.owner_holds(0.5, fig(kWing));
  longer.hold(0.4, People{{1, fig(kWing)}}, 1, tc::Validity::Predicted);
  longer.owner_holds(0.6, fig(kWing));
  REQUIRE(longer.count() == 0);
  longer.owner_holds(0.6, fig(kWing));
  REQUIRE(longer.count() == 1);
}

TEST_CASE("The owner moving to another track ends the hold on the old one", "[taught][gesture][owner]")
{
  Rig rig;
  rig.hold(0.8, People{{1, fig(kWing)}, {2, fig(kWing)}}, 1);
  // the lock goes to track 2, which has been in the same pose: it starts from nothing
  rig.hold(0.4, People{{1, fig(kWing)}, {2, fig(kWing)}}, 2);
  REQUIRE(rig.count() == 0);
  rig.hold(1.0, People{{1, fig(kWing)}, {2, fig(kWing)}}, 2);
  REQUIRE(rig.count() == 1);
  REQUIRE(rig.intents.front().track_id == 2);
}

// ═══════════════════════════════════════════════════════════════════════════
// What breaks a hold, and what is bridged
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("A frame on which the arms are judged and out of the pose breaks the hold",
          "[taught][gesture][rules][safety]")
{
  SECTION("one frame in a row is tolerated: the hold is issued on time")
  {
    Rig rig;
    rig.owner_holds(0.5, fig(kWing));
    rig.owner_holds(1.0 / 30.0, fig(kIdle));
    rig.owner_holds(1.0, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
  }

  SECTION("two frames in a row break it: the hold starts again and is issued a hold later")
  {
    Rig rig;
    rig.owner_holds(0.5, fig(kWing));
    rig.owner_holds(2.0 / 30.0, fig(kIdle)); // frames 15 and 16
    rig.owner_holds(1.5, fig(kWing));        // the pose is back at frame 17: 0.5667 s
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(17.0 / 30.0 + 1.0).margin(1e-9));
  }

  SECTION("a pose that shows on two frames in three never completes: under 80% of the judged frames")
  {
    Rig rig;
    for (int i = 0; i < 90; ++i)
    {
      rig.frame(People{{1, i % 3 == 2 ? fig(kIdle) : fig(kWing)}}, 1);
    }
    REQUIRE(rig.count() == 0);
  }

  SECTION("a pose that shows on nine frames in ten is issued")
  {
    Rig rig;
    for (int i = 0; i < 90; ++i)
    {
      rig.frame(People{{1, i % 10 == 9 ? fig(kIdle) : fig(kWing)}}, 1);
    }
    REQUIRE(rig.count() >= 1);
  }

  SECTION("arms moving to another taught gesture are not the first one")
  {
    Rig rig;
    rig.owner_holds(0.9, fig(kWing));
    rig.owner_holds(0.9, fig(kCross)); // the wing hold is over; the cross hold starts
    REQUIRE(rig.count() == 0);
    rig.owner_holds(0.5, fig(kCross));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().name == "fore_cross");
  }
}

namespace
{

// The same keypoints with the confidence of some points set (a point the model lost)
tc::Keypoints lost(tc::Keypoints kp, std::initializer_list<size_t> indices)
{
  for (const size_t i : indices)
  {
    kp.points[i].z = 0.1f;
  }
  return kp;
}

// How many frames in a row on which a wrist is lost (the arms cannot be judged) a hold survives,
// at `fps`: the largest count after which the pose, shown again, still completes the original hold.
// The pose is shown from about 0.5 s, with the hold due hold_s later; the frames are lost 0.4 s
// into the hold.
int bridged_lost_frames(const tt::ModuleParams& params, double fps, int most = 12)
{
  const int idle_frames = static_cast<int>(std::lround(0.5 * fps));
  const int shown_frames = std::max(2, static_cast<int>(std::lround(0.4 * fps)));
  int survives = -1;
  for (int n = 0; n <= most; ++n)
  {
    Rig rig(params, fps);
    for (int i = 0; i < idle_frames; ++i)
    {
      rig.frame(People{{1, fig(kIdle)}}, 1);
    }
    const double start_s = rig.now();
    for (int i = 0; i < shown_frames; ++i)
    {
      rig.frame(People{{1, fig(kWing)}}, 1);
    }
    for (int i = 0; i < n; ++i)
    {
      rig.frame(People{{1, lost(fig(kWing), {synthpose::LWrist})}}, 1);
    }
    // the pose comes back; a hold that survived is due at start + hold_s
    while (rig.now() < start_s + params.hold_s + 0.5 / fps)
    {
      rig.frame(People{{1, fig(kWing)}}, 1);
    }
    if (rig.count() == 1 &&
        std::fabs(rig.intents.front().timestamp_s - (start_s + params.hold_s)) < 0.5 / fps)
    {
      survives = n;
    }
    else
    {
      break;
    }
  }
  return survives;
}

} // namespace

TEST_CASE("Frames on which the arms cannot be judged are bridged, up to the gap", "[taught][gesture][rules]")
{
  // 30 fps: the gap is 0.15 s, so a wrist lost for 3 frames in a row (the next pose frame is 4
  // intervals, 0.133 s, after the last) is bridged and 4 frames (0.167 s) are not
  REQUIRE(bridged_lost_frames(plain(), 30.0) == 3);

  SECTION("keypoints that are not Fresh cannot be judged either, and are bridged the same way")
  {
    Rig rig;
    rig.owner_holds(0.5, fig(kWing));
    tc::Keypoints predicted = fig(kWing);
    predicted.validity = tc::Validity::Predicted;
    rig.owner_holds(0.1, predicted);
    rig.owner_holds(0.6, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
  }

  SECTION("a person who turns sideways cannot be judged: bridged for a moment, not for long")
  {
    // shoulders nearly on top of each other and no hips: the scale cannot be found
    tc::Keypoints turned = fig(kWing);
    turned.points[synthpose::LShoulder].x = turned.points[synthpose::RShoulder].x + 2.0f;
    turned.points[synthpose::LShoulder].y = turned.points[synthpose::RShoulder].y;
    for (const size_t hip : {static_cast<size_t>(synthpose::LHip), static_cast<size_t>(synthpose::RHip)})
    {
      turned.points[hip].z = 0.0f;
    }
    Rig rig;
    rig.owner_holds(0.5, fig(kWing));
    rig.owner_holds(0.1, turned);
    rig.owner_holds(0.6, fig(kWing));
    REQUIRE(rig.count() == 1);
    Rig long_turn;
    long_turn.owner_holds(0.5, fig(kWing));
    long_turn.owner_holds(0.3, turned);
    long_turn.owner_holds(0.6, fig(kWing));
    REQUIRE(long_turn.count() == 0);
  }

  SECTION("a hold of nothing but unjudgeable frames issues nothing")
  {
    Rig rig;
    rig.owner_holds(5.0, lost(fig(kWing), {synthpose::LWrist}));
    REQUIRE(rig.count() == 0);
  }
}

TEST_CASE("At 5 frames per second a wing held for two seconds is issued, and lost frames are bridged",
          "[taught][gesture][rules][lowfps]")
{
  SECTION("two seconds, at the first frame 1.0 s into the hold")
  {
    Rig rig(plain(), 5.0);
    rig.owner_holds(1.0, fig(kIdle));
    rig.owner_holds(2.0, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(2.0).margin(1e-9));
  }

  SECTION("0.8 s (four frames) is too short")
  {
    Rig rig(plain(), 5.0);
    rig.owner_holds(1.0, fig(kIdle));
    rig.owner_holds(0.8, fig(kWing));
    REQUIRE(rig.count() == 0);
  }

  SECTION("the gap follows the frame rate: the same lost frames as gesture_arm's confirm bridges")
  {
    // gap = (N + 1.5) x 0.2 s = 1.1 s with N = 4, but held below hold_s less a frame (just under
    // 0.8 s, so that a hold cannot be made of two frames a hold apart): 2 lost frames (0.6 s from
    // the last pose frame to the next) are bridged, 3 (0.8 s) are not: gesture_arm's confirm, too
    REQUIRE(bridged_lost_frames(plain(), 5.0) == 2);
    // with a hold of 2 s the limit is 1.8 s, and the gap itself 1.1 s: 4 lost frames (1.0 s) are bridged
    tt::ModuleParams longer = plain();
    longer.hold_s = 2.0;
    REQUIRE(bridged_lost_frames(longer, 5.0) == 4);
  }

  SECTION("a judged frame out of the pose still breaks the hold at 5 frames per second")
  {
    Rig rig(plain(), 5.0);
    rig.owner_holds(1.0, fig(kIdle));
    rig.owner_holds(0.8, fig(kWing));
    rig.owner_holds(0.4, fig(kIdle)); // two frames in a row
    rig.owner_holds(0.6, fig(kWing));
    REQUIRE(rig.count() == 0);
    rig.owner_holds(1.0, fig(kWing));
    REQUIRE(rig.count() == 1);
  }
}

TEST_CASE("The gap is capped at 1.5 s whatever the frame rate and the parameters", "[taught][gesture][rules]")
{
  // 3.5 fps (0.2857 s), N = 5: (5 + 1.5) x 0.2857 = 1.857 s without the cap. With the cap 1.5 s, a
  // run of 4 lost frames (5 intervals, 1.43 s) is bridged and 5 (6 intervals, 1.71 s) are not.
  tt::ModuleParams p = plain();
  p.hold_s = 4.0;
  p.max_missing_frames = 5;
  const double fps = 3.5;
  REQUIRE(bridged_lost_frames(p, fps) == 4);
}

TEST_CASE("A taught gesture is not issued below 3 frames per second, and is at 3",
          "[taught][gesture][rules][lowfps]")
{
  const auto issued = [](double fps, double seconds)
  {
    Rig rig(plain(), fps);
    rig.owner_holds(2.0, fig(kIdle));
    rig.owner_holds(seconds, fig(kWing));
    return rig.count();
  };
  REQUIRE(issued(3.0, 4.0) == 1);
  REQUIRE(issued(2.9, 20.0) == 0);
  REQUIRE(issued(2.0, 20.0) == 0);
  REQUIRE(issued(1.0, 20.0) == 0);
  REQUIRE(issued(5.0, 4.0) == 1);
}

TEST_CASE("Below 3 frames per second the log says so once", "[taught][gesture][rules][lowfps]")
{
  std::ostringstream captured;
  const auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(captured);
  const auto logger = std::make_shared<spdlog::logger>("gesture_taught_test", sink);
  const auto previous = spdlog::default_logger();
  spdlog::set_default_logger(logger);

  Rig rig(plain(), 2.0);
  rig.owner_holds(10.0, fig(kIdle));
  rig.owner_holds(20.0, fig(kWing));
  const std::string log = captured.str();
  spdlog::set_default_logger(previous);

  REQUIRE(rig.count() == 0);
  const size_t first = log.find("frames per second");
  REQUIRE(first != std::string::npos);
  REQUIRE(log.find("gesture_taught") != std::string::npos);
  REQUIRE(log.find("frames per second", first + 1) == std::string::npos); // once, not on every frame
}

TEST_CASE("Nothing is issued before the frame rate is known", "[taught][gesture][rules][lowfps]")
{
  // a hold of 0.1 s is over after 4 frames at 30 fps; the third interval is on the fourth frame
  tt::ModuleParams p = plain();
  p.hold_s = 0.1;
  p.max_gap_s = 0.05;
  p.owner_fresh_grace_s = 0.05;
  Rig rig(p);
  for (int i = 0; i < 3; ++i)
  {
    rig.frame(People{{1, fig(kWing)}}, 1);
    REQUIRE(rig.count() == 0);
  }
  rig.frame(People{{1, fig(kWing)}}, 1); // frame 3: three intervals seen, the hold is 0.1 s
  REQUIRE(rig.count() == 1);
}

// ═══════════════════════════════════════════════════════════════════════════
// A fixed gesture wins
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

// A taught gesture centred on a fixed pose. The loader would refuse such a file; the machine is
// built from it directly to see what it does with a frame the fixed classifier reads.
tt::TaughtFile overlapping(const Posture& fixed, double angle_tolerance_deg = 20.0)
{
  return file_of({synthtaught::gesture_for("overlapping", fixed, angle_tolerance_deg)});
}

} // namespace

TEST_CASE("No taught intent on a frame the fixed classifier reads as recall, confirm or point",
          "[taught][gesture][fixed][safety]")
{
  // every fixed pose is read as such by the fixed classifier, so that the zeros below are about
  // the module and not about a figure the classifier does not read
  REQUIRE(gs::classify_pose(fig(kRecall)) == gs::Pose::Recall);
  REQUIRE(gs::classify_pose(fig(kConfirm)) == gs::Pose::Confirm);
  REQUIRE(gs::classify_pose(fig(kPointLeft)) == gs::Pose::PointLeft);
  REQUIRE(gs::classify_pose(fig(kPointRight)) == gs::Pose::PointRight);

  for (const Posture& fixed : {kRecall, kConfirm, kPointLeft, kPointRight})
  {
    Rig rig(plain(), 30.0, overlapping(fixed));
    rig.owner_holds(0.5, fig(kIdle));
    rig.owner_holds(10.0, fig(fixed));
    REQUIRE(rig.count() == 0);
    Rig slow(plain(), 5.0, overlapping(fixed));
    slow.owner_holds(1.0, fig(kIdle));
    slow.owner_holds(10.0, fig(fixed));
    REQUIRE(slow.count() == 0);
  }
}

TEST_CASE("A pose the fixed classifier reads only with its loosened thresholds is not taught either",
          "[taught][gesture][fixed][safety]")
{
  // Arms at 62/62 degrees on both sides: 28 degrees below level. The strict confirm needs 25, the
  // loosened one (a confirm already held) 30. gesture_arm may be holding a confirm through such a
  // frame, so no taught intent comes out of it.
  const Posture shallow_t{Arm{62.0, 62.0}, Arm{62.0, 62.0}};
  REQUIRE_FALSE(gs::classify_pose(fig(shallow_t)).has_value());
  REQUIRE(gs::classify_pose(fig(shallow_t), {}, gs::Pose::Confirm) == gs::Pose::Confirm);
  Rig rig(plain(), 30.0, overlapping(shallow_t, 12.0));
  rig.owner_holds(0.5, fig(kIdle));
  rig.owner_holds(5.0, fig(shallow_t));
  REQUIRE(rig.count() == 0);
}

TEST_CASE("A frame that reads as a fixed pose breaks a taught hold at once",
          "[taught][gesture][fixed][safety]")
{
  // wing: left arm up, right arm down. One frame of both arms up (a recall) in the middle: the
  // taught hold starts again, although one frame out of the pose is otherwise tolerated.
  Rig recall_frame;
  recall_frame.owner_holds(0.5, fig(kWing));
  recall_frame.owner_holds(1.0 / 30.0, fig(kRecall));
  recall_frame.owner_holds(1.5, fig(kWing));
  REQUIRE(recall_frame.count() == 1);
  REQUIRE(recall_frame.intents.front().timestamp_s == Approx(16.0 / 30.0 + 1.0).margin(1e-9));

  Rig idle_frame; // control: one idle frame is tolerated
  idle_frame.owner_holds(0.5, fig(kWing));
  idle_frame.owner_holds(1.0 / 30.0, fig(kIdle));
  idle_frame.owner_holds(1.5, fig(kWing));
  REQUIRE(idle_frame.count() == 1);
  REQUIRE(idle_frame.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
}

TEST_CASE("A recall from anyone clears every hold and every waiting confirm and silences the module",
          "[taught][gesture][recall][safety]")
{
  SECTION("a recall by a bystander ends the owner's hold and starts a quiet time of 2 s")
  {
    Rig rig;
    rig.hold(0.6, People{{1, fig(kWing)}, {2, fig(kIdle)}}, 1);
    // frame 18: the bystander's recall is issued by gesture_arm
    rig.frame(People{{1, fig(kWing)}, {2, fig(kRecall)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Recall, 2)});
    const double recall_s = rig.now() - 1.0 / 30.0;
    rig.hold(5.0, People{{1, fig(kWing)}, {2, fig(kIdle)}}, 1);
    REQUIRE(rig.count() == 1);
    // the hold would have been due at 1.0 s; the pose goes on, and the intent comes when the quiet
    // time is over
    REQUIRE(rig.intents.front().timestamp_s == Approx(recall_s + 2.0).margin(1e-9));
  }

  SECTION("a recall by the owner too")
  {
    Rig rig;
    rig.hold(0.2, People{{1, fig(kIdle)}}, 1);
    rig.frame(People{{1, fig(kRecall)}}, 1, tc::Validity::Fresh, {earlier_intent(tc::IntentKind::Recall, 1)});
    const double recall_s = rig.now() - 1.0 / 30.0;
    rig.owner_holds(5.0, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s >= recall_s + 2.0 - 1e-9);
  }

  SECTION("a recall clears the confirm the module is waiting on")
  {
    tt::ModuleParams p = plain();
    p.require_confirm = true;
    Rig rig(p);
    rig.owner_holds(0.5, fig(kIdle));
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    rig.owner_holds(0.5, fig(kIdle));
    rig.frame(People{{1, fig(kIdle)}, {2, fig(kRecall)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Recall, 2)});
    rig.owner_holds(6.0, fig(kWing));
    REQUIRE(rig.count() == 0);
  }
}

// ═══════════════════════════════════════════════════════════════════════════
// The confirm
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("require_confirm defaults to true", "[taught][gesture][confirm]")
{
  REQUIRE(tt::ModuleParams{}.require_confirm);
  tc::ModuleConfig config;
  config.params.insert_or_assign("file", tc::ConfigValue(std::string("taught.json")));
  REQUIRE(tt::read_params(config).require_confirm);
  config.params.insert_or_assign("require_confirm", tc::ConfigValue(false));
  REQUIRE_FALSE(tt::read_params(config).require_confirm);
}

TEST_CASE("With require_confirm a taught intent follows the same person's confirm, within the timeout",
          "[taught][gesture][confirm]")
{
  tt::ModuleParams p = plain();
  p.require_confirm = true;

  SECTION("no confirm: nothing, however long")
  {
    Rig rig(p);
    rig.owner_holds(10.0, fig(kWing));
    REQUIRE(rig.count() == 0);
  }

  SECTION("a confirm, then the pose: issued when the refractory of the confirm is over")
  {
    Rig rig(p);
    rig.owner_holds(1.0, fig(kIdle));
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    const double confirm_s = rig.now() - 1.0 / 30.0;
    rig.owner_holds(5.0, fig(kWing));
    REQUIRE(rig.count() == 1);
    // the hold of 1 s is over at confirm + 1.03 s; a person who was issued an intent is quiet for
    // the refractory (2 s), as for gesture_arm's point
    REQUIRE(rig.intents.front().timestamp_s == Approx(confirm_s + 2.0).margin(1e-9));
  }

  SECTION("a confirm uses up: the next taught intent needs another")
  {
    Rig rig(p);
    rig.owner_holds(1.0, fig(kIdle));
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    rig.owner_holds(3.5, fig(kWing));
    REQUIRE(rig.count() == 1);
    rig.owner_holds(1.0, fig(kIdle));
    rig.owner_holds(3.0, fig(kWing)); // released, past the refractory, no new confirm
    REQUIRE(rig.count() == 1);
    rig.owner_holds(1.0, fig(kIdle));
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    rig.owner_holds(3.5, fig(kWing));
    REQUIRE(rig.count() == 2);
  }

  SECTION("a confirm older than confirm_timeout_s is not enough")
  {
    Rig rig(p);
    rig.owner_holds(1.0, fig(kIdle));
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    rig.owner_holds(5.5, fig(kIdle));
    rig.owner_holds(3.0, fig(kWing));
    REQUIRE(rig.count() == 0);
  }

  SECTION("confirm_timeout_s is a parameter")
  {
    tt::ModuleParams longer = p;
    longer.confirm_timeout_s = 10.0;
    Rig rig(longer);
    rig.owner_holds(1.0, fig(kIdle));
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    rig.owner_holds(5.5, fig(kIdle));
    rig.owner_holds(3.0, fig(kWing));
    REQUIRE(rig.count() == 1);
  }

  SECTION("a confirm of someone else is not the owner's confirm")
  {
    Rig rig(p);
    rig.owner_holds(1.0, fig(kIdle));
    rig.frame(People{{1, fig(kIdle)}, {2, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 2)});
    rig.owner_holds(5.0, fig(kWing));
    REQUIRE(rig.count() == 0);
  }

  SECTION("a confirm is lost when the owner is lost for longer than the grace")
  {
    Rig rig(p);
    rig.owner_holds(1.0, fig(kIdle));
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    rig.hold(0.6, People{{1, fig(kIdle)}}, 1, tc::Validity::Predicted);
    rig.owner_holds(3.5, fig(kWing));
    REQUIRE(rig.count() == 0);
  }
}

TEST_CASE("Behind the real gesture_arm: its confirm is what the taught gesture waits for",
          "[taught][gesture][confirm][module]")
{
  const auto run = [](bool with_confirm)
  {
    gs::GestureStateMachine arm;
    tt::ModuleParams params = plain();
    params.require_confirm = true;
    tt::TaughtMachine taught(params, two_gestures());
    std::vector<tc::Intent> all;
    for (int i = 0; i < 30 * 8; ++i)
    {
      const double t = static_cast<double>(i) / 30.0;
      // 0.5 s idle; 1.5 s of T pose (or idle); then the taught pose
      const Posture& posture = t < 0.5 ? kIdle : (t < 2.0 ? (with_confirm ? kConfirm : kIdle) : kWing);
      tc::PerceptionOutput out;
      out.keypoints.insert_or_assign(1, fig(posture));
      out.owner_id = 1;
      out.owner_validity = tc::Validity::Fresh;
      arm.update(t, out);
      taught.update(t, out);
      all.insert(all.end(), out.intents.begin(), out.intents.end());
    }
    return all;
  };

  const std::vector<tc::Intent> with_confirm = run(true);
  REQUIRE(with_confirm.size() == 2);
  REQUIRE(with_confirm[0].kind == tc::IntentKind::Confirm);
  REQUIRE(with_confirm[1].kind == tc::IntentKind::Taught);
  REQUIRE(with_confirm[1].name == "wing_up_left");
  // the confirm is issued 1 s into the T pose; the owner is then quiet for the refractory
  REQUIRE(with_confirm[1].timestamp_s == Approx(with_confirm[0].timestamp_s + 2.0).margin(1e-9));

  REQUIRE(run(false).empty());
}

TEST_CASE("A person who was issued any intent this frame is quiet for the refractory time",
          "[taught][gesture][rules]")
{
  // a point issued by gesture_arm on frame 15, while the owner's pose is already the taught one
  // (a pose far from point) would be issued at 1.0 s without it
  Rig rig;
  rig.owner_holds(0.5, fig(kWing));
  rig.frame(People{{1, fig(kWing)}}, 1, tc::Validity::Fresh, {earlier_intent(tc::IntentKind::PointLeft, 1)});
  const double other_s = rig.now() - 1.0 / 30.0;
  rig.owner_holds(5.0, fig(kWing));
  REQUIRE(rig.count() == 1);
  REQUIRE(rig.intents.front().timestamp_s == Approx(other_s + 2.0).margin(1e-9));
}

// ═══════════════════════════════════════════════════════════════════════════
// Parameters
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

tc::ModuleConfig config_with(const std::string& key, const tc::ConfigValue& value)
{
  tc::ModuleConfig config;
  config.name = "mine";
  config.type = "gesture_taught";
  config.params.insert_or_assign("file", tc::ConfigValue(std::string("taught.json")));
  config.params.insert_or_assign(key, value);
  return config;
}

} // namespace

TEST_CASE("The parameters have the documented defaults", "[taught][gesture][module]")
{
  tc::ModuleConfig config;
  config.params.insert_or_assign("file", tc::ConfigValue(std::string("taught.json")));
  const tt::ModuleParams p = tt::read_params(config);
  REQUIRE(p.file == "taught.json");
  REQUIRE(p.hold_s == Approx(1.0));
  REQUIRE(p.refractory_s == Approx(2.0));
  REQUIRE(p.require_confirm);
  REQUIRE(p.confirm_timeout_s == Approx(5.0));
  REQUIRE(p.min_keypoint_confidence == Approx(0.3f));
  REQUIRE(p.max_gap_s == Approx(0.15));
  REQUIRE(p.max_missing_frames == gs::GestureParams{}.max_missing_frames);
  REQUIRE(p.owner_fresh_grace_s == Approx(0.3));
  REQUIRE(p.after_recall_quiet_s == Approx(2.0));
  REQUIRE(p.hysteresis == Approx(0.25));
  REQUIRE(p.setup_check);
}

TEST_CASE("The module takes its parameters from the config and refuses unusable ones",
          "[taught][gesture][module][failure]")
{
  SECTION("unknown parameter keys are refused, naming the key")
  {
    REQUIRE_THROWS_WITH(tt::read_params(config_with("require_owner", false)),
                        ContainsSubstring("unknown parameter 'require_owner'"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("hold", 1.0)),
                        ContainsSubstring("unknown parameter 'hold'"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("recall_hold_s", 0.7)),
                        ContainsSubstring("unknown parameter 'recall_hold_s'"));
  }

  SECTION("the file is required, and must be a path")
  {
    tc::ModuleConfig none;
    REQUIRE_THROWS_WITH(tt::read_params(none), ContainsSubstring("'file' is required"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("file", std::string(""))), ContainsSubstring("'file'"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("file", 3)), ContainsSubstring("'file'"));
  }

  SECTION("every number is read, and the ranges are enforced")
  {
    REQUIRE(tt::read_params(config_with("hold_s", 2.5)).hold_s == Approx(2.5));
    REQUIRE(tt::read_params(config_with("hold_s", 2)).hold_s == Approx(2.0)); // an integer is a number too
    REQUIRE(tt::read_params(config_with("refractory_s", 0.0)).refractory_s == Approx(0.0));
    REQUIRE(tt::read_params(config_with("confirm_timeout_s", 9.0)).confirm_timeout_s == Approx(9.0));
    REQUIRE(tt::read_params(config_with("min_keypoint_confidence", 0.5)).min_keypoint_confidence ==
            Approx(0.5f));
    REQUIRE(tt::read_params(config_with("max_gap_s", 0.1)).max_gap_s == Approx(0.1));
    REQUIRE(tt::read_params(config_with("max_missing_frames", 2)).max_missing_frames == 2);
    REQUIRE(tt::read_params(config_with("owner_fresh_grace_s", 0.2)).owner_fresh_grace_s == Approx(0.2));
    REQUIRE(tt::read_params(config_with("after_recall_quiet_s", 0.0)).after_recall_quiet_s == Approx(0.0));
    REQUIRE(tt::read_params(config_with("hysteresis", 0.5)).hysteresis == Approx(0.5));
    REQUIRE_FALSE(tt::read_params(config_with("setup_check", false)).setup_check);

    for (const std::string key : {"hold_s", "confirm_timeout_s"})
    {
      REQUIRE_THROWS_WITH(tt::read_params(config_with(key, 0.0)), ContainsSubstring(key));
      REQUIRE_THROWS_WITH(tt::read_params(config_with(key, -1.0)), ContainsSubstring(key));
    }
    REQUIRE_THROWS_WITH(tt::read_params(config_with("hold_s", 61.0)), ContainsSubstring("hold_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("refractory_s", -0.1)),
                        ContainsSubstring("refractory_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("refractory_s", 601.0)),
                        ContainsSubstring("refractory_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("min_keypoint_confidence", 0.0)),
                        ContainsSubstring("min_keypoint_confidence"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("min_keypoint_confidence", 1.5)),
                        ContainsSubstring("min_keypoint_confidence"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("max_gap_s", -0.1)), ContainsSubstring("max_gap_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("max_gap_s", 1.0)), ContainsSubstring("max_gap_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("owner_fresh_grace_s", 1.0)),
                        ContainsSubstring("owner_fresh_grace_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("owner_fresh_grace_s", 0.6)),
                        ContainsSubstring("owner_fresh_grace_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("after_recall_quiet_s", -1.0)),
                        ContainsSubstring("after_recall_quiet_s"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("hysteresis", 0.51)), ContainsSubstring("hysteresis"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("hysteresis", -0.1)), ContainsSubstring("hysteresis"));
  }

  SECTION("max_missing_frames is a whole number from 0 to 5")
  {
    for (const double bad : {-1.0, 6.0, 2.5, 1e12, std::numeric_limits<double>::infinity()})
    {
      REQUIRE_THROWS_WITH(tt::read_params(config_with("max_missing_frames", bad)),
                          ContainsSubstring("max_missing_frames"));
    }
    REQUIRE(tt::read_params(config_with("max_missing_frames", 0)).max_missing_frames == 0);
    REQUIRE(tt::read_params(config_with("max_missing_frames", 5)).max_missing_frames == 5);
  }

  SECTION("a flag must be true or false and a number a number")
  {
    REQUIRE_THROWS_WITH(tt::read_params(config_with("require_confirm", std::string("yes"))),
                        ContainsSubstring("require_confirm"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("require_confirm", 1)),
                        ContainsSubstring("require_confirm"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("setup_check", 0.0)), ContainsSubstring("setup_check"));
    REQUIRE_THROWS_WITH(tt::read_params(config_with("hold_s", std::string("long"))),
                        ContainsSubstring("hold_s"));
  }

  SECTION("the machine refuses what the file could not have: no gestures, repeated names, bad numbers")
  {
    REQUIRE_THROWS_WITH(tt::TaughtMachine(plain(), tt::TaughtFile{}), ContainsSubstring("no gestures"));
    REQUIRE_THROWS_WITH(tt::TaughtMachine(plain(), file_of({wing_gesture(), wing_gesture()})),
                        ContainsSubstring("names"));
    tt::TaughtGesture bad = wing_gesture();
    bad.tolerance[2] = 0.0;
    REQUIRE_THROWS_WITH(tt::TaughtMachine(plain(), file_of({bad})), ContainsSubstring("tolerance"));
    bad = wing_gesture();
    bad.centre[0] = std::numeric_limits<double>::quiet_NaN();
    REQUIRE_THROWS_WITH(tt::TaughtMachine(plain(), file_of({bad})), ContainsSubstring("centre"));
    std::vector<tt::TaughtGesture> nine;
    for (int i = 0; i < 9; ++i)
    {
      nine.push_back(synthtaught::gesture_for("g" + std::to_string(i), kWing));
    }
    REQUIRE_THROWS_WITH(tt::TaughtMachine(plain(), file_of(nine)), ContainsSubstring("at most"));
  }
}

// ═══════════════════════════════════════════════════════════════════════════
// The file, the setup and the module in a pipeline
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

tt::Setup teaching_setup()
{
  tt::Setup s;
  s.pose_model = "mediapipe_pose";
  s.input_mirrored = true;
  s.frame_interval_s = 0.033;
  return s;
}

Body varied_body(Rng& rng)
{
  Body b = synthpose::random_body(rng);
  b.upper_len = 0.8;
  b.fore_len = 0.7;
  return b;
}

// Five noisy demonstrations of `pose` by bodies of different size and place, taught with a
// TeachSession as the owner on track 1. The report is returned whether or not it was accepted.
tt::TeachReport teach(const std::string& name, const Posture& pose, uint64_t seed, double fps,
                      const tt::Setup& setup = teaching_setup())
{
  Rng rng(seed);
  tt::TeachSession session(name, setup);
  double t = 0.0;
  for (int k = 0; k < tt::kDefaultDemonstrations; ++k)
  {
    const Body body = varied_body(rng);
    session.start_demonstration(t);
    for (int i = 0; static_cast<double>(i) / fps < 2.0; ++i)
    {
      tc::PerceptionOutput out;
      out.owner_id = 1;
      out.owner_validity = tc::Validity::Fresh;
      out.keypoints.insert_or_assign(1, synthpose::with_noise(fig(pose, body), body.sw, Noise{}, rng));
      session.add(t + static_cast<double>(i) / fps, out);
    }
    session.end_demonstration(t + 2.0);
    t += 3.0;
  }
  return session.report();
}

// The first accepted session of `pose` among a few seeds, as a one-gesture file
tt::TaughtFile taught_file(const std::string& name, const Posture& pose, double fps,
                           uint64_t first_seed = 7000)
{
  for (uint64_t seed = first_seed; seed < first_seed + 20; ++seed)
  {
    const tt::TeachReport report = teach(name, pose, seed, fps);
    if (report.ok)
    {
      return file_of({*report.gesture}); // the report stamps created_utc
    }
  }
  throw std::runtime_error("no accepted teaching session for " + name);
}

// A file saved and loaded again, as a run would
tt::TaughtFile saved_and_loaded(const tt::TaughtFile& file, const fs::path& path)
{
  tt::save_taught_file(path.generic_string(), file, true);
  return tt::load_taught_file(path.generic_string(), teaching_setup());
}

tc::ModuleConfig module_config(const std::string& path)
{
  tc::ModuleConfig config;
  config.name = "taught";
  config.type = "gesture_taught";
  config.params.insert_or_assign("file", tc::ConfigValue(path));
  config.params.insert_or_assign("require_confirm", tc::ConfigValue(false));
  return config;
}

tc::PerceptionSetup run_setup(const std::string& pose_model = "mediapipe_pose", bool mirrored = true)
{
  tc::PerceptionSetup s;
  s.pose_model = pose_model;
  s.input_mirrored = mirrored;
  return s;
}

} // namespace

TEST_CASE("A gesture taught with TeachSession is saved, loaded and recognised",
          "[taught][gesture][integration]")
{
  const fs::path dir = fresh_dir("round_trip");
  for (const auto& [name, pose] : {std::make_pair(std::string("wing_up_left"), kWing),
                                   std::make_pair(std::string("fore_cross"), kCross)})
  {
    INFO(name);
    const tt::TaughtFile taught = taught_file(name, pose, 30.0);
    REQUIRE(taught.gestures.size() == 1);

    // the file the store writes is accepted by the loader (it recomputes centre and tolerance from
    // the demonstrations and refuses a mismatch), and says what was taught
    tt::TaughtFile loaded;
    REQUIRE_NOTHROW(loaded = saved_and_loaded(taught, dir / (name + ".json")));
    REQUIRE(loaded.gestures.size() == 1);
    REQUIRE(loaded.gestures[0].name == name);
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      REQUIRE(loaded.gestures[0].centre[i] == Approx(taught.gestures[0].centre[i]).margin(1e-6));
      REQUIRE(loaded.gestures[0].tolerance[i] == Approx(taught.gestures[0].tolerance[i]).margin(1e-6));
    }

    // the module recognises it on performances it was not taught on
    int recognised = 0;
    int wrong_name = 0;
    constexpr int kPerformances = 20;
    for (int k = 0; k < kPerformances; ++k)
    {
      Rng rng(9000 + static_cast<uint64_t>(k));
      const Body body = varied_body(rng);
      Rig rig(plain(), 30.0, loaded);
      rig.owner_holds(0.5, synthpose::with_noise(fig(kIdle, body), body.sw, Noise{}, rng));
      for (int i = 0; i < 60; ++i) // 2 s
      {
        rig.frame(People{{1, synthpose::with_noise(fig(pose, body), body.sw, Noise{}, rng)}}, 1);
      }
      recognised += rig.count() >= 1 ? 1 : 0;
      for (const tc::Intent& intent : rig.intents)
      {
        wrong_name += intent.name != name ? 1 : 0;
      }
      REQUIRE(rig.count() <= 1);
    }
    INFO("recognised " << recognised << " of " << kPerformances);
    REQUIRE(recognised >= kPerformances * 9 / 10);
    REQUIRE(wrong_name == 0);

    // and not the other pose
    const Posture& other = name == "wing_up_left" ? kCross : kWing;
    Rng rng(123);
    Rig rig(plain(), 30.0, loaded);
    for (int i = 0; i < 150; ++i)
    {
      rig.frame(People{{1, synthpose::with_noise(fig(other), 80.0, Noise{}, rng)}}, 1);
    }
    REQUIRE(rig.count() == 0);
  }
}

TEST_CASE("The module built from a config refuses a file that is missing, malformed or taught elsewhere",
          "[taught][gesture][module][failure][safety]")
{
  const fs::path dir = fresh_dir("refusals");
  const tt::TaughtFile taught = taught_file("wing_up_left", kWing, 30.0);
  const fs::path good = dir / "good.json";
  tt::save_taught_file(good.generic_string(), taught, true);

  SECTION("the good file starts, with its setup")
  {
    REQUIRE_NOTHROW(tc::make_gesture_taught_module(module_config(good.generic_string()), run_setup()));
    const auto module = tc::make_gesture_taught_module(module_config(good.generic_string()), run_setup());
    REQUIRE(std::string(module->name()) == "gesture_taught");
  }

  SECTION("a file that does not exist")
  {
    const std::string path = (dir / "nothing.json").generic_string();
    REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(module_config(path), run_setup()),
                        ContainsSubstring("nothing.json"));
  }

  SECTION("a folder is not a file")
  {
    REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(module_config(dir.generic_string()), run_setup()),
                        ContainsSubstring("taught gestures file"));
  }

  SECTION("an empty file, a file that is not JSON, and JSON that is not a taught-gestures file")
  {
    for (const std::string& text : {std::string(), std::string("not json at all"), std::string("{}"),
                                    std::string("[1, 2, 3]"), std::string("{\"gestures\": []}")})
    {
      const fs::path path = dir / "bad.json";
      {
        std::ofstream out(path, std::ios::binary);
        out << text;
      }
      INFO("text '" << text << "'");
      REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(module_config(path.generic_string()), run_setup()),
                          ContainsSubstring("taught gestures file"));
    }
  }

  SECTION("a file edited by hand: a tolerance that does not follow from the demonstrations")
  {
    std::ifstream in(good);
    std::stringstream text;
    text << in.rdbuf();
    std::string edited = text.str();
    const size_t at = edited.find("\"tolerance\"");
    REQUIRE(at != std::string::npos);
    const size_t bracket = edited.find('[', at);
    const size_t comma = edited.find(',', bracket);
    REQUIRE(comma != std::string::npos);
    edited.replace(bracket + 1, comma - bracket - 1, "29.0"); // the first tolerance, whatever it was
    const fs::path path = dir / "edited.json";
    {
      std::ofstream out(path, std::ios::binary);
      out << edited;
    }
    REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(module_config(path.generic_string()), run_setup()),
                        ContainsSubstring("taught gestures file"));
  }

  SECTION("taught under another pose model: refused, naming both")
  {
    REQUIRE_THROWS_WITH(
        tc::make_gesture_taught_module(module_config(good.generic_string()), run_setup("rtmpose")),
        ContainsSubstring("mediapipe_pose") && ContainsSubstring("rtmpose"));
  }

  SECTION("taught with another mirroring: refused")
  {
    REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(module_config(good.generic_string()),
                                                       run_setup("mediapipe_pose", false)),
                        ContainsSubstring("mirrored"));
  }

  SECTION("setup_check: false lets a file taught elsewhere run, and only that check")
  {
    tc::ModuleConfig config = module_config(good.generic_string());
    config.params.insert_or_assign("setup_check", tc::ConfigValue(false));
    REQUIRE_NOTHROW(tc::make_gesture_taught_module(config, run_setup("rtmpose", false)));
    config.params.insert_or_assign("file", tc::ConfigValue((dir / "nothing.json").generic_string()));
    REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(config, run_setup("rtmpose", false)),
                        ContainsSubstring("nothing.json"));
  }

  SECTION("unknown parameters and a missing file parameter are refused before any file is read")
  {
    tc::ModuleConfig config = module_config(good.generic_string());
    config.params.insert_or_assign("require_owner", tc::ConfigValue(false));
    REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(config, run_setup()),
                        ContainsSubstring("require_owner"));
    config.params.erase("require_owner");
    config.params.erase("file");
    REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(config, run_setup()), ContainsSubstring("'file'"));
  }
}

TEST_CASE("The module in a pipeline: the setup comes from the config, the order and hold are checked",
          "[taught][gesture][module]")
{
  const auto parse = [](const std::string& yaml) { return tc::parse_config(yaml, "test"); };

  SECTION("a webcam is mirrored by default, a file is not; the pose model is the pose module's")
  {
    const tc::PipelineConfig webcam = parse("pipeline:\n  input:\n    type: webcam\n  perception:\n"
                                            "    - type: pose_rtmpose\n      name: pose\n");
    REQUIRE(tc::perception_setup(webcam).input_mirrored);
    REQUIRE(tc::perception_setup(webcam).pose_model == "mediapipe_pose");
    REQUIRE_FALSE(tc::perception_setup(webcam).keypoints_replayed);

    const tc::PipelineConfig file_input =
        parse("pipeline:\n  input:\n    type: file\n    path: clip.mp4\n  perception:\n"
              "    - type: pose_rtmpose\n      name: pose\n      params:\n        model: rtmpose\n");
    REQUIRE_FALSE(tc::perception_setup(file_input).input_mirrored);
    REQUIRE(tc::perception_setup(file_input).pose_model == "rtmpose");

    const tc::PipelineConfig unmirrored =
        parse("pipeline:\n  input:\n    type: webcam\n    mirror: false\n"
              "  perception:\n    - type: pose_rtmpose\n      name: pose\n");
    REQUIRE_FALSE(tc::perception_setup(unmirrored).input_mirrored);

    const tc::PipelineConfig replay = parse("pipeline:\n  input:\n    type: webcam\n  perception:\n"
                                            "    - type: keypoint_replay\n      name: replay\n"
                                            "      params:\n        path: log.jsonl\n");
    REQUIRE(tc::perception_setup(replay).keypoints_replayed);
    REQUIRE(tc::perception_setup(replay).pose_model == "keypoint_replay");
  }

  SECTION("hold_s must be at least gesture_arm's recall hold")
  {
    const auto order = [&parse](const std::string& arm_params, const std::string& taught_params)
    {
      return parse("pipeline:\n  input:\n    type: webcam\n  perception:\n"
                   "    - type: keypoint_replay\n      name: replay\n      params:\n        path: log.jsonl\n"
                   "    - type: gesture_arm\n      name: arms\n" +
                   arm_params + "    - type: gesture_taught\n      name: mine\n" + taught_params);
    };
    // default recall hold 0.7 s; a taught hold of 0.5 s is quicker than a recall
    REQUIRE_THROWS_WITH(tc::require_perception_order(order("", "      params:\n        hold_s: 0.5\n")),
                        ContainsSubstring("gesture_taught") && ContainsSubstring("hold_s") &&
                            ContainsSubstring("recall_hold_s"));
    REQUIRE_NOTHROW(tc::require_perception_order(order("", "      params:\n        hold_s: 0.7\n")));
    REQUIRE_NOTHROW(tc::require_perception_order(order("", "")));
    // the recall hold of gesture_arm is a parameter too
    REQUIRE_THROWS_WITH(tc::require_perception_order(
                            order("      params:\n        recall_hold_s: 1.5\n        hold_s: 2.0\n", "")),
                        ContainsSubstring("recall_hold_s"));
    REQUIRE_NOTHROW(
        tc::require_perception_order(order("      params:\n        recall_hold_s: 0.3\n        hold_s: 0.5\n",
                                           "      params:\n        hold_s: 0.5\n")));
  }

  SECTION("a Perception whose file is missing does not start, and the message names the module")
  {
    const fs::path dir = fresh_dir("pipeline");
    const std::string log = (dir / "log.jsonl").generic_string();
    {
      std::ofstream out(log, std::ios::binary);
      tc::PerceptionOutput o;
      o.keypoints.insert_or_assign(1, fig(kIdle));
      out << tc::perception_json_line(0, o) << "\n";
    }
    const tc::PipelineConfig config =
        parse("pipeline:\n  input:\n    type: webcam\n  perception:\n"
              "    - type: keypoint_replay\n      name: replay\n      params:\n        path: \"" +
              log +
              "\"\n    - type: gesture_arm\n      name: arms\n      params:\n        require_owner: false\n"
              "    - type: gesture_taught\n      name: mine\n      params:\n        file: \"" +
              (dir / "missing.json").generic_string() + "\"\n");
    REQUIRE_THROWS_WITH(tc::Perception(config, false), ContainsSubstring("perception module 'mine'") &&
                                                           ContainsSubstring("gesture_taught") &&
                                                           ContainsSubstring("missing.json"));
  }
}

TEST_CASE("The taught module beside a controller is still refused", "[taught][gesture][module][safety]")
{
  const tc::PipelineConfig c =
      tc::parse_config("pipeline:\n  input:\n    type: webcam\n"
                       "  modules:\n    - type: pid_velocity\n      params:\n"
                       "        desired_offset_m: [-3, 0, 0]\n        kp: [1, 1, 1]\n"
                       "        max_speed_mps: 2.0\n"
                       "  perception:\n    - type: gesture_taught\n      name: mine\n",
                       "test");
  REQUIRE_THROWS_WITH(tc::Perception(c, true), ContainsSubstring("produces intents"));
}

// ═══════════════════════════════════════════════════════════════════════════
// A file written from a TeachSession result is always accepted by the loader
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("Every accepted noisy teaching session gives a file the loader accepts",
          "[taught][gesture][integration]")
{
  // The loader recomputes centre and tolerance from the stored demonstrations and refuses a
  // mismatch, so this is the check that teaching and the store do the same arithmetic.
  const fs::path dir = fresh_dir("every_session");
  int accepted = 0;
  int refused_by_loader = 0;
  std::string first_refusal;
  for (const double fps : {30.0, 5.0})
  {
    for (const auto& named : synthtaught::accepted_test_poses())
    {
      for (uint64_t seed = 0; seed < 25; ++seed)
      {
        const tt::TeachReport report = teach(named.name, named.posture, 4000 + seed, fps);
        if (!report.ok)
        {
          continue;
        }
        ++accepted;
        tt::TaughtGesture gesture = *report.gesture;
        gesture.created_utc = "2026-12-02T14:03:11Z";
        try
        {
          saved_and_loaded(file_of({gesture}), dir / "session.json");
        }
        catch (const std::exception& e)
        {
          ++refused_by_loader;
          first_refusal = e.what();
        }
      }
    }
  }
  WARN("[measure] SYNTHETIC figures: "
       << accepted << " of 200 noisy teaching sessions (4 poses, 25 seeds, 30 and 5 fps) were accepted; "
       << refused_by_loader << " of the files written from them were refused by the loader");
  INFO("accepted sessions " << accepted << ", refused by the loader " << refused_by_loader << ": "
                            << first_refusal);
  REQUIRE(accepted > 40); // of 200 sessions: some poses are rarely accepted (see test_taught_teach.cpp)
  REQUIRE(refused_by_loader == 0);
}

// ═══════════════════════════════════════════════════════════════════════════
// Measurements on synthetic stick figures
//
// 30 and 5 fps, Gaussian jitter of 0.05 shoulder widths on every point, 5% of the points lost
// (low confidence) on any frame, random size, position and mirroring. These are SYNTHETIC
// figures: they say how the rules behave, not how the pose model does on real people. Every
// number printed here comes from these tests; nothing is tuned to make them pass.
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

// A held pose as a performance: the sway of a person who does not hold still, around `pose`
synthpose::Performance held_pose(const Posture& pose, Rng& rng, double seconds)
{
  synthpose::Performance perf = synthpose::make_performance(Activity::Idle, rng, seconds);
  perf.base = pose;
  return perf;
}

// idle, [a confirm], the pose, idle: `confirm_s` of 0 leaves the confirm out. Returns the time the
// pose's window starts and ends.
struct Scene
{
  synthpose::Timeline timeline;
  double pose_start_s{0.0};
  double pose_end_s{0.0};
};

Scene scene_of(const Posture& pose, Rng& rng, double hold_s, double confirm_s)
{
  Scene scene;
  scene.timeline.add(synthpose::make_performance(Activity::Idle, rng, 0.5));
  if (confirm_s > 0.0)
  {
    scene.timeline.add(synthpose::make_performance(Activity::Confirm, rng, confirm_s));
  }
  scene.pose_start_s = scene.timeline.add(held_pose(pose, rng, hold_s));
  scene.pose_end_s = scene.timeline.end_s();
  scene.timeline.add(synthpose::make_performance(Activity::Idle, rng, 1.0));
  return scene;
}

struct Chain
{
  std::vector<tc::Intent> taught;
  std::vector<tc::Intent> fixed;
};

// gesture_arm and then the taught module on the samples of a person who is the owner (`owner` 1) or
// not (the owner is track 2, who is not in the frame, with the tag seen)
Chain run_chain(const std::vector<synthpose::Sample>& samples, const tt::ModuleParams& params,
                const tt::TaughtFile& file, bool person_is_owner, bool with_arm = true)
{
  gs::GestureStateMachine arm;
  tt::TaughtMachine taught(params, file);
  Chain chain;
  for (const auto& s : samples)
  {
    tc::PerceptionOutput out;
    out.keypoints.insert_or_assign(1, s.keypoints);
    out.owner_id = person_is_owner ? 1 : 2;
    out.owner_validity = tc::Validity::Fresh;
    if (with_arm)
    {
      arm.update(s.t_s, out);
    }
    const size_t before = out.intents.size();
    taught.update(s.t_s, out);
    for (size_t i = 0; i < out.intents.size(); ++i)
    {
      (i < before ? chain.fixed : chain.taught).push_back(out.intents[i]);
    }
  }
  return chain;
}

// A file with the two poses, each taught from noisy demonstrations at `fps`
tt::TaughtFile both_taught(double fps)
{
  tt::TaughtFile file;
  file.gestures.push_back(taught_file("wing_up_left", kWing, fps).gestures[0]);
  file.gestures.push_back(taught_file("fore_cross", kCross, fps).gestures[0]);
  return file;
}

struct Named
{
  std::string name;
  Posture pose;
};
const std::vector<Named>& taught_poses()
{
  static const std::vector<Named> poses = {{"wing_up_left", kWing}, {"fore_cross", kCross}};
  return poses;
}

tt::ModuleParams chain_params(bool require_confirm)
{
  tt::ModuleParams p = plain();
  p.require_confirm = require_confirm;
  return p;
}

} // namespace

TEST_CASE("Recognition of a taught gesture held for 2 s: 200 performances, at 30 and at 5 frames per second",
          "[taught][gesture][measure]")
{
  constexpr int kPerformances = 200;
  std::ostringstream report;
  report << "[measure] SYNTHETIC figures, " << kPerformances << " performances of each pose held 2 s:";
  for (const double fps : {30.0, 5.0})
  {
    const tt::TaughtFile file = both_taught(fps);
    for (const bool require_confirm : {false, true})
    {
      for (const Named& named : taught_poses())
      {
        int recognised = 0;
        int wrong = 0;
        int more_than_one = 0;
        int confirmed = 0;
        for (int k = 0; k < kPerformances; ++k)
        {
          Rng rng(20000 + static_cast<uint64_t>(k));
          const Body body = synthpose::random_body(rng);
          const Scene scene = scene_of(named.pose, rng, 2.0, require_confirm ? 1.5 : 0.0);
          const auto samples = synthpose::render(scene.timeline, body, Noise{}, rng, fps);
          const Chain chain = run_chain(samples, chain_params(require_confirm), file, true);
          int right = 0;
          for (const tc::Intent& intent : chain.taught)
          {
            if (intent.name == named.name && intent.timestamp_s >= scene.pose_start_s &&
                intent.timestamp_s <= scene.pose_end_s + 1.0)
            {
              ++right;
            }
            else
            {
              ++wrong;
            }
          }
          recognised += right >= 1 ? 1 : 0;
          more_than_one += right > 1 ? 1 : 0;
          confirmed += std::any_of(chain.fixed.begin(), chain.fixed.end(),
                                   [](const tc::Intent& i) { return i.kind == tc::IntentKind::Confirm; })
                           ? 1
                           : 0;
        }
        report << "\n  " << named.name << " at " << fps << " fps"
               << (require_confirm ? " after a confirm" : "") << ": recognised " << recognised << " of "
               << kPerformances << ", more than one intent " << more_than_one
               << ", intents of another name or outside the window " << wrong
               << (require_confirm
                       ? "; gesture_arm issued the confirm in " + std::to_string(confirmed) + " of them"
                       : "");
        if (!require_confirm)
        {
          // a confirm is not needed here, so this is the rate of the hold rules alone; the design's
          // targets are 95% at 30 fps and 90% at 5 fps
          REQUIRE(wrong == 0);
          REQUIRE(more_than_one == 0);
        }
      }
    }
  }
  WARN(report.str());
}

TEST_CASE("A bystander performing a taught gesture: no intents", "[taught][gesture][measure][safety]")
{
  constexpr int kPerformances = 200;
  std::ostringstream report;
  report << "[measure] SYNTHETIC figures, a bystander (the owner is someone else, tag seen) performs "
         << "each pose for 5 s, " << kPerformances << " times:";
  for (const double fps : {30.0, 5.0})
  {
    const tt::TaughtFile file = both_taught(fps);
    for (const Named& named : taught_poses())
    {
      int intents = 0;
      for (int k = 0; k < kPerformances; ++k)
      {
        Rng rng(30000 + static_cast<uint64_t>(k));
        const Body body = synthpose::random_body(rng);
        const Scene scene = scene_of(named.pose, rng, 5.0, 1.5);
        const auto samples = synthpose::render(scene.timeline, body, Noise{}, rng, fps);
        for (const bool require_confirm : {false, true})
        {
          intents +=
              static_cast<int>(run_chain(samples, chain_params(require_confirm), file, false).taught.size());
        }
      }
      report << "\n  " << named.name << " at " << fps << " fps: " << intents << " intents";
      REQUIRE(intents == 0);
    }
  }
  WARN(report.str());
}

TEST_CASE("Fixed gestures are not misread as taught ones, and taught poses are not taken for each other",
          "[taught][gesture][measure][safety]")
{
  constexpr int kPerformances = 200;
  std::ostringstream report;
  report << "[measure] SYNTHETIC figures, " << kPerformances
         << " performances of 2 s by the owner, taught module alone (no confirm needed), the two taught "
         << "poses loaded:";
  for (const double fps : {30.0, 5.0})
  {
    const tt::TaughtFile file = both_taught(fps);
    for (const Activity activity :
         {Activity::Recall, Activity::Confirm, Activity::PointLeft, Activity::PointRight})
    {
      int intents = 0;
      for (int k = 0; k < kPerformances; ++k)
      {
        Rng rng(40000 + static_cast<uint64_t>(k));
        const Body body = synthpose::random_body(rng);
        const auto tl = synthpose::performance_timeline(activity, rng, 2.0);
        const auto samples = synthpose::render(tl, body, Noise{}, rng, fps);
        intents += static_cast<int>(run_chain(samples, chain_params(false), file, true, false).taught.size());
      }
      report << "\n  " << synthpose::name(activity) << " at " << fps << " fps: " << intents
             << " taught intents";
      REQUIRE(intents == 0);
    }
    // each taught pose performed against a file that holds only the other one
    for (const Named& named : taught_poses())
    {
      const tt::TaughtFile other_only = file_of({file.gestures[named.name == "wing_up_left" ? 1u : 0u]});
      int intents = 0;
      for (int k = 0; k < kPerformances; ++k)
      {
        Rng rng(50000 + static_cast<uint64_t>(k));
        const Body body = synthpose::random_body(rng);
        const Scene scene = scene_of(named.pose, rng, 2.0, 0.0);
        const auto samples = synthpose::render(scene.timeline, body, Noise{}, rng, fps);
        intents +=
            static_cast<int>(run_chain(samples, chain_params(false), other_only, true, false).taught.size());
      }
      report << "\n  " << named.name << " against the other gesture only, at " << fps << " fps: " << intents
             << " taught intents";
      REQUIRE(intents == 0);
    }
  }
  WARN(report.str());
}

TEST_CASE("Everyday movement of the owner: false taught intents per minute", "[taught][gesture][measure]")
{
  constexpr int kSessions = 25;
  constexpr double kSecondsEach = 60.0;
  std::ostringstream report;
  report
      << "[measure] SYNTHETIC figures, " << kSessions << " sessions of about " << kSecondsEach
      << " s of idle, walking, waving, hands on hips, stretching and scratching the head, the owner is the "
      << "person (the most permissive case):";
  for (const double fps : {30.0, 5.0})
  {
    const tt::TaughtFile file = both_taught(fps);
    for (const bool require_confirm : {false, true})
    {
      double minutes = 0.0;
      std::map<std::string, int> by_activity;
      std::map<std::string, double> minutes_by_activity;
      int total = 0;
      for (int i = 0; i < kSessions; ++i)
      {
        Rng rng(60000 + static_cast<uint64_t>(i));
        const Body body = synthpose::random_body(rng);
        const synthpose::Timeline tl = synthpose::distractor_timeline(rng, kSecondsEach);
        const auto samples = synthpose::render(tl, body, Noise{}, rng, fps);
        const Chain chain = run_chain(samples, chain_params(require_confirm), file, true);
        minutes += tl.end_s() / 60.0;
        for (const auto& seg : tl.segments)
        {
          minutes_by_activity[synthpose::name(seg.perf.activity)] += seg.perf.duration_s / 60.0;
        }
        for (const tc::Intent& intent : chain.taught)
        {
          ++by_activity[synthpose::name(
              tl.segments[synthpose::segment_at(tl, intent.timestamp_s)].perf.activity)];
          ++total;
        }
      }
      report << "\n  " << static_cast<int>(fps) << " fps"
             << (require_confirm ? ", confirm needed" : ", no confirm needed") << ": " << total
             << " taught intents in " << std::fixed << std::setprecision(1) << minutes
             << " minutes of two taught gestures (" << std::setprecision(3) << total / minutes
             << " per minute); by activity:";
      for (const auto& [activity, minutes_in] : minutes_by_activity)
      {
        report << " " << activity << " " << by_activity[activity] << "/" << std::setprecision(1) << minutes_in
               << "min";
      }
      // the design's target is at most 0.1 false taught intents per minute per pose
      REQUIRE(total / minutes <= 0.2);
    }
  }
  WARN(report.str());
}

TEST_CASE("Exploration: why a held taught pose is missed", "[.][explore]")
{
  for (const double fps : {30.0, 5.0})
  {
    const tt::TaughtFile file = both_taught(fps);
    const tt::TaughtGesture& g = file.gestures[0];
    int frames = 0;
    int judged = 0;
    int in_pose = 0;
    int missed = 0;
    int missed_two_out_in_row = 0;
    int missed_share = 0;
    int missed_gap = 0;
    double dist_sum = 0.0;
    std::array<int, tt::kFeatureCount> worst_feature{};
    std::ostringstream tol;
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      tol << " " << g.tolerance[i];
    }
    for (int k = 0; k < 200; ++k)
    {
      Rng rng(20000 + static_cast<uint64_t>(k));
      const Body body = synthpose::random_body(rng);
      const Scene scene = scene_of(kWing, rng, 2.0, 0.0);
      const auto samples = synthpose::render(scene.timeline, body, Noise{}, rng, fps);
      const Chain chain = run_chain(samples, chain_params(false), file, true);
      bool got = false;
      for (const tc::Intent& intent : chain.taught)
      {
        got = got || intent.timestamp_s >= scene.pose_start_s;
      }
      // the frames from the time the pose is reached
      int run_out = 0;
      int worst_run = 0;
      int j = 0;
      int p = 0;
      int unjudged_run = 0;
      int worst_unjudged = 0;
      for (const auto& s : samples)
      {
        if (s.t_s < scene.pose_start_s + synthpose::kTransitionS + 0.05 || s.t_s > scene.pose_end_s)
        {
          continue;
        }
        ++frames;
        const auto x = tt::features(s.keypoints, 0.3);
        if (!x)
        {
          ++unjudged_run;
          worst_unjudged = std::max(worst_unjudged, unjudged_run);
          continue;
        }
        unjudged_run = 0;
        ++judged;
        ++j;
        const double d = tt::distance(g, *x);
        dist_sum += d;
        if (d <= 1.0)
        {
          ++in_pose;
          ++p;
          run_out = 0;
        }
        else
        {
          ++run_out;
          worst_run = std::max(worst_run, run_out);
          size_t worst = 0;
          double wd = 0.0;
          for (size_t i = 0; i < tt::kFeatureCount; ++i)
          {
            const double di =
                (tt::is_angle_feature(i) ? std::fabs(synthtaught::wrap_deg((*x)[i] - g.centre[i]))
                                         : std::fabs((*x)[i] - g.centre[i])) /
                g.tolerance[i];
            if (di > wd)
            {
              wd = di;
              worst = i;
            }
          }
          ++worst_feature[worst];
        }
      }
      if (!got)
      {
        ++missed;
        missed_two_out_in_row += worst_run >= 2 ? 1 : 0;
        missed_share += (j > 0 && p < 0.8 * j) ? 1 : 0;
        missed_gap += worst_unjudged >= (fps > 10 ? 4 : 3) ? 1 : 0;
      }
    }
    std::cerr << "wing at " << fps << " fps, tolerance" << tol.str() << "\n  frames " << frames << " judged "
              << judged << " in pose " << in_pose << " mean distance " << dist_sum / std::max(1, judged)
              << "; missed " << missed << " (two out in a row " << missed_two_out_in_row << ", share<80% "
              << missed_share << ", long unjudged run " << missed_gap
              << "); worst feature of out-of-pose frames:";
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      std::cerr << " " << worst_feature[i];
    }
    std::cerr << "\n";
  }
  SUCCEED();
}

TEST_CASE("Recall intents are identical with and without the taught module",
          "[taught][gesture][measure][safety]")
{
  constexpr int kPerformances = 100;
  int different = 0;
  int recalls = 0;
  for (const double fps : {30.0, 5.0})
  {
    const tt::TaughtFile file = both_taught(fps);
    for (int k = 0; k < kPerformances; ++k)
    {
      Rng rng(70000 + static_cast<uint64_t>(k));
      const Body body = synthpose::random_body(rng);
      const auto tl = synthpose::performance_timeline(Activity::Recall, rng, 2.0);
      const auto samples = synthpose::render(tl, body, Noise{}, rng, fps);

      gs::GestureStateMachine alone;
      std::vector<tc::Intent> alone_intents;
      for (const auto& s : samples)
      {
        tc::PerceptionOutput out;
        out.keypoints.insert_or_assign(1, s.keypoints);
        out.owner_id = 1;
        out.owner_validity = tc::Validity::Fresh;
        alone.update(s.t_s, out);
        alone_intents.insert(alone_intents.end(), out.intents.begin(), out.intents.end());
      }
      const Chain chain = run_chain(samples, chain_params(false), file, true);
      recalls += static_cast<int>(alone_intents.size());
      bool same = chain.fixed.size() == alone_intents.size();
      for (size_t i = 0; same && i < alone_intents.size(); ++i)
      {
        same = chain.fixed[i].kind == alone_intents[i].kind &&
               chain.fixed[i].track_id == alone_intents[i].track_id &&
               chain.fixed[i].timestamp_s == alone_intents[i].timestamp_s;
      }
      different += same ? 0 : 1;
    }
  }
  WARN("[measure] SYNTHETIC figures: "
       << 2 * kPerformances << " recall performances at 30 and 5 fps, " << recalls
       << " fixed intents in all; performances whose fixed intents differ with "
          "the taught module present: "
       << different);
  REQUIRE(recalls >= kPerformances);
  REQUIRE(different == 0);
}

// ═══════════════════════════════════════════════════════════════════════════
// Safety review: the taught module obeys the rules gesture_arm applies to confirm and point
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

// A figure of `posture` with both arms pointing at the camera: every arm point is seen and the
// segments are far shorter than a quarter of a shoulder width
tc::Keypoints toward_camera(const Posture& posture)
{
  Body body;
  body.upper_len = 0.2;
  body.fore_len = 0.2;
  return fig(posture, body);
}

// The time of the first taught intent of a rig, or -1
double first_intent_s(const Rig& rig)
{
  return rig.intents.empty() ? -1.0 : rig.intents.front().timestamp_s;
}

} // namespace

TEST_CASE("A tag dropout while the pose is held does not let it fire a second time",
          "[taught][gesture][owner][safety]")
{
  SECTION("30 fps, the pose held for 10 s, the tag lost from 3.0 s to 3.4 s")
  {
    Rig rig;
    for (int i = 0; i < 300; ++i)
    {
      const bool tag_lost = i >= 90 && i < 102;
      rig.frame(People{{1, fig(kWing)}}, 1, tag_lost ? tc::Validity::Predicted : tc::Validity::Fresh);
    }
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
  }

  SECTION("the pose released during the dropout is released: it is issued again after the refractory")
  {
    Rig rig;
    rig.owner_holds(1.5, fig(kWing)); // issued at 1.0 s
    REQUIRE(rig.count() == 1);
    rig.hold(0.5, People{{1, fig(kIdle)}}, 1, tc::Validity::Predicted); // arms down, tag not seen
    rig.owner_holds(3.0, fig(kWing));                                   // held from 2.0 s
    REQUIRE(rig.count() == 2);
    REQUIRE(rig.intents[1].timestamp_s == Approx(3.0).margin(1e-9)); // hold due and refractory over
  }

  SECTION("losing the owner still ends a hold in progress")
  {
    Rig rig;
    rig.owner_holds(0.7, fig(kWing));
    rig.hold(0.5, People{{1, fig(kWing)}}, 1, tc::Validity::Predicted); // longer than the grace
    rig.owner_holds(0.5, fig(kWing));
    REQUIRE(rig.count() == 0); // the hold started again when the tag came back
    rig.owner_holds(0.6, fig(kWing));
    REQUIRE(rig.count() == 1);
  }
}

TEST_CASE("An arm pointing at the camera is judged and out of the pose, not lost",
          "[taught][gesture][rules][safety]")
{
  const tc::Keypoints toward = toward_camera(kWing);
  REQUIRE_FALSE(tt::features(toward, 0.3).has_value());
  REQUIRE(tt::arms_seen_but_too_short(toward, 0.3));
  REQUIRE_FALSE(gs::classify_pose(toward).has_value()); // and no fixed pose either

  SECTION("30 fps: two such frames in a row break the hold, as two idle frames do")
  {
    Rig rig;
    rig.owner_holds(0.5, fig(kWing));
    rig.owner_holds(2.0 / 30.0, toward); // frames 15 and 16
    rig.owner_holds(1.5, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(17.0 / 30.0 + 1.0).margin(1e-9));
  }

  SECTION("5 fps, hold 1 s: the pose, the arm toward the camera three times, the pose twice")
  {
    Rig rig(plain(), 5.0);
    rig.owner_holds(1.0, fig(kIdle)); // the frame rate is known from the fourth frame on
    rig.owner_holds(0.2, fig(kWing));
    rig.owner_holds(0.6, toward);
    rig.owner_holds(0.4, fig(kWing)); // frames 0.8 s and 1.0 s into the hold
    REQUIRE(rig.count() == 0);
  }

  SECTION("5 fps: two such frames are inside the gap, yet break the hold; it is due a hold later")
  {
    Rig rig(plain(), 5.0);
    rig.owner_holds(1.0, fig(kIdle));
    rig.owner_holds(0.2, fig(kWing));
    rig.owner_holds(0.4, toward); // frames 0.2 s and 0.4 s into the hold
    rig.owner_holds(2.0, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(2.6).margin(1e-9)); // the hold from 1.6 s
  }

  SECTION("one such frame in a row is tolerated, like one idle frame")
  {
    Rig rig;
    rig.owner_holds(0.5, fig(kWing));
    rig.owner_holds(1.0 / 30.0, toward);
    rig.owner_holds(1.0, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
  }

  SECTION("control: a lost wrist is still bridged")
  {
    Rig rig;
    rig.owner_holds(0.5, fig(kWing));
    rig.owner_holds(2.0 / 30.0, lost(fig(kWing), {synthpose::LWrist}));
    rig.owner_holds(1.0, fig(kWing));
    REQUIRE(rig.count() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
  }
}

TEST_CASE("max_gap_s is at most half the hold and at most 1.5 s", "[taught][gesture][module][failure]")
{
  const auto with_gap = [](double hold_s, double gap_s)
  {
    tc::ModuleConfig config = config_with("hold_s", hold_s);
    config.params.insert_or_assign("max_gap_s", tc::ConfigValue(gap_s));
    return config;
  };

  // a hold of 4 s with a gap of 3 s: the hold could be made of two frames 3 s apart
  REQUIRE_THROWS_WITH(tt::read_params(with_gap(4.0, 3.0)),
                      ContainsSubstring("max_gap_s") && ContainsSubstring("half"));
  REQUIRE_THROWS_WITH(tt::read_params(with_gap(4.0, 2.0)),
                      ContainsSubstring("max_gap_s") && ContainsSubstring("1.5"));
  REQUIRE_THROWS_WITH(tt::read_params(with_gap(1.0, 0.6)), ContainsSubstring("max_gap_s"));
  REQUIRE_NOTHROW(tt::read_params(with_gap(4.0, 1.5)));
  REQUIRE_NOTHROW(tt::read_params(with_gap(1.0, 0.5)));
  REQUIRE_NOTHROW(tt::read_params(with_gap(1.0, 0.15)));

  tt::ModuleParams p = plain();
  p.hold_s = 4.0;
  p.max_gap_s = 3.0;
  REQUIRE_THROWS_WITH(tt::validate(p), ContainsSubstring("max_gap_s"));
  REQUIRE_THROWS_WITH(tt::TaughtMachine(p, two_gestures()), ContainsSubstring("max_gap_s"));
}

TEST_CASE("A point issued by gesture_arm uses the confirm up: one confirm, one intent",
          "[taught][gesture][confirm][safety]")
{
  tt::ModuleParams p = plain();
  p.require_confirm = true;

  // a confirm at 0, a point at 2.0 s, then the taught pose from 2.1 s
  const auto run = [&p](std::optional<tc::Intent> point)
  {
    Rig rig(p);
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Fresh,
              {earlier_intent(tc::IntentKind::Confirm, 1)});
    for (int i = 1; i < 60; ++i)
    {
      rig.frame(People{{1, fig(kIdle)}}, 1);
    }
    rig.frame(People{{1, fig(kPointLeft)}}, 1, tc::Validity::Fresh,
              point ? std::vector<tc::Intent>{*point} : std::vector<tc::Intent>{}); // frame 60: 2.0 s
    rig.owner_holds(2.0 / 30.0, fig(kIdle));
    rig.owner_holds(4.0, fig(kWing)); // from 2.1 s to 6.1 s
    return rig.intents;
  };

  SECTION("the owner's point: nothing follows, although the confirm is younger than 5 s at 4.0 s")
  {
    REQUIRE(run(earlier_intent(tc::IntentKind::PointLeft, 1, 2.0)).empty());
  }

  SECTION("control: without the point the taught pose is issued on the confirm")
  {
    const std::vector<tc::Intent> intents = run(std::nullopt);
    REQUIRE(intents.size() == 1);
    REQUIRE(intents.front().timestamp_s == Approx(3.1).margin(1e-9)); // the pose from 2.1 s, held 1 s
  }

  SECTION("someone else's point does not use up the owner's confirm")
  {
    REQUIRE(run(earlier_intent(tc::IntentKind::PointLeft, 2, 2.0)).size() == 1);
  }
}

TEST_CASE("A repeated or backward timestamp keeps the quiet time that is left after a recall",
          "[taught][gesture][recall][safety]")
{
  // The owner is idle until a recall at 10.0 s (gesture_arm's), then holds the taught pose. The
  // quiet time ends at 12.0 s. `glitch` repeats the timestamp of frame 315 (10.5 s).
  const auto first_taught_s = [](bool glitch)
  {
    Rig rig;
    const auto step = [&rig](int i, const tc::Keypoints& kp, const std::vector<tc::Intent>& earlier = {})
    { rig.at(static_cast<double>(i) / 30.0, People{{1, kp}}, 1, tc::Validity::Fresh, earlier); };
    for (int i = 0; i < 300; ++i)
    {
      step(i, fig(kIdle));
    }
    step(300, fig(kRecall), {earlier_intent(tc::IntentKind::Recall, 1)});
    for (int i = 301; i <= 480; ++i)
    {
      step(i, fig(kWing));
      if (glitch && i == 315)
      {
        step(i, fig(kWing)); // the same time again
      }
    }
    return first_intent_s(rig);
  };

  REQUIRE(first_taught_s(false) == Approx(12.0).margin(1e-9));
  REQUIRE(first_taught_s(true) >= 12.0 - 1e-9);
  REQUIRE(first_taught_s(true) == Approx(12.0).margin(1e-9));
}

TEST_CASE("Confirm and point intents are identical with and without the taught module in the chain",
          "[taught][gesture][safety]")
{
  // idle, confirm, idle, point left, idle, the taught pose, idle, point right, idle
  const auto posture_at = [](double t) -> const Posture&
  {
    if (t < 0.5)
    {
      return kIdle;
    }
    if (t < 2.0)
    {
      return kConfirm;
    }
    if (t < 2.5)
    {
      return kIdle;
    }
    if (t < 4.0)
    {
      return kPointLeft;
    }
    if (t < 4.5)
    {
      return kIdle;
    }
    if (t < 8.5)
    {
      return kWing;
    }
    if (t < 9.0)
    {
      return kIdle;
    }
    return t < 10.5 ? kPointRight : kIdle;
  };

  const auto same_intent = [](const tc::Intent& a, const tc::Intent& b)
  {
    return a.kind == b.kind && a.track_id == b.track_id && a.timestamp_s == b.timestamp_s &&
           a.confidence == b.confidence && a.bearing_deg == b.bearing_deg && a.validity == b.validity;
  };

  size_t compared = 0;
  size_t taught_seen = 0;
  for (const double fps : {30.0, 5.0})
  {
    for (const bool require_confirm : {false, true})
    {
      INFO("fps " << fps << (require_confirm ? ", confirm needed" : ", no confirm needed"));
      gs::GestureStateMachine alone;
      gs::GestureStateMachine arm;
      tt::TaughtMachine taught(chain_params(require_confirm), two_gestures());
      std::vector<tc::Intent> alone_intents;
      std::vector<tc::Intent> chain_intents; // the fixed ones in the chain, in order
      std::vector<tc::Intent> taught_intents;
      const int frames = static_cast<int>(std::lround(12.0 * fps));
      for (int i = 0; i < frames; ++i)
      {
        const double t = static_cast<double>(i) / fps;
        tc::PerceptionOutput a;
        a.keypoints.insert_or_assign(1, fig(posture_at(t)));
        a.owner_id = 1;
        a.owner_validity = tc::Validity::Fresh;
        tc::PerceptionOutput b = a;
        alone.update(t, a);
        alone_intents.insert(alone_intents.end(), a.intents.begin(), a.intents.end());
        arm.update(t, b);
        const size_t before = b.intents.size();
        taught.update(t, b);
        for (size_t k = 0; k < b.intents.size(); ++k)
        {
          (k < before ? chain_intents : taught_intents).push_back(b.intents[k]);
        }
      }
      REQUIRE(chain_intents.size() == alone_intents.size());
      for (size_t k = 0; k < alone_intents.size(); ++k)
      {
        REQUIRE(same_intent(chain_intents[k], alone_intents[k]));
      }
      const auto count_kind = [&alone_intents](tc::IntentKind kind)
      {
        return std::count_if(alone_intents.begin(), alone_intents.end(),
                             [kind](const tc::Intent& i) { return i.kind == kind; });
      };
      // the sequence does issue a confirm and a point, or this compares nothing
      REQUIRE(count_kind(tc::IntentKind::Confirm) >= 1);
      REQUIRE(count_kind(tc::IntentKind::PointLeft) + count_kind(tc::IntentKind::PointRight) >= 1);
      compared += alone_intents.size();
      taught_seen += taught_intents.size();
    }
  }
  REQUIRE(compared > 0);
  REQUIRE(taught_seen > 0); // the taught module was doing something in the chain
}
