// B9.7: the numbers a teaching run measures, kept or not (include/tiercel/taught_measure.hpp).
// What they are checked against: the frame counts worked out from the times given, the feature
// vector of a clean figure worked out from its geometry (tests/support/synthetic_taught.hpp), and
// for an accepted gesture the numbers a TeachSession stored from the same frames. The noise is
// seeded, and only equalities between two computations of the same frames are asserted on it.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "tiercel/taught_gestures.hpp"
#include "tiercel/taught_measure.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using synthpose::Body;
using synthpose::Posture;
namespace tt = tc::taught;

namespace
{

constexpr int kOwnerId = 1;

tt::Setup test_setup()
{
  tt::Setup s;
  s.pose_model = "synthetic";
  return s;
}

tc::PerceptionOutput owner_frame(const tc::Keypoints& kp, int track = kOwnerId, bool fresh = true)
{
  tc::PerceptionOutput out;
  out.owner_id = track;
  out.owner_validity = fresh ? tc::Validity::Fresh : tc::Validity::Stale;
  out.keypoints.insert_or_assign(track, kp);
  return out;
}

tc::PerceptionOutput clean_frame(const Posture& p)
{
  return owner_frame(synthpose::figure(Body{}, p));
}

// Frames at `fps` in [start, start + seconds), every one the same posture
void feed(tt::DemonstrationMeter& meter, double start, double seconds, double fps, const Posture& posture)
{
  const tc::PerceptionOutput out = clean_frame(posture);
  for (int i = 0; static_cast<double>(i) / fps < seconds; ++i)
  {
    meter.add(start + static_cast<double>(i) / fps, out);
  }
}

} // namespace

TEST_CASE("A clean demonstration is counted and measured from the figure's geometry", "[taught][measure]")
{
  tt::DemonstrationMeter meter;
  meter.start(100.0);
  feed(meter, 100.0, 2.0, 10.0, synthtaught::wing_up_left());
  const tt::DemonstrationStats s = meter.finish(102.0);

  CHECK(s.frames_arrived == 20);
  CHECK(s.frames_usable == 20);
  CHECK(s.frames_expected == Approx(20.0));
  CHECK(s.interval_s == Approx(0.1));
  REQUIRE(s.measured);
  const tt::FeatureVector want = synthtaught::expected_features(synthtaught::wing_up_left());
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    INFO("feature " << i);
    CHECK(s.median[i] == Approx(want[i]).margin(0.05));
    CHECK(s.jitter[i] == Approx(0.0).margin(1e-3));
  }
}

TEST_CASE("Frames that do not count are told apart from frames that arrived", "[taught][measure]")
{
  tt::DemonstrationMeter meter;
  meter.start(10.0);
  const tc::PerceptionOutput good = clean_frame(synthtaught::wing_up_left());

  meter.add(9.5, good);                                      // before the start: nothing
  meter.add(10.0, good);                                     // 1 arrived, usable
  meter.add(10.0, good);                                     // the same time again: ignored
  meter.add(9.9, good);                                      // backwards: ignored
  meter.add(std::numeric_limits<double>::quiet_NaN(), good); // not a time: ignored
  meter.add(std::numeric_limits<double>::infinity(), good);  // not a time: ignored

  tc::Keypoints no_wrist = synthpose::figure(Body{}, synthtaught::wing_up_left());
  no_wrist.points[synthpose::LWrist].z = 0.1f; // below the confidence limit
  meter.add(10.1, owner_frame(no_wrist));      // 2 arrived, not usable
  meter.add(10.2, good);                       // 3 arrived, usable

  tc::Keypoints too_short = synthpose::figure(Body{}, synthtaught::wing_up_left());
  too_short.points[synthpose::LWrist] = too_short.points[synthpose::LElbow]; // pointing at the camera
  meter.add(10.3, owner_frame(too_short));                                   // 4 arrived, not usable

  tc::PerceptionOutput no_keypoints = good;
  no_keypoints.keypoints.clear();
  meter.add(10.4, no_keypoints); // 5 arrived, not usable

  CHECK_FALSE(meter.owner_lost());
  const tt::DemonstrationStats s = meter.finish(10.5);
  CHECK(s.frames_arrived == 5);
  CHECK(s.frames_usable == 2);
  CHECK(s.interval_s == Approx(0.1));
  CHECK(s.frames_expected == Approx(5.0));
}

TEST_CASE("Losing the owner, or the owner moving to another track, loses the window", "[taught][measure]")
{
  const tc::PerceptionOutput good = clean_frame(synthtaught::wing_up_left());

  SECTION("no owner on a frame")
  {
    tt::DemonstrationMeter meter;
    meter.start(0.0);
    meter.add(0.0, good);
    meter.add(0.1, good);
    tc::PerceptionOutput none = good;
    none.owner_id.reset();
    meter.add(0.2, none);
    CHECK(meter.owner_lost());
    meter.add(0.3, good); // too late: the window stays lost, the frame still arrived
    const tt::DemonstrationStats s = meter.finish(0.4);
    CHECK(s.frames_arrived == 4);
    CHECK(s.frames_usable == 2);
  }
  SECTION("the owner's lock is stale")
  {
    tt::DemonstrationMeter meter;
    meter.start(0.0);
    meter.add(0.0, owner_frame(synthpose::figure(Body{}, synthtaught::wing_up_left()), kOwnerId, false));
    CHECK(meter.owner_lost());
  }
  SECTION("the owner is on another track")
  {
    tt::DemonstrationMeter meter;
    meter.start(0.0);
    meter.add(0.0, good);
    meter.add(0.1, owner_frame(synthpose::figure(Body{}, synthtaught::wing_up_left()), 7));
    CHECK(meter.owner_lost());
  }
}

TEST_CASE("Frames that stopped coming leave a long window with few frames", "[taught][measure]")
{
  tt::DemonstrationMeter meter;
  meter.start(0.0);
  feed(meter, 0.0, 0.5, 10.0, synthtaught::wing_up_left()); // five frames, then nothing
  const tt::DemonstrationStats s = meter.finish(2.0);
  CHECK(s.frames_arrived == 5);
  CHECK(s.frames_usable == 5);
  CHECK(s.frames_expected == Approx(20.0));
}

TEST_CASE("A window with no usable frame has no numbers, not zeros", "[taught][measure]")
{
  tt::DemonstrationMeter meter;
  meter.start(0.0);
  tc::PerceptionOutput none;
  meter.add(0.0, none);
  meter.add(0.1, none);
  const tt::DemonstrationStats s = meter.finish(0.2);
  CHECK(s.frames_arrived == 2);
  CHECK(s.frames_usable == 0);
  CHECK_FALSE(s.measured);
}

TEST_CASE("The meter is used in order", "[taught][measure]")
{
  tt::DemonstrationMeter meter;
  CHECK_FALSE(meter.running());
  CHECK_THROWS_AS(meter.finish(1.0), std::logic_error);
  CHECK_THROWS_AS(meter.start(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
  meter.start(5.0);
  CHECK(meter.running());
  CHECK_THROWS_AS(meter.finish(5.0), std::invalid_argument); // not after the start
  CHECK_THROWS_AS(meter.finish(std::numeric_limits<double>::infinity()), std::invalid_argument);
  CHECK(meter.running()); // a refused end leaves the window open
  meter.add(5.0, clean_frame(synthtaught::wing_up_left()));
  meter.cancel();
  CHECK_FALSE(meter.running());
  meter.add(5.1, clean_frame(synthtaught::wing_up_left())); // nothing is running: ignored
  meter.start(6.0);
  const tt::DemonstrationStats s = meter.finish(7.0);
  CHECK(s.frames_arrived == 0); // the cancelled window's frames are gone
}

TEST_CASE("For an accepted gesture the numbers are the ones the session stored", "[taught][measure][session]")
{
  // Five demonstrations of a pose, 30 frames per second, with seeded noise. The same frames go to
  // a TeachSession and to the meter; what the session keeps and what the meter measures must be
  // the same numbers, bit for bit: the meter is only worth anything if it measures what the
  // session used.
  synthpose::Rng rng(20261130);
  const synthpose::Noise noise;
  tt::TeachSession session("wing_up_left", test_setup());
  std::vector<tt::DemonstrationStats> stats;
  const tc::Keypoints clean = synthpose::figure(Body{}, synthtaught::wing_up_left());
  for (int k = 0; k < 5; ++k)
  {
    const double start = 10.0 + 7.0 * k;
    session.start_demonstration(start);
    tt::DemonstrationMeter meter;
    meter.start(start);
    for (int i = 0; i < 60; ++i)
    {
      const double t = start + static_cast<double>(i) / 30.0;
      const tc::PerceptionOutput out = owner_frame(synthpose::with_noise(clean, 80.0, noise, rng));
      session.add(t, out);
      meter.add(t, out);
    }
    const int before = session.kept_demonstrations();
    session.end_demonstration(start + 2.0);
    tt::DemonstrationStats s = meter.finish(start + 2.0);
    s.number = k + 1;
    s.kept = session.kept_demonstrations() > before;
    stats.push_back(s);
  }
  const tt::TeachReport report = session.report();
  REQUIRE(report.ok);
  REQUIRE(report.gesture);
  const tt::TaughtGesture& g = *report.gesture;
  REQUIRE(g.demonstrations.size() == 5);

  for (size_t k = 0; k < 5; ++k)
  {
    INFO("demonstration " << k);
    REQUIRE(stats[k].kept);
    CHECK(stats[k].frames_usable == g.demonstrations[k].frames);
    CHECK(stats[k].median == g.demonstrations[k].median);
    CHECK(stats[k].jitter == g.demonstrations[k].jitter);
  }

  const std::optional<tt::TemplateMeasure> m = tt::measure_template(stats);
  REQUIRE(m);
  CHECK(m->demonstrations == 5);
  CHECK(m->centre == g.centre);
  CHECK(m->tolerance == g.tolerance);
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    // the tolerance is the raw one within the floor and the cap, and the raw one is never below
    // the larger of the two things it is made of
    CHECK(m->raw_tolerance[i] >= 1.5 * m->spread[i]);
    CHECK(m->raw_tolerance[i] >= 3.0 * m->jitter[i]);
    const double floor = tt::is_angle_feature(i) ? tt::kAngleToleranceFloorDeg : tt::kReachToleranceFloorSw;
    const double cap = tt::is_angle_feature(i) ? tt::kAngleToleranceCapDeg : tt::kReachToleranceCapSw;
    CHECK(m->tolerance[i] >= floor);
    CHECK(m->tolerance[i] <= cap);
  }
}

TEST_CASE("A refused demonstration still has its jitter measured", "[taught][measure][session]")
{
  // The upper arm of the left arm swings 15 degrees either way on alternate frames: the session
  // refuses the demonstration ("moved during the hold"), the meter says how much it moved
  tt::TeachSession session("wing_up_left", test_setup());
  session.start_demonstration(0.0);
  tt::DemonstrationMeter meter;
  meter.start(0.0);
  for (int i = 0; i < 20; ++i)
  {
    Posture p = synthtaught::wing_up_left();
    p.left.upper_deg += (i % 2 == 0) ? 15.0 : -15.0;
    const tc::PerceptionOutput out = clean_frame(p);
    session.add(static_cast<double>(i) / 10.0, out);
    meter.add(static_cast<double>(i) / 10.0, out);
  }
  session.end_demonstration(2.0);
  const tt::DemonstrationStats s = meter.finish(2.0);
  CHECK(session.kept_demonstrations() == 0);
  CHECK_FALSE(session.last_demonstration_problem().empty());
  REQUIRE(s.measured);
  CHECK(s.jitter[0] == Approx(15.0 * 1.4826).margin(0.5));
  CHECK(s.jitter[0] > tt::kAngleToleranceCapDeg / 3.0);
}

namespace
{

// A session and a meter given the same frames, one demonstration
struct Pair
{
  tt::TeachSession session{"wing_up_left", test_setup()};
  tt::DemonstrationMeter meter;

  void start(double t)
  {
    session.start_demonstration(t);
    meter.start(t);
  }
  void add(double t, const tc::PerceptionOutput& out)
  {
    session.add(t, out);
    meter.add(t, out);
  }
  // The session's verdict on the demonstration and the meter's numbers for it
  tt::DemonstrationStats end(double t)
  {
    session.end_demonstration(t);
    return meter.finish(t);
  }
};

std::string fixed(double value, int decimals)
{
  std::ostringstream s;
  s << std::fixed << std::setprecision(decimals) << value;
  return s.str();
}

} // namespace

TEST_CASE("For a refused demonstration the numbers the session shows are the meter's",
          "[taught][measure][session]")
{
  const tc::PerceptionOutput good = clean_frame(synthtaught::wing_up_left());

  SECTION("too few usable frames: the counts in the session's words are the meter's")
  {
    Pair p;
    p.start(0.0);
    tc::Keypoints no_wrist = synthpose::figure(Body{}, synthtaught::wing_up_left());
    no_wrist.points[synthpose::LWrist].z = 0.1f;
    const tc::PerceptionOutput bad = owner_frame(no_wrist);
    for (int i = 0; i < 20; ++i)
    {
      p.add(static_cast<double>(i) / 10.0, i % 4 == 0 ? good : bad); // 5 usable of 20
    }
    const tt::DemonstrationStats s = p.end(2.0);
    CHECK(p.session.kept_demonstrations() == 0);
    CHECK(s.frames_arrived == 20);
    CHECK(s.frames_usable == 5);
    const std::string expected = "only " + std::to_string(s.frames_usable) + " of about " +
                                 std::to_string(std::llround(s.frames_expected)) + " frames";
    CHECK_THAT(p.session.last_demonstration_problem(), ContainsSubstring(expected));
  }
  SECTION("a window that was mostly empty: expected counts agree")
  {
    Pair p;
    p.start(0.0);
    for (int i = 0; i < 6; ++i)
    {
      p.add(static_cast<double>(i) / 10.0, good); // 6 frames in a window that wants 40
    }
    const tt::DemonstrationStats s = p.end(4.0);
    CHECK(p.session.kept_demonstrations() == 0);
    CHECK(s.frames_usable == 6);
    CHECK(s.frames_expected == Approx(40.0));
    const std::string expected = "only 6 of about 40 frames";
    CHECK_THAT(p.session.last_demonstration_problem(), ContainsSubstring(expected));
  }
  SECTION("moved during the hold: the jitter the session reports is the meter's")
  {
    Pair p;
    p.start(0.0);
    for (int i = 0; i < 20; ++i)
    {
      Posture posture = synthtaught::wing_up_left();
      posture.left.upper_deg += (i % 2 == 0) ? 15.0 : -15.0;
      p.add(static_cast<double>(i) / 10.0, clean_frame(posture));
    }
    const tt::DemonstrationStats s = p.end(2.0);
    CHECK(p.session.kept_demonstrations() == 0);
    CHECK(s.frames_usable == 20);
    REQUIRE(s.measured);
    CHECK_THAT(p.session.last_demonstration_problem(), ContainsSubstring("left upper arm moved"));
    CHECK_THAT(p.session.last_demonstration_problem(),
               ContainsSubstring("by about " + fixed(s.jitter[0], 0) + " degrees"));
  }
  SECTION("the owner lost: both say so, and both still count the frames")
  {
    Pair p;
    p.start(0.0);
    p.add(0.0, good);
    p.add(0.1, good);
    tc::PerceptionOutput none = good;
    none.owner_id.reset();
    p.add(0.2, none);
    p.add(0.3, good);
    CHECK(p.meter.owner_lost());
    const tt::DemonstrationStats s = p.end(0.4);
    CHECK(p.session.kept_demonstrations() == 0);
    CHECK_THAT(p.session.last_demonstration_problem(), ContainsSubstring("lost track"));
    CHECK(s.frames_arrived == 4);
  }
}

TEST_CASE("A demonstration longer than the cap gives the same counts in the session and the meter",
          "[taught][measure][session][cap]")
{
  // 3500 frames a millisecond apart in a window that ends at 10 s. The session looks at no more
  // than 3000 frames of one demonstration (a front end that never stops cannot grow it forever);
  // the meter must stop at the same frame, or the numbers it brings back are not the session's.
  const tc::PerceptionOutput good = clean_frame(synthtaught::wing_up_left());
  tt::TeachSession session("wing_up_left", test_setup());
  tt::DemonstrationMeter meter;
  session.start_demonstration(0.0);
  meter.start(0.0);
  for (int i = 0; i < 3500; ++i)
  {
    const double t = static_cast<double>(i) / 1000.0;
    session.add(t, good);
    meter.add(t, good);
  }
  session.end_demonstration(10.0);
  const tt::DemonstrationStats s = meter.finish(10.0);

  CHECK(s.frames_arrived == 3000);
  CHECK(s.frames_usable == 3000);
  CHECK(s.frames_expected == Approx(10000.0));
  // the session refused it (3000 of 10000 expected is less than half) and says the same counts
  CHECK(session.kept_demonstrations() == 0);
  CHECK_THAT(session.last_demonstration_problem(), ContainsSubstring("only 3000 of about 10000 frames"));
}

TEST_CASE("A demonstration that fills its window at the cap is kept with the same frames in both",
          "[taught][measure][session][cap]")
{
  // Three demonstrations of 3500 frames in a window of 3.5 s: each is kept with the first 3000
  // frames in the session, and the meter has the same count
  const tc::PerceptionOutput good = clean_frame(synthtaught::wing_up_left());
  tt::TeachSession session("wing_up_left", test_setup());
  std::vector<tt::DemonstrationStats> stats;
  for (int k = 0; k < 3; ++k)
  {
    const double start = 20.0 * k;
    session.start_demonstration(start);
    tt::DemonstrationMeter meter;
    meter.start(start);
    for (int i = 0; i < 3500; ++i)
    {
      const double t = start + static_cast<double>(i) / 1000.0;
      session.add(t, good);
      meter.add(t, good);
    }
    const int before = session.kept_demonstrations();
    session.end_demonstration(start + 3.5);
    tt::DemonstrationStats s = meter.finish(start + 3.5);
    s.kept = session.kept_demonstrations() > before;
    stats.push_back(s);
  }
  const tt::TeachReport report = session.report();
  REQUIRE(report.gesture);
  REQUIRE(report.gesture->demonstrations.size() == 3);
  for (size_t k = 0; k < 3; ++k)
  {
    INFO("demonstration " << k);
    CHECK(stats[k].kept);
    CHECK(stats[k].frames_arrived == 3000);
    CHECK(stats[k].frames_usable == report.gesture->demonstrations[k].frames);
    CHECK(stats[k].median == report.gesture->demonstrations[k].median);
    CHECK(stats[k].jitter == report.gesture->demonstrations[k].jitter);
  }
}

TEST_CASE("The template over the kept demonstrations only", "[taught][measure]")
{
  const auto demo = [](int number, bool kept, double upper, double jitter)
  {
    tt::DemonstrationStats s;
    s.number = number;
    s.kept = kept;
    s.measured = true;
    s.frames_usable = 20;
    s.median = {upper, 175.0, 6.0, 8.0, 1.5, 1.4};
    s.jitter = {jitter, jitter, jitter, jitter, 0.05, 0.05};
    return s;
  };

  SECTION("nothing kept")
  {
    CHECK_FALSE(tt::measure_template({}));
    CHECK_FALSE(tt::measure_template({demo(1, false, 170.0, 2.0)}));
    tt::DemonstrationStats unmeasured = demo(1, true, 170.0, 2.0);
    unmeasured.measured = false;
    CHECK_FALSE(tt::measure_template({unmeasured}));
  }
  SECTION("a demonstration that was not kept does not move the template")
  {
    const std::vector<tt::DemonstrationStats> all = {demo(1, true, 170.0, 2.0), demo(2, true, 172.0, 2.0),
                                                     demo(3, true, 174.0, 2.0), demo(4, false, 90.0, 9.0)};
    const auto m = tt::measure_template(all);
    REQUIRE(m);
    CHECK(m->demonstrations == 3);
    CHECK(m->centre[0] == Approx(172.0));
    CHECK(m->spread[0] == Approx(2.0));
    CHECK(m->jitter[0] == Approx(2.0));
    // 1.5 * 2 = 3 and 3 * 2 = 6: both under the 12 degree floor
    CHECK(m->raw_tolerance[0] == Approx(6.0));
    CHECK(m->tolerance[0] == Approx(tt::kAngleToleranceFloorDeg));
    // reach: 3 * 0.05 = 0.15, under the 0.20 floor
    CHECK(m->raw_tolerance[4] == Approx(0.15));
    CHECK(m->tolerance[4] == Approx(tt::kReachToleranceFloorSw));
  }
  SECTION("a raw tolerance above the cap is reported as it is, and the tolerance stops at the cap")
  {
    const std::vector<tt::DemonstrationStats> all = {demo(1, true, 170.0, 14.0), demo(2, true, 170.0, 14.0),
                                                     demo(3, true, 170.0, 14.0)};
    const auto m = tt::measure_template(all);
    REQUIRE(m);
    CHECK(m->raw_tolerance[0] == Approx(42.0));
    CHECK(m->tolerance[0] == Approx(tt::kAngleToleranceCapDeg));
  }
  SECTION("angles are measured on the circle")
  {
    // 178 and -178 are 4 degrees apart, not 356
    const std::vector<tt::DemonstrationStats> all = {demo(1, true, 178.0, 1.0), demo(2, true, -178.0, 1.0),
                                                     demo(3, true, 179.0, 1.0)};
    const auto m = tt::measure_template(all);
    REQUIRE(m);
    CHECK(std::fabs(tt::wrap_degrees(m->centre[0] - 179.0)) < 1.5);
    CHECK(m->spread[0] < 4.0);
  }
}
