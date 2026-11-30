// B9.2: the teaching session (plans/stage-b9-taught-gestures.md, sections 2.4, 2.6 and 3.1).
//
// Demonstrations are built from the synthetic stick figures of tests/support/synthetic_taught.hpp
// and synthetic_pose.hpp. Expected numbers come from the geometry of the figure or from
// arithmetic worked out in the comments, not from the code under test. Where random noise is
// used the checks are bounds, never exact counts.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using synthpose::Arm;
using synthpose::Body;
using synthpose::Noise;
using synthpose::Posture;
using synthpose::Rng;
using synthtaught::expected_features;
using synthtaught::wrap_deg;
namespace tt = tc::taught;

namespace
{

constexpr int kOwnerId = 1;
constexpr int kOtherId = 2;
constexpr double kAngleCheckDeg = 0.5; // what "the same angle" means in these tests
constexpr double kReachCheckSw = 0.01;

using PostureAt = std::function<Posture(double)>; // the posture t seconds into a demonstration
using Tweak = std::function<void(double, tc::PerceptionOutput&)>;

tt::Setup test_setup()
{
  tt::Setup s;
  s.pose_model = "synthetic";
  s.input_mirrored = false;
  s.frame_interval_s = 0.0;
  return s;
}

// A body of random size, position and mirroring, with the limbs of the standard figure (the limb
// lengths of random_body change the reach by up to 0.15 sw, which is not what clean figures are
// for)
Body varied_body(Rng& rng)
{
  Body b = synthpose::random_body(rng);
  b.upper_len = 0.8;
  b.fore_len = 0.7;
  return b;
}

tc::PerceptionOutput frame_with(const tc::Keypoints& owner_points, const tc::Keypoints* other_points)
{
  tc::PerceptionOutput out;
  out.owner_id = kOwnerId;
  out.owner_validity = tc::Validity::Fresh;
  out.keypoints.insert_or_assign(kOwnerId, owner_points);
  if (other_points != nullptr)
  {
    out.keypoints.insert_or_assign(kOtherId, *other_points);
  }
  return out;
}

// One demonstration of `seconds` at `fps`: start, one frame per tick, end. `t` is the clock of the
// test; it moves past the demonstration and one second of rest. `noise` empty means a clean
// figure. `other` is a second person in the frame, if any. `tweak` may change a frame's output.
void perform(tt::TeachSession& session, double& t, const PostureAt& posture_at, const Body& body,
             const std::optional<Noise>& noise, Rng& rng, double fps = 30.0, double seconds = 2.0,
             const PostureAt& other = {}, const Tweak& tweak = {})
{
  session.start_demonstration(t);
  for (int i = 0; static_cast<double>(i) / fps < seconds; ++i)
  {
    const double local = static_cast<double>(i) / fps;
    tc::Keypoints kp = synthpose::figure(body, posture_at(local));
    if (noise)
    {
      kp = synthpose::with_noise(kp, body.sw, *noise, rng);
    }
    std::optional<tc::Keypoints> other_kp;
    if (other)
    {
      other_kp = synthpose::figure(Body{}, other(local));
    }
    tc::PerceptionOutput out = frame_with(kp, other_kp ? &*other_kp : nullptr);
    if (tweak)
    {
      tweak(local, out);
    }
    session.add(t + local, out);
  }
  session.end_demonstration(t + seconds); // the capture window is `seconds` long
  t += seconds + 1.0;
}

PostureAt hold(const Posture& p)
{
  return [p](double) { return p; };
}

// `count` demonstrations of one posture, each by a body of its own
void teach_pose(tt::TeachSession& session, double& t, const Posture& pose, int count, Rng& rng,
                const std::optional<Noise>& noise, double fps = 30.0)
{
  for (int k = 0; k < count; ++k)
  {
    const Body body = varied_body(rng);
    perform(session, t, hold(pose), body, noise, rng, fps);
  }
}

bool any_contains(const std::vector<std::string>& lines, const std::string& text)
{
  return std::any_of(lines.begin(), lines.end(),
                     [&](const std::string& line) { return line.find(text) != std::string::npos; });
}

std::string joined(const std::vector<std::string>& lines)
{
  std::string all;
  for (const std::string& line : lines)
  {
    all += line + "\n";
  }
  return all;
}

// The angle features agree within 0.5 degrees (round the circle), the reach within 0.01 sw
bool close_to(const std::array<double, tt::kFeatureCount>& a, const std::array<double, tt::kFeatureCount>& b,
              double angle_deg = kAngleCheckDeg, double reach_sw = kReachCheckSw)
{
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    const double diff = tt::is_angle_feature(i) ? std::fabs(wrap_deg(a[i] - b[i])) : std::fabs(a[i] - b[i]);
    if (!(diff <= (tt::is_angle_feature(i) ? angle_deg : reach_sw)))
    {
      return false;
    }
  }
  return true;
}

std::string show(const std::array<double, tt::kFeatureCount>& x)
{
  std::ostringstream s;
  s << "[";
  for (size_t i = 0; i < x.size(); ++i)
  {
    s << (i ? ", " : "") << x[i];
  }
  s << "]";
  return s.str();
}

// A taught file holding the given gestures, as the store would hold them
tt::TaughtFile file_of(const std::vector<tt::TaughtGesture>& gestures)
{
  tt::TaughtFile f;
  f.gestures = gestures;
  return f;
}

// The tolerances of clean demonstrations: the floors
std::array<double, tt::kFeatureCount> floors()
{
  std::array<double, tt::kFeatureCount> f{};
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    f[i] = tt::is_angle_feature(i) ? tt::kAngleToleranceFloorDeg : tt::kReachToleranceFloorSw;
  }
  return f;
}

// "2026-12-02T14:03:11Z" for a time, in UTC; empty if the time cannot be broken down
std::string utc_text(std::time_t when)
{
  std::tm parts{};
#ifdef _WIN32
  if (gmtime_s(&parts, &when) != 0)
  {
    return {};
  }
#else
  if (gmtime_r(&when, &parts) == nullptr)
  {
    return {};
  }
#endif
  std::array<char, 32> text{};
  if (std::strftime(text.data(), text.size(), "%Y-%m-%dT%H:%M:%SZ", &parts) == 0)
  {
    return {};
  }
  return text.data();
}

// A file name under the temp directory that is removed afterwards
class ScratchFile
{
public:
  explicit ScratchFile(const std::string& leaf)
      : path_(std::filesystem::temp_directory_path() /
              ("tiercel_teach_" +
               std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" + leaf))
  {
  }
  ~ScratchFile()
  {
    std::error_code ec;
    std::filesystem::remove(path_, ec);
  }
  ScratchFile(const ScratchFile&) = delete;
  ScratchFile& operator=(const ScratchFile&) = delete;
  const std::filesystem::path& path() const { return path_; }
  std::string utf8() const
  {
    const std::u8string s = path_.u8string();
    return std::string(reinterpret_cast<const char*>(s.data()), s.size());
  }

private:
  std::filesystem::path path_;
};

} // namespace

// ── Clean demonstrations ──────────────────────────────────────────────────

TEST_CASE("clean demonstrations of each accepted test pose give the pose at the tolerance floors",
          "[taught][teach]")
{
  Rng rng(41);
  for (const auto& named : synthtaught::accepted_test_poses())
  {
    INFO(named.name);
    tt::TeachSession session(named.name, test_setup());
    double t = 0.0;
    teach_pose(session, t, named.posture, 5, rng, std::nullopt);

    const tt::TeachReport report = session.report();
    INFO("refusals: " << joined(report.refusals) << "warnings: " << joined(report.warnings));
    REQUIRE(report.ok);
    CHECK(report.refusals.empty());
    CHECK(report.warnings.empty());
    REQUIRE(report.gesture.has_value());
    const tt::TaughtGesture& g = *report.gesture;
    CHECK(g.name == named.name);
    CHECK(g.demonstrations.size() == 5U);

    const auto want = expected_features(named.posture);
    INFO("centre " << show(g.centre) << " want " << show(want));
    CHECK(close_to(g.centre, want));

    // No jitter and no spread: every tolerance is at its floor
    const auto at_floor = floors();
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      INFO("feature " << tt::kFeatureNames[i]);
      CHECK(g.tolerance[i] == Catch::Approx(at_floor[i]).margin(1e-6));
    }

    // Every demonstration agrees perfectly with the others
    REQUIRE(report.agreement.size() == 5U);
    for (double a : report.agreement)
    {
      CHECK(a == Catch::Approx(1.0));
    }
    // 2 s at 30 frames per second: 60 frames, all usable
    for (const tt::Demonstration& d : g.demonstrations)
    {
      CHECK(d.frames == 60);
      CHECK(close_to(d.median, want));
      for (size_t i = 0; i < tt::kFeatureCount; ++i)
      {
        CHECK(d.jitter[i] < 0.01);
      }
    }
  }
}

TEST_CASE("the four accepted test poses can be taught one after the other into the same file",
          "[taught][teach]")
{
  Rng rng(42);
  std::vector<tt::TaughtGesture> taught;
  for (const auto& named : synthtaught::accepted_test_poses())
  {
    INFO(named.name);
    tt::TeachSession session(named.name, test_setup(), file_of(taught));
    double t = 0.0;
    teach_pose(session, t, named.posture, 4, rng, std::nullopt);
    const tt::TeachReport report = session.report();
    INFO("refusals: " << joined(report.refusals));
    REQUIRE(report.ok);
    taught.push_back(*report.gesture);
  }
  CHECK(taught.size() == 4U);
}

TEST_CASE("clean demonstrations at 5 frames per second are accepted too", "[taught][teach]")
{
  Rng rng(43);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::wing_up_left(), 5, rng, std::nullopt, 5.0);
  const tt::TeachReport report = session.report();
  INFO("refusals: " << joined(report.refusals));
  REQUIRE(report.ok);
  // 2 s at 5 frames per second: 10 frames
  for (const tt::Demonstration& d : report.gesture->demonstrations)
  {
    CHECK(d.frames == 10);
  }
  // The frame interval of the setup is filled in from the frames when the caller gave none
  CHECK(report.gesture->setup.frame_interval_s == Catch::Approx(0.2).margin(1e-9));
}

TEST_CASE("the setup is kept and the report stamps the creation time in UTC", "[taught][teach]")
{
  Rng rng(44);
  tt::Setup setup;
  setup.pose_model = "mediapipe_pose";
  setup.input_mirrored = true;
  setup.frame_interval_s = 0.205;
  tt::TeachSession session("out_and_up", setup);
  double t = 0.0;
  teach_pose(session, t, synthtaught::out_and_up(), 3, rng, std::nullopt);
  const std::time_t before = std::time(nullptr);
  const tt::TeachReport report = session.report();
  const std::time_t after = std::time(nullptr);
  REQUIRE(report.ok);
  CHECK(report.gesture->setup.pose_model == "mediapipe_pose");
  CHECK(report.gesture->setup.input_mirrored);
  CHECK(report.gesture->setup.frame_interval_s == 0.205); // the caller's value is not overwritten

  // The time of the report, as the file wants it. The strings sort like the times, so a local time
  // that differs from UTC would fall outside the two UTC readings.
  const std::string& created = report.gesture->created_utc;
  INFO("created_utc '" << created << "'");
  REQUIRE(created.size() == 20U);
  CHECK(created.back() == 'Z');
  CHECK(created >= utc_text(before));
  CHECK(created <= utc_text(after));
}

TEST_CASE("every gesture a session reports as ok can be saved and loaded", "[taught][teach][store]")
{
  Rng rng(441);
  std::vector<tt::TaughtGesture> taught;
  for (const auto& named : synthtaught::accepted_test_poses())
  {
    INFO(named.name);
    tt::TeachSession session(named.name, test_setup(), file_of(taught));
    double t = 0.0;
    teach_pose(session, t, named.posture, 4, rng, std::nullopt);
    const tt::TeachReport report = session.report();
    INFO("refusals: " << joined(report.refusals));
    REQUIRE(report.ok);
    taught.push_back(*report.gesture);
  }
  REQUIRE(taught.size() == 4U);

  const ScratchFile file("save_load.json");
  REQUIRE_NOTHROW(tt::save_taught_file(file.utf8(), file_of(taught), true));
  const tt::TaughtFile back = tt::load_taught_file(file.utf8(), test_setup());
  REQUIRE(back.gestures.size() == taught.size());
  for (size_t k = 0; k < taught.size(); ++k)
  {
    CHECK(back.gestures[k].name == taught[k].name);
    CHECK(back.gestures[k].created_utc == taught[k].created_utc);
    CHECK(back.gestures[k].setup.frame_interval_s == taught[k].setup.frame_interval_s);
  }
}

TEST_CASE("a setup that the file would refuse makes the report refuse, not say ok", "[taught][teach][store]")
{
  struct Bad
  {
    const char* label;
    std::string pose_model;
    double frame_interval_s;
  };
  const double infinity = std::numeric_limits<double>::infinity();
  const std::vector<Bad> bad = {{"no pose model", "", 0.0},
                                {"a control character in the pose model", "model\nname", 0.0},
                                {"a pose model of 65 characters", std::string(65, 'm'), 0.0},
                                {"an infinite frame interval", "synthetic", infinity},
                                {"a frame interval of 11 seconds", "synthetic", 11.0}};
  Rng rng(442);
  for (const Bad& b : bad)
  {
    INFO(b.label);
    tt::Setup setup = test_setup();
    setup.pose_model = b.pose_model;
    setup.frame_interval_s = b.frame_interval_s;
    tt::TeachSession session("wing_up_left", setup);
    double t = 0.0;
    teach_pose(session, t, synthtaught::wing_up_left(), 3, rng, std::nullopt);
    const tt::TeachReport report = session.report();
    INFO("refusals: " << joined(report.refusals));
    CHECK_FALSE(report.ok);
    CHECK_FALSE(report.gesture.has_value());
    CHECK(any_contains(report.refusals, "cannot be saved"));
  }
}

TEST_CASE("a frame interval that is not a usable number is replaced by the measured one", "[taught][teach]")
{
  Rng rng(443);
  for (const double given : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()})
  {
    tt::Setup setup = test_setup();
    setup.frame_interval_s = given;
    tt::TeachSession session("wing_up_left", setup);
    double t = 0.0;
    teach_pose(session, t, synthtaught::wing_up_left(), 3, rng, std::nullopt);
    const tt::TeachReport report = session.report();
    INFO("given " << given);
    REQUIRE(report.ok);
    CHECK(report.gesture->setup.frame_interval_s == Catch::Approx(1.0 / 30.0).margin(1e-9));
  }
}

TEST_CASE("a reach the file cannot hold makes the report refuse", "[taught][teach][store]")
{
  Rng rng(444);
  // Arms of 3 + 3 shoulder widths held straight out: the wrists are 6 shoulder widths from the
  // shoulders, and the file accepts at most 5. The angles are those of an accepted pose.
  Body giant = varied_body(rng);
  giant.upper_len = 3.0;
  giant.fore_len = 3.0;
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  for (int k = 0; k < 3; ++k)
  {
    perform(session, t, hold(synthtaught::wing_up_left()), giant, std::nullopt, rng);
  }
  REQUIRE(session.kept_demonstrations() == 3);
  const tt::TeachReport report = session.report();
  INFO("refusals: " << joined(report.refusals));
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture.has_value());
  CHECK(any_contains(report.refusals, "cannot be saved"));
  CHECK(any_contains(report.refusals, "shoulder widths"));
}

// ── Noisy demonstrations ──────────────────────────────────────────────────

TEST_CASE("noisy demonstrations give a template near the pose and tolerances between floor and cap",
          "[taught][teach]")
{
  Rng rng(51);
  // The pose that stays clear of every separation check even at the larger tolerances that
  // noise gives
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::wing_up_left(), 5, rng, Noise{});
  const tt::TeachReport report = session.report();
  INFO("refusals: " << joined(report.refusals) << "warnings: " << joined(report.warnings));
  REQUIRE(report.ok);
  const tt::TaughtGesture& g = *report.gesture;
  const auto want = expected_features(synthtaught::wing_up_left());
  INFO("centre " << show(g.centre) << " want " << show(want));
  // The template is within a few degrees and a tenth of a shoulder width of the clean pose (the
  // median of 5 medians of about 50 noisy frames each)
  CHECK(close_to(g.centre, want, 3.0, 0.1));
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    INFO("feature " << tt::kFeatureNames[i] << " tolerance " << g.tolerance[i]);
    const double floor = tt::is_angle_feature(i) ? tt::kAngleToleranceFloorDeg : tt::kReachToleranceFloorSw;
    const double cap = tt::is_angle_feature(i) ? tt::kAngleToleranceCapDeg : tt::kReachToleranceCapSw;
    CHECK(g.tolerance[i] >= floor - 1e-9);
    CHECK(g.tolerance[i] <= cap + 1e-9);
  }
  // The jitter of a demonstration is the jitter of the figure: 5 to 6 degrees on the angles
  // (measured in B9.1), and 0.10 to 0.16 sw on the reach. Bounds, not exact numbers.
  for (const tt::Demonstration& d : g.demonstrations)
  {
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      INFO("feature " << tt::kFeatureNames[i] << " jitter " << d.jitter[i]);
      CHECK(d.jitter[i] > 0.0);
      CHECK(d.jitter[i] < (tt::is_angle_feature(i) ? 10.0 : 0.2));
    }
  }
  // Frames lost to dropped points are not counted: about three quarters of 60 are usable
  for (const tt::Demonstration& d : g.demonstrations)
  {
    CHECK(d.frames >= 30);
    CHECK(d.frames <= 60);
  }
  for (double a : report.agreement)
  {
    CHECK(a >= 0.8);
  }
}

TEST_CASE("an arm near 180 degrees whose noise crosses the seam is handled as a circle", "[taught][teach]")
{
  // 178 degrees with 5 degrees of noise: about a third of the frames read -180 to -170. A plain
  // median would land anywhere between the two groups, and its jitter would be huge.
  Rng rng(52);
  const Posture pose{Arm{178.0, 178.0}, Arm{6.0, 8.0}};
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  teach_pose(session, t, pose, 5, rng, Noise{});
  const tt::TeachReport report = session.report();
  INFO("refusals: " << joined(report.refusals));
  REQUIRE(report.ok);
  const tt::TaughtGesture& g = *report.gesture;
  CHECK(std::fabs(wrap_deg(g.centre[0] - 178.0)) < 3.0);
  CHECK(std::fabs(wrap_deg(g.centre[1] - 178.0)) < 3.0);
  CHECK(g.centre[0] > -180.0);
  CHECK(g.centre[0] <= 180.0);
  // The tolerance is that of the jitter, not of the seam
  CHECK(g.tolerance[0] < 25.0);
  CHECK(g.tolerance[1] < 25.0);
}

TEST_CASE("the same frames give the same report", "[taught][teach]")
{
  const auto run = []()
  {
    Rng rng(53);
    tt::TeachSession session("wing_up_left", test_setup());
    double t = 0.0;
    teach_pose(session, t, synthtaught::wing_up_left(), 5, rng, Noise{});
    return session.report();
  };
  const tt::TeachReport a = run();
  const tt::TeachReport b = run();
  REQUIRE(a.ok == b.ok);
  REQUIRE(a.gesture.has_value());
  REQUIRE(b.gesture.has_value());
  CHECK(a.gesture->centre == b.gesture->centre);
  CHECK(a.gesture->tolerance == b.gesture->tolerance);
  CHECK(a.agreement == b.agreement);
  CHECK(a.refusals == b.refusals);
  CHECK(a.warnings == b.warnings);
  REQUIRE(a.gesture->demonstrations.size() == b.gesture->demonstrations.size());
  for (size_t j = 0; j < a.gesture->demonstrations.size(); ++j)
  {
    CHECK(a.gesture->demonstrations[j].frames == b.gesture->demonstrations[j].frames);
    CHECK(a.gesture->demonstrations[j].median == b.gesture->demonstrations[j].median);
    CHECK(a.gesture->demonstrations[j].jitter == b.gesture->demonstrations[j].jitter);
  }
  // Asking twice is the same as asking once
  Rng rng(53);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::wing_up_left(), 5, rng, Noise{});
  const tt::TeachReport first = session.report();
  const tt::TeachReport second = session.report();
  CHECK(first.gesture->centre == second.gesture->centre);
  CHECK(first.agreement == second.agreement);
}

TEST_CASE("most noisy synthetic sessions are accepted at 30 and at 5 frames per second", "[taught][teach]")
{
  // The rate was measured with the hidden test "[measure]" below; the bound leaves room for the
  // random numbers of other seeds
  for (const double fps : {30.0, 5.0})
  {
    int accepted = 0;
    constexpr int kSessions = 30;
    for (int s = 0; s < kSessions; ++s)
    {
      Rng rng(1000 + static_cast<uint64_t>(s));
      tt::TeachSession session("wing_up_left", test_setup());
      double t = 0.0;
      teach_pose(session, t, synthtaught::wing_up_left(), 5, rng, Noise{}, fps);
      if (session.report().ok)
      {
        ++accepted;
      }
    }
    INFO("fps " << fps << " accepted " << accepted << " of " << kSessions);
    CHECK(accepted >= kSessions * 8 / 10);
  }
}

// ── Refusals: a demonstration that cannot be used ─────────────────────────

TEST_CASE("a demonstration with too few usable frames is not used, and says why", "[taught][teach]")
{
  Rng rng(61);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // A left wrist the model cannot find on two frames out of three: 20 usable frames of 60, below
  // the half of the expected 60 that is needed
  const Tweak lose_wrist = [](double local, tc::PerceptionOutput& out)
  {
    const long frame = std::lround(local * 30.0);
    if (frame % 3 != 0)
    {
      out.keypoints.at(kOwnerId).points[synthpose::LWrist].z = 0.0f;
    }
  };
  const Body body = varied_body(rng);
  perform(session, t, hold(synthtaught::wing_up_left()), body, std::nullopt, rng, 30.0, 2.0, {}, lose_wrist);
  CHECK(session.kept_demonstrations() == 0);
  const std::string problem = session.last_demonstration_problem();
  INFO(problem);
  CHECK_FALSE(problem.empty());
  CHECK_THAT(problem, ContainsSubstring("20 of about 60 frames"));
  CHECK_THAT(problem, ContainsSubstring("at least 30"));

  // Four good demonstrations do not make up for it: it was dropped, and three are enough
  teach_pose(session, t, synthtaught::wing_up_left(), 3, rng, std::nullopt);
  CHECK(session.kept_demonstrations() == 3);
  CHECK(session.last_demonstration_problem().empty());
  const tt::TeachReport report = session.report();
  REQUIRE(report.ok);
  CHECK(report.agreement.size() == 3U);
  // The dropped one is reported as a warning
  INFO(joined(report.warnings));
  CHECK(any_contains(report.warnings, "Demonstration 1 was not used"));
  CHECK(any_contains(report.warnings, "20 of about 60 frames"));
}

TEST_CASE("a demonstration with only a handful of frames is not used, whatever the expected count",
          "[taught][teach]")
{
  Rng rng(62);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // Two frames only: fewer than the three that any demonstration needs
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 0.05);
  CHECK(session.kept_demonstrations() == 0);
  CHECK_THAT(session.last_demonstration_problem(), ContainsSubstring("frames"));
}

TEST_CASE("a few frames at the end of a long capture window are not a whole demonstration", "[taught][teach]")
{
  Rng rng(621);
  tt::TeachSession session("wing_up_left", test_setup());
  const tc::PerceptionOutput frame =
      frame_with(synthpose::figure(varied_body(rng), synthtaught::wing_up_left()), nullptr);
  // The window is 2 s at 30 frames per second: 60 frames are expected. Three frames within 0.07 s
  // at the very end are all that arrived (a camera that stalled, or a pose model that started late).
  session.start_demonstration(0.0);
  session.add(2.0 - 2.0 / 30.0, frame);
  session.add(2.0 - 1.0 / 30.0, frame);
  session.add(2.0, frame);
  session.end_demonstration(2.0);
  CHECK(session.kept_demonstrations() == 0);
  const std::string problem = session.last_demonstration_problem();
  INFO(problem);
  CHECK_THAT(problem, ContainsSubstring("only 3 of about 60 frames"));
  CHECK_THAT(problem, ContainsSubstring("at least 30"));
}

TEST_CASE("the end of a demonstration must be a time after its start", "[taught][teach]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  session.start_demonstration(5.0);
  CHECK_THROWS_AS(session.end_demonstration(std::nan("")), std::invalid_argument);
  CHECK_THROWS_AS(session.end_demonstration(std::numeric_limits<double>::infinity()), std::invalid_argument);
  CHECK_THROWS_AS(session.end_demonstration(-std::numeric_limits<double>::infinity()), std::invalid_argument);
  CHECK_THROWS_AS(session.end_demonstration(5.0), std::invalid_argument);
  CHECK_THROWS_AS(session.end_demonstration(4.0), std::invalid_argument);
  // The demonstration is still running after each refusal, and can be ended properly
  CHECK_THROWS_AS(session.start_demonstration(6.0), std::logic_error);
  CHECK_NOTHROW(session.end_demonstration(7.0));
  CHECK(session.kept_demonstrations() == 0);
  CHECK_FALSE(session.last_demonstration_problem().empty());
}

TEST_CASE("fewer than three kept demonstrations refuse the gesture and give the reasons", "[taught][teach]")
{
  Rng rng(63);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::wing_up_left(), 2, rng, std::nullopt);
  const Tweak lose_wrist = [](double, tc::PerceptionOutput& out)
  { out.keypoints.at(kOwnerId).points[synthpose::LWrist].z = 0.0f; };
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0, {},
          lose_wrist);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture.has_value());
  INFO(joined(report.refusals));
  CHECK(any_contains(report.refusals, "at least 3"));
  CHECK(any_contains(report.refusals, "2 usable"));
  CHECK(any_contains(report.refusals, "Demonstration 3 was not used"));
}

TEST_CASE("a session with no demonstrations is refused", "[taught][teach]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture.has_value());
  CHECK(any_contains(report.refusals, "at least 3"));
  CHECK(report.agreement.empty());
  CHECK(session.kept_demonstrations() == 0);
  CHECK(session.last_demonstration_problem().empty());
}

TEST_CASE("moving during the hold makes the demonstration unusable and names the arm", "[taught][teach]")
{
  Rng rng(64);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // The right upper arm drifts from 6 to 40 degrees over the 2 s: its values spread evenly over
  // 34 degrees, so the median distance from their median is 8.5 and the robust jitter 1.4826 *
  // 8.5 = 12.6, above the 10 degrees (a third of the 30 degree cap) that is allowed
  const PostureAt drift = [](double local)
  { return Posture{Arm{175.0, 175.0}, Arm{6.0 + 34.0 * local / 2.0, 8.0}}; };
  perform(session, t, drift, varied_body(rng), std::nullopt, rng);
  CHECK(session.kept_demonstrations() == 0);
  const std::string problem = session.last_demonstration_problem();
  INFO(problem);
  CHECK_THAT(problem, ContainsSubstring("moved"));
  CHECK_THAT(problem, ContainsSubstring("right upper arm"));
  CHECK_THAT(problem, ContainsSubstring("degrees"));

  // And the report carries it
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK(any_contains(report.refusals, "Demonstration 1 was not used"));
  CHECK(any_contains(report.refusals, "right upper arm"));
}

TEST_CASE("a small movement during the hold is allowed", "[taught][teach]")
{
  Rng rng(65);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // 12 degrees of drift: robust jitter 1.4826 * 3 = 4.4, well under the 10 that is allowed
  const PostureAt drift = [](double local)
  { return Posture{Arm{175.0, 175.0}, Arm{6.0 + 12.0 * local / 2.0, 8.0}}; };
  perform(session, t, drift, varied_body(rng), std::nullopt, rng);
  CHECK(session.kept_demonstrations() == 1);
  CHECK(session.last_demonstration_problem().empty());
}

TEST_CASE("demonstrations that disagree refuse the gesture, naming the feature and the degrees",
          "[taught][teach]")
{
  Rng rng(66);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // The left forearm is held at 175, 175, 175, 150 and 150: the median 175, the largest spread
  // 25 degrees, so 1.5 * 25 = 37.5 is over the 30 degree cap
  for (const double fore : {175.0, 175.0, 175.0, 150.0, 150.0})
  {
    perform(session, t, hold(Posture{Arm{175.0, fore}, Arm{6.0, 8.0}}), varied_body(rng), std::nullopt, rng);
  }
  CHECK(session.kept_demonstrations() == 5);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture.has_value());
  INFO(joined(report.refusals));
  CHECK(any_contains(report.refusals, "left forearm varied by 25 degrees between demonstrations"));
}

TEST_CASE("demonstrations that disagree a little only widen the tolerance", "[taught][teach]")
{
  Rng rng(67);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // The right upper arm at 6, 6, 6, 16 and 16: median 6, spread 10, so 1.5 * 10 = 15 degrees of
  // tolerance, above the floor of 12
  for (const double upper : {6.0, 6.0, 6.0, 16.0, 16.0})
  {
    perform(session, t, hold(Posture{Arm{175.0, 175.0}, Arm{upper, 8.0}}), varied_body(rng), std::nullopt,
            rng);
  }
  const tt::TeachReport report = session.report();
  INFO(joined(report.refusals));
  REQUIRE(report.ok);
  CHECK(report.gesture->tolerance[2] == Catch::Approx(15.0).margin(0.1));
  CHECK(report.gesture->centre[2] == Catch::Approx(6.0).margin(kAngleCheckDeg));
}

TEST_CASE("one demonstration far from the others is caught by the leave-one-out agreement", "[taught][teach]")
{
  Rng rng(68);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // Four demonstrations of the pose and one with the right upper arm 17 degrees off. With all
  // five, the spread is 17 and the tolerance 1.5 * 17 = 25.5 (inside the cap), so the odd one
  // looks fine. Held out, it is judged against the other four alone, at the floor of 12 degrees,
  // and none of its frames match.
  teach_pose(session, t, synthtaught::wing_up_left(), 4, rng, std::nullopt);
  perform(session, t, hold(Posture{Arm{175.0, 175.0}, Arm{23.0, 8.0}}), varied_body(rng), std::nullopt, rng);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture.has_value());
  REQUIRE(report.agreement.size() == 5U);
  for (size_t j = 0; j < 4; ++j)
  {
    CHECK(report.agreement[j] == Catch::Approx(1.0));
  }
  CHECK(report.agreement[4] == Catch::Approx(0.0).margin(1e-9));
  INFO(joined(report.refusals));
  CHECK(any_contains(report.refusals, "Demonstration 5 agrees with the others on only 0%"));
}

TEST_CASE("partial agreement between demonstrations gives a warning, not a refusal", "[taught][teach]")
{
  Rng rng(69);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::wing_up_left(), 4, rng, std::nullopt);
  // The right upper arm drifts from 6 to 24 degrees: held out, the frames within 12 degrees of the
  // others are those of the first 12 of the 18 degrees, two thirds of them. The drift is small
  // enough (robust jitter 1.4826 * 4.5 = 6.7) to be allowed.
  const PostureAt drift = [](double local)
  { return Posture{Arm{175.0, 175.0}, Arm{6.0 + 18.0 * local / 2.0, 8.0}}; };
  perform(session, t, drift, varied_body(rng), std::nullopt, rng);
  const tt::TeachReport report = session.report();
  INFO(joined(report.refusals) << joined(report.warnings));
  REQUIRE(report.ok);
  REQUIRE(report.agreement.size() == 5U);
  CHECK(report.agreement[4] >= tt::kAgreementRefuseBelow);
  CHECK(report.agreement[4] < tt::kAgreementWarnBelow);
  CHECK(any_contains(report.warnings, "Demonstration 5 agrees with the others on only"));
}

// ── Refusals: a pose that cannot be taught ────────────────────────────────

TEST_CASE("a Y with both arms at 135 degrees is refused because it reads as recall", "[taught][teach]")
{
  Rng rng(71);
  tt::TeachSession session("big_y", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::y_pose(), 5, rng, std::nullopt);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture.has_value());
  INFO(joined(report.refusals));
  CHECK(any_contains(report.refusals, "recall"));
  CHECK(any_contains(report.refusals, "fixed gesture"));
}

TEST_CASE("a cactus with the forearms up is refused because it reads as recall", "[taught][teach]")
{
  Rng rng(72);
  tt::TeachSession session("cactus_arms", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::cactus(), 5, rng, std::nullopt);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  INFO(joined(report.refusals));
  CHECK(any_contains(report.refusals, "recall"));
}

TEST_CASE("standing with the arms down is refused", "[taught][teach]")
{
  Rng rng(73);
  tt::TeachSession session("standing", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::arms_at_rest(), 5, rng, std::nullopt);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture.has_value());
  INFO(joined(report.refusals));
  CHECK(any_contains(report.refusals, "arms at rest"));
}

TEST_CASE("both hands on the hips is only a warning", "[taught][teach]")
{
  Rng rng(74);
  tt::TeachSession session("hands_hips", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::hands_on_hips(), 5, rng, std::nullopt);
  const tt::TeachReport report = session.report();
  INFO(joined(report.refusals) << joined(report.warnings));
  // It may be refused by something else (a fixed gesture), but never for the hips
  CHECK_FALSE(any_contains(report.refusals, "hands on the hips"));
  CHECK(any_contains(report.warnings, "hands on the hips"));
}

TEST_CASE("a pose 10 degrees from an existing gesture is refused, naming it", "[taught][teach]")
{
  Rng rng(75);
  const tt::TaughtGesture existing = synthtaught::gesture_for("fore_cross", synthtaught::fore_cross());
  tt::TeachSession session("fore_cross_two", test_setup(), file_of({existing}));
  double t = 0.0;
  teach_pose(session, t, synthtaught::shifted(synthtaught::fore_cross(), 10.0), 5, rng, std::nullopt);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  INFO(joined(report.refusals));
  CHECK(any_contains(report.refusals, "too close to the taught gesture 'fore_cross'"));
}

TEST_CASE("a pose far from every existing gesture is accepted beside them", "[taught][teach]")
{
  Rng rng(76);
  const tt::TaughtGesture a = synthtaught::gesture_for("wing_up_left", synthtaught::wing_up_left());
  const tt::TaughtGesture b = synthtaught::gesture_for("out_and_up", synthtaught::out_and_up());
  tt::TeachSession session("fore_cross", test_setup(), file_of({a, b}));
  double t = 0.0;
  teach_pose(session, t, synthtaught::fore_cross(), 5, rng, std::nullopt);
  const tt::TeachReport report = session.report();
  INFO(joined(report.refusals));
  CHECK(report.ok);
}

// ── Who is taught ─────────────────────────────────────────────────────────

TEST_CASE("losing the owner during a demonstration discards it, and a repeat is accepted", "[taught][teach]")
{
  Rng rng(81);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  teach_pose(session, t, synthtaught::wing_up_left(), 2, rng, std::nullopt);

  // The owner lock is gone for 0.2 s in the middle
  const Tweak lose_owner = [](double local, tc::PerceptionOutput& out)
  {
    if (local >= 0.9 && local < 1.1)
    {
      out.owner_id.reset();
      out.owner_validity = tc::Validity::Unavailable;
    }
  };
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0, {},
          lose_owner);
  CHECK(session.kept_demonstrations() == 2);
  CHECK_THAT(session.last_demonstration_problem(), ContainsSubstring("lost"));

  // The repeat, and one more, bring it to three kept
  teach_pose(session, t, synthtaught::wing_up_left(), 1, rng, std::nullopt);
  CHECK(session.kept_demonstrations() == 3);
  CHECK(session.last_demonstration_problem().empty());
  const tt::TeachReport report = session.report();
  REQUIRE(report.ok);
  CHECK(any_contains(report.warnings, "Demonstration 3 was not used"));
  CHECK(report.agreement.size() == 3U);
}

TEST_CASE("an owner who is not fresh, or a different owner track, discards the demonstration",
          "[taught][teach]")
{
  Rng rng(82);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;

  const Tweak stale = [](double local, tc::PerceptionOutput& out)
  {
    if (local >= 1.0 && local < 1.05)
    {
      out.owner_validity = tc::Validity::Stale;
    }
  };
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0, {},
          stale);
  CHECK(session.kept_demonstrations() == 0);
  CHECK_THAT(session.last_demonstration_problem(), ContainsSubstring("lost"));

  // The owner moves to another track id half way: the track that was the owner is no longer
  const Tweak other_track = [](double local, tc::PerceptionOutput& out)
  {
    if (local >= 1.0)
    {
      const tc::Keypoints kp = out.keypoints.at(kOwnerId);
      out.keypoints.clear();
      out.keypoints.insert_or_assign(7, kp);
      out.owner_id = 7;
    }
  };
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0, {},
          other_track);
  CHECK(session.kept_demonstrations() == 0);
  CHECK_THAT(session.last_demonstration_problem(), ContainsSubstring("lost"));
}

TEST_CASE("a bystander in the frame contributes nothing", "[taught][teach]")
{
  Rng rng(83);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // The owner holds wing_up_left; a second person next to them does a Y the whole time
  for (int k = 0; k < 5; ++k)
  {
    perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0,
            hold(synthtaught::y_pose()));
  }
  const tt::TeachReport report = session.report();
  INFO(joined(report.refusals));
  REQUIRE(report.ok);
  CHECK(close_to(report.gesture->centre, expected_features(synthtaught::wing_up_left())));
  for (const tt::Demonstration& d : report.gesture->demonstrations)
  {
    CHECK(d.frames == 60);
  }
}

TEST_CASE("frames with no keypoints for the owner give nothing, even when someone else is perfect",
          "[taught][teach]")
{
  Rng rng(84);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // The owner is locked but the pose model only found the bystander
  const Tweak owner_missing = [](double, tc::PerceptionOutput& out) { out.keypoints.erase(kOwnerId); };
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0,
          hold(synthtaught::wing_up_left()), owner_missing);
  CHECK(session.kept_demonstrations() == 0);
  CHECK_THAT(session.last_demonstration_problem(), ContainsSubstring("frames"));
}

TEST_CASE("keypoints that are not fresh do not count as frames", "[taught][teach]")
{
  Rng rng(85);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  // Two frames in three have Stale keypoints: 20 usable of 60, clearly under the half needed
  const Tweak stale_two_in_three = [](double local, tc::PerceptionOutput& out)
  {
    if (std::lround(local * 30.0) % 3 != 0)
    {
      out.keypoints.at(kOwnerId).validity = tc::Validity::Stale;
    }
  };
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0, {},
          stale_two_in_three);
  CHECK(session.kept_demonstrations() == 0);
  CHECK_THAT(session.last_demonstration_problem(), ContainsSubstring("20 of about 60 frames"));
}

// ── Driving the session ───────────────────────────────────────────────────

TEST_CASE("frames outside a demonstration, before its start or going back in time are ignored",
          "[taught][teach]")
{
  Rng rng(91);
  tt::TeachSession session("wing_up_left", test_setup());
  const Body body = varied_body(rng);
  const tc::PerceptionOutput frame =
      frame_with(synthpose::figure(body, synthtaught::wing_up_left()), nullptr);

  // The prepare phase: frames arrive but no demonstration is running
  for (int i = 0; i < 90; ++i)
  {
    session.add(static_cast<double>(i) / 30.0, frame);
  }
  session.start_demonstration(10.0);
  // A frame from before the start, then 60 frames, with an old time and a repeated time among them
  session.add(9.9, frame);
  for (int i = 0; i < 60; ++i)
  {
    session.add(10.0 + static_cast<double>(i) / 30.0, frame);
    if (i == 30)
    {
      session.add(10.0 + 5.0 / 30.0, frame);  // goes back in time
      session.add(10.0 + 30.0 / 30.0, frame); // the same time again
    }
  }
  session.end_demonstration(12.0); // the window was 2 s: the 60 frames are all that were expected
  CHECK(session.kept_demonstrations() == 1);
  double later = 100.0;
  teach_pose(session, later, synthtaught::wing_up_left(), 2, rng, std::nullopt);
  const tt::TeachReport report = session.report();
  REQUIRE(report.ok);
  CHECK(report.gesture->demonstrations[0].frames == 60);
}

TEST_CASE("misuse of the session fails loudly and plainly", "[taught][teach]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  CHECK_THROWS_AS(session.end_demonstration(1.0), std::logic_error);
  session.start_demonstration(0.0);
  CHECK_THROWS_AS(session.start_demonstration(1.0), std::logic_error);
  CHECK_THROWS_AS(session.discard_last(), std::logic_error);
  CHECK_NOTHROW(session.end_demonstration(1.0));
  CHECK_THROWS_AS(session.start_demonstration(std::nan("")), std::invalid_argument);

  // A demonstration still being recorded makes the report not ok
  session.start_demonstration(5.0);
  const tt::TeachReport during = session.report();
  CHECK_FALSE(during.ok);
  CHECK(any_contains(during.refusals, "still being recorded"));
}

TEST_CASE("the name is checked at once", "[taught][teach]")
{
  for (const char* bad :
       {"", "a", "Wing", "1wing", "wing up", "wing-up", "wing.up", "recall", "confirm", "point_left",
        "point_right", "taught", "unknown", "this_name_is_far_too_long_for_the_file_x"})
  {
    INFO(bad);
    CHECK_THROWS_AS(tt::TeachSession(bad, test_setup()), std::invalid_argument);
  }
  CHECK_NOTHROW(tt::TeachSession("ab", test_setup()));
  CHECK_NOTHROW(tt::TeachSession("wing_up_left_2", test_setup()));
  CHECK_NOTHROW(tt::TeachSession("abcdefghijklmnopqrstuvwxyz012345", test_setup())); // 32 characters

  // The name of a gesture already in the file, and a file that is full
  const tt::TaughtGesture existing = synthtaught::gesture_for("wing_up_left", synthtaught::wing_up_left());
  CHECK_THROWS_WITH(tt::TeachSession("wing_up_left", test_setup(), file_of({existing})),
                    ContainsSubstring("already taught"));
  tt::TaughtFile full;
  for (size_t i = 0; i < tt::kMaxGestures; ++i)
  {
    tt::TaughtGesture g = existing;
    g.name = "gesture_" + std::to_string(i);
    full.gestures.push_back(g);
  }
  CHECK_THROWS_WITH(tt::TeachSession("one_more", test_setup(), full), ContainsSubstring("8 gestures"));
}

TEST_CASE("a refused name is not repeated back at length or with control characters", "[taught][teach]")
{
  const std::string hostile = std::string("bad\nname\x1b[31m\x01") + std::string(5000, 'z');
  std::string message;
  try
  {
    tt::TeachSession session(hostile, test_setup());
  }
  catch (const std::invalid_argument& e)
  {
    message = e.what();
  }
  INFO(message.substr(0, 300));
  REQUIRE_FALSE(message.empty());
  CHECK(message.size() < 300U);
  CHECK(std::all_of(message.begin(), message.end(), [](char c) { return c >= 0x20 && c <= 0x7e; }));
  CHECK_THAT(message, ContainsSubstring("'bad?name?[31m?zzz"));
  CHECK_THAT(message, ContainsSubstring("is not allowed"));
}

TEST_CASE("discard_last drops the last finished demonstration, kept or not", "[taught][teach]")
{
  Rng rng(92);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  CHECK_NOTHROW(session.discard_last()); // nothing to drop: nothing happens
  teach_pose(session, t, synthtaught::wing_up_left(), 4, rng, std::nullopt);
  CHECK(session.kept_demonstrations() == 4);

  // A demonstration of something else, then dropped: the report is as without it
  perform(session, t, hold(synthtaught::out_and_up()), varied_body(rng), std::nullopt, rng);
  CHECK(session.kept_demonstrations() == 5);
  CHECK_FALSE(session.report().ok);
  session.discard_last();
  CHECK(session.kept_demonstrations() == 4);
  const tt::TeachReport report = session.report();
  REQUIRE(report.ok);
  CHECK(report.gesture->demonstrations.size() == 4U);
  CHECK(close_to(report.gesture->centre, expected_features(synthtaught::wing_up_left())));

  // A demonstration that was not used is dropped without touching the kept ones
  const Tweak lose_wrist = [](double, tc::PerceptionOutput& out)
  { out.keypoints.at(kOwnerId).points[synthpose::LWrist].z = 0.0f; };
  perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 30.0, 2.0, {},
          lose_wrist);
  CHECK(session.kept_demonstrations() == 4);
  CHECK(any_contains(session.report().warnings, "was not used"));
  session.discard_last();
  CHECK(session.kept_demonstrations() == 4);
  CHECK(session.report().warnings.empty());
}

TEST_CASE("at most 20 demonstrations are kept", "[taught][teach]")
{
  Rng rng(93);
  tt::TeachSession session("wing_up_left", test_setup());
  double t = 0.0;
  for (int k = 0; k < tt::kMaxDemonstrations; ++k)
  {
    perform(session, t, hold(synthtaught::wing_up_left()), varied_body(rng), std::nullopt, rng, 5.0, 1.0);
  }
  CHECK(session.kept_demonstrations() == tt::kMaxDemonstrations);
  CHECK_THROWS_AS(session.start_demonstration(t), std::logic_error);
  CHECK(session.report().ok);
}

// ── Measurement (hidden: run with "[measure]") ────────────────────────────

TEST_CASE("measure: how often noisy synthetic sessions are accepted, and the tolerances they give",
          "[.][measure][taught][teach]")
{
  const double fps_list[] = {30.0, 5.0};
  for (const auto& named : synthtaught::accepted_test_poses())
  {
    for (const double fps : fps_list)
    {
      constexpr int kSessions = 100;
      int accepted = 0;
      int dropped_demos = 0;
      std::array<double, tt::kFeatureCount> tol_sum{};
      std::array<double, tt::kFeatureCount> tol_max{};
      std::vector<std::string> reasons;
      for (int s = 0; s < kSessions; ++s)
      {
        Rng rng(5000 + static_cast<uint64_t>(s));
        tt::TeachSession session(named.name, test_setup());
        double t = 0.0;
        teach_pose(session, t, named.posture, 5, rng, Noise{}, fps);
        dropped_demos += 5 - session.kept_demonstrations();
        const tt::TeachReport r = session.report();
        for (const std::string& line : r.refusals)
        {
          reasons.push_back(line);
        }
        for (const std::string& line : r.warnings)
        {
          reasons.push_back(line);
        }
        if (r.ok)
        {
          ++accepted;
          for (size_t i = 0; i < tt::kFeatureCount; ++i)
          {
            tol_sum[i] += r.gesture->tolerance[i];
            tol_max[i] = std::max(tol_max[i], r.gesture->tolerance[i]);
          }
        }
      }
      std::cerr << named.name << " at " << fps << " fps: accepted " << accepted << " of " << kSessions
                << ", demonstrations not used " << dropped_demos << " of " << 5 * kSessions << "\n";
      if (accepted > 0)
      {
        std::cerr << "  mean tolerance:";
        for (size_t i = 0; i < tt::kFeatureCount; ++i)
        {
          std::cerr << " " << tol_sum[i] / accepted;
        }
        std::cerr << "\n  max tolerance: ";
        for (size_t i = 0; i < tt::kFeatureCount; ++i)
        {
          std::cerr << " " << tol_max[i];
        }
        std::cerr << "\n";
      }
      // What the reports said, by kind
      int moved = 0;
      int too_few = 0;
      int disagree = 0;
      int fixed_overlap = 0;
      int rest_overlap = 0;
      for (const std::string& r : reasons)
      {
        moved += r.find("moved during the hold") != std::string::npos ? 1 : 0;
        too_few += r.find("frames showed") != std::string::npos ? 1 : 0;
        disagree += r.find("agrees with the others") != std::string::npos ? 1 : 0;
        fixed_overlap += r.find("fixed gesture") != std::string::npos ? 1 : 0;
        rest_overlap += r.find("arms at rest") != std::string::npos ? 1 : 0;
      }
      std::cerr << "  lines: moved " << moved << ", too few frames " << too_few << ", disagreement "
                << disagree << ", fixed-gesture overlap " << fixed_overlap << ", arms at rest "
                << rest_overlap << "\n";
    }
  }
  SUCCEED();
}
