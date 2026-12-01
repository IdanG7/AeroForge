// B9.6: the fixed teaching schedule (plans/stage-b9-taught-gestures.md, section 3.2), as a state
// machine fed frame times. Nothing here reads a clock: the frames are given times, the tests
// give them at 5, 10 and 30 frames per second, and the expected prompts and times are worked out
// from the schedule (a lead of 2 s, then 3 s to prepare, 2 s of capture and 2 s of rest for each
// demonstration) and not read from the code under test. The figures are clean (no noise), so
// what a session makes of them is the same on every platform.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "tiercel/config.hpp"
#include "tiercel/taught_gestures.hpp"
#include "tiercel/taught_schedule.hpp"

#include <algorithm>
#include <atomic>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <nlohmann/json.hpp>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using synthpose::Body;
using synthpose::Posture;
namespace tt = tc::taught;

namespace
{

constexpr int kOwnerId = 1;
constexpr double kStart = 100.0; // the time of the first frame in every run: a whole number of seconds

tt::Setup test_setup()
{
  tt::Setup s;
  s.pose_model = "synthetic";
  s.input_mirrored = false;
  return s;
}

// The two postures a person moves between: the taught one, and both arms up (which is not it)
Posture taught_pose()
{
  return synthtaught::wing_up_left();
}
Posture other_pose()
{
  return Posture{synthpose::Arm{170.0, 170.0}, synthpose::Arm{170.0, 170.0}};
}

tc::PerceptionOutput frame_of(const Posture& posture, bool owner_known = true, bool owner_fresh = true,
                              bool keypoints = true)
{
  tc::PerceptionOutput out;
  if (owner_known)
  {
    out.owner_id = kOwnerId;
    out.owner_validity = owner_fresh ? tc::Validity::Fresh : tc::Validity::Stale;
  }
  if (keypoints)
  {
    out.keypoints.insert_or_assign(kOwnerId, synthpose::figure(Body{}, posture));
  }
  return out;
}

struct Prompt
{
  double t{0.0};
  std::string text;
};

using PostureAt = std::function<Posture(double)>;
using OwnerAt = std::function<bool(double)>;

Posture always_taught(double)
{
  return taught_pose();
}
bool always_owner(double)
{
  return true;
}

// Frame `i` of a run at `fps` starts at kStart. `twice` gives every frame two times in a row.
struct Run
{
  std::vector<Prompt> prompts;
  double done_at{-1.0}; // the time of the first frame after which done() was true
};

Run drive(tt::TeachDriver& driver, double seconds, double fps, const PostureAt& posture = always_taught,
          const OwnerAt& owner_at = always_owner, bool twice = false)
{
  Run run;
  for (int i = 0; static_cast<double>(i) / fps <= seconds; ++i)
  {
    const double t = kStart + static_cast<double>(i) / fps;
    const double local = t - kStart;
    const tc::PerceptionOutput out = frame_of(posture(local), owner_at(local), true, true);
    for (int again = 0; again < (twice ? 2 : 1); ++again)
    {
      for (std::string& text : driver.update(t, out))
      {
        run.prompts.push_back(Prompt{t, std::move(text)});
      }
    }
    if (run.done_at < 0.0 && driver.done())
    {
      run.done_at = t;
    }
  }
  return run;
}

std::vector<std::string> texts_of(const Run& run)
{
  std::vector<std::string> texts;
  for (const Prompt& p : run.prompts)
  {
    texts.push_back(p.text);
  }
  return texts;
}

int count_of(const Run& run, const std::string& text)
{
  return static_cast<int>(
      std::count_if(run.prompts.begin(), run.prompts.end(), [&](const Prompt& p) { return p.text == text; }));
}

bool any_contains(const Run& run, const std::string& part)
{
  return std::any_of(run.prompts.begin(), run.prompts.end(),
                     [&](const Prompt& p) { return p.text.find(part) != std::string::npos; });
}

// The posture a taught figure has during the capture window of slot `slot` (0 based) and the
// other one outside it: what a person who gets ready during the 3 s and relaxes does.
// Slot k starts at 2 + 7k seconds after the first frame; its capture is [5 + 7k, 7 + 7k).
double capture_start(int slot)
{
  return 2.0 + 7.0 * slot + 3.0;
}
Posture in_capture_only(double local)
{
  for (int slot = 0; slot < 8; ++slot)
  {
    if (local >= capture_start(slot) && local < capture_start(slot) + 2.0)
    {
      return taught_pose();
    }
  }
  return other_pose();
}

// The first-principles twin of a run: a session driven by hand over the same windows
tt::TeachReport by_hand(double fps, int demonstrations, const PostureAt& posture, double seconds)
{
  tt::TeachSession session("wing_up_left", test_setup());
  for (int slot = 0; slot < demonstrations; ++slot)
  {
    const double start = kStart + capture_start(slot);
    session.start_demonstration(start);
    for (int i = 0; static_cast<double>(i) / fps <= seconds; ++i)
    {
      const double t = kStart + static_cast<double>(i) / fps;
      if (t >= start && t < start + 2.0)
      {
        session.add(t, frame_of(posture(t - kStart)));
      }
    }
    session.end_demonstration(start + 2.0);
  }
  return session.report();
}

} // namespace

TEST_CASE("The schedule prompts at the fixed times, counted from the first frame with the owner",
          "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  REQUIRE(driver.phase() == tt::SchedulePhase::WaitingForOwner);
  const Run run = drive(driver, 40.0, 10.0);

  // The first demonstration: owner found at 0, lead 2 s, 3 s to prepare with a countdown, hold 2 s
  REQUIRE(run.prompts.size() >= 7);
  const std::vector<std::pair<double, std::string>> first = {
      {0.0, "Owner found."},
      {2.0, "Demonstration 1 of 5: get into the pose"},
      {2.0, "3"},
      {3.0, "2"},
      {4.0, "1"},
      {5.0, "HOLD"},
      {7.0, "relax"},
      {9.0, "Demonstration 2 of 5: get into the pose"},
  };
  for (size_t i = 0; i < first.size(); ++i)
  {
    INFO("prompt " << i);
    CHECK(run.prompts[i].text == first[i].second);
    CHECK(run.prompts[i].t == kStart + first[i].first);
  }

  // Five demonstrations: 2 + 5 * 7 = 37 s, done on the frame at that time and not before
  CHECK(count_of(run, "HOLD") == 5);
  CHECK(count_of(run, "relax") == 5);
  CHECK(count_of(run, "Demonstration 5 of 5: get into the pose") == 1);
  CHECK(run.done_at == kStart + 37.0);
  CHECK(run.prompts.back().text == "Teaching finished.");
  CHECK(run.prompts.back().t == kStart + 37.0);
  CHECK(driver.done());
  CHECK(driver.phase() == tt::SchedulePhase::Done);
  CHECK(driver.note().empty());
  CHECK(driver.attempts() == 5);
  CHECK(session.kept_demonstrations() == 5);
  CHECK(session.report().ok);
}

TEST_CASE("The same prompts at the same times at 5, 10 and 30 frames per second", "[taught][schedule]")
{
  std::vector<Run> runs;
  for (const double fps : {5.0, 10.0, 30.0})
  {
    tt::TeachSession session("wing_up_left", test_setup());
    tt::TeachDriver driver(session);
    runs.push_back(drive(driver, 40.0, fps));
  }
  REQUIRE(runs.size() == 3);
  for (size_t k = 1; k < runs.size(); ++k)
  {
    REQUIRE(runs[k].prompts.size() == runs[0].prompts.size());
    for (size_t i = 0; i < runs[0].prompts.size(); ++i)
    {
      CHECK(runs[k].prompts[i].text == runs[0].prompts[i].text);
      CHECK(runs[k].prompts[i].t == runs[0].prompts[i].t);
    }
    CHECK(runs[k].done_at == runs[0].done_at);
  }
}

TEST_CASE("The schedule follows the frame times, not the number of frames", "[taught][schedule]")
{
  // 3 frames per second, with a hole of 4 s in the middle of the first prepare
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  std::vector<Prompt> prompts;
  const auto feed = [&](double local)
  {
    for (std::string& text : driver.update(kStart + local, frame_of(taught_pose())))
    {
      prompts.push_back(Prompt{kStart + local, std::move(text)});
    }
  };
  feed(0.0);
  feed(1.0);
  feed(2.5); // the lead is over at 2: the demonstration and the first count down both start here
  feed(8.5); // the capture (5 to 7) is over, the rest too: nothing in between was seen
  std::vector<std::string> texts;
  for (const Prompt& p : prompts)
  {
    texts.push_back(p.text);
  }
  // At 2.5 s: the lead is over, so the demonstration starts and the count begins with its 3. At
  // 8.5 s everything up to then is told, in order, although one frame jumped over it all: the
  // 2 and the 1, HOLD (5 s), relax (7 s), and that the capture had no frames in it. The rest
  // lasts until 9 s.
  const std::vector<std::string> expected = {
      "Owner found.", "Demonstration 1 of 5: get into the pose", "3", "2", "1", "HOLD", "relax"};
  REQUIRE(texts.size() == expected.size() + 1);
  for (size_t i = 0; i < expected.size(); ++i)
  {
    CHECK(texts[i] == expected[i]);
  }
  CHECK_THAT(texts.back(), ContainsSubstring("Demonstration 1 of 5 was not used: "));
  CHECK_FALSE(session.last_demonstration_problem().empty());
  CHECK(prompts[2].t == kStart + 2.5);
  CHECK(prompts[3].t == kStart + 8.5);
  // A capture that saw no frame is not a demonstration
  CHECK(session.kept_demonstrations() == 0);
  CHECK(driver.phase() == tt::SchedulePhase::Rest);
}

TEST_CASE("Frames outside the capture are ignored", "[taught][schedule]")
{
  // Between captures the person holds a different pose, as one does while getting ready or
  // relaxing. Only the capture windows may count, so the result must equal a session driven by
  // hand over exactly those windows, and equal a run in which the pose was held all the time.
  for (const double fps : {10.0, 30.0})
  {
    INFO("fps " << fps);
    tt::TeachSession session("wing_up_left", test_setup());
    tt::TeachDriver driver(session);
    drive(driver, 40.0, fps, in_capture_only);
    const tt::TeachReport got = session.report();

    tt::TeachSession held("wing_up_left", test_setup());
    tt::TeachDriver held_driver(held);
    drive(held_driver, 40.0, fps, always_taught);
    const tt::TeachReport all_the_time = held.report();

    const tt::TeachReport twin = by_hand(fps, 5, in_capture_only, 40.0);

    REQUIRE(got.ok);
    REQUIRE(got.gesture);
    REQUIRE(all_the_time.gesture);
    REQUIRE(twin.gesture);
    CHECK(got.gesture->centre == twin.gesture->centre);
    CHECK(got.gesture->tolerance == twin.gesture->tolerance);
    CHECK(got.gesture->centre == all_the_time.gesture->centre);
    CHECK(got.gesture->tolerance == all_the_time.gesture->tolerance);
    REQUIRE(got.gesture->demonstrations.size() == twin.gesture->demonstrations.size());
    for (size_t i = 0; i < twin.gesture->demonstrations.size(); ++i)
    {
      CHECK(got.gesture->demonstrations[i].frames == twin.gesture->demonstrations[i].frames);
      CHECK(got.gesture->demonstrations[i].median == twin.gesture->demonstrations[i].median);
      CHECK(got.gesture->demonstrations[i].jitter == twin.gesture->demonstrations[i].jitter);
    }
    // A capture of 2 s holds 2 * fps frames, from its first frame up to but not including its end
    CHECK(got.gesture->demonstrations[0].frames == static_cast<int>(2.0 * fps));
  }
}

TEST_CASE("The schedule waits for the owner's keypoints before it starts", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  // Ten seconds with no owner, then the owner: the clock starts at 10
  const Run run = drive(driver, 60.0, 10.0, always_taught, [](double local) { return local >= 10.0; });
  REQUIRE(!run.prompts.empty());
  CHECK(run.prompts.front().text == "Owner found.");
  CHECK(run.prompts.front().t == kStart + 10.0);
  CHECK(run.done_at == kStart + 10.0 + 37.0);
  CHECK(session.report().ok);
}

TEST_CASE("The owner must be fresh and have keypoints to start the clock", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  // A stale owner, an owner with no keypoints and keypoints with no owner: none of them starts it
  CHECK(driver.update(kStart + 0.0, frame_of(taught_pose(), true, false, true)).empty());
  CHECK(driver.update(kStart + 1.0, frame_of(taught_pose(), true, true, false)).empty());
  CHECK(driver.update(kStart + 2.0, frame_of(taught_pose(), false, true, true)).empty());
  CHECK(driver.phase() == tt::SchedulePhase::WaitingForOwner);
  // Someone else's keypoints are not the owner's
  tc::PerceptionOutput other = frame_of(taught_pose());
  other.keypoints.clear();
  other.keypoints.insert_or_assign(kOwnerId + 1, synthpose::figure(Body{}, taught_pose()));
  CHECK(driver.update(kStart + 3.0, other).empty());
  CHECK(driver.phase() == tt::SchedulePhase::WaitingForOwner);
  const auto told = driver.update(kStart + 4.0, frame_of(taught_pose()));
  REQUIRE(told.size() == 1);
  CHECK(told[0] == "Owner found.");
  CHECK(driver.phase() == tt::SchedulePhase::Lead);
}

TEST_CASE("The schedule gives up when the owner is never seen", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  const Run run = drive(driver, 100.0, 5.0, always_taught, [](double) { return false; });
  CHECK(run.done_at == kStart + 60.0);
  CHECK(driver.done());
  CHECK_THAT(driver.note(), ContainsSubstring("owner"));
  CHECK_THAT(driver.note(), ContainsSubstring("60"));
  CHECK(count_of(run, "HOLD") == 0);
  const tt::TeachReport report = session.report();
  CHECK_FALSE(report.ok);
  CHECK_FALSE(report.gesture);
  CHECK(session.kept_demonstrations() == 0);
}

TEST_CASE("A demonstration that lost the owner is repeated after the planned ones", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  // The owner's tag is lost from 13.0 to 13.5 s after the first frame. The second capture is
  // [2 + 7 + 3, +2) = [12, 14): the loss is inside it
  const Run run =
      drive(driver, 60.0, 10.0, always_taught, [](double local) { return local < 13.0 || local >= 13.5; });
  CHECK(driver.attempts() == 6);
  CHECK(session.kept_demonstrations() == 5);
  CHECK(count_of(run, "HOLD") == 6);
  CHECK(count_of(run, "Demonstration 2 of 5: get into the pose") == 1);
  CHECK(count_of(run, "Extra demonstration 1 of 3: get into the pose") == 1);
  CHECK(any_contains(run, "Demonstration 2 of 5 was not used: "));
  // Six slots of 7 s after the lead
  CHECK(run.done_at == kStart + 2.0 + 6.0 * 7.0);
  CHECK(driver.note().empty());
  CHECK(session.report().ok);
}

TEST_CASE("At most three demonstrations are repeated", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  // The owner is lost during every capture
  const Run run = drive(driver, 120.0, 10.0, always_taught,
                        [](double local)
                        {
                          for (int slot = 0; slot < 8; ++slot)
                          {
                            if (local >= capture_start(slot) + 0.5 && local < capture_start(slot) + 1.0)
                            {
                              return false;
                            }
                          }
                          return true;
                        });
  CHECK(driver.attempts() == 8);
  CHECK(count_of(run, "HOLD") == 8);
  CHECK(count_of(run, "Extra demonstration 3 of 3: get into the pose") == 1);
  CHECK(run.done_at == kStart + 2.0 + 8.0 * 7.0);
  CHECK(session.kept_demonstrations() == 0);
  CHECK_THAT(driver.note(), ContainsSubstring("0 of 5"));
  CHECK_FALSE(session.report().ok);
}

TEST_CASE("Only as many are repeated as are needed", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  // Lost during the first and the third captures
  const Run run = drive(driver, 120.0, 10.0, always_taught,
                        [](double local)
                        {
                          for (const int slot : {0, 2})
                          {
                            if (local >= capture_start(slot) + 0.5 && local < capture_start(slot) + 1.0)
                            {
                              return false;
                            }
                          }
                          return true;
                        });
  CHECK(driver.attempts() == 7);
  CHECK(session.kept_demonstrations() == 5);
  CHECK(count_of(run, "Extra demonstration 2 of 3: get into the pose") == 1);
  CHECK(count_of(run, "Extra demonstration 3 of 3: get into the pose") == 0);
  CHECK(run.done_at == kStart + 2.0 + 7.0 * 7.0);
  CHECK(session.report().ok);
}

TEST_CASE("A frame time that repeats, goes back or is not a number does not move the schedule",
          "[taught][schedule]")
{
  tt::TeachSession plain_session("wing_up_left", test_setup());
  tt::TeachDriver plain(plain_session);
  const Run once = drive(plain, 40.0, 10.0);

  tt::TeachSession twice_session("wing_up_left", test_setup());
  tt::TeachDriver twice(twice_session);
  const Run doubled = drive(twice, 40.0, 10.0, always_taught, always_owner, true);
  CHECK(texts_of(doubled) == texts_of(once));
  CHECK(doubled.done_at == once.done_at);
  REQUIRE(twice_session.report().gesture);
  REQUIRE(plain_session.report().gesture);
  CHECK(twice_session.report().gesture->centre == plain_session.report().gesture->centre);

  tt::TeachSession odd_session("wing_up_left", test_setup());
  tt::TeachDriver odd(odd_session);
  CHECK(odd.update(std::numeric_limits<double>::quiet_NaN(), frame_of(taught_pose())).empty());
  CHECK(odd.update(std::numeric_limits<double>::infinity(), frame_of(taught_pose())).empty());
  CHECK(odd.phase() == tt::SchedulePhase::WaitingForOwner);
  CHECK(odd.update(kStart, frame_of(taught_pose())).size() == 1);
  // Going back in time after the start tells nothing new and does not undo the start
  CHECK(odd.update(kStart - 50.0, frame_of(taught_pose())).empty());
  CHECK(odd.phase() == tt::SchedulePhase::Lead);
}

TEST_CASE("Parameters that cannot make a schedule are refused", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  const auto with = [&](const std::function<void(tt::ScheduleParams&)>& change)
  {
    tt::ScheduleParams p;
    change(p);
    return p;
  };
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_THROWS_AS(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.demonstrations = 2; })),
                  std::invalid_argument);
  CHECK_THROWS_AS(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.demonstrations = 21; })),
                  std::invalid_argument);
  CHECK_THROWS_AS(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.capture_s = 0.0; })),
                  std::invalid_argument);
  CHECK_THROWS_AS(tt::TeachDriver(session, with([&](tt::ScheduleParams& p) { p.lead_s = nan; })),
                  std::invalid_argument);
  CHECK_THROWS_AS(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.rest_s = -1.0; })),
                  std::invalid_argument);
  CHECK_THROWS_AS(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.max_extra = -1; })),
                  std::invalid_argument);
  CHECK_THROWS_AS(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.owner_wait_s = 0.0; })),
                  std::invalid_argument);
  // The smallest and the largest number of demonstrations are fine
  CHECK_NOTHROW(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.demonstrations = 3; })));
  CHECK_NOTHROW(tt::TeachDriver(session, with([](tt::ScheduleParams& p) { p.demonstrations = 20; })));
}

TEST_CASE("A different number of demonstrations changes the length of the schedule", "[taught][schedule]")
{
  tt::TeachSession session("wing_up_left", test_setup());
  tt::ScheduleParams params;
  params.demonstrations = 3;
  tt::TeachDriver driver(session, params);
  const Run run = drive(driver, 40.0, 10.0);
  CHECK(count_of(run, "HOLD") == 3);
  CHECK(run.done_at == kStart + 2.0 + 3.0 * 7.0);
  CHECK(count_of(run, "Demonstration 3 of 3: get into the pose") == 1);
  CHECK(session.report().ok);
}

// ── Which configs may be used for teaching ────────────────────────────────

namespace
{

tc::PipelineConfig config_with(const std::string& perception_yaml, const std::string& modules_yaml = "")
{
  return tc::parse_config("pipeline:\n  input:\n    type: webcam\n" + modules_yaml + perception_yaml, "test");
}

const char* kControllerYaml = "  modules:\n"
                              "    - type: pid_velocity\n"
                              "      params:\n"
                              "        desired_offset_m: [-3, 0, 0]\n"
                              "        kp: [1, 1, 1]\n"
                              "        max_speed_mps: 2.0\n";

} // namespace

TEST_CASE("Teaching needs keypoints, an owner and no controller", "[taught][schedule][config]")
{
  SECTION("a model with an owner tag is enough")
  {
    CHECK(tt::teach_config_problem(config_with("  perception:\n"
                                               "    - type: owner_aruco\n"
                                               "    - type: pose_rtmpose\n"))
              .empty());
  }

  SECTION("a replayed log carries both")
  {
    CHECK(tt::teach_config_problem(config_with("  perception:\n"
                                               "    - type: keypoint_replay\n"
                                               "      params:\n"
                                               "        path: log.jsonl\n"))
              .empty());
  }

  SECTION("a controller is refused, whatever else is there")
  {
    const std::string problem = tt::teach_config_problem(config_with("  perception:\n"
                                                                     "    - type: owner_aruco\n"
                                                                     "    - type: pose_rtmpose\n",
                                                                     kControllerYaml));
    CHECK_THAT(problem, ContainsSubstring("controller"));
    CHECK_THAT(problem, ContainsSubstring("--teach"));
  }

  SECTION("no owner source is refused")
  {
    const std::string problem = tt::teach_config_problem(config_with("  perception:\n"
                                                                     "    - type: pose_rtmpose\n"));
    CHECK_THAT(problem, ContainsSubstring("owner"));
    CHECK_THAT(problem, ContainsSubstring("owner_aruco"));
  }

  SECTION("no keypoint source is refused")
  {
    const std::string problem = tt::teach_config_problem(config_with("  perception:\n"
                                                                     "    - type: owner_aruco\n"));
    CHECK_THAT(problem, ContainsSubstring("keypoint"));
    CHECK_THAT(problem, ContainsSubstring("pose_rtmpose"));
  }

  SECTION("no perception at all is refused")
  {
    CHECK_THAT(tt::teach_config_problem(config_with("")), ContainsSubstring("keypoint"));
  }
}

// ── The file a teaching run adds to, and what it prints ───────────────────

namespace
{

namespace fs = std::filesystem;

// A folder of its own under the temporary folder, removed afterwards
class ScratchDir
{
public:
  ScratchDir()
  {
    static std::atomic<unsigned> counter{0};
    std::random_device rd;
    std::ostringstream name;
    name << "tiercel_schedule_" << std::hex << rd() << "_" << counter.fetch_add(1) << "_"
         << std::chrono::steady_clock::now().time_since_epoch().count();
    root_ = fs::temp_directory_path() / name.str();
    fs::create_directories(root_);
  }
  ~ScratchDir()
  {
    std::error_code ec;
    fs::remove_all(root_, ec);
  }
  ScratchDir(const ScratchDir&) = delete;
  ScratchDir& operator=(const ScratchDir&) = delete;

  // A path inside the folder as UTF-8, with forward slashes
  std::string path(const std::string& leaf) const { return utf8(root_) + "/" + leaf; }

  static std::string utf8(const fs::path& p)
  {
    const std::u8string text = p.generic_u8string();
    return std::string(reinterpret_cast<const char*>(text.data()), text.size());
  }

private:
  fs::path root_;
};

fs::path from_utf8(const std::string& text)
{
  return fs::path(std::u8string(reinterpret_cast<const char8_t*>(text.data()), text.size()));
}

tt::TaughtGesture taught_gesture(const std::string& name, const Posture& pose)
{
  tt::TeachSession session(name, test_setup());
  tt::TeachDriver driver(session);
  drive(driver, 40.0, 10.0, [pose](double) { return pose; });
  const tt::TeachReport report = session.report();
  REQUIRE(report.ok);
  REQUIRE(report.gesture);
  return *report.gesture;
}

std::vector<std::string> names_in(const std::string& path)
{
  std::vector<std::string> names;
  for (const tt::TaughtGesture& g : tt::load_taught_file(path, test_setup()).gestures)
  {
    names.push_back(g.name);
  }
  return names;
}

} // namespace

TEST_CASE("A teaching run adds a gesture to the file, making it when there is none",
          "[taught][schedule][file]")
{
  const ScratchDir dir;
  const std::string path = dir.path("made/in/a/new/folder/taught.json");

  const tt::TeachTarget first = tt::open_teach_target(path, "wing_up_left", false, test_setup());
  CHECK(first.path == path);
  CHECK_FALSE(first.file_exists);
  CHECK(first.existing.gestures.empty());
  const tt::TaughtGesture wing = taught_gesture("wing_up_left", taught_pose());
  tt::save_teach_target(first, wing);
  CHECK(names_in(path) == std::vector<std::string>{"wing_up_left"});

  // A second gesture goes into the same file; the first one is kept as it was
  const tt::TeachTarget second = tt::open_teach_target(path, "fore_cross", false, test_setup());
  CHECK(second.file_exists);
  REQUIRE(second.existing.gestures.size() == 1);
  CHECK(second.existing.gestures[0].name == "wing_up_left");
  tt::save_teach_target(second, taught_gesture("fore_cross", synthtaught::fore_cross()));
  CHECK(names_in(path) == std::vector<std::string>{"wing_up_left", "fore_cross"});
  const tt::TaughtFile both = tt::load_taught_file(path, test_setup());
  REQUIRE(both.gestures.size() == 2);
  CHECK(both.gestures[0].centre == wing.centre);
  CHECK(both.gestures[0].tolerance == wing.tolerance);
}

TEST_CASE("A name already in the file is refused unless it is replaced", "[taught][schedule][file]")
{
  const ScratchDir dir;
  const std::string path = dir.path("taught.json");
  tt::save_teach_target(tt::open_teach_target(path, "wing_up_left", false, test_setup()),
                        taught_gesture("wing_up_left", taught_pose()));
  tt::save_teach_target(tt::open_teach_target(path, "fore_cross", false, test_setup()),
                        taught_gesture("fore_cross", synthtaught::fore_cross()));

  SECTION("without replace the message says what to do and the file is untouched")
  {
    const auto before = names_in(path);
    REQUIRE_THROWS_WITH(tt::open_teach_target(path, "wing_up_left", false, test_setup()),
                        ContainsSubstring("'wing_up_left'") && ContainsSubstring("--teach-replace"));
    CHECK(names_in(path) == before);
  }

  SECTION("with replace the old gesture is left out and the new one takes its place")
  {
    const tt::TeachTarget target = tt::open_teach_target(path, "wing_up_left", true, test_setup());
    CHECK(target.file_exists);
    REQUIRE(target.existing.gestures.size() == 1);
    CHECK(target.existing.gestures[0].name == "fore_cross");
    tt::save_teach_target(target, taught_gesture("wing_up_left", taught_pose()));
    const std::vector<std::string> names = names_in(path);
    REQUIRE(names.size() == 2);
    CHECK(std::count(names.begin(), names.end(), "wing_up_left") == 1);
    CHECK(std::count(names.begin(), names.end(), "fore_cross") == 1);
  }

  SECTION("replace of a name that is not there leaves the file's gestures as they are")
  {
    const tt::TeachTarget target = tt::open_teach_target(path, "another_name", true, test_setup());
    CHECK(target.existing.gestures.size() == 2);
  }
}

TEST_CASE("A file taught under another setup, or damaged, is refused whole", "[taught][schedule][file]")
{
  const ScratchDir dir;
  const std::string path = dir.path("taught.json");
  tt::save_teach_target(tt::open_teach_target(path, "wing_up_left", false, test_setup()),
                        taught_gesture("wing_up_left", taught_pose()));

  tt::Setup other = test_setup();
  other.pose_model = "another_model";
  CHECK_THROWS_AS(tt::open_teach_target(path, "fore_cross", false, other), std::runtime_error);

  const std::string broken = dir.path("broken.json");
  {
    std::ofstream f(from_utf8(broken), std::ios::binary);
    f << "{ not json";
  }
  CHECK_THROWS_AS(tt::open_teach_target(broken, "fore_cross", false, test_setup()), std::runtime_error);
  CHECK_THROWS_AS(tt::open_teach_target("", "fore_cross", false, test_setup()), std::invalid_argument);
}

TEST_CASE("Saving never replaces a file that appeared after the target was opened",
          "[taught][schedule][file]")
{
  const ScratchDir dir;
  const std::string path = dir.path("taught.json");
  const tt::TeachTarget target = tt::open_teach_target(path, "wing_up_left", false, test_setup());
  REQUIRE_FALSE(target.file_exists);
  // Someone else makes the file in between
  tt::TaughtFile other;
  other.gestures.push_back(taught_gesture("fore_cross", synthtaught::fore_cross()));
  tt::save_taught_file(path, other, false);
  CHECK_THROWS_AS(tt::save_teach_target(target, taught_gesture("wing_up_left", taught_pose())),
                  std::runtime_error);
  CHECK(names_in(path) == std::vector<std::string>{"fore_cross"});
}

namespace
{

size_t entries_in(const std::string& folder)
{
  size_t count = 0;
  for (const fs::directory_entry& entry : fs::directory_iterator(from_utf8(folder)))
  {
    static_cast<void>(entry);
    ++count;
  }
  return count;
}

std::string bytes_of(const std::string& path)
{
  std::ifstream in(from_utf8(path), std::ios::binary);
  std::ostringstream text;
  text << in.rdbuf();
  return text.str();
}

} // namespace

TEST_CASE("A target that cannot be written is found before anything is taught", "[taught][schedule][file]")
{
  const ScratchDir dir;

  SECTION("a folder that is a file is refused, whoever runs the test")
  {
    // Works the same as root and as an ordinary user, on every platform: nothing can be made
    // inside a regular file
    const std::string blocker = dir.path("not_a_folder");
    {
      std::ofstream f(from_utf8(blocker), std::ios::binary);
      f << "x";
    }
    REQUIRE_THROWS_WITH(tt::check_teach_target_writable(dir.path("not_a_folder/taught.json")),
                        ContainsSubstring("cannot be written"));
    CHECK(bytes_of(blocker) == "x");
  }

  SECTION("a folder that is missing is made, and nothing is left in it")
  {
    const std::string path = dir.path("made/in/a/new/folder/taught.json");
    REQUIRE_NOTHROW(tt::check_teach_target_writable(path));
    const std::string folder = dir.path("made/in/a/new/folder");
    CHECK(fs::is_directory(from_utf8(folder)));
    CHECK(entries_in(folder) == 0);
    CHECK_FALSE(fs::exists(from_utf8(path)));
  }

  SECTION("a file that is there is not opened, changed or replaced")
  {
    const std::string path = dir.path("taught.json");
    tt::save_teach_target(tt::open_teach_target(path, "wing_up_left", false, test_setup()),
                          taught_gesture("wing_up_left", taught_pose()));
    const std::string before = bytes_of(path);
    REQUIRE_FALSE(before.empty());
    REQUIRE_NOTHROW(tt::check_teach_target_writable(path));
    CHECK(bytes_of(path) == before);
    CHECK(entries_in(dir.path("")) == 1);
  }

  SECTION("something that is not a file at the name is refused")
  {
    const std::string path = dir.path("taken");
    fs::create_directories(from_utf8(path));
    CHECK_THROWS_WITH(tt::check_teach_target_writable(path), ContainsSubstring("cannot be written"));
  }

  SECTION("an empty path is refused")
  {
    CHECK_THROWS_AS(tt::check_teach_target_writable(""), std::invalid_argument);
  }
}

TEST_CASE("A run that kept fewer demonstrations than were asked for is refused, not saved",
          "[taught][schedule][report]")
{
  // 30 s of a clean pose: the first four captures (ending at 7, 14, 21 and 28 s) are over, the
  // fifth is not
  tt::TeachSession session("wing_up_left", test_setup());
  tt::TeachDriver driver(session);
  drive(driver, 30.0, 10.0);
  REQUIRE_FALSE(driver.done());
  REQUIRE(session.kept_demonstrations() == 4);
  const tt::TeachReport cut_short = session.report();
  REQUIRE(cut_short.ok); // enough for the session: the schedule is what asks for more

  SECTION("the verdict is refused, with how many were kept of how many were asked for")
  {
    const tt::TeachReport report = tt::require_all_demonstrations(cut_short, 4, 5);
    CHECK_FALSE(report.ok);
    CHECK_FALSE(report.gesture);
    REQUIRE_FALSE(report.refusals.empty());
    CHECK_THAT(report.refusals.front(), ContainsSubstring("only 4 of 5 demonstrations were kept"));

    tt::TeachSummary summary;
    summary.name = "wing_up_left";
    summary.wanted = 5;
    summary.kept = 4;
    const nlohmann::json j = nlohmann::json::parse(tt::teach_report_json(summary, report));
    CHECK(j.at("verdict") == "refused");
    CHECK(j.at("saved") == false);
    CHECK_FALSE(j.contains("gesture"));
  }

  SECTION("every demonstration kept leaves the report as it was")
  {
    const tt::TeachReport report = tt::require_all_demonstrations(cut_short, 5, 5);
    CHECK(report.ok);
    CHECK(report.gesture.has_value());
    CHECK(report.refusals == cut_short.refusals);
  }
}

TEST_CASE("The file path is UTF-8, also in a folder with a name that is not ASCII",
          "[taught][schedule][file]")
{
  const ScratchDir dir;
  const std::string path = dir.path("caf\xC3\xA9_\xE6\x97\xA5\xE6\x9C\xAC\xE8\xAA\x9E/taught.json");
  tt::save_teach_target(tt::open_teach_target(path, "wing_up_left", false, test_setup()),
                        taught_gesture("wing_up_left", taught_pose()));
  const tt::TeachTarget again = tt::open_teach_target(path, "fore_cross", false, test_setup());
  CHECK(again.file_exists);
  CHECK(again.existing.gestures.size() == 1);
}

TEST_CASE("The teach report says the verdict, what was kept and why a gesture was refused",
          "[taught][schedule][report]")
{
  SECTION("an ok verdict carries the template and the tolerance and nothing else of the file")
  {
    tt::TeachSession session("wing_up_left", test_setup());
    tt::TeachDriver driver(session);
    drive(driver, 40.0, 10.0);
    const tt::TeachReport report = session.report();
    REQUIRE(report.ok);
    REQUIRE(report.gesture);

    tt::TeachSummary summary;
    summary.name = "wing_up_left";
    summary.file = "some/where.json";
    summary.wanted = 5;
    summary.kept = session.kept_demonstrations();
    summary.attempts = driver.attempts();
    summary.saved = true;
    const nlohmann::json j = nlohmann::json::parse(tt::teach_report_json(summary, report));
    CHECK(j.at("name") == "wing_up_left");
    CHECK(j.at("verdict") == "ok");
    CHECK(j.at("saved") == true);
    CHECK(j.at("file") == "some/where.json");
    CHECK(j.at("demonstrations_wanted") == 5);
    CHECK(j.at("demonstrations_kept") == 5);
    CHECK(j.at("attempts") == 5);
    CHECK(j.at("agreement").size() == 5);
    CHECK(j.at("refusals").empty());
    REQUIRE(j.contains("gesture"));
    CHECK(j.at("gesture").at("centre").size() == tt::kFeatureCount);
    CHECK(j.at("gesture").at("tolerance").size() == tt::kFeatureCount);
    CHECK(j.at("gesture").at("feature_names").size() == tt::kFeatureCount);
    CHECK(j.at("gesture").at("centre")[0].get<double>() == report.gesture->centre[0]);
    CHECK_FALSE(j.at("gesture").contains("demonstrations"));
  }

  SECTION("a refusal names the reason and the report says nothing was saved")
  {
    tt::TeachSession session("y_pose", test_setup());
    tt::TeachDriver driver(session);
    drive(driver, 40.0, 10.0, [](double) { return synthtaught::y_pose(); });
    const tt::TeachReport report = session.report();
    REQUIRE_FALSE(report.ok);

    tt::TeachSummary summary;
    summary.name = "y_pose";
    summary.file = "x.json";
    summary.wanted = 5;
    summary.kept = session.kept_demonstrations();
    summary.attempts = driver.attempts();
    summary.note = "a note";
    const nlohmann::json j = nlohmann::json::parse(tt::teach_report_json(summary, report));
    CHECK(j.at("verdict") == "refused");
    CHECK(j.at("saved") == false);
    CHECK_FALSE(j.contains("gesture"));
    REQUIRE(j.at("refusals").size() >= 1);
    CHECK_THAT(j.at("refusals")[0].get<std::string>(), ContainsSubstring("recall"));
    CHECK(j.at("note") == "a note");
  }

  SECTION("text that is not valid UTF-8 is replaced, never an error")
  {
    tt::TeachSummary summary;
    summary.name = "x";
    summary.file = "bad\xFF.json";
    tt::TeachReport report;
    report.refusals.push_back("broken \xC3 text");
    std::string text;
    REQUIRE_NOTHROW(text = tt::teach_report_json(summary, report));
    nlohmann::json parsed;
    CHECK_NOTHROW(parsed = nlohmann::json::parse(text));
    CHECK(parsed.is_object());
  }
}
