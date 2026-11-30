#include "tiercel/evaluation.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace
{

tc::PersonTruth person(int id, float x, float y, float w = 100.0f, float h = 100.0f)
{
  tc::PersonTruth p;
  p.id = id;
  p.box = cv::Rect2f(x, y, w, h);
  return p;
}

tc::PeopleTruth frame_of(std::vector<tc::PersonTruth> people, std::optional<int> owner = std::nullopt)
{
  tc::PeopleTruth t;
  t.people = std::move(people);
  t.owner = owner;
  return t;
}

tc::Detection track(int id, int x, int y, int w = 100, int h = 100, tc::Validity v = tc::Validity::Fresh)
{
  tc::Detection d;
  d.id = id;
  d.bbox = cv::Rect(x, y, w, h);
  d.centroid = cv::Point2f(static_cast<float>(x) + static_cast<float>(w) / 2.0f,
                           static_cast<float>(y) + static_cast<float>(h) / 2.0f);
  d.validity = v;
  return d;
}

tc::Intent intent(tc::IntentKind kind, int track_id = -1)
{
  tc::Intent i;
  i.kind = kind;
  i.track_id = track_id;
  i.validity = tc::Validity::Fresh;
  return i;
}

std::string write_temp(const char* name, const std::string& text)
{
  const auto dir = std::filesystem::temp_directory_path() / "tiercel_tests";
  std::filesystem::create_directories(dir);
  const auto path = dir / name;
  std::ofstream out(path, std::ios::trunc);
  out << text;
  return path.string();
}

std::string read_all(const std::string& path)
{
  std::ifstream in(path);
  return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
}

} // namespace

// ── People: matching, precision and recall ───────────────────────────────

TEST_CASE("Precision and recall count matched, spurious and missed people", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  const auto a = person(1, 0, 0);
  const auto b = person(2, 200, 0);

  // Both found
  eval.add(frame_of({a, b}), {track(10, 0, 0), track(11, 200, 0)});
  // B missed, and a track appears where nobody is
  eval.add(frame_of({a, b}), {track(10, 0, 0), track(12, 500, 500, 50, 50)});
  // B has left; a track stays on the spot where B was
  eval.add(frame_of({a}), {track(10, 0, 0), track(11, 200, 0)});

  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.frames == 3);
  REQUIRE(s.true_positives == 4);
  REQUIRE(s.false_positives == 2);
  REQUIRE(s.false_negatives == 1);
  REQUIRE(s.precision == Approx(4.0 / 6.0));
  REQUIRE(s.recall == Approx(4.0 / 5.0));
  REQUIRE(s.unique_true == 2);
  REQUIRE(s.id_switches == 0);
  REQUIRE(s.fragmentations == 1); // B: matched, then unmatched while still visible
  REQUIRE_THAT(s.json(), ContainsSubstring("\"true_positives\": 4"));
}

TEST_CASE("Only fresh tracks with an id are scored", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  eval.add(frame_of({person(1, 0, 0)}), {track(-1, 0, 0), track(3, 0, 0, 100, 100, tc::Validity::Predicted),
                                         track(4, 0, 0, 100, 100, tc::Validity::Stale)});
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.true_positives == 0);
  REQUIRE(s.false_positives == 0);
  REQUIRE(s.false_negatives == 1);
}

TEST_CASE("A pair needs an IoU of at least 0.5", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  const auto p = person(1, 0, 0, 10, 10);
  // Exactly 0.5: intersection 100, union 200
  eval.add(frame_of({p}), {track(1, 0, 0, 10, 20)});
  // 100 / 210 = 0.476
  eval.add(frame_of({p}), {track(1, 0, 0, 10, 21)});
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.true_positives == 1);
  REQUIRE(s.false_positives == 1);
  REQUIRE(s.false_negatives == 1);
}

TEST_CASE("An empty frame with nothing reported scores nothing and divides by nothing", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  eval.add(frame_of({}), {});
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.frames == 1);
  REQUIRE(s.precision == 0.0);
  REQUIRE(s.recall == 0.0);
  REQUIRE(s.unique_true == 0);
}

// ── People: identity ─────────────────────────────────────────────────────

TEST_CASE("Two people who cross and have their track ids swapped count two ID switches", "[evaluation_multi]")
{
  // A walks right along y = 0, B walks left along y = 20; they overlap at x = 120 (frame 3).
  // Track 1 follows A and track 2 follows B up to frame 3; from frame 4 track 1 follows B
  // and track 2 follows A.
  tc::MultiTrackEvaluator eval;
  for (int f = 0; f <= 6; ++f)
  {
    const int ax = 40 * f;
    const int bx = 240 - 40 * f;
    const bool swapped = f >= 4;
    const tc::Detection t1 = swapped ? track(1, bx, 20) : track(1, ax, 0);
    const tc::Detection t2 = swapped ? track(2, ax, 0) : track(2, bx, 20);
    eval.add(frame_of({person(1, static_cast<float>(ax), 0), person(2, static_cast<float>(bx), 20)}),
             {t1, t2});
  }
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.true_positives == 14);
  REQUIRE(s.false_positives == 0);
  REQUIRE(s.false_negatives == 0);
  REQUIRE(s.id_switches == 2); // one per person, both at frame 4
  REQUIRE(s.fragmentations == 0);
}

TEST_CASE("Losing a person and finding them again under a new id is a fragmentation and an ID switch",
          "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  const auto a = person(1, 0, 0);
  eval.add(frame_of({a}), {track(1, 0, 0)});
  eval.add(frame_of({a}), {track(1, 0, 0)});
  eval.add(frame_of({a}), {});               // lost while still visible
  eval.add(frame_of({a}), {});               // still lost: not counted again
  eval.add(frame_of({a}), {track(2, 0, 0)}); // back under another id
  eval.add(frame_of({a}), {track(2, 0, 0)});
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.fragmentations == 1);
  REQUIRE(s.id_switches == 1);
  REQUIRE(s.false_negatives == 2);
}

TEST_CASE("A person who leaves the scene is not fragmented and keeps the same id on return",
          "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  const auto a = person(1, 0, 0);
  eval.add(frame_of({a}), {track(5, 0, 0)});
  eval.add(frame_of({}), {});                // left the view
  eval.add(frame_of({a}), {});               // back, tracker has not caught up
  eval.add(frame_of({a}), {track(5, 0, 0)}); // same id as before the gap
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.fragmentations == 0);
  REQUIRE(s.id_switches == 0);
  REQUIRE(s.false_negatives == 1);
}

// ── People: count ────────────────────────────────────────────────────────

TEST_CASE("The count range is scored against the number of different people", "[evaluation_multi]")
{
  const auto run = [](int low, int high)
  {
    tc::MultiTrackEvaluator eval;
    eval.add(frame_of({person(1, 0, 0), person(2, 200, 0)}), {});
    eval.add(frame_of({person(2, 200, 0), person(3, 400, 0)}), {}); // three different people in all
    tc::PeopleCount count;
    count.low = low;
    count.high = high;
    count.validity = tc::Validity::Fresh;
    eval.set_count(count);
    return eval.score();
  };

  SECTION("inside the range")
  {
    const auto s = run(2, 4);
    REQUIRE(s.unique_true == 3);
    REQUIRE(s.count_reported);
    REQUIRE(s.count_in_range);
    REQUIRE(s.count_error == 0);
    REQUIRE(s.metrics().at("count_in_range") == 1.0);
  }
  SECTION("on the edge of the range")
  {
    REQUIRE(run(3, 3).count_in_range);
    REQUIRE(run(1, 3).count_error == 0);
  }
  SECTION("too low")
  {
    const auto s = run(4, 6);
    REQUIRE_FALSE(s.count_in_range);
    REQUIRE(s.count_error == 1);
    REQUIRE(s.metrics().at("count_in_range") == 0.0);
    REQUIRE(s.metrics().at("count_error") == 1.0);
  }
  SECTION("too high")
  {
    const auto s = run(0, 1);
    REQUIRE_FALSE(s.count_in_range);
    REQUIRE(s.count_error == 2);
  }
  SECTION("not reported")
  {
    tc::MultiTrackEvaluator eval;
    eval.add(frame_of({person(1, 0, 0)}), {});
    const auto s = eval.score();
    REQUIRE_FALSE(s.count_reported);
    REQUIRE(s.metrics().count("count_in_range") == 0);
  }
}

// ── People: owner ────────────────────────────────────────────────────────

TEST_CASE("Owner frames are correct, wrong or silent, and acquisition is timed", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  const auto owner = person(1, 0, 0);
  const auto other = person(2, 300, 0);
  const tc::Detection t7 = track(7, 0, 0);
  const tc::Detection t8 = track(8, 300, 0);

  eval.add(frame_of({other}), {t8});                  // 0: owner not visible, nothing reported
  eval.add(frame_of({owner, other}, 1), {t7, t8});    // 1: first visible, nothing reported
  eval.add(frame_of({owner, other}, 1), {t7, t8}, 8); // 2: reported someone else
  eval.add(frame_of({owner, other}, 1), {t7, t8}, 7); // 3: correct, first time
  eval.add(frame_of({owner, other}, 1), {t7, t8}, 7); // 4: correct
  eval.add(frame_of({other}), {t8}, 7);               // 5: reported while the owner is not visible
  eval.add(frame_of({owner, other}, 1), {t8}, 7);     // 6: owner visible but not tracked

  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.owner_scored);
  REQUIRE(s.owner_correct_frames == 2);
  REQUIRE(s.owner_wrong_frames == 3);
  REQUIRE(s.owner_acquired);
  REQUIRE(s.owner_acquire_frames == 2); // frames 1 and 2 passed before the first correct one
  REQUIRE(s.metrics().at("owner_acquire_frames") == 2.0);
}

TEST_CASE("An owner that is never reported is never acquired", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  for (int i = 0; i < 3; ++i)
  {
    eval.add(frame_of({person(1, 0, 0)}, 1), {track(7, 0, 0)});
  }
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.owner_scored);
  REQUIRE_FALSE(s.owner_acquired);
  REQUIRE(s.owner_acquire_frames == 3);
  REQUIRE(s.owner_correct_frames == 0);
  REQUIRE(s.owner_wrong_frames == 0);
  REQUIRE(s.owner_missing_frames == 0); // never had a lock to lose
}

TEST_CASE("A lock on a coasting track is correct and a lock that is lost is counted as missing",
          "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  const auto owner = person(1, 0, 0);
  const auto other = person(2, 300, 0);
  const auto both = frame_of({owner, other}, 1);
  const auto only_other = frame_of({other});
  const tc::Detection t8 = track(8, 300, 0);
  const tc::Detection stray = track(9, 600, 600, 50, 50); // matches nobody

  eval.add(both, {track(7, 0, 0), t8}, 7);                                    // 0: correct (acquired)
  eval.add(both, {track(7, 0, 0, 100, 100, tc::Validity::Predicted), t8}, 7); // 1: correct while coasting
  eval.add(both, {track(7, 0, 0), t8});                                       // 2: lock lost: missing
  eval.add(both, {track(7, 0, 0), t8}, 8);        // 3: locked on the other person: wrong
  eval.add(both, {track(7, 0, 0), t8, stray}, 9); // 4: locked on an unmatched track: wrong
  eval.add(only_other, {track(7, 0, 0), t8}, 7);  // 5: owner not visible, one reported: wrong
  eval.add(only_other, {t8});                     // 6: owner not visible, none reported: nothing
  eval.add(both, {track(7, 0, 0), t8});           // 7: lock lost again: missing

  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.owner_correct_frames == 2);
  REQUIRE(s.owner_wrong_frames == 3);
  REQUIRE(s.owner_missing_frames == 2);
  REQUIRE(s.owner_acquired);
  REQUIRE(s.owner_acquire_frames == 0);
  REQUIRE(s.metrics().at("owner_missing_frames") == 2.0);
  REQUIRE_THAT(s.json(), ContainsSubstring("\"owner_missing_frames\": 2"));

  // Precision and recall still use fresh tracks only: the coasting track on frame 1 is not a hit
  REQUIRE(s.true_positives == 13);
  REQUIRE(s.false_negatives == 1);
  REQUIRE(s.false_positives == 2); // the stray track on frame 4, the track on nobody on frame 5
  REQUIRE(s.id_switches == 0);
}

TEST_CASE("A silent owner before the first correct lock is not counted as missing", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  const auto t = frame_of({person(1, 0, 0)}, 1);
  eval.add(t, {track(7, 0, 0)});    // no lock yet
  eval.add(t, {track(7, 0, 0)});    // no lock yet
  eval.add(t, {track(7, 0, 0)}, 7); // acquired
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.owner_missing_frames == 0);
  REQUIRE(s.owner_acquire_frames == 2);
}

TEST_CASE("A box that is not a number cannot pair with a track or disturb the other pairs",
          "[evaluation_multi]")
{
  const float inf = std::numeric_limits<float>::infinity();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  tc::MultiTrackEvaluator eval;
  eval.add(frame_of({person(1, nan, 0), person(2, 200, 0), person(3, 400, 0, inf, 100)}),
           {track(10, 0, 0), track(11, 200, 0), track(12, 400, 0)});
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.true_positives == 1); // only person 2
  REQUIRE(s.false_negatives == 2);
  REQUIRE(s.false_positives == 2);
  REQUIRE(s.precision == Approx(1.0 / 3.0));
}

TEST_CASE("Owner metrics are absent when no owner exists in the truth or the reports", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  eval.add(frame_of({person(1, 0, 0)}), {track(7, 0, 0)});
  const tc::MultiTrackScore s = eval.score();
  REQUIRE_FALSE(s.owner_scored);
  REQUIRE(s.metrics().count("owner_correct_frames") == 0);
}

TEST_CASE("Acquisition is zero when the first visible frame is already correct", "[evaluation_multi]")
{
  tc::MultiTrackEvaluator eval;
  eval.add(frame_of({person(1, 0, 0)}, 1), {track(7, 0, 0)}, 7);
  const tc::MultiTrackScore s = eval.score();
  REQUIRE(s.owner_acquired);
  REQUIRE(s.owner_acquire_frames == 0);
}

// ── Gestures ─────────────────────────────────────────────────────────────

namespace
{

tc::GestureWindow window(uint64_t start, uint64_t end, tc::IntentKind kind)
{
  tc::GestureWindow w;
  w.start = start;
  w.end = end;
  w.kind = kind;
  return w;
}

// Runs frames 0 .. frames-1 at 30 fps; `at` lists (frame, kind) for intents issued.
tc::GestureScore run_gestures(const std::vector<tc::GestureWindow>& windows, uint64_t frames,
                              const std::vector<std::pair<uint64_t, tc::IntentKind>>& at, uint64_t grace = 15)
{
  tc::GestureEvaluator eval(windows, 30.0, grace);
  for (uint64_t f = 0; f < frames; ++f)
  {
    std::vector<tc::Intent> issued;
    for (const auto& [frame, kind] : at)
    {
      if (frame == f)
      {
        issued.push_back(intent(kind));
      }
    }
    eval.add(f, issued);
  }
  return eval.score();
}

} // namespace

TEST_CASE("Gesture recall, false triggers, missed recalls and latency on a hand-scored clip",
          "[evaluation_multi]")
{
  using tc::IntentKind;
  const std::vector<tc::GestureWindow> windows = {
      window(100, 140, IntentKind::Recall),
      window(200, 230, IntentKind::Confirm),
      window(300, 320, IntentKind::PointLeft),
      window(500, 540, IntentKind::Recall),
  };
  const std::vector<std::pair<uint64_t, IntentKind>> at = {
      {110, IntentKind::Recall},     // inside the first window: detected after 10 frames
      {120, IntentKind::Recall},     // a repeat inside the same window: no effect
      {245, IntentKind::Confirm},    // 15 frames after the window ended: still detected (45 frames)
      {246, IntentKind::Confirm},    // one frame too late: false trigger
      {310, IntentKind::PointRight}, // wrong kind inside the point-left window: false trigger
      {700, IntentKind::Recall},     // outside every window: false trigger
      {720, IntentKind::Recall},     // 20 frames (under 1 s) after the last one: same trigger
      {751, IntentKind::Recall},     // 31 frames after 720: a new trigger
  };
  const tc::GestureScore s = run_gestures(windows, 900, at); // 900 frames at 30 fps = 30 s

  REQUIRE(s.events == 4);
  REQUIRE(s.detected_events == 2);
  REQUIRE(s.gesture_recall == Approx(0.5));
  REQUIRE(s.by_kind.at("recall").events == 2);
  REQUIRE(s.by_kind.at("recall").detected == 1);
  REQUIRE(s.by_kind.at("recall").recall == Approx(0.5));
  REQUIRE(s.by_kind.at("confirm").recall == Approx(1.0));
  REQUIRE(s.by_kind.at("point_left").detected == 0);
  REQUIRE(s.by_kind.count("point_right") == 0);
  REQUIRE(s.missed_recall == 1);
  REQUIRE(s.false_triggers == 4); // 246, 310, 700 (with 720), 751
  REQUIRE(s.false_confirm == 1);  // 246
  REQUIRE(s.false_point == 1);    // 310
  REQUIRE(s.false_recall == 2);   // 700 (with 720), 751
  REQUIRE(s.duration_s == Approx(30.0));
  REQUIRE(s.false_triggers_per_min == Approx(8.0));
  REQUIRE(s.mean_latency_frames == Approx(27.5)); // (10 + 45) / 2

  const auto m = s.metrics();
  REQUIRE(m.at("missed_recall") == 1.0);
  REQUIRE(m.at("false_triggers_per_min") == Approx(8.0));
  REQUIRE(m.at("recall_recall") == Approx(0.5));
  REQUIRE_THAT(s.json(), ContainsSubstring("\"missed_recall\": 1"));
}

TEST_CASE("Intents within one second of each other count as one false trigger", "[evaluation_multi]")
{
  using tc::IntentKind;
  const auto count = [](std::vector<uint64_t> frames)
  {
    std::vector<std::pair<uint64_t, IntentKind>> at;
    for (uint64_t f : frames)
    {
      at.emplace_back(f, IntentKind::Confirm);
    }
    return run_gestures({}, 200, at).false_triggers;
  };
  REQUIRE(count({10, 40}) == 1); // exactly 1 s apart
  REQUIRE(count({10, 41}) == 2); // just over
  REQUIRE(count({}) == 0);
}

namespace
{

struct FalseIntent
{
  uint64_t frame;
  tc::IntentKind kind;
  int track_id;
};

TEST_CASE(
    "Until taught gestures are scored, a taught intent counts as nothing and a taught window is refused",
    "[evaluation][gestures]")
{
  SECTION("a taught intent is not a false trigger of any fixed kind and does not detect a recall window")
  {
    tc::GestureWindow window;
    window.start = 10;
    window.end = 40;
    window.kind = tc::IntentKind::Recall;
    tc::GestureEvaluator eval({window}, 30.0);
    for (uint64_t f = 0; f < 100; ++f)
    {
      std::vector<tc::Intent> now;
      if (f == 20 || f == 80) // one inside the recall window, one outside every window
      {
        tc::Intent taught = intent(tc::IntentKind::Taught, 1);
        taught.name = "wing_up_left";
        now.push_back(taught);
      }
      eval.add(f, now);
    }
    const tc::GestureScore s = eval.score();
    REQUIRE(s.false_triggers == 0);
    REQUIRE(s.false_recall == 0);
    REQUIRE(s.false_confirm == 0);
    REQUIRE(s.false_point == 0);
    REQUIRE(s.metrics().at("recall_recall") == 0.0); // the window was not detected
  }

  SECTION("a ground-truth file with a taught window does not load")
  {
    const std::string path =
        write_temp("gest_taught.jsonl", "{\"start\":1,\"end\":9,\"gesture\":\"taught\",\"name\":\"x\"}\n");
    REQUIRE_THROWS_WITH(tc::load_gesture_truth(path), ContainsSubstring("unknown gesture 'taught'"));
  }

  SECTION("no gate metric is offered for taught gestures")
  {
    for (const std::string& name : tc::GestureScore::metric_names())
    {
      INFO(name);
      REQUIRE(name.find("taught") == std::string::npos);
    }
  }
}

// No windows at all, so every intent is false. 30 fps, 400 frames.
tc::GestureScore run_false(const std::vector<FalseIntent>& issued)
{
  tc::GestureEvaluator eval({}, 30.0);
  for (uint64_t f = 0; f < 400; ++f)
  {
    std::vector<tc::Intent> now;
    for (const FalseIntent& i : issued)
    {
      if (i.frame == f)
      {
        now.push_back(intent(i.kind, i.track_id));
      }
    }
    eval.add(f, now);
  }
  return eval.score();
}

} // namespace

TEST_CASE("A run of false intents cannot extend itself past one second from its first", "[evaluation_multi]")
{
  using tc::IntentKind;
  const auto count = [](std::vector<uint64_t> frames)
  {
    std::vector<FalseIntent> issued;
    for (uint64_t f : frames)
    {
      issued.push_back({f, IntentKind::Confirm, 1});
    }
    return run_false(issued).false_triggers;
  };
  REQUIRE(count({100, 130}) == 1);           // exactly 1 s after the first
  REQUIRE(count({100, 131}) == 2);           // just over
  REQUIRE(count({100, 127, 154, 181}) == 2); // every 0.9 s: runs start at 100 and 154
  REQUIRE(count({100, 120, 140, 160}) == 2); // 140 is over 1 s after 100: new run; 160 joins it
  REQUIRE(count({10, 40, 70}) == 2);         // was 1 when each intent extended the run
  REQUIRE(count({100, 150, 200, 250}) == 4); // 1.67 s apart: all separate
}

TEST_CASE("False intents of different kinds or from different people are separate false triggers",
          "[evaluation_multi]")
{
  using tc::IntentKind;
  SECTION("a confirm and a point-left 25 frames apart")
  {
    const auto s = run_false({{100, IntentKind::Confirm, 1}, {125, IntentKind::PointLeft, 1}});
    REQUIRE(s.false_triggers == 2);
    REQUIRE(s.false_confirm == 1);
    REQUIRE(s.false_point == 1);
    REQUIRE(s.false_recall == 0);
  }
  SECTION("the same kind from two track ids")
  {
    const auto s = run_false({{100, IntentKind::Confirm, 3}, {101, IntentKind::Confirm, 5}});
    REQUIRE(s.false_triggers == 2);
    REQUIRE(s.false_confirm == 2);
  }
  SECTION("the same kind from the same track id merges")
  {
    const auto s = run_false({{100, IntentKind::Confirm, 3}, {101, IntentKind::Confirm, 3}});
    REQUIRE(s.false_triggers == 1);
  }
  SECTION("interleaved runs of two kinds each merge on their own")
  {
    const auto s = run_false({{100, IntentKind::Recall, 1},
                              {110, IntentKind::Confirm, 1},
                              {120, IntentKind::Recall, 1},
                              {125, IntentKind::Confirm, 1},
                              {131, IntentKind::Recall, 1}}); // 31 after the recall run began
    REQUIRE(s.false_triggers == 3);
    REQUIRE(s.false_recall == 2);
    REQUIRE(s.false_confirm == 1);
  }
}

TEST_CASE("False triggers are counted per kind and exposed as metrics", "[evaluation_multi]")
{
  using tc::IntentKind;
  const auto s = run_false({{10, IntentKind::Recall, 1},
                            {10, IntentKind::Confirm, 1},
                            {10, IntentKind::PointLeft, 1},
                            {10, IntentKind::PointRight, 1},
                            {200, IntentKind::PointLeft, 1}});
  REQUIRE(s.false_triggers == 5);
  REQUIRE(s.false_recall == 1);
  REQUIRE(s.false_confirm == 1);
  REQUIRE(s.false_point == 3); // point_left and point_right together
  const auto m = s.metrics();
  REQUIRE(m.at("false_recall") == 1.0);
  REQUIRE(m.at("false_confirm") == 1.0);
  REQUIRE(m.at("false_point") == 3.0);
  REQUIRE(m.at("false_triggers") == 5.0);
  REQUIRE_THAT(s.json(), ContainsSubstring("\"false_point\": 3"));

  const auto names = tc::GestureScore::metric_names();
  REQUIRE(names.count("false_recall") == 1);
  REQUIRE(names.count("false_confirm") == 1);
  REQUIRE(names.count("false_point") == 1);
  REQUIRE(s.metrics().size() == run_false({}).metrics().size()); // always present, even at zero
  REQUIRE(run_false({}).metrics().at("false_point") == 0.0);
}

TEST_CASE("An intent just before a window is a false trigger and the event is missed", "[evaluation_multi]")
{
  const auto s =
      run_gestures({window(100, 140, tc::IntentKind::Recall)}, 300, {{99, tc::IntentKind::Recall}});
  REQUIRE(s.false_triggers == 1);
  REQUIRE(s.missed_recall == 1);
  REQUIRE(s.detected_events == 0);
  REQUIRE(s.mean_latency_frames == 0.0);
}

TEST_CASE("Grace frames are configurable", "[evaluation_multi]")
{
  const std::vector<tc::GestureWindow> w = {window(100, 140, tc::IntentKind::Recall)};
  REQUIRE(run_gestures(w, 300, {{150, tc::IntentKind::Recall}}, 10).detected_events == 1);
  REQUIRE(run_gestures(w, 300, {{151, tc::IntentKind::Recall}}, 10).detected_events == 0);
}

TEST_CASE("A window the run never reached is not counted as an event", "[evaluation_multi]")
{
  const auto s =
      run_gestures({window(100, 140, tc::IntentKind::Recall), window(5000, 5040, tc::IntentKind::Recall)},
                   300, {{105, tc::IntentKind::Recall}});
  REQUIRE(s.events == 1);
  REQUIRE(s.missed_recall == 0);
}

TEST_CASE("A gesture evaluation without frames scores zero", "[evaluation_multi]")
{
  const tc::GestureScore s = tc::GestureEvaluator({}, 30.0).score();
  REQUIRE(s.frames == 0);
  REQUIRE(s.false_triggers_per_min == 0.0);
  REQUIRE(s.gesture_recall == 0.0);
}

// ── Ground truth files ───────────────────────────────────────────────────

TEST_CASE("People ground truth files are parsed", "[evaluation_multi]")
{
  const auto path =
      write_temp("people_valid.jsonl",
                 "{\"index\": 0, \"people\": [{\"id\": 1, \"box\": [10, 20, 30, 40]}, "
                 "{\"id\": 2, \"box\": [100, 20, 30, 40]}], \"owner\": 1}\n"
                 "\n"
                 "{\"index\": 5, \"people\": []}\n"
                 "{\"index\": 6, \"people\": [{\"id\": 2, \"box\": [1, 2, 3, 4]}], \"owner\": null}\n");
  const auto truth = tc::load_people_truth(path);
  REQUIRE(truth.size() == 3);
  REQUIRE(truth.at(0).people.size() == 2);
  REQUIRE(truth.at(0).people[1].id == 2);
  REQUIRE(truth.at(0).people[0].box.width == Approx(30.0f));
  REQUIRE(truth.at(0).owner == std::optional<int>(1));
  REQUIRE(truth.at(5).people.empty());
  REQUIRE_FALSE(truth.at(5).owner.has_value());
  REQUIRE_FALSE(truth.at(6).owner.has_value());
}

TEST_CASE("Malformed people ground truth names the file and the line", "[evaluation_multi]")
{
  const std::string good = "{\"index\": 0, \"people\": [{\"id\": 1, \"box\": [1, 2, 3, 4]}]}\n";
  const auto fails_at_line_2 = [&](const char* name, const std::string& bad_line, const char* what)
  {
    const std::string path = write_temp(name, good + bad_line + "\n");
    INFO(what);
    REQUIRE_THROWS_WITH(tc::load_people_truth(path), ContainsSubstring("line 2") && ContainsSubstring(name));
  };

  fails_at_line_2("people_no_people.jsonl", "{\"index\": 1}", "missing people");
  fails_at_line_2("people_no_index.jsonl", "{\"people\": []}", "missing index");
  fails_at_line_2("people_neg_index.jsonl", "{\"index\": -1, \"people\": []}", "negative index");
  fails_at_line_2("people_text.jsonl", "this is not json", "not json");
  fails_at_line_2("people_zero_box.jsonl", "{\"index\": 1, \"people\": [{\"id\": 1, \"box\": [1, 2, 0, 4]}]}",
                  "zero width");
  fails_at_line_2("people_short_box.jsonl", "{\"index\": 1, \"people\": [{\"id\": 1, \"box\": [1, 2, 3]}]}",
                  "three numbers in box");
  fails_at_line_2("people_no_id.jsonl", "{\"index\": 1, \"people\": [{\"box\": [1, 2, 3, 4]}]}",
                  "missing id");
  fails_at_line_2(
      "people_dup_id.jsonl",
      "{\"index\": 1, \"people\": [{\"id\": 1, \"box\": [1, 2, 3, 4]}, {\"id\": 1, \"box\": [9, 9, 3, 4]}]}",
      "repeated id");
  fails_at_line_2("people_bad_owner.jsonl", "{\"index\": 1, \"people\": [], \"owner\": 3}",
                  "owner not present");
  fails_at_line_2("people_dup_index.jsonl", "{\"index\": 0, \"people\": []}", "repeated frame index");
}

TEST_CASE("Box values that are not finite or are absurdly large are refused", "[evaluation_multi]")
{
  const std::string good = "{\"index\": 0, \"people\": [{\"id\": 1, \"box\": [1, 2, 3, 4]}]}\n";
  const auto refused = [&](const char* name, const char* box)
  {
    const std::string path =
        write_temp(name, good + "{\"index\": 1, \"people\": [{\"id\": 1, \"box\": " + box + "}]}\n");
    INFO(box);
    REQUIRE_THROWS_WITH(tc::load_people_truth(path), ContainsSubstring("line 2") && ContainsSubstring(name));
  };
  refused("people_box_1e300.jsonl", "[1, 2, 1e300, 4]"); // inf as a float
  refused("people_box_1e400.jsonl", "[1, 2, 3, 1e400]"); // inf as a double
  refused("people_box_big_w.jsonl", "[1, 2, 1000001, 4]");
  refused("people_box_big_x.jsonl", "[-1000001, 2, 3, 4]");
  refused("people_box_big_y.jsonl", "[1, 2000000, 3, 4]");

  // The limit itself is allowed
  const auto truth = tc::load_people_truth(
      write_temp("people_box_limit.jsonl",
                 "{\"index\": 0, \"people\": [{\"id\": 1, \"box\": [-1000000, 0, 1000000, 4]}]}\n"));
  REQUIRE(truth.at(0).people[0].box.width == 1000000.0f);
}

TEST_CASE("Ground truth files over 64 MB or with a line over 1 MB are refused", "[evaluation_multi]")
{
  constexpr uintmax_t kMaxFile = 64ull * 1024 * 1024;
  constexpr size_t kMaxLine = 1024 * 1024;

  const auto sized_file = [](const char* name, uintmax_t size)
  {
    const std::string path = write_temp(name, "{\"index\": 0, \"people\": []}\n");
    std::filesystem::resize_file(path, size); // the tail is zero bytes; the size check comes first
    return path;
  };
  const std::string big_people = sized_file("people_too_big.jsonl", kMaxFile + 1);
  const std::string big_gestures = sized_file("gestures_too_big.jsonl", kMaxFile + 1);
  REQUIRE_THROWS_WITH(tc::load_people_truth(big_people),
                      ContainsSubstring("too large") && ContainsSubstring("people_too_big.jsonl"));
  REQUIRE_THROWS_WITH(tc::load_gesture_truth(big_gestures),
                      ContainsSubstring("too large") && ContainsSubstring("gestures_too_big.jsonl"));
  std::filesystem::remove(big_people);
  std::filesystem::remove(big_gestures);

  // A line is a valid JSON object padded with a long string value; `total` is its length
  const auto line_of = [](const std::string& head, const std::string& tail, size_t total)
  { return head + std::string(total - head.size() - tail.size(), 'x') + tail; };
  const std::string people_head = "{\"index\": 0, \"people\": [], \"note\": \"";
  const std::string gesture_head = "{\"start\": 1, \"end\": 5, \"gesture\": \"recall\", \"note\": \"";

  REQUIRE_THROWS_WITH(tc::load_people_truth(write_temp("people_long_line.jsonl",
                                                       line_of(people_head, "\"}", kMaxLine + 1) + "\n")),
                      ContainsSubstring("too long") && ContainsSubstring("people_long_line.jsonl") &&
                          ContainsSubstring("line 1"));
  REQUIRE_THROWS_WITH(tc::load_gesture_truth(write_temp("gest_long_line.jsonl",
                                                        line_of(gesture_head, "\"}", kMaxLine + 1) + "\n")),
                      ContainsSubstring("too long") && ContainsSubstring("gest_long_line.jsonl"));

  // Exactly 1 MB is still fine
  REQUIRE(
      tc::load_people_truth(write_temp("people_max_line.jsonl", line_of(people_head, "\"}", kMaxLine) + "\n"))
          .size() == 1);
  REQUIRE(
      tc::load_gesture_truth(write_temp("gest_max_line.jsonl", line_of(gesture_head, "\"}", kMaxLine) + "\n"))
          .size() == 1);
}

TEST_CASE("People ground truth files that cannot be used are refused", "[evaluation_multi]")
{
  REQUIRE_THROWS_WITH(tc::load_people_truth("no_such_people_truth.jsonl"), ContainsSubstring("cannot open"));
  REQUIRE_THROWS_WITH(tc::load_people_truth(write_temp("people_empty.jsonl", "\n")),
                      ContainsSubstring("no annotated frames"));
}

TEST_CASE("People ground truth survives a save and a load", "[evaluation_multi]")
{
  tc::PeopleTruthMap truth;
  truth[3] = frame_of({person(1, 10, 20, 30, 40), person(4, 100.5f, 20, 30, 40)}, 4);
  truth[9] = frame_of({});
  truth[12] = frame_of({person(1, 0, 0, 5, 5)});

  const std::string path = write_temp("people_roundtrip.jsonl", "old content that must go\n");
  tc::save_people_truth(truth, path);
  const auto back = tc::load_people_truth(path);

  REQUIRE(back.size() == 3);
  REQUIRE(back.at(3).people.size() == 2);
  REQUIRE(back.at(3).people[1].box.x == Approx(100.5f));
  REQUIRE(back.at(3).owner == std::optional<int>(4));
  REQUIRE(back.at(9).people.empty());
  REQUIRE_FALSE(back.at(12).owner.has_value());
  REQUIRE_THAT(read_all(path), ContainsSubstring("\"box\":[10,20,30,40]"));
  REQUIRE_FALSE(std::filesystem::exists(path + ".tmp"));
}

TEST_CASE("Saving to a place that cannot be written fails with an error", "[evaluation_multi]")
{
  tc::PeopleTruthMap truth;
  truth[0] = frame_of({});
  const auto blocker = write_temp("people_blocker.txt", "a file, not a directory");
  REQUIRE_THROWS_AS(tc::save_people_truth(truth, blocker + "/people.jsonl"), std::runtime_error);
}

TEST_CASE("Gesture ground truth files are parsed", "[evaluation_multi]")
{
  const auto windows = tc::load_gesture_truth(
      write_temp("gestures_valid.jsonl", "{\"start\": 300, \"end\": 320, \"gesture\": \"point_left\"}\n"
                                         "\n"
                                         "{\"start\": 100, \"end\": 140, \"gesture\": \"recall\"}\n"
                                         "{\"start\": 150, \"end\": 150, \"gesture\": \"confirm\"}\n"));
  REQUIRE(windows.size() == 3);
  REQUIRE(windows[0].start == 100); // sorted by start
  REQUIRE(windows[0].kind == tc::IntentKind::Recall);
  REQUIRE(windows[1].end == 150);
  REQUIRE(windows[2].kind == tc::IntentKind::PointLeft);
}

TEST_CASE("A gesture file without windows is valid", "[evaluation_multi]")
{
  REQUIRE(tc::load_gesture_truth(write_temp("gestures_none.jsonl", "\n")).empty());
}

TEST_CASE("Malformed gesture ground truth names the file and the line", "[evaluation_multi]")
{
  const std::string good = "{\"start\": 1, \"end\": 5, \"gesture\": \"recall\"}\n";
  const auto fails_at_line_2 = [&](const char* name, const std::string& bad_line, const char* what)
  {
    const std::string path = write_temp(name, good + bad_line + "\n");
    INFO(what);
    REQUIRE_THROWS_WITH(tc::load_gesture_truth(path), ContainsSubstring("line 2") && ContainsSubstring(name));
  };

  fails_at_line_2("gest_unknown.jsonl", "{\"start\": 1, \"end\": 5, \"gesture\": \"wave\"}", "unknown name");
  fails_at_line_2("gest_backwards.jsonl", "{\"start\": 9, \"end\": 5, \"gesture\": \"recall\"}",
                  "start after end");
  fails_at_line_2("gest_no_end.jsonl", "{\"start\": 9, \"gesture\": \"recall\"}", "missing end");
  fails_at_line_2("gest_no_name.jsonl", "{\"start\": 1, \"end\": 5}", "missing gesture");
  fails_at_line_2("gest_neg.jsonl", "{\"start\": -1, \"end\": 5, \"gesture\": \"recall\"}", "negative start");
  fails_at_line_2("gest_number.jsonl", "{\"start\": 1, \"end\": 5, \"gesture\": 3}", "gesture not a string");
  REQUIRE_THROWS_WITH(tc::load_gesture_truth("no_such_gestures.jsonl"), ContainsSubstring("cannot open"));
}

TEST_CASE("An unknown gesture name lists the accepted names", "[evaluation_multi]")
{
  REQUIRE_THROWS_WITH(tc::load_gesture_truth(write_temp(
                          "gest_names.jsonl", "{\"start\": 1, \"end\": 5, \"gesture\": \"wave\"}\n")),
                      ContainsSubstring("recall") && ContainsSubstring("point_right"));
}

TEST_CASE("Gesture ground truth survives a save and a load", "[evaluation_multi]")
{
  std::vector<tc::GestureWindow> windows;
  tc::add_gesture_window(windows, window(200, 230, tc::IntentKind::Confirm));
  tc::add_gesture_window(windows, window(100, 140, tc::IntentKind::Recall));
  const std::string path = write_temp("gestures_roundtrip.jsonl", "");
  tc::save_gesture_truth(windows, path);
  const auto back = tc::load_gesture_truth(path);
  REQUIRE(back.size() == 2);
  REQUIRE(back[0].kind == tc::IntentKind::Recall);
  REQUIRE(back[1].start == 200);
  REQUIRE_THAT(read_all(path), ContainsSubstring("\"gesture\":\"recall\""));
}

TEST_CASE("Gesture windows are added in order and removed by frame", "[evaluation_multi]")
{
  std::vector<tc::GestureWindow> windows;
  tc::add_gesture_window(windows, window(200, 230, tc::IntentKind::Confirm));
  tc::add_gesture_window(windows, window(100, 140, tc::IntentKind::Recall));
  REQUIRE(windows.front().start == 100);
  REQUIRE_THROWS_AS(tc::add_gesture_window(windows, window(9, 5, tc::IntentKind::Recall)),
                    std::invalid_argument);

  REQUIRE(tc::remove_gesture_windows_at(windows, 150) == 0);
  REQUIRE(tc::remove_gesture_windows_at(windows, 140) == 1); // the end frame is inside
  REQUIRE(windows.size() == 1);
  REQUIRE(windows.front().kind == tc::IntentKind::Confirm);
}

TEST_CASE("Gesture names match the intent names", "[evaluation_multi]")
{
  // tc_core cannot link tc_perception, so the name table in evaluation_multi.cpp repeats
  // to_string(IntentKind). This walks every IntentKind value from 0 up to the first one
  // to_string does not know, so a kind added to the enum (values stay consecutive) and to
  // to_string is checked here without editing this test. Still extend kExpectedKinds when a
  // kind is added: it pins how many kinds there are, and fails if one is dropped or skipped.
  constexpr int kExpectedKinds = 5;
  int checked = 0;
  for (int value = 0; value < 64; ++value)
  {
    const auto kind = static_cast<tc::IntentKind>(value);
    if (std::string(tc::to_string(kind)) == "unknown")
    {
      break;
    }
    INFO("IntentKind value " << value << " (" << tc::to_string(kind) << ")");
    if (kind == tc::IntentKind::Taught)
    {
      // Not scored until B9.5: no name in the table, so a "taught" window cannot be loaded
      REQUIRE(std::string(tc::gesture_name(kind)) == "unknown");
      REQUIRE_FALSE(tc::gesture_from_name("taught").has_value());
      ++checked;
      continue;
    }
    REQUIRE(std::string(tc::gesture_name(kind)) == tc::to_string(kind));
    REQUIRE(tc::gesture_from_name(tc::to_string(kind)) == std::optional<tc::IntentKind>(kind));
    ++checked;
  }
  REQUIRE(checked == kExpectedKinds);
  REQUIRE_FALSE(tc::gesture_from_name("wave").has_value());
}

// ── Editing helpers used by tiercel-annotate ───────────────────────────

TEST_CASE("Interpolating a person fills the frames between two keyframes", "[evaluation_multi]")
{
  tc::PeopleTruthMap truth;
  truth[10] = frame_of({person(1, 0, 0, 100, 100)});
  truth[12] = frame_of({person(2, 500, 500, 10, 10)}); // someone else, already annotated
  truth[14] = frame_of({person(1, 40, 20, 60, 100)});

  REQUIRE(tc::interpolate_person(truth, 1, 10, 14) == 3);

  const auto box_of = [&](uint64_t frame, int id)
  {
    const auto& people = truth.at(frame).people;
    const auto it =
        std::find_if(people.begin(), people.end(), [id](const tc::PersonTruth& p) { return p.id == id; });
    INFO("person " << id << " on frame " << frame);
    REQUIRE(it != people.end());
    return it->box;
  };
  // t = 0.25, 0.5, 0.75
  REQUIRE(box_of(11, 1) == cv::Rect2f(10, 5, 90, 100));
  REQUIRE(box_of(12, 1) == cv::Rect2f(20, 10, 80, 100));
  REQUIRE(box_of(13, 1) == cv::Rect2f(30, 15, 70, 100));
  REQUIRE(box_of(12, 2) == cv::Rect2f(500, 500, 10, 10)); // untouched
  REQUIRE(truth.at(12).people.size() == 2);
  REQUIRE(box_of(10, 1) == cv::Rect2f(0, 0, 100, 100));
}

TEST_CASE("Interpolation refuses frames that cannot be interpolated", "[evaluation_multi]")
{
  tc::PeopleTruthMap truth;
  truth[10] = frame_of({person(1, 0, 0)});
  truth[14] = frame_of({person(2, 0, 0)});
  REQUIRE_THROWS_AS(tc::interpolate_person(truth, 1, 10, 14), std::invalid_argument); // no id 1 at 14
  REQUIRE_THROWS_AS(tc::interpolate_person(truth, 1, 14, 10), std::invalid_argument); // backwards
  REQUIRE_THROWS_AS(tc::interpolate_person(truth, 1, 10, 99), std::invalid_argument); // no frame 99
  REQUIRE(truth.size() == 2);
}

TEST_CASE("Annotation editing helpers change only what they say", "[evaluation_multi]")
{
  tc::PeopleTruthMap truth;
  REQUIRE(tc::next_free_person_id(truth) == 1);

  tc::set_person_box(truth, 1, 0, cv::Rect2f(0, 0, 10, 10));
  tc::set_person_box(truth, 2, 0, cv::Rect2f(50, 0, 10, 10));
  tc::set_person_box(truth, 1, 0, cv::Rect2f(1, 1, 10, 10)); // replaces
  REQUIRE(truth.at(0).people.size() == 2);
  REQUIRE(truth.at(0).people[0].box.x == 1.0f);
  REQUIRE(tc::next_free_person_id(truth) == 3);

  REQUIRE_FALSE(tc::previous_people_frame(truth, 0).has_value());
  tc::copy_people_frame(truth, 0, 1);
  tc::copy_people_frame(truth, 1, 2);
  REQUIRE(truth.at(2).people.size() == 2);
  REQUIRE(tc::previous_people_frame(truth, 2) == std::optional<uint64_t>(1));
  REQUIRE_THROWS_AS(tc::copy_people_frame(truth, 77, 3), std::invalid_argument);
  REQUIRE(truth.count(3) == 0);

  tc::set_owner_from(truth, 2, 1);
  REQUIRE_FALSE(truth.at(0).owner.has_value());
  REQUIRE(truth.at(1).owner == std::optional<int>(2));
  REQUIRE(truth.at(2).owner == std::optional<int>(2));

  REQUIRE(tc::remove_person(truth, 2, 2)); // the owner leaves frame 2
  REQUIRE_FALSE(truth.at(2).owner.has_value());
  REQUIRE(truth.at(2).people.size() == 1);
  REQUIRE_FALSE(tc::remove_person(truth, 2, 2));
  REQUIRE(truth.at(1).owner == std::optional<int>(2)); // other frames unchanged

  // Owner is set only where the person is present
  tc::set_owner_from(truth, 2, 1);
  REQUIRE(truth.at(1).owner == std::optional<int>(2));
  REQUIRE_FALSE(truth.at(2).owner.has_value());

  REQUIRE(tc::previous_frame_with_person(truth, 2, 2) == std::optional<uint64_t>(1));
  REQUIRE_FALSE(tc::previous_frame_with_person(truth, 2, 0).has_value());

  // Everything the helpers make is a file the loader accepts
  const std::string path = write_temp("people_edited.jsonl", "");
  tc::save_people_truth(truth, path);
  REQUIRE(tc::load_people_truth(path).size() == 3);
}

// ── Metric names ─────────────────────────────────────────────────────────

TEST_CASE("Metric names are unique across the three evaluations and cover what is measured",
          "[evaluation_multi]")
{
  const auto tracking = tc::TrackingScore::metric_names();
  const auto multi = tc::MultiTrackScore::metric_names();
  const auto gesture = tc::GestureScore::metric_names();
  REQUIRE_FALSE(tracking.empty());
  REQUIRE_FALSE(multi.empty());
  REQUIRE_FALSE(gesture.empty());

  std::set<std::string> all;
  all.insert(tracking.begin(), tracking.end());
  all.insert(multi.begin(), multi.end());
  all.insert(gesture.begin(), gesture.end());
  REQUIRE(all.size() == tracking.size() + multi.size() + gesture.size());

  REQUIRE(tracking.count("success_auc") == 1);
  REQUIRE(multi.count("id_switches") == 1);
  REQUIRE(multi.count("count_in_range") == 1);
  REQUIRE(multi.count("owner_acquire_frames") == 1);
  REQUIRE(gesture.count("false_triggers_per_min") == 1);
  REQUIRE(gesture.count("missed_recall") == 1);
  REQUIRE(gesture.count("point_left_recall") == 1);

  // What an evaluation measures is always a name that a gate accepts
  tc::MultiTrackEvaluator eval;
  eval.add(frame_of({person(1, 0, 0)}, 1), {track(7, 0, 0)}, 7);
  eval.set_count(tc::PeopleCount{1, 1, tc::Validity::Fresh});
  for (const auto& [name, value] : eval.score().metrics())
  {
    INFO(name << " = " << value);
    REQUIRE(multi.count(name) == 1);
  }
  REQUIRE(eval.score().metrics().size() == multi.size());
}

TEST_CASE("The single-target score exposes its numbers as metrics", "[evaluation_multi]")
{
  tc::TrackingEvaluator eval;
  tc::GroundTruth gt;
  gt.box = cv::Rect2f(0, 0, 40, 40);
  tc::Detection d;
  d.bbox = cv::Rect(0, 0, 40, 40);
  d.centroid = cv::Point2f(20, 20);
  eval.add(gt, &d);
  eval.add(gt, nullptr);
  const auto score = eval.score();
  const auto m = score.metrics();
  REQUIRE(m.at("frames_scored") == 2.0);
  REQUIRE(m.at("losses") == 1.0);
  REQUIRE(m.at("mean_iou") == Approx(score.mean_iou));
  REQUIRE(m.at("success_auc") == Approx(score.success_auc));
  REQUIRE(m.size() == tc::TrackingScore::metric_names().size());
}
