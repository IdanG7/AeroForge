#include "../support/synthetic.hpp"
#include "../support/synthetic_people.hpp"
#include "tiercel/assignment.hpp"
#include "tiercel/config.hpp"
#include "tiercel/modules.hpp"
#include "tiercel/pipeline.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using Catch::Matchers::ContainsSubstring;

namespace
{

constexpr double kDt = 1.0 / 30.0;

tc::ModuleConfig config(tc::ConfigMap params = {})
{
  return {"tracker", "bytetrack", std::move(params)};
}

tc::Detection det(int x, int y, int w, int h, float score)
{
  tc::Detection d;
  d.bbox = {x, y, w, h};
  d.centroid = {x + w / 2.0f, y + h / 2.0f};
  d.score = score;
  return d;
}

// Person walking right at 60 px/s (2 px per frame at 30 fps)
tc::Detection walker(int frame, float score = 0.9f)
{
  return det(200 + 2 * frame, 150, 80, 200, score);
}

double iou(const cv::Rect& a, const cv::Rect& b)
{
  const double inter = static_cast<double>((a & b).area());
  const double uni = static_cast<double>(a.area()) + static_cast<double>(b.area()) - inter;
  return uni > 0.0 ? inter / uni : 0.0;
}

void require_ordered_unique_ids(const std::vector<tc::Detection>& out)
{
  for (size_t i = 1; i < out.size(); ++i)
  {
    REQUIRE(out[i - 1].id < out[i].id);
  }
}

} // namespace

TEST_CASE("Bytetrack parameters are validated", "[bytetrack][config]")
{
  SECTION("the defaults are accepted and the tracker names itself")
  {
    auto t = tc::make_bytetrack_tracker(config());
    REQUIRE(std::string(t->name()) == "bytetrack");
  }

  SECTION("bad values are refused with the key in the message")
  {
    struct Case
    {
      const char* key;
      tc::ConfigValue value;
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const std::vector<Case> cases = {
        {"high_thresh", 0.0},
        {"high_thresh", 1.5},
        {"high_thresh", nan},
        {"low_thresh", -0.1},
        {"low_thresh", 0.5},
        {"low_thresh", 0.7},
        {"match_iou", 0.0},
        {"match_iou", 1.2},
        {"low_match_iou", -1.0},
        {"new_track_thresh", 0.4},
        {"new_track_thresh", 1.1},
        {"min_hits", 0},
        {"min_hits", 2.5},
        {"max_coast_s", -1.0},
        {"max_coast_s", 601.0},
        {"max_coast_s", nan},
        {"max_coast_frames", 30}, // replaced by max_coast_s: refused, not silently
                                  // ignored
        {"max_tracks", 0},
        {"max_tracks", 1e12},
        {"high_thresh", std::string("high")},
    };
    for (const auto& c : cases)
    {
      INFO("key " << c.key);
      tc::ConfigMap params{{c.key, c.value}};
      REQUIRE_THROWS_AS(tc::make_bytetrack_tracker(config(params)), std::invalid_argument);
      REQUIRE_THROWS_WITH(tc::make_bytetrack_tracker(config(params)),
                          ContainsSubstring("bytetrack") && ContainsSubstring(c.key));
    }
  }

  SECTION("integer and floating-point spellings are both accepted")
  {
    REQUIRE_NOTHROW(
        tc::make_bytetrack_tracker(config({{"min_hits", 2}, {"max_tracks", 10.0}, {"high_thresh", 1}})));
  }
}

TEST_CASE("A single steady person gets one id that never changes and appears after min_hits frames",
          "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config());
  REQUIRE(t->update(kDt, {walker(0)}).empty());
  REQUIRE(t->update(kDt, {walker(1)}).empty());

  int id = -1;
  for (int f = 2; f < 120; ++f)
  {
    const auto out = t->update(kDt, {walker(f)});
    REQUIRE(out.size() == 1);
    if (id < 0)
    {
      id = out[0].id;
      REQUIRE(id >= 0);
    }
    REQUIRE(out[0].id == id);
    REQUIRE(out[0].validity == tc::Validity::Fresh);
    REQUIRE(out[0].score == 0.9f);
    REQUIRE(iou(out[0].bbox, walker(f).bbox) > 0.8);
    REQUIRE(std::abs(out[0].centroid.x - (out[0].bbox.x + out[0].bbox.width / 2.0f)) <= 1.0f);
  }
}

TEST_CASE("A track coasts as Predicted through a one second occlusion and comes back with the same id",
          "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config());
  int id = -1;
  int f = 0;
  for (; f < 30; ++f)
  {
    const auto out = t->update(kDt, {walker(f)});
    if (!out.empty())
    {
      id = out[0].id;
    }
  }
  REQUIRE(id >= 0);

  for (; f < 60; ++f) // 30 frames at 30 fps without a detection
  {
    const auto out = t->update(kDt, {});
    REQUIRE(out.size() == 1);
    REQUIRE(out[0].id == id);
    REQUIRE(out[0].validity == tc::Validity::Predicted);
    REQUIRE(out[0].score == 0.9f);
    // The prediction keeps walking with the person
    REQUIRE(iou(out[0].bbox, walker(f).bbox) > 0.5);
  }

  const auto back = t->update(kDt, {walker(f)});
  REQUIRE(back.size() == 1);
  REQUIRE(back[0].id == id);
  REQUIRE(back[0].validity == tc::Validity::Fresh);
}

TEST_CASE("A coasting track is dropped after max_coast_s and a returning person gets a new id", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config({{"max_coast_s", 5 * kDt}}));
  int id = -1;
  for (int f = 0; f < 10; ++f)
  {
    const auto out = t->update(kDt, {walker(f)});
    if (!out.empty())
    {
      id = out[0].id;
    }
  }
  for (int f = 0; f < 5; ++f)
  {
    REQUIRE(t->update(kDt, {}).size() == 1);
  }
  REQUIRE(t->update(kDt, {}).empty());

  int new_id = -1;
  for (int f = 16; f < 20; ++f)
  {
    const auto out = t->update(kDt, {walker(f)});
    if (!out.empty())
    {
      new_id = out[0].id;
    }
  }
  REQUIRE(new_id > id);
}

TEST_CASE("The coast limit is a time: the same occlusion is survived at 30 and at 10 frames per second",
          "[bytetrack]")
{
  // 1.2 s without a detection. With the old limit of 30 frames this track was dropped at
  // 30 fps (36 frames) and kept at 10 fps (12 frames).
  for (int fps : {30, 10})
  {
    INFO(fps << " fps");
    const double dt = 1.0 / fps;
    const int step = 30 / fps; // walker() frames per update, so the walking speed is the same
    auto t = tc::make_bytetrack_tracker(config());
    int id = -1;
    int f = 0;
    for (; f < 30; f += step)
    {
      const auto out = t->update(dt, {walker(f)});
      if (!out.empty())
      {
        id = out[0].id;
      }
    }
    REQUIRE(id >= 0);
    for (int n = 0; n < static_cast<int>(1.2 * fps); ++n, f += step)
    {
      REQUIRE(t->update(dt, {}).size() == 1);
    }
    const auto back = t->update(dt, {walker(f)});
    REQUIRE(back.size() == 1);
    REQUIRE(back[0].id == id);

    // and 1.6 s is too long at either rate
    for (int n = 0; n < static_cast<int>(1.6 * fps) + 1; ++n)
    {
      t->update(dt, {});
    }
    REQUIRE(t->update(dt, {}).empty());
  }
}

TEST_CASE("Frames with an unusable time step still count against the coast limit", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config());
  for (int f = 0; f < 10; ++f)
  {
    t->update(kDt, {walker(f)});
  }
  size_t alive = 1;
  int frames = 0;
  for (; frames < 200 && alive > 0; ++frames)
  {
    alive = t->update(0.0, {}).size();
  }
  REQUIRE(alive == 0);
  REQUIRE(frames <= 50); // 1.5 s at the nominal 30 fps, with a margin
}

TEST_CASE("advance() moves tracks on prediction without confirming, missing or dropping early", "[bytetrack]")
{
  SECTION("a person detected on every third frame gets one id and stays close to the truth")
  {
    auto t = tc::make_bytetrack_tracker(config());
    int id = -1;
    for (int f = 0; f < 150; ++f)
    {
      const bool detect = f % 3 == 0;
      const auto out = detect ? t->update(kDt, {walker(f)}) : t->advance(kDt);
      if (f < 6) // detections on frames 0, 3 and 6 confirm the track (min_hits = 3)
      {
        REQUIRE(out.empty());
        continue;
      }
      REQUIRE(out.size() == 1);
      if (id < 0)
      {
        id = out[0].id;
      }
      REQUIRE(out[0].id == id);
      REQUIRE(out[0].validity == (detect ? tc::Validity::Fresh : tc::Validity::Predicted));
      if (f >= 30) // once the velocity has settled
      {
        REQUIRE(iou(out[0].bbox, walker(f).bbox) > 0.8);
      }
    }
  }

  SECTION("a tentative track survives the frames in between, a one-off false positive still dies")
  {
    auto t = tc::make_bytetrack_tracker(config());
    t->update(kDt, {walker(0)});
    t->advance(kDt);
    t->advance(kDt);
    REQUIRE(t->update(kDt, {}).empty()); // looked for and not found: the tentative track goes
    for (int f = 4; f < 20; ++f)
    {
      REQUIRE((f % 3 == 0 ? t->update(kDt, {}) : t->advance(kDt)).empty());
    }
  }

  SECTION("a low-score detection still keeps a track that was matched on the previous detection frame")
  {
    auto t = tc::make_bytetrack_tracker(config());
    for (int f = 0; f < 30; ++f)
    {
      f % 3 == 0 ? t->update(kDt, {walker(f)}) : t->advance(kDt);
    }
    const auto out = t->update(kDt, {walker(30, 0.3f)});
    REQUIRE(out.size() == 1);
    REQUIRE(out[0].validity == tc::Validity::Fresh);
  }

  SECTION("time without a match adds up over advance() too, so a lost track is dropped on time")
  {
    auto t = tc::make_bytetrack_tracker(config());
    for (int f = 0; f < 10; ++f)
    {
      t->update(kDt, {walker(f)});
    }
    int frames = 0;
    while (frames < 200 && !(frames % 3 == 0 ? t->update(kDt, {}) : t->advance(kDt)).empty())
    {
      ++frames;
    }
    REQUIRE(frames >= 44); // 1.5 s at 30 fps is 45 frames
    REQUIRE(frames <= 46);
  }

  SECTION("a bad time step does not corrupt the tracks")
  {
    auto t = tc::make_bytetrack_tracker(config());
    for (int f = 0; f < 10; ++f)
    {
      t->update(kDt, {walker(f)});
    }
    for (double dt :
         {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    {
      const auto out = t->advance(dt);
      REQUIRE(out.size() == 1);
      REQUIRE(out[0].bbox.width > 0);
    }
  }
}

TEST_CASE("A low-score detection keeps an existing track alive but never starts one", "[bytetrack]")
{
  SECTION("keeps alive")
  {
    auto t = tc::make_bytetrack_tracker(config());
    int id = -1;
    int f = 0;
    for (; f < 10; ++f)
    {
      const auto out = t->update(kDt, {walker(f)});
      if (!out.empty())
      {
        id = out[0].id;
      }
    }
    for (; f < 100; ++f) // 3 s, longer than max_coast_s
    {
      const auto out = t->update(kDt, {walker(f, 0.3f)});
      REQUIRE(out.size() == 1);
      REQUIRE(out[0].id == id);
      REQUIRE(out[0].validity == tc::Validity::Fresh);
      REQUIRE(out[0].score == 0.3f);
    }
  }

  SECTION("never starts")
  {
    auto t = tc::make_bytetrack_tracker(config());
    for (int f = 0; f < 60; ++f)
    {
      REQUIRE(t->update(kDt, {walker(f, 0.3f)}).empty());
    }
  }

  SECTION("below low_thresh it does not even keep a track alive")
  {
    auto t = tc::make_bytetrack_tracker(config());
    for (int f = 0; f < 10; ++f)
    {
      t->update(kDt, {walker(f)});
    }
    const auto out = t->update(kDt, {walker(10, 0.05f)});
    REQUIRE(out.size() == 1);
    REQUIRE(out[0].validity == tc::Validity::Predicted);
  }
}

TEST_CASE("An isolated one-frame high-score false positive never becomes a track", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config());
  std::set<int> ids;
  for (int f = 0; f < 60; ++f)
  {
    std::vector<tc::Detection> dets{walker(f)};
    if (f % 7 == 3)
    {
      // A different place every time
      dets.push_back(det(700 + 13 * f, 50 + 5 * f, 60, 150, 0.95f));
    }
    for (const auto& d : t->update(kDt, dets))
    {
      ids.insert(d.id);
    }
  }
  REQUIRE(ids.size() == 1);
}

TEST_CASE("The number of tracks is capped by max_tracks", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config({{"max_tracks", 2}}));
  for (int f = 0; f < 10; ++f)
  {
    std::vector<tc::Detection> dets;
    for (int p = 0; p < 5; ++p)
    {
      dets.push_back(det(50 + 220 * p + f, 100, 80, 200, 0.9f));
    }
    REQUIRE(t->update(kDt, dets).size() <= 2);
  }
}

TEST_CASE("After reset the tracker is empty and ids keep increasing", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config());
  int first = -1;
  for (int f = 0; f < 5; ++f)
  {
    const auto out = t->update(kDt, {walker(f)});
    if (!out.empty())
    {
      first = out[0].id;
    }
  }
  t->reset();
  REQUIRE(t->update(kDt, {walker(5)}).empty());
  t->update(kDt, {walker(6)});
  const auto out = t->update(kDt, {walker(7)});
  REQUIRE(out.size() == 1);
  REQUIRE(out[0].id > first);
}

TEST_CASE("A time step of zero, negative, NaN or infinity does not crash or corrupt the track", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config());
  const double bad[] = {0.0, -0.5, std::numeric_limits<double>::quiet_NaN(),
                        std::numeric_limits<double>::infinity()};
  int id = -1;
  for (int f = 0; f < 80; ++f)
  {
    const double dt = f >= 10 && f % 5 == 0 ? bad[(f / 5) % 4] : kDt;
    const auto out = t->update(dt, f % 11 == 0 ? std::vector<tc::Detection>{} : std::vector{walker(f)});
    for (const auto& d : out)
    {
      REQUIRE(std::isfinite(d.centroid.x));
      REQUIRE(std::isfinite(d.centroid.y));
      REQUIRE(d.bbox.width > 0);
      REQUIRE(d.bbox.height > 0);
      if (f >= 10)
      {
        REQUIRE(d.id == id);
      }
      id = d.id;
    }
  }
  REQUIRE(id >= 0);
}

TEST_CASE("Detections with an empty box are ignored", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config({{"min_hits", 1}}));
  REQUIRE(t->update(kDt, {det(10, 10, 0, 50, 0.9f), det(10, 10, 50, -5, 0.9f)}).empty());
  tc::Detection nan_score = walker(0);
  nan_score.score = std::numeric_limits<float>::quiet_NaN();
  REQUIRE(t->update(kDt, {nan_score}).empty());
}

TEST_CASE("A tracker that was reset starts over on a person who is still there, with a new id", "[bytetrack]")
{
  // What the pipeline does after a gap in the frames: reset, then run the tracker on the next
  // frame as a first frame (a time step of zero)
  auto t = tc::make_bytetrack_tracker(config());
  auto person_a = [](int f) { return det(100 + f, 150, 80, 200, 0.9f); };
  auto person_b = [](int f) { return det(400 + f, 150, 80, 200, 0.9f); };

  int old_a = -1;
  int old_b = -1;
  for (int f = 0; f < 10; ++f)
  {
    const auto out = t->update(kDt, {person_a(f), person_b(f)});
    if (out.size() == 2)
    {
      old_a = out[0].id;
      old_b = out[1].id;
    }
  }
  REQUIRE(old_a >= 0);
  REQUIRE(old_b > old_a);

  t->reset();
  // Only A is still there. Hits count from this frame, B's track is gone.
  REQUIRE(t->update(0.0, {person_a(10)}).empty());
  REQUIRE(t->update(kDt, {person_a(11)}).empty());
  const auto out = t->update(kDt, {person_a(12)});
  REQUIRE(out.size() == 1);
  REQUIRE(out[0].id > old_b);
  REQUIRE(out[0].validity == tc::Validity::Fresh);
}

TEST_CASE("A first frame with a time step of zero counts as the first hit", "[bytetrack]")
{
  auto t = tc::make_bytetrack_tracker(config());
  REQUIRE(t->accepts_unusable_dt());
  // The pipeline runs a tracker on such a frame only when it says so, and the Kalman tracker does not
  REQUIRE_FALSE(tc::make_kalman_tracker(0.02, 0.2)->accepts_unusable_dt());
  REQUIRE(t->update(0.0, {walker(0)}).empty());
  REQUIRE(t->update(kDt, {walker(1)}).empty());
  const auto out = t->update(kDt, {walker(2)}); // third hit: min_hits = 3
  REQUIRE(out.size() == 1);
  REQUIRE(out[0].id >= 0);
}

namespace
{

// A green ball the colorball detector finds, tracked by the tracker under test as if it were
// a person. The detector needs no model file, so the pipeline's handling of time can be
// tested without one.
tc::Pipeline make_ball_pipeline(const char* tracker_type)
{
  const std::string yaml = std::string(R"(
pipeline:
  modules:
    - name: detector
      type: colorball
      params: { hsv_lo: [30, 120, 80], hsv_hi: [90, 255, 255], min_area_px: 200 }
    - name: tracker
      type: )") + tracker_type +
                           "\n";
  return tc::Pipeline(tc::parse_config(yaml, "test"));
}

tc::PipelineOutput step_at(tc::Pipeline& pipeline, double timestamp_s, bool ball = true)
{
  tc::Frame frame;
  frame.timestamp_s = timestamp_s;
  frame.img = ball ? synth::ball_frame(cv::Point(300, 240), 30)
                   : cv::Mat(synth::kHeight, synth::kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
  return pipeline.step(frame, tc::Telemetry{}, false);
}

// Frames at 30 fps from `start_s`; returns the output of the last one
tc::PipelineOutput run_steady(tc::Pipeline& pipeline, double start_s, int frames)
{
  tc::PipelineOutput out;
  for (int i = 0; i < frames; ++i)
  {
    out = step_at(pipeline, start_s + i / 30.0);
  }
  return out;
}

} // namespace

TEST_CASE("In a pipeline bytetrack counts hits from the first frame, not from the second",
          "[bytetrack][pipeline]")
{
  auto pipeline = make_ball_pipeline("bytetrack");
  // Not the raw detection (it has no track id yet), and the third frame is the third hit
  REQUIRE(step_at(pipeline, 0.0).tracked.empty());
  REQUIRE(step_at(pipeline, 1.0 / 30.0).tracked.empty());
  const auto out = step_at(pipeline, 2.0 / 30.0);
  REQUIRE(out.tracked.size() == 1);
  REQUIRE(out.tracked[0].validity == tc::Validity::Fresh);
}

TEST_CASE("In a pipeline a repeated timestamp is not a gap: the track and its id stay",
          "[bytetrack][pipeline]")
{
  auto pipeline = make_ball_pipeline("bytetrack");
  const auto before = run_steady(pipeline, 0.0, 10); // the last frame is at 0.3 s
  REQUIRE(before.tracked.size() == 1);
  const int id = before.tracked[0].id;

  for (int i = 0; i < 5; ++i) // a source that repeats a timestamp must not lose its tracks
  {
    const auto same = step_at(pipeline, 0.3);
    REQUIRE(same.tracked.size() == 1);
    REQUIRE(same.tracked[0].id == id);
  }
  const auto after = step_at(pipeline, 0.3 + 1.0 / 30.0);
  REQUIRE(after.tracked.size() == 1);
  REQUIRE(after.tracked[0].id == id);
}

TEST_CASE("In a pipeline a gap in the frames starts the bytetrack tracks over", "[bytetrack][pipeline]")
{
  struct Gap
  {
    const char* what;
    double next_s; // timestamp of the first frame after the 10 steady ones (the last is at 0.3 s)
  };
  const Gap gaps[] = {{"2 s forward", 2.3}, {"1.5 s forward", 1.8}, {"timestamp goes back", 0.0}};
  // Plain blocks, not SECTIONs: a SECTION inside a loop runs for the first iteration only
  for (const auto& gap : gaps)
  {
    INFO(gap.what);
    {
      INFO("a person who is still there gets a new id, after min_hits frames");
      auto pipeline = make_ball_pipeline("bytetrack");
      const auto before = run_steady(pipeline, 0.0, 10);
      REQUIRE(before.tracked.size() == 1);
      const int old_id = before.tracked[0].id;
      REQUIRE(old_id >= 0);
      REQUIRE(step_at(pipeline, gap.next_s).tracked.empty());
      REQUIRE(step_at(pipeline, gap.next_s + 1.0 / 30.0).tracked.empty());
      const auto out = step_at(pipeline, gap.next_s + 2.0 / 30.0);
      REQUIRE(out.tracked.size() == 1);
      REQUIRE(out.tracked[0].id > old_id);
      REQUIRE(out.tracked[0].validity == tc::Validity::Fresh);
    }
    {
      INFO("a person who is gone is not carried across the gap by a coasting track");
      auto pipeline = make_ball_pipeline("bytetrack");
      REQUIRE(run_steady(pipeline, 0.0, 10).tracked.size() == 1);
      for (int i = 0; i < 5; ++i)
      {
        REQUIRE(step_at(pipeline, gap.next_s + i / 30.0, false).tracked.empty());
      }
    }
  }
}

TEST_CASE("In a pipeline one frame with a timestamp that is not a number costs one restart, not two",
          "[bytetrack][pipeline]")
{
  auto pipeline = make_ball_pipeline("bytetrack");
  REQUIRE(run_steady(pipeline, 0.0, 10).tracked.size() == 1); // the last frame is at 0.3 s

  // The bad frame restarts the tracks and counts as their first frame; the two good frames
  // after it complete min_hits = 3
  REQUIRE(step_at(pipeline, std::numeric_limits<double>::quiet_NaN()).tracked.empty());
  REQUIRE(step_at(pipeline, 0.3 + 1.0 / 30.0).tracked.empty());
  REQUIRE(step_at(pipeline, 0.3 + 2.0 / 30.0).tracked.size() == 1);
}

TEST_CASE("Trackers other than bytetrack are not run on a frame with an unusable time step", "[pipeline]")
{
  auto pipeline = make_ball_pipeline("kalman");
  const auto first = step_at(pipeline, 0.0);
  REQUIRE(first.detections.size() == 1);
  REQUIRE(first.tracked.size() == 1);
  REQUIRE(first.tracked[0].bbox == first.detections[0].bbox);

  run_steady(pipeline, 1.0 / 30.0, 10);
  const auto after_gap = step_at(pipeline, 5.0);
  REQUIRE(after_gap.tracked.size() == 1);
  REQUIRE(after_gap.tracked[0].bbox == after_gap.detections[0].bbox);
  REQUIRE(after_gap.tracked[0].id == after_gap.detections[0].id);
}

namespace
{

struct Metrics
{
  long truth_boxes{0};
  long matched{0};
  long id_switches{0};
  long false_outputs{0};
};

// Pair truth with output by IoU >= 0.5 (cost 1 - IoU <= 0.5). A truth id whose matched
// output id differs from the one it last had counts as one ID switch.
void score_frame(const std::vector<synth_people::TruthBox>& truth, const std::vector<tc::Detection>& out,
                 std::map<int, int>& last_output_id, Metrics& m)
{
  std::vector<std::vector<double>> cost(truth.size(), std::vector<double>(out.size()));
  for (size_t i = 0; i < truth.size(); ++i)
  {
    for (size_t j = 0; j < out.size(); ++j)
    {
      cost[i][j] = 1.0 - iou(truth[i].box, out[j].bbox);
    }
  }
  const auto pairs = tc::solve_assignment(cost, 0.5);
  m.truth_boxes += static_cast<long>(truth.size());
  long matched = 0;
  for (size_t i = 0; i < truth.size(); ++i)
  {
    if (pairs[i] < 0)
    {
      continue;
    }
    ++matched;
    const int out_id = out[static_cast<size_t>(pairs[i])].id;
    auto it = last_output_id.find(truth[i].id);
    if (it != last_output_id.end() && it->second != out_id)
    {
      ++m.id_switches;
    }
    last_output_id[truth[i].id] = out_id;
  }
  m.matched += matched;
  m.false_outputs += static_cast<long>(out.size()) - matched;
}

// The 20 seeded scenes, with the detector run on one frame in `detect_every`
Metrics run_scenes(int detect_every, double& update_s, long& updates)
{
  Metrics m;
  for (uint32_t seed = 1; seed <= 20; ++seed)
  {
    synth_people::Options opt;
    opt.seed = seed;
    opt.people = 3 + static_cast<int>(seed % 4); // 3 to 6 people
    const auto scene = synth_people::make_scene(opt);

    auto t = tc::make_bytetrack_tracker(config());
    std::map<int, int> last_output_id;
    std::set<int> live_before;
    int max_id = -1;
    int index = 0;
    for (const auto& frame : scene)
    {
      const auto start = std::chrono::steady_clock::now();
      const auto out =
          index++ % detect_every == 0 ? t->update(frame.dt_s, frame.detections) : t->advance(frame.dt_s);
      update_s += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      ++updates;

      require_ordered_unique_ids(out);
      std::set<int> live;
      for (const auto& d : out)
      {
        // An id that was not output last frame is new and larger than every earlier id, so
        // an id is never reused once its track has gone
        if (live_before.count(d.id) == 0)
        {
          REQUIRE(d.id > max_id);
        }
        live.insert(d.id);
        max_id = std::max(max_id, d.id);
      }
      live_before = live;
      score_frame(frame.truth, out, last_output_id, m);
    }
  }
  return m;
}

} // namespace

TEST_CASE("Over seeded synthetic scenes ID switches stay rare and recall stays high", "[bytetrack][measured]")
{
  double update_s = 0.0;
  long updates = 0;
  const Metrics m = run_scenes(1, update_s, updates);

  const double recall = static_cast<double>(m.matched) / static_cast<double>(m.truth_boxes);
  std::cout << "bytetrack synthetic: truth boxes " << m.truth_boxes << ", recall " << recall
            << ", ID switches " << m.id_switches << ", false outputs " << m.false_outputs << ", mean update "
            << 1e6 * update_s / static_cast<double>(updates) << " us over " << updates << " updates\n";

  // Measured with the default parameters (MSVC 2022, RelWithDebInfo, 2026-11-30): 27000 truth
  // boxes, recall 0.9897, 10 ID switches, 14 false outputs. All 10 switches are swaps while
  // two boxes overlap (two scenes). With the earlier limit of 30 frames instead of
  // max_coast_s = 1.5 there were 20: the other 10 were people coming back from a 1 s occlusion
  // that, with frame-time jitter and a nearby missed detection, ran past 30 frames.
  // Asserted with a margin: at most 20 switches, recall at least 0.98, at most 40 false outputs.
  CHECK(m.id_switches <= 20);
  CHECK(recall >= 0.98);
  CHECK(m.false_outputs <= 40);
}

TEST_CASE("Detecting on every second, third or fifth frame: what the tracker loses", "[bytetrack][measured]")
{
  for (int every : {2, 3, 5})
  {
    double update_s = 0.0;
    long updates = 0;
    const Metrics m = run_scenes(every, update_s, updates);
    const double recall = static_cast<double>(m.matched) / static_cast<double>(m.truth_boxes);
    std::cout << "bytetrack synthetic, detect every " << every << ": truth boxes " << m.truth_boxes
              << ", recall " << recall << ", ID switches " << m.id_switches << ", false outputs "
              << m.false_outputs << "\n";
    // Measured (same build, same scenes, ~30 fps; a predicted box counts when it overlaps the
    // true one at IoU 0.5):
    //   every 2: recall 0.9800, 14 ID switches,  77 false outputs
    //   every 3: recall 0.9667,  8 ID switches, 154 false outputs
    //   every 5: recall 0.9416, 22 ID switches, 113 false outputs
    // against 0.9897, 10 and 14 when detecting on every frame. The false outputs are
    // predictions that drifted off a person who turned or stopped between detections.
    // Asserted with a margin, the same for all three.
    CHECK(recall >= 0.92);
    CHECK(m.id_switches <= 40);
    CHECK(m.false_outputs <= 250);
  }
}
