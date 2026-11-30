#include "people_counter.hpp"
#include "tiercel/config.hpp"
#include "tiercel/perception.hpp"

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using Catch::Matchers::ContainsSubstring;

namespace
{

tc::Detection person(int id, float x, float y, tc::Validity validity = tc::Validity::Fresh)
{
  tc::Detection d;
  d.id = id;
  d.bbox = cv::Rect(static_cast<int>(x) - 20, static_cast<int>(y) - 50, 40, 100); // centre (x, y)
  d.centroid = cv::Point2f(x, y);
  d.validity = validity;
  return d;
}

// Feeds one track id, steady at (x, y), at 4 frames per second from `from_s` to `to_s`
void feed(tc::PeopleCounter& counter, int id, float x, float y, double from_s, double to_s)
{
  for (double t = from_s; t <= to_s + 1e-9; t += 0.25)
  {
    counter.update(t, {person(id, x, y)});
  }
}

// Feeds several tracks together; each is {id, x, y}
struct Spot
{
  int id;
  float x;
  float y;
};

void feed_together(tc::PeopleCounter& counter, const std::vector<Spot>& spots, double from_s, double to_s)
{
  for (double t = from_s; t <= to_s + 1e-9; t += 0.25)
  {
    std::vector<tc::Detection> dets;
    for (const auto& s : spots)
    {
      dets.push_back(person(s.id, s.x, s.y));
    }
    counter.update(t, dets);
  }
}

} // namespace

TEST_CASE("The people count is a range from track ids and boxes", "[perception][people]")
{
  tc::PeopleCounter counter;

  SECTION("nobody gives zero and zero")
  {
    counter.update(0.0, {});
    REQUIRE(counter.count().low == 0);
    REQUIRE(counter.count().high == 0);
    REQUIRE_FALSE(counter.has_seen_track());
  }

  SECTION("one steady person gives one")
  {
    feed(counter, 1, 300, 200, 0.0, 2.0);
    REQUIRE(counter.count().low == 1);
    REQUIRE(counter.count().high == 1);
    REQUIRE(counter.has_seen_track());
  }

  SECTION("a track seen for less than min_track_s is not counted")
  {
    feed(counter, 1, 300, 200, 0.0, 0.25);
    REQUIRE(counter.count().high == 0);
    REQUIRE(counter.count().low == 0);
    REQUIRE(counter.has_seen_track());
  }

  SECTION("a track seen for exactly min_track_s is counted")
  {
    feed(counter, 1, 300, 200, 0.0, 0.5);
    REQUIRE(counter.count().high == 1);
  }

  SECTION("a track that was only ever predicted is not counted")
  {
    for (double t = 0.0; t <= 2.0; t += 0.25)
    {
      counter.update(t, {person(1, 300, 200, tc::Validity::Predicted)});
    }
    REQUIRE(counter.count().high == 0);
  }

  SECTION("predicted frames count towards the time a track has been seen")
  {
    counter.update(0.0, {person(1, 300, 200)});
    counter.update(0.25, {person(1, 300, 200, tc::Validity::Predicted)});
    counter.update(0.5, {person(1, 300, 200, tc::Validity::Predicted)});
    REQUIRE(counter.count().high == 1);
  }

  SECTION("two people at once give two and two")
  {
    feed_together(counter, {{1, 100, 200}, {2, 600, 200}}, 0.0, 2.0);
    REQUIRE(counter.count().low == 2);
    REQUIRE(counter.count().high == 2);
  }

  SECTION("two people seen in turn, far apart, give two and two")
  {
    feed(counter, 1, 100, 200, 0.0, 2.0);
    feed(counter, 2, 900, 200, 2.25, 4.0);
    REQUIRE(counter.count().low == 2);
    REQUIRE(counter.count().high == 2);
  }

  SECTION("a track that breaks and restarts nearby within the gap may be one person")
  {
    feed(counter, 1, 300, 200, 0.0, 2.0);
    feed(counter, 2, 330, 200, 3.0, 5.0); // 1 s later, 30 px away
    REQUIRE(counter.count().high == 2);
    REQUIRE(counter.count().low == 1);
  }

  SECTION("the same restart far away is two people")
  {
    feed(counter, 1, 300, 200, 0.0, 2.0);
    feed(counter, 2, 700, 200, 3.0, 5.0);
    REQUIRE(counter.count().high == 2);
    REQUIRE(counter.count().low == 2);
  }

  SECTION("the same restart after the gap is two people")
  {
    feed(counter, 1, 300, 200, 0.0, 2.0);
    feed(counter, 2, 330, 200, 4.5, 6.0); // 2.5 s later
    REQUIRE(counter.count().high == 2);
    REQUIRE(counter.count().low == 2);
  }

  SECTION("a track that overlaps another in time is not a restart of it")
  {
    feed_together(counter, {{1, 300, 200}, {2, 330, 200}}, 0.0, 2.0);
    REQUIRE(counter.count().low == 2);
    REQUIRE(counter.count().high == 2);
  }

  SECTION("a track that is seen again after the newcomer started did not end")
  {
    feed(counter, 1, 300, 200, 0.0, 2.0);
    feed(counter, 2, 330, 200, 3.0, 5.0);
    counter.update(5.25, {person(1, 300, 200)}); // 1 was still there
    REQUIRE(counter.count().high == 2);
    REQUIRE(counter.count().low == 2);
  }

  SECTION("three ended tracks cannot all explain one newcomer")
  {
    feed_together(counter, {{1, 300, 200}, {2, 310, 200}, {3, 320, 200}}, 0.0, 1.0);
    feed(counter, 4, 315, 200, 2.0, 3.0);
    REQUIRE(counter.count().high == 4);
    REQUIRE(counter.count().low == 3);
  }

  SECTION("one ended track cannot explain two newcomers")
  {
    tc::PeopleCounter wide(tc::PeopleCounterParams{0.5, 5.0, 80.0});
    feed(wide, 1, 300, 200, 0.0, 1.0);
    feed(wide, 2, 360, 200, 2.0, 3.0); // near where 1 ended
    feed(wide, 3, 240, 200, 3.5, 4.5); // also near where 1 ended, 120 px from 2
    REQUIRE(wide.count().high == 3);
    REQUIRE(wide.count().low == 2);
  }

  SECTION("entries with an id below 0 are ignored")
  {
    for (double t = 0.0; t <= 2.0; t += 0.25)
    {
      counter.update(t, {person(-1, 300, 200), person(-1, 600, 200)});
    }
    REQUIRE(counter.count().high == 0);
    REQUIRE(counter.count().low == 0);
    REQUIRE_FALSE(counter.has_seen_track());
  }

  SECTION("reset forgets everything")
  {
    feed_together(counter, {{1, 100, 200}, {2, 600, 200}}, 0.0, 2.0);
    counter.reset();
    REQUIRE(counter.count().high == 0);
    REQUIRE(counter.count().low == 0);
    REQUIRE_FALSE(counter.has_seen_track());
    // and a reused id is a new track, not a continuation
    feed(counter, 1, 300, 200, 10.0, 10.25);
    REQUIRE(counter.count().high == 0);
  }

  SECTION("the parameters change what counts")
  {
    tc::PeopleCounter strict(tc::PeopleCounterParams{2.0, 2.0, 80.0});
    feed(strict, 1, 300, 200, 0.0, 1.5);
    REQUIRE(strict.count().high == 0);

    tc::PeopleCounter tight(tc::PeopleCounterParams{0.5, 2.0, 10.0});
    feed(tight, 1, 300, 200, 0.0, 2.0);
    feed(tight, 2, 330, 200, 3.0, 5.0);
    REQUIRE(tight.count().low == 2);
  }
}

namespace
{

tc::ModuleConfig module_config(const std::string& key = "", double value = 0.0)
{
  tc::ModuleConfig config;
  config.name = "people_count";
  config.type = "people_count";
  if (!key.empty())
  {
    config.params[key] = value;
  }
  return config;
}

tc::Frame frame_at(double t)
{
  tc::Frame frame;
  frame.timestamp_s = t;
  return frame;
}

} // namespace

TEST_CASE("The people count module validates its parameters", "[perception][people][failure]")
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  for (const char* key : {"min_track_s", "merge_gap_s", "merge_px"})
  {
    for (const double bad : {-1.0, nan, inf})
    {
      INFO(key << " = " << bad);
      REQUIRE_THROWS_AS(tc::make_people_count_module(module_config(key, bad)), std::invalid_argument);
      REQUIRE_THROWS_WITH(tc::make_people_count_module(module_config(key, bad)), ContainsSubstring(key));
    }
    REQUIRE_NOTHROW(tc::make_people_count_module(module_config(key, 0.0)));
  }

  REQUIRE_NOTHROW(tc::make_people_count_module(module_config()));
}

TEST_CASE("The people count module writes the count and its validity", "[perception][people]")
{
  auto module = tc::make_people_count_module(module_config());
  REQUIRE(std::string(module->name()) == "people_count");

  SECTION("without any track the count is zero and stale")
  {
    tc::PerceptionOutput out;
    module->update(frame_at(0.0), {person(-1, 300, 200)}, out);
    REQUIRE(out.count.has_value());
    REQUIRE(out.count->low == 0);
    REQUIRE(out.count->high == 0);
    REQUIRE(out.count->validity == tc::Validity::Stale);
  }

  SECTION("with tracks the count is fresh and uses the frame time")
  {
    tc::PerceptionOutput out;
    for (int i = 0; i <= 8; ++i)
    {
      out = tc::PerceptionOutput{};
      module->update(frame_at(i * 0.25), {person(1, 100, 200), person(2, 600, 200), person(-1, 900, 200)},
                     out);
    }
    REQUIRE(out.count.has_value());
    REQUIRE(out.count->low == 2);
    REQUIRE(out.count->high == 2);
    REQUIRE(out.count->validity == tc::Validity::Fresh);
  }

  SECTION("a track seen once makes the count fresh even before it is counted")
  {
    tc::PerceptionOutput out;
    module->update(frame_at(0.0), {person(1, 100, 200)}, out);
    REQUIRE(out.count->high == 0);
    REQUIRE(out.count->validity == tc::Validity::Fresh);
  }

  SECTION("reset returns to stale")
  {
    tc::PerceptionOutput out;
    module->update(frame_at(0.0), {person(1, 100, 200)}, out);
    module->reset();
    out = tc::PerceptionOutput{};
    module->update(frame_at(1.0), {}, out);
    REQUIRE(out.count->validity == tc::Validity::Stale);
    REQUIRE(out.count->high == 0);
  }
}

namespace
{

// A small random source whose results do not depend on the standard library (the
// <random> distributions give different numbers on different compilers; mt19937 does not).
class Random
{
public:
  explicit Random(uint32_t seed) : engine_(seed) {}

  double uniform(double lo, double hi)
  {
    return lo + (hi - lo) * (static_cast<double>(engine_()) / 4294967296.0);
  }
  int integer(int lo, int hi)
  {
    return lo + static_cast<int>(engine_() % static_cast<uint32_t>(hi - lo + 1));
  }
  double gaussian(double sigma)
  {
    double sum = 0.0;
    for (int i = 0; i < 12; ++i)
    {
      sum += uniform(0.0, 1.0);
    }
    return (sum - 6.0) * sigma;
  }

private:
  std::mt19937 engine_;
};

struct Segment
{
  int id;
  double from_s;
  double to_s;
  double x0, y0, vx, vy; // the person's position at time 0 and velocity, px and px/s
};

struct Scenario
{
  int people{0};
  std::vector<Segment> segments;
  double end_s{0.0};
};

constexpr double kFrameS = 0.1;

// People walk at constant velocity for a random interval. Each one's track is split 0 to 2
// times (a new id after a gap of 0.2 to 1.5 s, picked up where the walk has taken them),
// and there are a few short false tracks.
Scenario make_scenario(Random& rng)
{
  Scenario s;
  s.people = rng.integer(1, 6);
  int next_id = 0;
  for (int p = 0; p < s.people; ++p)
  {
    const double start = rng.uniform(0.0, 20.0);
    const double length = rng.uniform(4.0, 12.0);
    const double x0 = rng.uniform(100.0, 1100.0);
    const double y0 = rng.uniform(100.0, 600.0);
    const double vx = rng.uniform(-40.0, 40.0);
    const double vy = rng.uniform(-40.0, 40.0);

    // Every piece of track lasts at least 1 s, so the splits that fit in the interval
    int splits = rng.integer(0, 2);
    std::vector<double> gaps;
    double gap_total = 0.0;
    for (int i = 0; i < splits; ++i)
    {
      gaps.push_back(rng.uniform(0.2, 1.5));
      gap_total += gaps.back();
    }
    while (!gaps.empty() && length - gap_total < 1.0 * static_cast<double>(gaps.size() + 1))
    {
      gap_total -= gaps.back();
      gaps.pop_back();
    }
    splits = static_cast<int>(gaps.size());

    // Spread the time that is not gap over the pieces, 1 s minimum each
    const int pieces = splits + 1;
    std::vector<double> lengths(static_cast<size_t>(pieces), 1.0);
    double spare = length - gap_total - static_cast<double>(pieces);
    for (int i = 0; i < pieces - 1; ++i)
    {
      const double extra = rng.uniform(0.0, spare);
      lengths[static_cast<size_t>(i)] += extra;
      spare -= extra;
    }
    lengths.back() += spare;

    double t = start;
    for (int i = 0; i < pieces; ++i)
    {
      s.segments.push_back({next_id++, t, t + lengths[static_cast<size_t>(i)], x0, y0, vx, vy});
      t += lengths[static_cast<size_t>(i)];
      if (i < splits)
      {
        t += gaps[static_cast<size_t>(i)];
      }
    }
    s.end_s = std::max(s.end_s, t);
  }

  // False tracks: a few frames at a random place, always shorter than min_track_s
  const int false_tracks = rng.integer(0, 3);
  for (int i = 0; i < false_tracks; ++i)
  {
    const double from = rng.uniform(0.0, s.end_s);
    s.segments.push_back({next_id++, from, from + kFrameS * rng.integer(0, 3), rng.uniform(100.0, 1100.0),
                          rng.uniform(100.0, 600.0), 0.0, 0.0});
  }
  return s;
}

tc::PeopleCountRange run(const Scenario& s, Random& rng)
{
  tc::PeopleCounter counter;
  const int frames = static_cast<int>(std::ceil((s.end_s + 1.0) / kFrameS));
  for (int f = 0; f <= frames; ++f)
  {
    const double t = f * kFrameS;
    std::vector<tc::Detection> dets;
    for (const auto& seg : s.segments)
    {
      if (t >= seg.from_s - 1e-9 && t <= seg.to_s + 1e-9)
      {
        // Drawn in separate statements, y first: as two arguments of one call the order is
        // the compiler's choice (MSVC took y first, Clang x first), which gave each platform
        // different scenarios from the same seed
        const double noise_y = rng.gaussian(3.0);
        const double noise_x = rng.gaussian(3.0);
        dets.push_back(person(seg.id, static_cast<float>(seg.x0 + seg.vx * t + noise_x),
                              static_cast<float>(seg.y0 + seg.vy * t + noise_y)));
      }
    }
    counter.update(t, dets);
  }
  return counter.count();
}

} // namespace

TEST_CASE("The true number of people lies inside the counted range in 95% of broken-track scenarios",
          "[perception][people][measured]")
{
  Random rng(20240607);
  const int scenarios = 200;
  int inside = 0;
  int inverted = 0;
  double width_sum = 0.0;
  int low_too_high = 0;
  int high_too_low = 0;

  for (int i = 0; i < scenarios; ++i)
  {
    const Scenario s = make_scenario(rng);
    const tc::PeopleCountRange range = run(s, rng);
    if (range.low > range.high || range.low < 0)
    {
      ++inverted;
    }
    if (s.people >= range.low && s.people <= range.high)
    {
      ++inside;
    }
    else if (s.people < range.low)
    {
      ++low_too_high;
    }
    else
    {
      ++high_too_low;
    }
    width_sum += range.high - range.low;
  }

  const double percent = 100.0 * inside / scenarios;
  WARN("people count range: truth inside in " << inside << " of " << scenarios << " scenarios (" << percent
                                              << "%), mean width " << width_sum / scenarios
                                              << ", low above truth " << low_too_high << ", high below truth "
                                              << high_too_low);

  REQUIRE(inverted == 0);
  REQUIRE(percent >= 95.0);
}

// ── Settling finished groups ──────────────────────────────────────────────

namespace
{

// The people counter as it was before finished groups were settled: every track ever seen is
// kept and count() pairs all of them, every time. Kept here, plainly written, as the reference
// the real counter must agree with on every frame.
class ReferenceCounter
{
public:
  explicit ReferenceCounter(const tc::PeopleCounterParams& params) : params_(params) {}

  void update(double timestamp_s, const std::vector<tc::Detection>& tracked)
  {
    if (!std::isfinite(timestamp_s))
    {
      return;
    }
    for (const tc::Detection& det : tracked)
    {
      if (det.id < 0)
      {
        continue;
      }
      const auto found = tracks_.find(det.id);
      if (found != tracks_.end() && found->second.last_s == timestamp_s)
      {
        continue;
      }
      const cv::Point2f centre(static_cast<float>(det.bbox.x) + 0.5f * static_cast<float>(det.bbox.width),
                               static_cast<float>(det.bbox.y) + 0.5f * static_cast<float>(det.bbox.height));
      if (found == tracks_.end())
      {
        Track track;
        track.first_s = timestamp_s;
        track.first_centre = centre;
        tracks_[det.id] = track;
      }
      Track& track = tracks_[det.id];
      track.last_s = timestamp_s;
      track.last_centre = centre;
      track.seen_fresh = track.seen_fresh || det.validity == tc::Validity::Fresh;
    }
    int together = 0;
    for (const auto& entry : tracks_)
    {
      if (entry.second.last_s == timestamp_s && is_counted(entry.second))
      {
        for (const tc::Detection& det : tracked)
        {
          if (det.id == entry.first && det.validity == tc::Validity::Fresh)
          {
            ++together;
            break;
          }
        }
      }
    }
    most_at_once_ = std::max(most_at_once_, together);
  }

  bool has_seen_track() const { return !tracks_.empty(); }

  tc::PeopleCountRange count() const
  {
    std::vector<const Track*> counted;
    for (const auto& entry : tracks_)
    {
      if (is_counted(entry.second))
      {
        counted.push_back(&entry.second);
      }
    }
    const int high = static_cast<int>(counted.size());
    std::vector<std::vector<size_t>> explains(counted.size());
    for (size_t earlier = 0; earlier < counted.size(); ++earlier)
    {
      for (size_t later = 0; later < counted.size(); ++later)
      {
        const Track& a = *counted[earlier];
        const Track& b = *counted[later];
        const double gap = b.first_s - a.last_s;
        const cv::Point2f offset = b.first_centre - a.last_centre;
        if (earlier != later && gap > 0.0 && gap <= params_.merge_gap_s &&
            std::hypot(static_cast<double>(offset.x), static_cast<double>(offset.y)) <= params_.merge_px)
        {
          explains[earlier].push_back(later);
        }
      }
    }
    std::vector<int> newcomer_taken_by(counted.size(), -1);
    int duplicates = 0;
    for (size_t ended = 0; ended < counted.size(); ++ended)
    {
      std::vector<bool> visited(counted.size(), false);
      if (augment(ended, explains, visited, newcomer_taken_by))
      {
        ++duplicates;
      }
    }
    return {std::min(high, std::max(most_at_once_, high - duplicates)), high};
  }

private:
  struct Track
  {
    double first_s{0.0};
    double last_s{0.0};
    cv::Point2f first_centre;
    cv::Point2f last_centre;
    bool seen_fresh{false};
  };

  bool is_counted(const Track& track) const
  {
    return track.seen_fresh && track.last_s - track.first_s >= params_.min_track_s;
  }

  static bool augment(size_t ended, const std::vector<std::vector<size_t>>& explains,
                      std::vector<bool>& visited, std::vector<int>& newcomer_taken_by)
  {
    for (const size_t newcomer : explains[ended])
    {
      if (visited[newcomer])
      {
        continue;
      }
      visited[newcomer] = true;
      if (newcomer_taken_by[newcomer] < 0 ||
          augment(static_cast<size_t>(newcomer_taken_by[newcomer]), explains, visited, newcomer_taken_by))
      {
        newcomer_taken_by[newcomer] = static_cast<int>(ended);
        return true;
      }
    }
    return false;
  }

  tc::PeopleCounterParams params_;
  std::map<int, Track> tracks_;
  int most_at_once_{0};
};

// Feeds both counters the same frame and says whether they gave the same answer
struct Pair
{
  explicit Pair(const tc::PeopleCounterParams& params) : real(params), reference(params) {}

  // Returns false at the first frame on which they differ
  bool feed(double t, const std::vector<tc::Detection>& dets)
  {
    real.update(t, dets);
    reference.update(t, dets);
    const tc::PeopleCountRange a = real.count();
    const tc::PeopleCountRange b = reference.count();
    if (a.low != b.low || a.high != b.high || real.has_seen_track() != reference.has_seen_track())
    {
      UNSCOPED_INFO("at t = " << t << ": counter " << a.low << " to " << a.high << ", reference " << b.low
                              << " to " << b.high);
      return false;
    }
    ++frames;
    most_working = std::max(most_working, real.working_tracks());
    return true;
  }

  tc::PeopleCounter real;
  ReferenceCounter reference;
  int frames{0};
  size_t most_working{0};
};

// The scenario of run() above, fed to both counters. Takes noise from `rng` in the same order
// run() does, so the same seed gives the same 200 scenarios.
bool run_pair(const Scenario& s, Random& rng, Pair& pair)
{
  const int frames = static_cast<int>(std::ceil((s.end_s + 1.0) / kFrameS));
  for (int f = 0; f <= frames; ++f)
  {
    const double t = f * kFrameS;
    std::vector<tc::Detection> dets;
    for (const auto& seg : s.segments)
    {
      if (t >= seg.from_s - 1e-9 && t <= seg.to_s + 1e-9)
      {
        // Drawn in separate statements, y first: as two arguments of one call the order is
        // the compiler's choice (MSVC took y first, Clang x first), which gave each platform
        // different scenarios from the same seed
        const double noise_y = rng.gaussian(3.0);
        const double noise_x = rng.gaussian(3.0);
        dets.push_back(person(seg.id, static_cast<float>(seg.x0 + seg.vx * t + noise_x),
                              static_cast<float>(seg.y0 + seg.vy * t + noise_y)));
      }
    }
    if (!pair.feed(t, dets))
    {
      return false;
    }
  }
  return true;
}

} // namespace

TEST_CASE("The counter gives the same low and high as the plain version on every frame of the 200 scenarios",
          "[perception][people][equivalence]")
{
  Random rng(20240607);
  int inside = 0;
  int frames = 0;
  size_t most_working = 0;
  for (int i = 0; i < 200; ++i)
  {
    const Scenario s = make_scenario(rng);
    Pair pair{tc::PeopleCounterParams{}};
    INFO("scenario " << i);
    REQUIRE(run_pair(s, rng, pair));
    frames += pair.frames;
    most_working = std::max(most_working, pair.most_working);
    const tc::PeopleCountRange range = pair.real.count();
    inside += s.people >= range.low && s.people <= range.high ? 1 : 0;
  }
  WARN("frames compared: " << frames << ", truth inside the range in " << inside << " of 200 scenarios ("
                           << 100.0 * inside / 200 << "%), most tracks held at once: " << most_working);
  // 197 (98.5 %) is the figure measured on Windows before settling was added. The exact
  // count is not asserted: a position a rounding step from a threshold can fall the other way
  // on another compiler or processor. What this test is for is the REQUIRE in the loop.
  REQUIRE(inside >= 190);
}

namespace
{

// A crowded, untidy scene: everyone in a 300 x 200 px patch so that many tracks can be
// restarts of each other, ids that drop out for up to 90 % of merge_gap_s and come back,
// Predicted frames (some tracks are never Fresh), the same id twice in a frame, ids below 0.
// An id never reappears after more than merge_gap_s, which is what the counter relies on.
struct BusyTrack
{
  int id;
  double from_s;
  double to_s;
  double x0, y0, vx, vy;
  std::vector<std::pair<double, double>> absent;
};

std::vector<BusyTrack> make_busy_scene(Random& rng, double merge_gap_s)
{
  std::vector<BusyTrack> tracks;
  const int count = rng.integer(30, 70);
  for (int id = 0; id < count; ++id)
  {
    BusyTrack t;
    t.id = id;
    t.from_s = rng.uniform(0.0, 60.0);
    t.to_s = t.from_s + (rng.integer(0, 3) == 0 ? rng.uniform(0.0, 0.8) : rng.uniform(0.5, 9.0));
    t.x0 = rng.uniform(400.0, 700.0);
    t.y0 = rng.uniform(200.0, 400.0);
    t.vx = rng.uniform(-15.0, 15.0);
    t.vy = rng.uniform(-15.0, 15.0);
    double cursor = t.from_s;
    for (int k = rng.integer(0, 3); k > 0; --k)
    {
      const double start = cursor + rng.uniform(0.2, 2.0);
      const double end = start + rng.uniform(0.1, 0.9 * merge_gap_s);
      if (end >= t.to_s)
      {
        break;
      }
      t.absent.emplace_back(start, end);
      cursor = end + 0.2;
    }
    tracks.push_back(t);
  }
  return tracks;
}

bool run_busy(const std::vector<BusyTrack>& tracks, Random& rng, Pair& pair)
{
  for (int f = 0; f <= 750; ++f)
  {
    const double t = f * kFrameS;
    std::vector<tc::Detection> dets;
    for (const BusyTrack& track : tracks)
    {
      const bool absent = std::any_of(track.absent.begin(), track.absent.end(),
                                      [&](const auto& w) { return t >= w.first && t <= w.second; });
      if (t < track.from_s - 1e-9 || t > track.to_s + 1e-9 || absent)
      {
        continue;
      }
      const tc::Validity validity = rng.integer(0, 3) == 0 ? tc::Validity::Predicted : tc::Validity::Fresh;
      const float x = static_cast<float>(track.x0 + track.vx * (t - track.from_s) + rng.gaussian(2.0));
      const float y = static_cast<float>(track.y0 + track.vy * (t - track.from_s) + rng.gaussian(2.0));
      dets.push_back(person(track.id, x, y, validity));
      if (rng.integer(0, 19) == 0)
      {
        dets.push_back(person(track.id, x + 500.0f, y)); // the same id twice in one frame
      }
    }
    if (rng.integer(0, 9) == 0)
    {
      dets.push_back(person(-1, 500, 300));
    }
    if (!pair.feed(t, dets))
    {
      return false;
    }
  }
  return true;
}

} // namespace

TEST_CASE("The counter gives the same low and high as the plain version in crowded, untidy scenes",
          "[perception][people][equivalence]")
{
  struct Settings
  {
    tc::PeopleCounterParams params;
    const char* what;
  };
  const Settings settings[] = {{tc::PeopleCounterParams{}, "defaults"},
                               {tc::PeopleCounterParams{0.5, 1.0, 40.0}, "1 s gap, 40 px"},
                               {tc::PeopleCounterParams{1.5, 3.0, 120.0}, "3 s gap, 120 px, 1.5 s to count"},
                               {tc::PeopleCounterParams{0.0, 2.0, 80.0}, "everything that was seen counts"}};
  Random rng(987654);
  int frames = 0;
  size_t most_working = 0;
  size_t tracks_in_all = 0;
  for (const Settings& setting : settings)
  {
    for (int i = 0; i < 12; ++i)
    {
      const std::vector<BusyTrack> scene = make_busy_scene(rng, setting.params.merge_gap_s);
      Pair pair{setting.params};
      INFO(setting.what << ", scene " << i);
      REQUIRE(run_busy(scene, rng, pair));
      frames += pair.frames;
      most_working = std::max(most_working, pair.most_working);
      tracks_in_all += scene.size();
    }
  }
  WARN("frames compared: " << frames << ", most tracks held at once: " << most_working
                           << ", tracks over all scenes: " << tracks_in_all);
  REQUIRE(frames > 0);
}

TEST_CASE("An id that comes back after its whole group was settled is a new track", "[perception][people]")
{
  // Documented limit: once a finished group is settled its tracks are gone. Trackers do not
  // reuse ids, so this does not happen with real tracker output.
  tc::PeopleCounter counter;
  feed(counter, 1, 300, 200, 0.0, 2.0);
  REQUIRE(counter.count().high == 1);
  counter.update(10.0, {}); // 8 s later, far past merge_gap_s: the group is settled
  REQUIRE(counter.working_tracks() == 0);
  REQUIRE(counter.count().high == 1);
  REQUIRE(counter.count().low == 1);
  feed(counter, 1, 300, 200, 10.25, 12.0);
  REQUIRE(counter.count().high == 2);
}

TEST_CASE("The working table stays small over a 100000 frame run with a steady flow of people",
          "[perception][people][bounded]")
{
  constexpr int kFrames = 100000;
  constexpr size_t kBound = 60;
  Random rng(31337);
  tc::PeopleCounter counter;

  struct Visitor
  {
    int id;
    double first_s;
    double last_s;
    double until_s;
    double x0, y0, vx, vy;
  };
  std::vector<Visitor> here;
  int next_id = 0;
  double next_arrival_s = 0.0;
  int expected_counted = 0;
  const auto retire = [&](const Visitor& v) { expected_counted += v.last_s - v.first_s >= 0.5 ? 1 : 0; };

  size_t most_working = 0;
  int frames_run = 0;
  int inverted = 0;
  for (int f = 0; f < kFrames; ++f)
  {
    const double t = f * kFrameS;
    while (next_arrival_s <= t)
    {
      here.push_back({next_id++, t, t, t + rng.uniform(3.0, 6.0), rng.uniform(200.0, 1000.0),
                      rng.uniform(150.0, 550.0), rng.uniform(-20.0, 20.0), rng.uniform(-20.0, 20.0)});
      next_arrival_s += rng.uniform(0.3, 0.7);
    }
    std::vector<tc::Detection> dets;
    for (size_t i = 0; i < here.size();)
    {
      Visitor& v = here[i];
      if (t > v.until_s)
      {
        retire(v);
        here.erase(here.begin() + static_cast<std::ptrdiff_t>(i));
        continue;
      }
      v.last_s = t;
      dets.push_back(person(v.id, static_cast<float>(v.x0 + v.vx * (t - v.first_s)),
                            static_cast<float>(v.y0 + v.vy * (t - v.first_s))));
      ++i;
    }
    counter.update(t, dets);
    most_working = std::max(most_working, counter.working_tracks());
    if (most_working > kBound)
    {
      break; // already failed; do not spend the rest of the run finding out how bad
    }
    const tc::PeopleCountRange range = counter.count();
    inverted += range.low > range.high || range.low < 0 ? 1 : 0;
    ++frames_run;
  }
  for (const Visitor& v : here)
  {
    retire(v);
  }

  WARN("people sent through: " << next_id << ", most tracks held at once: " << most_working);
  REQUIRE(most_working <= kBound);
  REQUIRE(frames_run == kFrames);
  REQUIRE(inverted == 0);
  REQUIRE(counter.count().high == expected_counted);
  REQUIRE(counter.count().low >= 1);
}
