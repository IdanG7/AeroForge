// People count as a range, from track ids and boxes only (never pixels).
//
// A track counts once it has been seen for min_track_s. `high` is the number of counted
// tracks. A counted track that begins soon after, and close to where, another counted track
// ended may be the same person whose track broke: each such pair is a possible duplicate,
// and `low` takes them off. `low` is never below the most counted tracks seen together.
//
// Settling. Written plainly, count() would pair every counted track with every other, every
// frame, over a table that only grows. Instead, when a group of tracks can no longer change,
// its counted tracks and the number of duplicates in it are added to two running totals and
// the tracks are dropped. The totals give the same low and high as keeping everything.
//
// A track is "closed" when it was last seen more than max(merge_gap_s, 1 s) ago. Take the
// graph whose nodes are the tracks and whose edges join two tracks that could be a break and
// its restart (can_explain). A closed track's edges are all known: as the earlier half it can
// only be explained by a track born within merge_gap_s of its end, and every track born from
// now on is later than that; as the later half, its earlier halves ended before it was born
// and so are closed too. A track that has not been counted yet but still can be (it is not
// closed, so it may yet be seen long enough) is a node as well: it may gain edges to counted
// tracks. So a connected component whose tracks are all closed cannot change and is settled;
// one that has any other track in it is kept whole. A closed track that was never counted
// never will be and is dropped. The largest set of pairs is found per component and the sizes
// add up, so settling does not change the matching.
//
// An id that is seen again after being closed, once its group was settled, is a new track.
// Before that it carries on as the same track. Trackers do not reuse ids, and the count
// is the same as keeping everything for any input in which no id returns after that long.

#include "people_counter.hpp"

#include "aeroforge/perception.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>

namespace af
{
namespace
{

cv::Point2f box_centre(const cv::Rect& box)
{
  return {static_cast<float>(box.x) + 0.5f * static_cast<float>(box.width),
          static_cast<float>(box.y) + 0.5f * static_cast<float>(box.height)};
}

// Largest set of (ended, newcomer) pairs in which neither side repeats, by augmenting paths.
// `explains[e]` lists the newcomers that ended track e could be the earlier half of.
bool augment(size_t ended, const std::vector<std::vector<size_t>>& explains, std::vector<bool>& visited,
             std::vector<int>& newcomer_taken_by)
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

// A track not seen for this long is closed, whatever merge_gap_s is: a very small merge_gap_s
// must not make a track that misses a few frames start over
constexpr double kLeastClosedAfterS = 1.0;

double read_parameter(const ModuleConfig& config, const std::string& key, double default_value)
{
  const double value = get_number(config.params, key).value_or(default_value);
  if (!std::isfinite(value) || value < 0.0)
  {
    throw std::invalid_argument("parameter '" + key + "' must be a finite number >= 0");
  }
  return value;
}

class PeopleCountModule : public IPerceptionModule
{
public:
  explicit PeopleCountModule(const PeopleCounterParams& params) : counter_(params) {}

  void update(const Frame& frame, const std::vector<Detection>& tracked, PerceptionOutput& out) override
  {
    counter_.update(frame.timestamp_s, tracked);
    const PeopleCountRange range = counter_.count();

    PeopleCount count;
    count.low = range.low;
    count.high = range.high;
    // Nothing is tracking (a detector without a tracker gives ids of -1): say so, not "0 people"
    count.validity = counter_.has_seen_track() ? Validity::Fresh : Validity::Stale;
    out.count = count;
  }

  void reset() override { counter_.reset(); }

  const char* name() const override { return "people_count"; }

private:
  PeopleCounter counter_;
};

} // namespace

PeopleCounter::PeopleCounter(const PeopleCounterParams& params) : params_(params) {}

void PeopleCounter::update(double timestamp_s, const std::vector<Detection>& tracked)
{
  if (!std::isfinite(timestamp_s))
  {
    return;
  }

  for (const Detection& det : tracked)
  {
    if (det.id < 0)
    {
      continue;
    }
    const auto found = tracks_.find(det.id);
    if (found != tracks_.end() && found->second.last_s == timestamp_s)
    {
      continue; // the same id twice in one frame
    }

    const cv::Point2f centre = box_centre(det.bbox);
    if (found == tracks_.end())
    {
      Track track;
      track.first_s = timestamp_s;
      track.first_centre = centre;
      tracks_[det.id] = track;
      seen_any_ = true;
    }
    Track& track = tracks_[det.id];
    track.last_s = timestamp_s;
    track.last_centre = centre;
    track.seen_fresh = track.seen_fresh || det.validity == Validity::Fresh;
  }

  int together = 0;
  for (const auto& entry : tracks_)
  {
    const Track& track = entry.second;
    if (track.last_s == timestamp_s && is_counted(track))
    {
      // Only a measured box proves a person is there now, so a coasting track does not add
      for (const Detection& det : tracked)
      {
        if (det.id == entry.first && det.validity == Validity::Fresh)
        {
          ++together;
          break;
        }
      }
    }
  }
  most_at_once_ = std::max(most_at_once_, together);

  settle(timestamp_s);
}

void PeopleCounter::reset()
{
  tracks_.clear();
  settled_counted_ = 0;
  settled_duplicates_ = 0;
  most_at_once_ = 0;
  seen_any_ = false;
}

bool PeopleCounter::is_counted(const Track& track) const
{
  return track.seen_fresh && track.last_s - track.first_s >= params_.min_track_s;
}

bool PeopleCounter::is_closed(const Track& track, double now) const
{
  return now - track.last_s > std::max(params_.merge_gap_s, kLeastClosedAfterS);
}

bool PeopleCounter::can_explain(const Track& earlier, const Track& later) const
{
  const double gap = later.first_s - earlier.last_s;
  const cv::Point2f offset = later.first_centre - earlier.last_centre;
  return gap > 0.0 && gap <= params_.merge_gap_s &&
         std::hypot(static_cast<double>(offset.x), static_cast<double>(offset.y)) <= params_.merge_px;
}

int PeopleCounter::duplicates_among(const std::vector<const Track*>& group) const
{
  // Possible duplicates: pairs of an ended track and a later newcomer, each used once
  std::vector<std::vector<size_t>> explains(group.size());
  for (size_t earlier = 0; earlier < group.size(); ++earlier)
  {
    for (size_t later = 0; later < group.size(); ++later)
    {
      if (earlier != later && can_explain(*group[earlier], *group[later]))
      {
        explains[earlier].push_back(later);
      }
    }
  }
  std::vector<int> newcomer_taken_by(group.size(), -1);
  int duplicates = 0;
  for (size_t ended = 0; ended < group.size(); ++ended)
  {
    std::vector<bool> visited(group.size(), false);
    if (augment(ended, explains, visited, newcomer_taken_by))
    {
      ++duplicates;
    }
  }
  return duplicates;
}

void PeopleCounter::settle(double now)
{
  using Entry = std::map<int, Track>::iterator;

  // Nodes: every track that is still counted or may yet be. A closed track that was not
  // counted never will be, and is dropped.
  std::vector<Entry> nodes;
  std::vector<Entry> never_counted;
  bool any_closed = false;
  for (Entry it = tracks_.begin(); it != tracks_.end(); ++it)
  {
    const bool closed = is_closed(it->second, now);
    any_closed = any_closed || closed;
    if (closed && !is_counted(it->second))
    {
      never_counted.push_back(it);
    }
    else
    {
      nodes.push_back(it);
    }
  }
  if (!any_closed)
  {
    return; // the common case on a busy frame: nothing has ended long enough ago
  }

  // Connected components of the "could be a break and its restart" relation, by union-find
  std::vector<size_t> root(nodes.size());
  std::iota(root.begin(), root.end(), size_t{0});
  const auto find = [&root](size_t i)
  {
    while (root[i] != i)
    {
      root[i] = root[root[i]];
      i = root[i];
    }
    return i;
  };
  for (size_t a = 0; a < nodes.size(); ++a)
  {
    for (size_t b = a + 1; b < nodes.size(); ++b)
    {
      if (can_explain(nodes[a]->second, nodes[b]->second) || can_explain(nodes[b]->second, nodes[a]->second))
      {
        root[find(a)] = find(b);
      }
    }
  }

  std::map<size_t, std::vector<size_t>> components; // by root
  for (size_t i = 0; i < nodes.size(); ++i)
  {
    components[find(i)].push_back(i);
  }
  for (const auto& component : components)
  {
    const std::vector<size_t>& members = component.second;
    const bool finished = std::all_of(members.begin(), members.end(),
                                      [&](size_t i) { return is_closed(nodes[i]->second, now); });
    if (!finished)
    {
      continue;
    }
    std::vector<const Track*> group;
    for (const size_t i : members)
    {
      group.push_back(&nodes[i]->second);
    }
    settled_counted_ += static_cast<int>(group.size());
    settled_duplicates_ += duplicates_among(group);
    for (const size_t i : members)
    {
      tracks_.erase(nodes[i]);
    }
  }
  for (const Entry it : never_counted)
  {
    tracks_.erase(it);
  }
}

PeopleCountRange PeopleCounter::count() const
{
  std::vector<const Track*> counted;
  for (const auto& entry : tracks_)
  {
    if (is_counted(entry.second))
    {
      counted.push_back(&entry.second);
    }
  }
  const int high = settled_counted_ + static_cast<int>(counted.size());
  const int duplicates = settled_duplicates_ + duplicates_among(counted);

  const int low = std::min(high, std::max(most_at_once_, high - duplicates));
  return {low, high};
}

std::unique_ptr<IPerceptionModule> make_people_count_module(const ModuleConfig& config)
{
  const PeopleCounterParams defaults;
  PeopleCounterParams params;
  params.min_track_s = read_parameter(config, "min_track_s", defaults.min_track_s);
  params.merge_gap_s = read_parameter(config, "merge_gap_s", defaults.merge_gap_s);
  params.merge_px = read_parameter(config, "merge_px", defaults.merge_px);
  return std::make_unique<PeopleCountModule>(params);
}

} // namespace af
