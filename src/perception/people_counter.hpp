#pragma once

// The core of the people count (config type `people_count`), kept apart from the module so
// tests can drive it with plain track lists.
//
// Privacy: update() takes a timestamp and the tracker's detections, never a Frame or
// pixels. What is kept per track is its id, first and last time seen and its first and last
// box centre.
//
// Bounded work. A track whose group is finished is settled: folded into two running totals
// (counted tracks, confirmed duplicates) and dropped from the working table, so the cost of
// update() and count() depends on the people around now, not on how long the run has been.
// See people_counter.cpp for what "finished" means and why the answer does not change.

#include "aeroforge/core.hpp"

#include <cstddef>
#include <map>
#include <vector>

namespace af
{

struct PeopleCounterParams
{
  double min_track_s{0.5}; // a track counts once it has been seen this long
  double merge_gap_s{2.0}; // a track born within this time of another one's end may be the same person
  double merge_px{80.0};   // ... and within this distance of where that one ended
};

struct PeopleCountRange
{
  int low{0};
  int high{0};
};

class PeopleCounter
{
public:
  explicit PeopleCounter(const PeopleCounterParams& params = {});

  // Entries with an id below 0 are ignored. Time must not go backwards.
  //
  // A track id is not expected to come back after it was last seen more than
  // max(merge_gap_s, 1 s) ago: trackers do not reuse ids. If one does come back after its
  // group was settled, it starts a new track.
  void update(double timestamp_s, const std::vector<Detection>& tracked);
  void reset();

  PeopleCountRange count() const;

  // False until a track with id >= 0 has been seen: nothing is tracking before that.
  bool has_seen_track() const { return seen_any_; }

  // How many tracks are held for the next count(): for tests and diagnostics.
  size_t working_tracks() const { return tracks_.size(); }

private:
  struct Track
  {
    double first_s{0.0};
    double last_s{0.0};
    cv::Point2f first_centre;
    cv::Point2f last_centre;
    bool seen_fresh{false};
  };

  bool is_counted(const Track& track) const;
  // Last seen too long ago to be seen again, or to be what a track born from now on restarts
  bool is_closed(const Track& track, double now) const;
  // Whether `later` may be a restart of `earlier`: born soon after it ended, close to where
  bool can_explain(const Track& earlier, const Track& later) const;
  // The most pairs (ended, newcomer) among `group`, no track used twice on one side
  int duplicates_among(const std::vector<const Track*>& group) const;
  void settle(double now);

  PeopleCounterParams params_;
  std::map<int, Track> tracks_; // the working table
  int settled_counted_{0};      // counted tracks that were settled and dropped
  int settled_duplicates_{0};   // duplicates confirmed among them
  int most_at_once_{0};         // most counted tracks seen Fresh in one frame
  bool seen_any_{false};
};

} // namespace af
