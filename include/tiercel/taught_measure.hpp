#pragma once

// What a teaching run measured, kept or not (B9.7): per demonstration the frames that arrived,
// the frames that were usable and how many were expected, and the median and the jitter of every
// feature; over the kept ones the template and the tolerance as section 2.4 of
// plans/stage-b9-taught-gestures.md works them out.
//
// A TeachSession keeps these numbers to itself and, when it refuses a gesture, gives none of them
// back. They are what the project does not know yet (how much a real pose model jitters on a
// person holding still), and they matter most on the runs that are refused. So the same frames
// are measured here, by the same formulas, and the tests check that for an accepted gesture the
// numbers are the ones the session stored.
//
// No window, no files, no clock: it is given the frame times.

#include "perception.hpp"
#include "taught_gestures.hpp"

#include <optional>
#include <string>
#include <vector>

namespace tc::taught
{

struct DemonstrationStats
{
  int number{0};               // among the attempts that were not thrown away, from 1 (set by the
                               // caller); a discarded one has the number it held when it was thrown away
  int order{0};                // the order the attempts were made in, from 1, never given twice (set by
                               // the caller)
  bool kept{false};            // the session used it (set by the caller); never with `discarded`
  bool discarded{false};       // thrown away with Backspace after it was finished, or stopped while it
                               // ran (set by the caller). It is in the report, and counts for nothing
  std::string problem;         // when not kept: why (set by the caller; the session's words)
  int frames_arrived{0};       // frames that came inside the capture window
  int frames_usable{0};        // of those, the owner's, with all six arm points and the arms readable
  double frames_expected{0.0}; // the window divided by the median time between the frames that came
  double interval_s{0.0};      // that median time, 0 when fewer than two frames came
  bool measured{false};        // `median` and `jitter` are set: at least one usable frame
  FeatureVector median{};      // angles in degrees, reach in shoulder widths
  FeatureVector jitter{};      // 1.4826 times the median distance from the median, same units
};

// Measures one capture window at a time. Follows the rules of TeachSession::add, so that the
// frames it counts are the frames the session used: a time that is not finite, before the start
// or not after the last frame, or beyond the 3000 frames a session looks at in one demonstration,
// is ignored; the owner has to be known and fresh on every frame
// and on one track, otherwise the window is lost.
class DemonstrationMeter
{
public:
  // Starts a window at `t_s`. Throws std::invalid_argument for a time that is not finite.
  void start(double t_s);
  void add(double t_s, const PerceptionOutput& out);
  // The owner was lost in this window, so it will not count
  bool owner_lost() const { return owner_lost_; }
  bool running() const { return running_; }
  // Ends the window at `t_end_s` and returns what it saw (number, kept and problem are left for the
  // caller). Throws std::logic_error when no window is open, std::invalid_argument when `t_end_s`
  // is not finite or not after the start.
  DemonstrationStats finish(double t_end_s);
  // Throws the window away
  void cancel();

private:
  bool running_{false};
  double start_s_{0.0};
  std::vector<double> times_;
  std::vector<FeatureVector> frames_;
  std::optional<int> owner_track_;
  bool owner_lost_{false};
};

// What the kept demonstrations say together (section 2.4)
struct TemplateMeasure
{
  int demonstrations{0};         // kept demonstrations with at least one usable frame
  FeatureVector centre{};        // median of the demonstration medians (circular for angles)
  FeatureVector spread{};        // largest distance of a demonstration's median from the centre
  FeatureVector jitter{};        // median of the demonstration jitters
  FeatureVector raw_tolerance{}; // max(1.5 * spread, 3 * jitter), before the floor and the cap
  FeatureVector tolerance{};     // the raw tolerance within the floor and the cap
};

// Over the kept demonstrations that were measured and not thrown away; nullopt when there are none.
std::optional<TemplateMeasure> measure_template(const std::vector<DemonstrationStats>& all);

} // namespace tc::taught
