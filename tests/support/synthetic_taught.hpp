#pragma once

// Postures for the taught-gesture tests, built on synthetic_pose.hpp (which is not edited):
// the four poses a test teaches, the four that must be refused, and helpers that turn a
// posture into the numbers a taught gesture stores, worked out from the geometry and not by
// calling the code under test.
//
// Angles are in the convention of synthetic_pose.hpp: 0 hangs down, 90 is out to the side,
// 180 is straight up, negative crosses the body. Each pose gives (upper arm / forearm).

#include "synthetic_pose.hpp"
#include "tiercel/taught_gestures.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace synthtaught
{

using synthpose::Arm;
using synthpose::Body;
using synthpose::Posture;

struct NamedPosture
{
  std::string name;
  Posture posture;
};

// ── The four poses the tests teach (design, section 6) ────────────────────

// Left arm straight up, right arm down: L 175/175, R 6/8
inline Posture wing_up_left()
{
  return Posture{Arm{175.0, 175.0}, Arm{6.0, 8.0}};
}
// Left arm up, right arm out to the side: L 175/175, R 90/90
inline Posture out_and_up()
{
  return Posture{Arm{175.0, 175.0}, Arm{90.0, 90.0}};
}
// Both arms down and out in a V: 50/50
inline Posture low_v()
{
  return Posture{Arm{50.0, 50.0}, Arm{50.0, 50.0}};
}
// Upper arms down and slightly out, forearms across the body: 20 upper, -60 fore, both
inline Posture fore_cross()
{
  return Posture{Arm{20.0, -60.0}, Arm{20.0, -60.0}};
}

// The four poses of the design, in its words
inline std::vector<NamedPosture> test_poses()
{
  return {{"wing_up_left", wing_up_left()},
          {"out_and_up", out_and_up()},
          {"low_v", low_v()},
          {"fore_cross", fore_cross()}};
}

// low_v with the arms 10 degrees closer to hanging: 40/40. Measured (test_taught_features.cpp):
// low_v at 50/50 is NOT acceptable at the tolerance floor of 12 degrees, because the box inflated
// by 1.5 reaches 68 degrees, inside the loosened range of the fixed point_left (an arm level to
// within 30 degrees, that is from 60 degrees up, the other arm down). At 40/40 the box reaches 58,
// clear of it, and is still clear of arms at rest.
inline Posture shallow_v()
{
  return Posture{Arm{40.0, 40.0}, Arm{40.0, 40.0}};
}

// The test poses that pass every separation check at the floors: the design's set with low_v
// replaced by shallow_v
inline std::vector<NamedPosture> accepted_test_poses()
{
  return {{"wing_up_left", wing_up_left()},
          {"out_and_up", out_and_up()},
          {"shallow_v", shallow_v()},
          {"fore_cross", fore_cross()}};
}

// ── The poses that must be refused ────────────────────────────────────────

// Both arms at 135 degrees: a Y
inline Posture y_pose()
{
  return Posture{Arm{135.0, 135.0}, Arm{135.0, 135.0}};
}
// Upper arms out, forearms up
inline Posture cactus()
{
  return Posture{Arm{90.0, 180.0}, Arm{90.0, 180.0}};
}
// Standing still with the arms down
inline Posture arms_at_rest()
{
  return Posture{Arm{7.0, 8.0}, Arm{7.0, 8.0}};
}
// Both hands on the hips: only a warning
inline Posture hands_on_hips()
{
  return Posture{Arm{55.0, 0.0}, Arm{55.0, 0.0}};
}

// Every angle of the posture plus `degrees`
inline Posture shifted(const Posture& p, double degrees)
{
  return Posture{Arm{p.left.upper_deg + degrees, p.left.fore_deg + degrees},
                 Arm{p.right.upper_deg + degrees, p.right.fore_deg + degrees}};
}

// The duplicate of low_v that is 10 degrees off: too close to low_v to be told apart
inline Posture low_v_shifted()
{
  return shifted(low_v(), 10.0);
}

inline std::vector<NamedPosture> must_refuse_poses()
{
  return {{"y_pose", y_pose()},
          {"cactus", cactus()},
          {"arms_at_rest", arms_at_rest()},
          {"low_v_shifted", low_v_shifted()}};
}

// ── What the numbers of a posture are ─────────────────────────────────────

// An angle folded into (-180, 180]
inline double wrap_deg(double degrees)
{
  double r = std::fmod(degrees, 360.0);
  if (r <= -180.0)
  {
    r += 360.0;
  }
  else if (r > 180.0)
  {
    r -= 360.0;
  }
  return r;
}

// Reach of one arm in shoulder widths, from its two segments
inline double reach_of(const Arm& a, const Body& body = Body{})
{
  const double x = body.upper_len * std::sin(synthpose::rad(a.upper_deg)) +
                   body.fore_len * std::sin(synthpose::rad(a.fore_deg));
  const double y = body.upper_len * std::cos(synthpose::rad(a.upper_deg)) +
                   body.fore_len * std::cos(synthpose::rad(a.fore_deg));
  return std::hypot(x, y);
}

// The feature vector a clean figure of `posture` has: [upper L, fore L, upper R, fore R, reach L,
// reach R], worked out from the geometry
inline tc::taught::FeatureVector expected_features(const Posture& posture, const Body& body = Body{})
{
  return {wrap_deg(posture.left.upper_deg),  wrap_deg(posture.left.fore_deg),
          wrap_deg(posture.right.upper_deg), wrap_deg(posture.right.fore_deg),
          reach_of(posture.left, body),      reach_of(posture.right, body)};
}

// A taught gesture centred on the posture, with the given tolerances (the floors by default,
// which is what clean demonstrations give)
inline tc::taught::TaughtGesture gesture_for(const std::string& name, const Posture& posture,
                                             double angle_tolerance_deg = tc::taught::kAngleToleranceFloorDeg,
                                             double reach_tolerance_sw = tc::taught::kReachToleranceFloorSw)
{
  tc::taught::TaughtGesture g;
  g.name = name;
  g.centre = expected_features(posture);
  for (size_t i = 0; i < tc::taught::kFeatureCount; ++i)
  {
    g.tolerance[i] = tc::taught::is_angle_feature(i) ? angle_tolerance_deg : reach_tolerance_sw;
  }
  return g;
}

} // namespace synthtaught
