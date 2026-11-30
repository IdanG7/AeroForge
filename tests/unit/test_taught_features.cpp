// B9.1: the feature vector, the distance, the canonical stick figure and the separation checks
// of taught gestures (plans/stage-b9-taught-gestures.md, sections 2.1, 2.5 and 2.6).
//
// Every expected number below is worked out from the geometry of the synthetic figure
// (tests/support/synthetic_taught.hpp) or by hand, not by calling the code under test.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "perception/gesture_arm.hpp" // the real classifier, to cross-check the hits
#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <array>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using Catch::Matchers::ContainsSubstring;
using synthpose::Arm;
using synthpose::Body;
using synthpose::Posture;
using synthpose::Rng;
using synthtaught::expected_features;
using synthtaught::gesture_for;
using synthtaught::wrap_deg;
namespace tt = tc::taught;
namespace gs = tc::gesture;

namespace
{

constexpr double kAngleTolDeg = 0.5; // what "the same feature" means in these tests
constexpr double kReachTolSw = 0.01;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kMinConf = 0.3;

tc::Keypoints fig(const Posture& posture, const Body& body = Body{})
{
  return synthpose::figure(body, posture);
}

// The two vectors agree: angles within 0.5 degrees (around the circle), reach within 0.01 sw
bool same_features(const tt::FeatureVector& a, const tt::FeatureVector& b)
{
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    const double diff = tt::is_angle_feature(i) ? std::fabs(wrap_deg(a[i] - b[i])) : std::fabs(a[i] - b[i]);
    if (!(diff <= (tt::is_angle_feature(i) ? kAngleTolDeg : kReachTolSw)))
    {
      return false;
    }
  }
  return true;
}

std::string show(const tt::FeatureVector& x)
{
  std::ostringstream s;
  s << std::fixed << std::setprecision(2) << "[";
  for (size_t i = 0; i < x.size(); ++i)
  {
    s << (i ? ", " : "") << x[i];
  }
  s << "]";
  return s.str();
}

// The six arm points, as COCO indices
constexpr size_t kArmPoints[] = {5, 6, 7, 8, 9, 10};

Posture random_posture(Rng& rng)
{
  return Posture{Arm{rng.uniform(-180.0, 180.0), rng.uniform(-180.0, 180.0)},
                 Arm{rng.uniform(-180.0, 180.0), rng.uniform(-180.0, 180.0)}};
}

} // namespace

// ── wrap_degrees ──────────────────────────────────────────────────────────

TEST_CASE("wrap_degrees folds angles into (-180, 180]", "[taught][features]")
{
  CHECK(tt::wrap_degrees(0.0) == 0.0);
  CHECK(tt::wrap_degrees(180.0) == 180.0);
  CHECK(tt::wrap_degrees(-180.0) == 180.0); // the interval is open at -180
  CHECK(tt::wrap_degrees(181.0) == -179.0);
  CHECK(tt::wrap_degrees(-181.0) == 179.0);
  CHECK(tt::wrap_degrees(360.0) == 0.0);
  CHECK(tt::wrap_degrees(540.0) == 180.0);
  CHECK(tt::wrap_degrees(-540.0) == 180.0);
  CHECK(tt::wrap_degrees(350.0) == -10.0);
  CHECK(tt::wrap_degrees(-350.0) == 10.0);
  CHECK(tt::wrap_degrees(720.0 + 33.0) == 33.0);
  CHECK(std::isnan(tt::wrap_degrees(kNan)));
  CHECK(!std::isfinite(tt::wrap_degrees(kInf)));
}

TEST_CASE("only the four angle features wrap", "[taught][features]")
{
  for (size_t i = 0; i < 4; ++i)
  {
    CHECK(tt::is_angle_feature(i));
  }
  CHECK_FALSE(tt::is_angle_feature(4));
  CHECK_FALSE(tt::is_angle_feature(5));
  CHECK(tt::kAngleFeatureCount == 4);
}

// ── Features: what a posture measures ─────────────────────────────────────

TEST_CASE("features equal the geometry of the posture for each of the test poses", "[taught][features]")
{
  for (const auto& named : synthtaught::test_poses())
  {
    INFO(named.name);
    const auto got = tt::features(fig(named.posture), kMinConf);
    REQUIRE(got.has_value());
    const auto want = expected_features(named.posture);
    INFO("got " << show(*got) << " want " << show(want));
    CHECK(same_features(*got, want));
  }
}

TEST_CASE("features are the same across sizes 30 to 160 px, positions and mirroring", "[taught][features]")
{
  std::vector<Posture> postures;
  for (const auto& named : synthtaught::test_poses())
  {
    postures.push_back(named.posture);
  }
  for (const auto& named : synthtaught::must_refuse_poses())
  {
    postures.push_back(named.posture);
  }
  postures.push_back(synthtaught::hands_on_hips());

  int checked = 0;
  for (const Posture& posture : postures)
  {
    for (double sw : {30.0, 45.0, 80.0, 120.0, 160.0})
    {
      for (bool mirrored : {false, true})
      {
        for (double cx_frac : {0.3, 0.5, 0.7})
        {
          Body body;
          body.sw = sw;
          body.mirrored = mirrored;
          body.cx = 640.0 * cx_frac;
          body.cy = 40.0 + 300.0 * cx_frac;
          const auto got = tt::features(fig(posture, body), kMinConf);
          INFO("sw " << sw << " mirrored " << mirrored << " cx " << body.cx << " cy " << body.cy << " L "
                     << posture.left.upper_deg << "/" << posture.left.fore_deg);
          REQUIRE(got.has_value());
          const auto want = expected_features(posture, body);
          INFO("got " << show(*got) << " want " << show(want));
          CHECK(same_features(*got, want));
          ++checked;
        }
      }
    }
  }
  CHECK(checked == static_cast<int>(postures.size()) * 5 * 2 * 3);
}

TEST_CASE("features are the same for random bodies and random postures", "[taught][features]")
{
  Rng rng(9101);
  for (int i = 0; i < 400; ++i)
  {
    const Body body = synthpose::random_body(rng);
    const Posture posture = random_posture(rng);
    const auto got = tt::features(fig(posture, body), kMinConf);
    INFO("case " << i << " sw " << body.sw << " mirrored " << body.mirrored);
    REQUIRE(got.has_value());
    const auto want = expected_features(posture, body);
    INFO("got " << show(*got) << " want " << show(want));
    CHECK(same_features(*got, want));
  }
}

TEST_CASE("the left and right arm features follow the person's own arms, not the image sides",
          "[taught][features]")
{
  const Posture posture{Arm{175.0, 170.0}, Arm{20.0, -40.0}};
  for (bool mirrored : {false, true})
  {
    Body body;
    body.mirrored = mirrored;
    const auto got = tt::features(fig(posture, body), kMinConf);
    REQUIRE(got.has_value());
    CHECK((*got)[0] == Catch::Approx(175.0).margin(kAngleTolDeg));
    CHECK((*got)[1] == Catch::Approx(170.0).margin(kAngleTolDeg));
    CHECK((*got)[2] == Catch::Approx(20.0).margin(kAngleTolDeg));
    CHECK((*got)[3] == Catch::Approx(-40.0).margin(kAngleTolDeg));
  }
}

TEST_CASE("angles near plus and minus 180 land on the right side and never at -180", "[taught][features]")
{
  // An arm straight up is exactly on the seam: either sign is right, -180 is not allowed
  const auto up = tt::features(fig(Posture{Arm{180.0, 180.0}, Arm{180.0, 180.0}}), kMinConf);
  REQUIRE(up.has_value());
  for (size_t i = 0; i < 4; ++i)
  {
    CHECK((*up)[i] > -180.0);
    CHECK((*up)[i] <= 180.0);
    CHECK(std::fabs((*up)[i]) == Catch::Approx(180.0).margin(kAngleTolDeg));
  }

  // Either side of the seam, the sign follows the side
  const auto left_of_seam = tt::features(fig(Posture{Arm{175.0, 179.0}, Arm{-175.0, -179.0}}), kMinConf);
  REQUIRE(left_of_seam.has_value());
  CHECK((*left_of_seam)[0] == Catch::Approx(175.0).margin(kAngleTolDeg));
  CHECK((*left_of_seam)[1] == Catch::Approx(179.0).margin(kAngleTolDeg));
  CHECK((*left_of_seam)[2] == Catch::Approx(-175.0).margin(kAngleTolDeg));
  CHECK((*left_of_seam)[3] == Catch::Approx(-179.0).margin(kAngleTolDeg));

  // The posture was given as 181 (past straight up): that is -179 in the feature
  const auto past = tt::features(fig(Posture{Arm{181.0, 185.0}, Arm{-181.0, -185.0}}), kMinConf);
  REQUIRE(past.has_value());
  CHECK((*past)[0] == Catch::Approx(-179.0).margin(kAngleTolDeg));
  CHECK((*past)[1] == Catch::Approx(-175.0).margin(kAngleTolDeg));
  CHECK((*past)[2] == Catch::Approx(179.0).margin(kAngleTolDeg));
  CHECK((*past)[3] == Catch::Approx(175.0).margin(kAngleTolDeg));

  // Many angles round the seam, with sizes and mirroring: always in (-180, 180]
  for (int k = -40; k <= 40; ++k)
  {
    const double a = 180.0 + 0.25 * k;
    Body body;
    body.sw = 40.0 + k + 40.0;
    body.mirrored = (k % 2) != 0;
    const auto got = tt::features(fig(Posture{Arm{a, a}, Arm{a, a}}, body), kMinConf);
    REQUIRE(got.has_value());
    for (size_t i = 0; i < 4; ++i)
    {
      INFO("angle " << a << " feature " << i << " = " << (*got)[i]);
      CHECK((*got)[i] > -180.0);
      CHECK((*got)[i] <= 180.0);
      CHECK(std::fabs(wrap_deg((*got)[i] - a)) <= kAngleTolDeg);
    }
  }
}

TEST_CASE("the reach is measured in shoulder widths and does not depend on the size", "[taught][features]")
{
  // Straight out: 0.8 + 0.7 = 1.5 sw. Hanging with the elbow bent back on itself: 0.8 - 0.7 = 0.1,
  // too short a forearm direction to matter, but the reach is still defined.
  for (double sw : {30.0, 160.0})
  {
    Body body;
    body.sw = sw;
    const auto out = tt::features(fig(Posture{Arm{90.0, 90.0}, Arm{90.0, 90.0}}, body), kMinConf);
    REQUIRE(out.has_value());
    CHECK((*out)[4] == Catch::Approx(1.5).margin(kReachTolSw));
    CHECK((*out)[5] == Catch::Approx(1.5).margin(kReachTolSw));
    const auto folded = tt::features(fig(Posture{Arm{90.0, -90.0}, Arm{90.0, -90.0}}, body), kMinConf);
    REQUIRE(folded.has_value());
    CHECK((*folded)[4] == Catch::Approx(0.1).margin(kReachTolSw));
  }
}

TEST_CASE("points that features does not use may be missing", "[taught][features]")
{
  // Head and legs are not used; the hips are used only to detect a turned person
  tc::Keypoints kp = fig(synthtaught::wing_up_left());
  for (size_t i : {0u, 1u, 2u, 3u, 4u, 13u, 14u, 15u, 16u, 11u, 12u})
  {
    kp.points[i].z = 0.0f;
  }
  const auto got = tt::features(kp, kMinConf);
  REQUIRE(got.has_value());
  CHECK(same_features(*got, expected_features(synthtaught::wing_up_left())));
}

// ── Features: unjudgeable frames ──────────────────────────────────────────

TEST_CASE("features are unjudgeable when any of the six arm points is below the confidence",
          "[taught][features]")
{
  for (size_t index : kArmPoints)
  {
    INFO("keypoint " << index);
    tc::Keypoints kp = fig(synthtaught::low_v());
    kp.points[index].z = 0.29f;
    CHECK_FALSE(tt::features(kp, kMinConf).has_value());
    kp.points[index].z = 0.0f;
    CHECK_FALSE(tt::features(kp, kMinConf).has_value());
    // exactly at the confidence is usable, as in the fixed classifier
    kp.points[index].z = 0.3f;
    CHECK(tt::features(kp, static_cast<double>(0.3f)).has_value());
  }
}

TEST_CASE("the confidence limit is the one the caller gives", "[taught][features]")
{
  tc::Keypoints kp = fig(synthtaught::low_v());
  kp.points[9].z = 0.6f;
  CHECK(tt::features(kp, 0.5).has_value());
  CHECK_FALSE(tt::features(kp, 0.7).has_value());
  CHECK_FALSE(tt::features(kp, kNan).has_value());
}

TEST_CASE("features are unjudgeable when any of the six arm points is not finite", "[taught][features]")
{
  for (size_t index : kArmPoints)
  {
    for (int what = 0; what < 5; ++what)
    {
      INFO("keypoint " << index << " case " << what);
      tc::Keypoints kp = fig(synthtaught::low_v());
      auto& p = kp.points[index];
      switch (what)
      {
        case 0:
          p.x = std::numeric_limits<float>::quiet_NaN();
          break;
        case 1:
          p.y = std::numeric_limits<float>::quiet_NaN();
          break;
        case 2:
          p.x = std::numeric_limits<float>::infinity();
          break;
        case 3:
          p.y = -std::numeric_limits<float>::infinity();
          break;
        default:
          p.z = std::numeric_limits<float>::quiet_NaN();
          break;
      }
      CHECK_FALSE(tt::features(kp, kMinConf).has_value());
    }
  }
}

TEST_CASE("features are unjudgeable unless the keypoints are Fresh", "[taught][features]")
{
  for (tc::Validity v :
       {tc::Validity::Unavailable, tc::Validity::Invalid, tc::Validity::Stale, tc::Validity::Predicted})
  {
    INFO("validity " << tc::to_string(v));
    tc::Keypoints kp = fig(synthtaught::low_v());
    kp.validity = v;
    CHECK_FALSE(tt::features(kp, kMinConf).has_value());
  }
  CHECK(tt::features(fig(synthtaught::low_v()), kMinConf).has_value());
  CHECK_FALSE(tt::features(tc::Keypoints{}, kMinConf).has_value()); // nothing at all
}

TEST_CASE("features are unjudgeable when the scale cannot be found", "[taught][features]")
{
  // Shoulders closer than 6 px, with and without hips to say otherwise
  for (bool hips : {true, false})
  {
    Body body;
    body.sw = 5.0;
    tc::Keypoints kp = fig(synthtaught::low_v(), body);
    if (!hips)
    {
      kp.points[11].z = 0.0f;
      kp.points[12].z = 0.0f;
    }
    INFO("hips " << hips);
    CHECK_FALSE(tt::features(kp, kMinConf).has_value());
  }
  // Just above the limit is fine
  Body body;
  body.sw = 7.0;
  CHECK(tt::features(fig(synthtaught::low_v(), body), kMinConf).has_value());
  // Both shoulders at one point and no hips
  tc::Keypoints kp = fig(synthtaught::low_v());
  kp.points[6] = kp.points[5];
  kp.points[11].z = 0.0f;
  CHECK_FALSE(tt::features(kp, kMinConf).has_value());
}

TEST_CASE("features are unjudgeable when the confidence limit is not in (0, 1]", "[taught][features]")
{
  const tc::Keypoints kp = fig(synthtaught::low_v());
  REQUIRE(tt::features(kp, kMinConf).has_value());
  CHECK(tt::features(kp, 1.0).has_value() == tt::features(kp, 0.999).has_value());
  // A limit of 0 would accept points the pose model did not find; the fixed gestures refuse it too
  CHECK_FALSE(tt::features(kp, 0.0).has_value());
  CHECK_FALSE(tt::features(kp, -0.1).has_value());
  CHECK_FALSE(tt::features(kp, 1.5).has_value());
  CHECK_FALSE(tt::features(kp, 1e300).has_value()); // does not fit a float
  CHECK_FALSE(tt::features(kp, std::numeric_limits<double>::quiet_NaN()).has_value());
  CHECK_FALSE(tt::features(kp, std::numeric_limits<double>::infinity()).has_value());
}

TEST_CASE("features are unjudgeable for a person turned sideways", "[taught][features]")
{
  // The shoulders squeeze together while the hips stay where they are: "outward" is undefined
  for (double narrow : {0.05, 0.2, 0.28})
  {
    tc::Keypoints kp = fig(synthtaught::low_v()); // sw 80, neck at x 320
    kp.points[5].x = static_cast<float>(320.0 + narrow * 80.0);
    kp.points[6].x = static_cast<float>(320.0 - narrow * 80.0);
    INFO("shoulders " << 2.0 * narrow << " of the usual width");
    CHECK_FALSE(tt::features(kp, kMinConf).has_value());
  }
  // A slight turn (shoulders 0.8 of the hip-predicted width) is still judged
  tc::Keypoints kp = fig(synthtaught::low_v());
  kp.points[5].x = static_cast<float>(320.0 + 0.4 * 80.0);
  kp.points[6].x = static_cast<float>(320.0 - 0.4 * 80.0);
  CHECK(tt::features(kp, kMinConf).has_value());
}

TEST_CASE("features are unjudgeable when the shoulders are not apart sideways", "[taught][features]")
{
  // One shoulder above the other (a person lying down or rolled), no hips to say turned
  tc::Keypoints kp = fig(synthtaught::low_v());
  kp.points[11].z = 0.0f;
  kp.points[12].z = 0.0f;
  kp.points[5].x = 320.0f;
  kp.points[5].y = 160.0f;
  kp.points[6].x = 320.0f;
  kp.points[6].y = 240.0f;
  CHECK_FALSE(tt::features(kp, kMinConf).has_value());
}

TEST_CASE("features are unjudgeable when a segment is shorter than 0.25 shoulder widths",
          "[taught][features]")
{
  struct Cut
  {
    const char* name;
    size_t from; // the segment from this keypoint
    size_t to;   // to this one: the second is moved
  };
  const Cut cuts[] = {
      {"left upper arm", 5, 7}, {"left forearm", 7, 9}, {"right upper arm", 6, 8}, {"right forearm", 8, 10}};
  for (const Cut& cut : cuts)
  {
    for (double length_sw : {0.0, 0.1, 0.24})
    {
      INFO(cut.name << " " << length_sw << " sw");
      tc::Keypoints kp = fig(synthtaught::low_v());
      // Move the far end of the segment to 80 px * length_sw from its start, straight down
      kp.points[cut.to].x = kp.points[cut.from].x;
      kp.points[cut.to].y = kp.points[cut.from].y + static_cast<float>(length_sw * 80.0);
      CHECK_FALSE(tt::features(kp, kMinConf).has_value());
    }
    // 0.26 sw is long enough
    tc::Keypoints kp = fig(synthtaught::low_v());
    kp.points[cut.to].x = kp.points[cut.from].x;
    kp.points[cut.to].y = kp.points[cut.from].y + static_cast<float>(0.26 * 80.0);
    INFO(cut.name << " 0.26 sw");
    CHECK(tt::features(kp, kMinConf).has_value());
  }
  // An arm pointing at the camera: both segments short at once
  Body body;
  body.upper_len = 0.2;
  body.fore_len = 0.2;
  CHECK_FALSE(tt::features(fig(synthtaught::low_v(), body), kMinConf).has_value());
}

TEST_CASE("arms_seen_but_too_short is true only for a frame judged and too foreshortened",
          "[taught][features]")
{
  // An arm pointing at the camera: every arm point seen, both segments short
  Body short_arms;
  short_arms.upper_len = 0.2;
  short_arms.fore_len = 0.2;
  const tc::Keypoints toward = fig(synthtaught::low_v(), short_arms);
  REQUIRE_FALSE(tt::features(toward, kMinConf).has_value());
  CHECK(tt::arms_seen_but_too_short(toward, kMinConf));

  // each of the four segments alone
  const std::pair<size_t, size_t> segments[] = {{5, 7}, {7, 9}, {6, 8}, {8, 10}};
  for (const auto& [from, to] : segments)
  {
    INFO("segment " << from << " to " << to);
    tc::Keypoints kp = fig(synthtaught::low_v());
    kp.points[to].x = kp.points[from].x;
    kp.points[to].y = kp.points[from].y + 0.1f * 80.0f;
    CHECK(tt::arms_seen_but_too_short(kp, kMinConf));
  }

  // a frame with features is not "too short"
  CHECK_FALSE(tt::arms_seen_but_too_short(fig(synthtaught::low_v()), kMinConf));

  // everything else that makes features() empty is not "too short" either: the arms are not seen
  for (size_t index : kArmPoints)
  {
    tc::Keypoints kp = toward;
    kp.points[index].z = 0.1f;
    CHECK_FALSE(tt::arms_seen_but_too_short(kp, kMinConf));
  }
  for (tc::Validity v :
       {tc::Validity::Unavailable, tc::Validity::Invalid, tc::Validity::Stale, tc::Validity::Predicted})
  {
    tc::Keypoints kp = toward;
    kp.validity = v;
    CHECK_FALSE(tt::arms_seen_but_too_short(kp, kMinConf));
  }
  CHECK_FALSE(tt::arms_seen_but_too_short(tc::Keypoints{}, kMinConf));
  for (const double bad : {0.0, -0.1, 1.5, kNan, kInf})
  {
    CHECK_FALSE(tt::arms_seen_but_too_short(toward, bad));
  }
  // the scale unknown, and a person turned sideways
  Body tiny;
  tiny.sw = 5.0;
  tiny.upper_len = 0.2;
  tiny.fore_len = 0.2;
  CHECK_FALSE(tt::arms_seen_but_too_short(fig(synthtaught::low_v(), tiny), kMinConf));
  tc::Keypoints turned = toward;
  turned.points[5].x = 320.0f + 0.1f * 80.0f;
  turned.points[6].x = 320.0f - 0.1f * 80.0f;
  CHECK_FALSE(tt::arms_seen_but_too_short(turned, kMinConf));
}

// ── Distance ──────────────────────────────────────────────────────────────

namespace
{

tt::TaughtGesture by_hand_gesture()
{
  tt::TaughtGesture g;
  g.name = "by_hand";
  g.centre = {10.0, 20.0, 30.0, 40.0, 1.0, 1.2};
  g.tolerance = {12.0, 12.0, 15.0, 20.0, 0.15, 0.3};
  return g;
}

} // namespace

TEST_CASE("distance is the largest deviation in tolerance units (worked by hand)", "[taught][distance]")
{
  const tt::TaughtGesture g = by_hand_gesture();

  // On the centre: 0
  CHECK(tt::distance(g, g.centre) == 0.0);

  // One feature off by half its tolerance
  tt::FeatureVector x = g.centre;
  x[0] += 6.0; // 6 / 12
  CHECK(tt::distance(g, x) == Catch::Approx(0.5).margin(1e-12));

  // Several features off, the largest decides: 6/12 = 0.5, 6/12 = 0.5, 15/15 = 1.0, 10/20 = 0.5,
  // 0.075/0.15 = 0.5, 0.15/0.3 = 0.5
  x = {16.0, 14.0, 15.0, 50.0, 1.075, 1.05};
  CHECK(tt::distance(g, x) == Catch::Approx(1.0).margin(1e-12));

  // Either direction counts the same
  x = {4.0, 26.0, 15.0, 30.0, 0.925, 1.35};
  CHECK(tt::distance(g, x) == Catch::Approx(1.0).margin(1e-12));

  // A feature with a small tolerance dominates: reach right 0.3 off with tolerance 0.3
  x = g.centre;
  x[5] += 0.45; // 0.45 / 0.3 = 1.5
  CHECK(tt::distance(g, x) == Catch::Approx(1.5).margin(1e-12));

  // Exactly one tolerance away is a distance of 1: the edge of a match
  x = g.centre;
  x[3] -= 20.0;
  CHECK(tt::distance(g, x) == Catch::Approx(1.0).margin(1e-12));
}

TEST_CASE("distance wraps the angle features at 180 and not the reach features", "[taught][distance]")
{
  tt::TaughtGesture g = by_hand_gesture();
  g.centre = {175.0, -170.0, 0.0, 180.0, 0.5, 0.5};

  // 175 against -175 is 10 degrees apart (not 350): 10 / 12
  tt::FeatureVector x = g.centre;
  x[0] = -175.0;
  CHECK(tt::distance(g, x) == Catch::Approx(10.0 / 12.0).margin(1e-12));

  // -170 against 170 is 20 degrees apart: 20 / 12
  x = g.centre;
  x[1] = 170.0;
  CHECK(tt::distance(g, x) == Catch::Approx(20.0 / 12.0).margin(1e-12));

  // 180 against -180 is the same angle
  x = g.centre;
  x[3] = -180.0;
  CHECK(tt::distance(g, x) == 0.0);

  // The same seam from the centre at 0: 180 and -180 are both 180 degrees away
  x = g.centre;
  x[2] = 180.0;
  CHECK(tt::distance(g, x) == Catch::Approx(180.0 / 15.0).margin(1e-12));
  x[2] = -180.0;
  CHECK(tt::distance(g, x) == Catch::Approx(180.0 / 15.0).margin(1e-12));

  // A full turn is no difference
  x = g.centre;
  x[0] += 360.0;
  x[1] -= 720.0;
  CHECK(tt::distance(g, x) == Catch::Approx(0.0).margin(1e-9));

  // Reach does not wrap: 360 off is 360 off
  x = g.centre;
  x[4] += 360.0;
  CHECK(tt::distance(g, x) == Catch::Approx(360.0 / 0.15).margin(1e-6));
}

TEST_CASE("distance treats a vector that is not finite as infinitely far, and bad tolerances as errors",
          "[taught][distance]")
{
  const tt::TaughtGesture g = by_hand_gesture();
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    for (double bad : {kNan, kInf, -kInf})
    {
      tt::FeatureVector x = g.centre;
      x[i] = bad;
      INFO("feature " << i << " = " << bad);
      CHECK(tt::distance(g, x) == kInf);
    }
  }
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    for (double bad : {0.0, -1.0, kNan, kInf})
    {
      tt::TaughtGesture broken = g;
      broken.tolerance[i] = bad;
      INFO("tolerance " << i << " = " << bad);
      CHECK_THROWS_AS(tt::distance(broken, g.centre), std::invalid_argument);
    }
  }
}

TEST_CASE("a clean figure of a posture is at distance zero from the gesture centred on it",
          "[taught][distance]")
{
  for (const auto& named : synthtaught::test_poses())
  {
    INFO(named.name);
    const tt::TaughtGesture g = gesture_for(named.name, named.posture);
    for (bool mirrored : {false, true})
    {
      Body body;
      body.mirrored = mirrored;
      body.sw = mirrored ? 35.0 : 150.0;
      const auto x = tt::features(fig(named.posture, body), kMinConf);
      REQUIRE(x.has_value());
      CHECK(tt::distance(g, *x) < 0.1);
    }
  }
}

// ── The canonical stick figure ────────────────────────────────────────────

TEST_CASE("the canonical figure has the proportions and head and hips of synthetic_pose",
          "[taught][canonical]")
{
  const Posture posture{Arm{175.0, 170.0}, Arm{20.0, -40.0}};
  const auto x = expected_features(posture);
  const tc::Keypoints canon = tt::canonical_keypoints(x);

  CHECK(canon.validity == tc::Validity::Fresh);
  for (const auto& p : canon.points)
  {
    CHECK(p.z == 1.0f);
  }

  // The same as the synthetic figure of a person 100 px wide in the middle of a 640 by 400 image
  Body body;
  body.sw = 100.0;
  const tc::Keypoints want = fig(posture, body);
  for (size_t i = 0; i < tc::kBodyKeypoints; ++i)
  {
    INFO("keypoint " << i);
    CHECK(canon.points[i].x == Catch::Approx(want.points[i].x).margin(1e-3));
    CHECK(canon.points[i].y == Catch::Approx(want.points[i].y).margin(1e-3));
  }

  // The stated sizes: shoulder width 100, upper arm 80, forearm 70
  const auto dist = [&](size_t a, size_t b)
  { return std::hypot(canon.points[a].x - canon.points[b].x, canon.points[a].y - canon.points[b].y); };
  CHECK(dist(5, 6) == Catch::Approx(100.0).margin(1e-3));
  CHECK(dist(5, 7) == Catch::Approx(80.0).margin(1e-3));
  CHECK(dist(7, 9) == Catch::Approx(70.0).margin(1e-3));
  CHECK(dist(6, 8) == Catch::Approx(80.0).margin(1e-3));
  CHECK(dist(8, 10) == Catch::Approx(70.0).margin(1e-3));
}

TEST_CASE("the canonical figure of a vector with a non-finite angle is empty and unjudgeable",
          "[taught][canonical]")
{
  for (size_t i = 0; i < tt::kAngleFeatureCount; ++i)
  {
    tt::FeatureVector x = expected_features(synthtaught::low_v());
    x[i] = kNan;
    const tc::Keypoints kp = tt::canonical_keypoints(x);
    INFO("feature " << i);
    CHECK(kp.validity != tc::Validity::Fresh);
    CHECK_FALSE(tt::features(kp, kMinConf).has_value());
    CHECK_FALSE(gs::classify_pose(kp).has_value());
  }
}

TEST_CASE("the canonical figure round-trips: features of canonical(x) equal x", "[taught][canonical]")
{
  // The poses
  for (const auto& named : synthtaught::test_poses())
  {
    const auto x = expected_features(named.posture);
    const auto y = tt::features(tt::canonical_keypoints(x), kMinConf);
    INFO(named.name);
    REQUIRE(y.has_value());
    INFO("x " << show(x) << " y " << show(*y));
    CHECK(same_features(*y, x));
  }
  for (const auto& named : synthtaught::must_refuse_poses())
  {
    const auto x = expected_features(named.posture);
    const auto y = tt::features(tt::canonical_keypoints(x), kMinConf);
    INFO(named.name);
    REQUIRE(y.has_value());
    CHECK(same_features(*y, x));
  }
  // Random vectors, the seam included; the reach of the canonical proportions follows the angles
  Rng rng(4242);
  for (int i = 0; i < 500; ++i)
  {
    const auto x = expected_features(random_posture(rng));
    const auto y = tt::features(tt::canonical_keypoints(x), kMinConf);
    REQUIRE(y.has_value());
    INFO("x " << show(x) << " y " << show(*y));
    CHECK(same_features(*y, x));
  }
  // And from a measured vector of a figure of another size, mirroring and arm length
  for (int i = 0; i < 100; ++i)
  {
    const Body body = synthpose::random_body(rng);
    const auto measured = tt::features(fig(random_posture(rng), body), kMinConf);
    REQUIRE(measured.has_value());
    const auto y = tt::features(tt::canonical_keypoints(*measured), kMinConf);
    REQUIRE(y.has_value());
    for (size_t k = 0; k < tt::kAngleFeatureCount; ++k)
    {
      INFO("feature " << k << ": " << (*measured)[k] << " vs " << (*y)[k]);
      CHECK(std::fabs(wrap_deg((*y)[k] - (*measured)[k])) <= kAngleTolDeg);
    }
  }
}

// ── The sample points ─────────────────────────────────────────────────────

TEST_CASE(
    "the inflated box is sampled at the centre, corners, axis extremes, face centres and 2000 points inside",
    "[taught][separation]")
{
  tt::TaughtGesture g = gesture_for("sample_me", synthtaught::low_v());
  g.tolerance = {12.0, 14.0, 16.0, 18.0, 0.15, 0.2};
  const auto samples = tt::inflated_box_samples(g);
  REQUIRE(samples.size() == 1u + 16u + 8u + 24u + static_cast<size_t>(tt::kFixedGestureRandomSamples));
  REQUIRE(tt::kFirstRandomSample == 49u);

  // 0: the centre
  CHECK(samples[0] == g.centre);

  // 1..16: the corners, every sign combination of the four angle features once
  std::vector<int> seen;
  for (size_t s = 1; s <= 16; ++s)
  {
    int mask = 0;
    for (size_t i = 0; i < 4; ++i)
    {
      const double offset = samples[s][i] - g.centre[i];
      CHECK(std::fabs(offset) == Catch::Approx(tt::kSeparationInflation * g.tolerance[i]).margin(1e-9));
      mask |= (offset > 0.0 ? 1 : 0) << i;
    }
    seen.push_back(mask);
  }
  std::sort(seen.begin(), seen.end());
  for (int m = 0; m < 16; ++m)
  {
    CHECK(seen[static_cast<size_t>(m)] == m);
  }

  // 17..24: one angle feature at either end, the rest at the centre
  for (size_t s = 17; s <= 24; ++s)
  {
    int moved = 0;
    for (size_t i = 0; i < 4; ++i)
    {
      const double offset = samples[s][i] - g.centre[i];
      if (offset != 0.0)
      {
        ++moved;
        CHECK(std::fabs(offset) == Catch::Approx(tt::kSeparationInflation * g.tolerance[i]).margin(1e-9));
      }
    }
    CHECK(moved == 1);
  }

  // 25..48: two angle features at an end, every pair and sign combination once
  std::vector<int> faces;
  for (size_t s = 25; s <= 48; ++s)
  {
    int moved = 0;
    int code = 0;
    for (size_t i = 0; i < 4; ++i)
    {
      const double offset = samples[s][i] - g.centre[i];
      if (offset != 0.0)
      {
        ++moved;
        CHECK(std::fabs(offset) == Catch::Approx(tt::kSeparationInflation * g.tolerance[i]).margin(1e-9));
        code |= (offset > 0.0 ? 2 : 1) << (2 * i);
      }
    }
    CHECK(moved == 2);
    faces.push_back(code);
  }
  std::sort(faces.begin(), faces.end());
  CHECK(std::adjacent_find(faces.begin(), faces.end()) == faces.end());

  // The rest: inside the box, and the reach entries are the centre's
  for (size_t s = tt::kFirstRandomSample; s < samples.size(); ++s)
  {
    for (size_t i = 0; i < 4; ++i)
    {
      CHECK(std::fabs(samples[s][i] - g.centre[i]) <= tt::kSeparationInflation * g.tolerance[i] + 1e-9);
    }
    CHECK(samples[s][4] == g.centre[4]);
    CHECK(samples[s][5] == g.centre[5]);
  }
}

TEST_CASE("the samples are the same on every call and every platform", "[taught][separation]")
{
  const tt::TaughtGesture g = gesture_for("repeatable", synthtaught::fore_cross());
  const auto a = tt::inflated_box_samples(g);
  const auto b = tt::inflated_box_samples(g);
  CHECK(a == b);

  // The random samples come from std::mt19937_64's raw output through plain arithmetic, so the
  // sequence is fixed by the standard. Rebuilt here with the same recipe: the first inside point
  // takes four draws, the first of them for feature 0.
  std::mt19937_64 engine(tt::kSeparationSeed);
  const auto unit = [&engine]() { return static_cast<double>(engine() >> 11) * (1.0 / 9007199254740992.0); };
  tt::FeatureVector first = g.centre;
  for (size_t i = 0; i < 4; ++i)
  {
    const double u = unit();
    first[i] = g.centre[i] + tt::kSeparationInflation * g.tolerance[i] * (2.0 * u - 1.0);
  }
  for (size_t i = 0; i < tt::kFeatureCount; ++i)
  {
    CHECK(a[tt::kFirstRandomSample][i] == Catch::Approx(first[i]).margin(1e-9));
  }
}

// ── Separation: against the fixed gestures ────────────────────────────────

TEST_CASE("a pose in the middle of a fixed gesture is refused and names it", "[taught][separation]")
{
  const struct
  {
    const char* expect;
    Posture posture;
  } cases[] = {
      {"recall", Posture{Arm{170.0, 172.0}, Arm{170.0, 172.0}}},
      {"confirm", Posture{Arm{90.0, 90.0}, Arm{90.0, 90.0}}},
      {"point_left", Posture{Arm{90.0, 90.0}, Arm{6.0, 6.0}}},
      {"point_right", Posture{Arm{6.0, 6.0}, Arm{90.0, 90.0}}},
  };
  for (const auto& c : cases)
  {
    INFO(c.expect);
    const auto hit = tt::overlap_with_fixed_gestures(gesture_for("mine", c.posture));
    REQUIRE(hit.has_value());
    CHECK(hit->with == c.expect);
    CHECK_THAT(hit->message, ContainsSubstring(c.expect));
  }
}

TEST_CASE("y_pose and cactus overlap recall", "[taught][separation]")
{
  for (const auto& named : {synthtaught::NamedPosture{"y_pose", synthtaught::y_pose()},
                            synthtaught::NamedPosture{"cactus", synthtaught::cactus()}})
  {
    INFO(named.name);
    const auto hit = tt::overlap_with_fixed_gestures(gesture_for(named.name, named.posture));
    REQUIRE(hit.has_value());
    INFO(hit->message);
    CHECK(hit->with == "recall");
  }
}

TEST_CASE("every hit is a pose the real classifier reads as that fixed gesture", "[taught][separation]")
{
  // The reported sample, drawn as the canonical figure, is classified by gesture::classify_pose
  // with the thresholds loosened for the gesture that was named
  const std::vector<Posture> hits = {
      synthtaught::y_pose(), synthtaught::cactus(), Posture{Arm{90.0, 90.0}, Arm{90.0, 90.0}},
      Posture{Arm{90.0, 90.0}, Arm{6.0, 6.0}}, Posture{Arm{6.0, 6.0}, Arm{90.0, 90.0}}};
  for (const Posture& posture : hits)
  {
    const auto hit = tt::overlap_with_fixed_gestures(gesture_for("mine", posture));
    REQUIRE(hit.has_value());
    const tc::Keypoints kp = tt::canonical_keypoints(hit->at);
    bool found = false;
    for (std::optional<gs::Pose> previous :
         {std::optional<gs::Pose>{}, std::optional<gs::Pose>{gs::Pose::Recall},
          std::optional<gs::Pose>{gs::Pose::Confirm}, std::optional<gs::Pose>{gs::Pose::PointLeft},
          std::optional<gs::Pose>{gs::Pose::PointRight}})
    {
      const auto pose = gs::classify_pose(kp, gs::PoseParams{}, previous);
      found = found || (pose.has_value() && std::string(gs::to_string(*pose)) == hit->with);
    }
    INFO(hit->with << " at " << show(hit->at));
    CHECK(found);
  }
}

TEST_CASE("the margin of the inflated box is what pushes a pose into a fixed gesture", "[taught][separation]")
{
  // Both arms at an angle below the horizontal: the exact pose is no fixed gesture, but the box
  // inflated by 1.5 x the 12 degree tolerance reaches into the loosened range of confirm and
  // point (60 degrees from hanging and up, with the 5 degrees of hysteresis)
  const Posture below_level{Arm{48.0, 48.0}, Arm{48.0, 48.0}};
  CHECK_FALSE(gs::classify_pose(tt::canonical_keypoints(expected_features(below_level)), gs::PoseParams{})
                  .has_value());
  const auto near_level = tt::overlap_with_fixed_gestures(gesture_for("near", below_level));
  REQUIRE(near_level.has_value());
  INFO(near_level->with << ": " << near_level->message);
  CHECK((near_level->with == "confirm" || near_level->with == "point_left" ||
         near_level->with == "point_right"));

  // The same pose with a tolerance of 6 degrees (inflated 9) stays out of it
  const auto far = tt::overlap_with_fixed_gestures(gesture_for("far", below_level, 6.0));
  CHECK_FALSE(far.has_value());
}

TEST_CASE("low_v at 50/50 overlaps point_left at the floor tolerance, which the design did not expect",
          "[taught][separation]")
{
  // MEASURED, contradicting the hand-worked expectation of the design (section 6) that low_v is
  // acceptable: the box inflated by 1.5 x 12 = 18 degrees reaches 68 degrees on the left arm
  // (level to within 22 degrees, inside the loosened 30) with the right arm at 32 (down).
  const auto hit = tt::overlap_with_fixed_gestures(gesture_for("low_v", synthtaught::low_v()));
  REQUIRE(hit.has_value());
  INFO(hit->message);
  CHECK(hit->with == "point_left");
  // The classifier agrees on the reported sample
  bool found = false;
  for (gs::Pose previous : {gs::Pose::Recall, gs::Pose::Confirm, gs::Pose::PointLeft, gs::Pose::PointRight})
  {
    const auto pose = gs::classify_pose(tt::canonical_keypoints(hit->at), gs::PoseParams{}, previous);
    found = found || (pose && *pose == gs::Pose::PointLeft);
  }
  CHECK(found);
  // ... and not on the centre itself: the pose as such is no gesture, even with point_left loosened
  CHECK_FALSE(gs::classify_pose(tt::canonical_keypoints(expected_features(synthtaught::low_v())),
                                gs::PoseParams{}, gs::Pose::PointLeft)
                  .has_value());
}

TEST_CASE("the poses taught in the tests do or do not overlap a fixed gesture (as measured)",
          "[taught][separation]")
{
  std::ostringstream report;
  report << "Fixed-gesture overlap of the test poses, tolerance at the floors (12 deg, 0.15 sw):\n";
  for (const auto& named : synthtaught::test_poses())
  {
    const auto hit = tt::overlap_with_fixed_gestures(gesture_for(named.name, named.posture));
    report << "  " << named.name << ": " << (hit ? "OVERLAPS " + hit->with + " at " + show(hit->at) : "clear")
           << "\n";
  }
  const auto shallow = tt::overlap_with_fixed_gestures(gesture_for("shallow_v", synthtaught::shallow_v()));
  report << "  shallow_v (low_v at 40/40): " << (shallow ? "OVERLAPS " + shallow->with : "clear") << "\n";
  WARN(report.str());

  // wing_up_left, out_and_up and fore_cross are clear; low_v is not (previous test); shallow_v is
  CHECK_FALSE(tt::overlap_with_fixed_gestures(gesture_for("wing_up_left", synthtaught::wing_up_left())));
  CHECK_FALSE(tt::overlap_with_fixed_gestures(gesture_for("out_and_up", synthtaught::out_and_up())));
  CHECK_FALSE(tt::overlap_with_fixed_gestures(gesture_for("fore_cross", synthtaught::fore_cross())));
  CHECK_FALSE(shallow.has_value());
}

TEST_CASE("the accepted test poses are clear of the fixed gestures on an independent sample",
          "[taught][separation]")
{
  // A second sample, with another seed, for the poses that passed the check: the first sample
  // cannot have missed a region the classifier accepts
  for (const auto& named : synthtaught::accepted_test_poses())
  {
    const std::string& name = named.name;
    const Posture& posture = named.posture;
    const tt::TaughtGesture g = gesture_for(name, posture);
    std::mt19937_64 engine(987654321ULL);
    const auto unit = [&engine]()
    { return static_cast<double>(engine() >> 11) * (1.0 / 9007199254740992.0); };
    int hits = 0;
    for (int s = 0; s < 3000; ++s)
    {
      tt::FeatureVector x = g.centre;
      for (size_t i = 0; i < 4; ++i)
      {
        const double u = unit();
        x[i] = g.centre[i] + tt::kSeparationInflation * g.tolerance[i] * (2.0 * u - 1.0);
      }
      const tc::Keypoints kp = tt::canonical_keypoints(x);
      for (std::optional<gs::Pose> previous :
           {std::optional<gs::Pose>{gs::Pose::Recall}, std::optional<gs::Pose>{gs::Pose::Confirm},
            std::optional<gs::Pose>{gs::Pose::PointLeft}, std::optional<gs::Pose>{gs::Pose::PointRight}})
      {
        hits += gs::classify_pose(kp, gs::PoseParams{}, previous).has_value() ? 1 : 0;
      }
    }
    INFO(name);
    CHECK(hits == 0);
  }
}

// ── Separation: arms at rest and hands on hips ────────────────────────────

TEST_CASE("arms at rest overlap the rest range and are refused", "[taught][separation]")
{
  const auto hit = tt::overlap_with_arms_at_rest(gesture_for("standing", synthtaught::arms_at_rest()));
  REQUIRE(hit.has_value());
  CHECK(hit->with == "arms_at_rest");
  CHECK_THAT(hit->message, ContainsSubstring("rest"));

  // Not just exactly at rest: anything whose inflated box reaches the range (the range is
  // upper 3..12 and fore 3..14 degrees, widened by 5, on both arms)
  CHECK(
      tt::overlap_with_arms_at_rest(gesture_for("a", Posture{Arm{30.0, 30.0}, Arm{30.0, 30.0}})).has_value());
  CHECK_FALSE(
      tt::overlap_with_arms_at_rest(gesture_for("b", Posture{Arm{60.0, 60.0}, Arm{60.0, 60.0}})).has_value());
  // Only one arm down is not standing still
  CHECK_FALSE(tt::overlap_with_arms_at_rest(gesture_for("wing", synthtaught::wing_up_left())).has_value());
}

TEST_CASE("the rest range wraps: an arm at -170 is far from rest, one at -2 is rest", "[taught][separation]")
{
  CHECK(
      tt::overlap_with_arms_at_rest(gesture_for("a", Posture{Arm{-2.0, -2.0}, Arm{-2.0, -2.0}})).has_value());
  CHECK_FALSE(
      tt::overlap_with_arms_at_rest(gesture_for("b", Posture{Arm{-170.0, -170.0}, Arm{-170.0, -170.0}}))
          .has_value());
}

TEST_CASE("hands on hips overlap the hips range and only warn", "[taught][separation]")
{
  const auto hit = tt::overlap_with_hands_on_hips(gesture_for("hips", synthtaught::hands_on_hips()));
  REQUIRE(hit.has_value());
  CHECK(hit->with == "hands_on_hips");
  CHECK_THAT(hit->message, ContainsSubstring("hips"));

  // It is not at rest, and the hips pose is not a fixed gesture
  CHECK_FALSE(tt::overlap_with_arms_at_rest(gesture_for("hips", synthtaught::hands_on_hips())).has_value());
  CHECK_FALSE(tt::overlap_with_fixed_gestures(gesture_for("hips", synthtaught::hands_on_hips())).has_value());

  // Arms at rest and the test poses are clear of the hips
  CHECK_FALSE(tt::overlap_with_hands_on_hips(gesture_for("rest", synthtaught::arms_at_rest())).has_value());
  CHECK_FALSE(tt::overlap_with_hands_on_hips(gesture_for("wing", synthtaught::wing_up_left())).has_value());
}

TEST_CASE("the rest and hips checks follow the tolerance of the gesture", "[taught][separation]")
{
  // 12 degree tolerance inflates to 18: a pose 30 degrees from the edge of the rest range is
  // clear with a small tolerance and touching with a large one
  const Posture p{Arm{50.0, 50.0}, Arm{50.0, 50.0}};
  CHECK_FALSE(tt::overlap_with_arms_at_rest(gesture_for("small", p, 12.0)).has_value()); // 32 > 19
  CHECK(tt::overlap_with_arms_at_rest(gesture_for("large", p, 30.0)).has_value());       // 5 < 19
}

// ── Separation: between taught gestures ───────────────────────────────────

TEST_CASE("separation between two gestures is the largest gap in summed tolerances (by hand)",
          "[taught][separation]")
{
  tt::TaughtGesture a = by_hand_gesture();
  tt::TaughtGesture b = by_hand_gesture();
  b.centre = {10.0 + 30.0, 20.0, 30.0, 40.0, 1.0, 1.2};
  b.tolerance = {12.0, 12.0, 15.0, 20.0, 0.15, 0.3};

  // 30 / (12 + 12) = 1.25: boxes overlap
  CHECK(tt::separation(a, b) == Catch::Approx(1.25).margin(1e-12));
  CHECK(tt::separation(b, a) == Catch::Approx(1.25).margin(1e-12));
  const auto hit = tt::overlap_with_taught(b, a);
  REQUIRE(hit.has_value());
  CHECK(hit->with == "by_hand");

  // 36 / 24 = 1.5: exactly clear (refuse below 1.5)
  b.centre[0] = 10.0 + 36.0;
  CHECK(tt::separation(a, b) == Catch::Approx(1.5).margin(1e-12));
  CHECK_FALSE(tt::overlap_with_taught(b, a).has_value());

  // The largest feature decides, not the first: reach left differs by 0.6 with tolerances
  // 0.15 + 0.15: 0.6 / 0.3 = 2
  b.centre = a.centre;
  b.centre[4] += 0.6;
  CHECK(tt::separation(a, b) == Catch::Approx(2.0).margin(1e-12));

  // Different tolerances add: 40 / (12 + 28) = 1.0
  b.centre = a.centre;
  b.centre[1] += 40.0;
  b.tolerance[1] = 28.0;
  CHECK(tt::separation(a, b) == Catch::Approx(1.0).margin(1e-12));
  CHECK(tt::overlap_with_taught(b, a).has_value());
}

TEST_CASE("separation wraps the angles across 180 and not the reach", "[taught][separation]")
{
  tt::TaughtGesture a = by_hand_gesture();
  tt::TaughtGesture b = by_hand_gesture();
  a.centre = {175.0, 20.0, 30.0, 40.0, 1.0, 1.2};
  b.centre = {-175.0, 20.0, 30.0, 40.0, 1.0, 1.2};
  // 10 degrees apart, not 350: 10 / 24
  CHECK(tt::separation(a, b) == Catch::Approx(10.0 / 24.0).margin(1e-12));
  CHECK(tt::overlap_with_taught(a, b).has_value());

  b.centre = a.centre;
  a.centre[4] = 0.5;
  b.centre[4] = 0.5 + 360.0;
  CHECK(tt::separation(a, b) == Catch::Approx(360.0 / 0.3).margin(1e-6));
}

TEST_CASE("the message names the feature that sets the separation, not the largest raw gap",
          "[taught][separation]")
{
  tt::TaughtGesture a = by_hand_gesture();
  tt::TaughtGesture b = by_hand_gesture();
  b.name = "other";
  // 6 degrees over 24 is 0.25; 0.2 shoulder widths over 0.3 is 0.67 and sets the separation
  b.centre[0] += 6.0;
  b.centre[4] += 0.2;
  CHECK(tt::separation(a, b) == Catch::Approx(0.2 / 0.3).margin(1e-9));
  const auto hit = tt::overlap_with_taught(a, b);
  REQUIRE(hit.has_value());
  CHECK_THAT(hit->message, ContainsSubstring("reach_left_sw"));
  CHECK_THAT(hit->message, ContainsSubstring("0.20 shoulder widths"));
}

TEST_CASE("a duplicate of low_v shifted by 10 degrees is refused against low_v", "[taught][separation]")
{
  const tt::TaughtGesture low_v = gesture_for("low_v", synthtaught::low_v());
  const tt::TaughtGesture twin = gesture_for("low_v_shifted", synthtaught::low_v_shifted());
  // 10 / 24 on every angle; the reach of the two V's is the same
  CHECK(tt::separation(low_v, twin) == Catch::Approx(10.0 / 24.0).margin(1e-6));
  const auto hit = tt::overlap_with_taught(twin, low_v);
  REQUIRE(hit.has_value());
  CHECK(hit->with == "low_v");
  CHECK_THAT(hit->message, ContainsSubstring("low_v"));
}

TEST_CASE("the test poses are separated from each other", "[taught][separation]")
{
  std::ostringstream report;
  report << std::fixed << std::setprecision(2);
  for (const auto& poses : {synthtaught::test_poses(), synthtaught::accepted_test_poses()})
  {
    report << "Pairwise separation (refused below " << tt::kMinTaughtSeparation << ") of " << poses[0].name
           << ", " << poses[1].name << ", " << poses[2].name << ", " << poses[3].name << ":\n";
    for (size_t i = 0; i < poses.size(); ++i)
    {
      for (size_t j = i + 1; j < poses.size(); ++j)
      {
        const auto a = gesture_for(poses[i].name, poses[i].posture);
        const auto b = gesture_for(poses[j].name, poses[j].posture);
        const double sep = tt::separation(a, b);
        report << "  " << poses[i].name << " / " << poses[j].name << ": " << sep << "\n";
        INFO(poses[i].name << " / " << poses[j].name << " = " << sep);
        CHECK(sep >= tt::kMinTaughtSeparation);
        CHECK_FALSE(tt::overlap_with_taught(a, b).has_value());
        CHECK_FALSE(tt::overlap_with_taught(b, a).has_value());
        CHECK(tt::separation(a, b) == tt::separation(b, a));
      }
    }
  }
  WARN(report.str());
}

TEST_CASE("the accepted test poses pass every separation check", "[taught][separation]")
{
  // wing_up_left, out_and_up, shallow_v and fore_cross: no fixed gesture, not at rest, not on the
  // hips (no warning either), and none overlaps another
  const auto poses = synthtaught::accepted_test_poses();
  std::vector<tt::TaughtGesture> taught;
  for (const auto& named : poses)
  {
    const tt::TaughtGesture g = gesture_for(named.name, named.posture);
    INFO(named.name);
    CHECK_FALSE(tt::overlap_with_fixed_gestures(g).has_value());
    CHECK_FALSE(tt::overlap_with_arms_at_rest(g).has_value());
    CHECK_FALSE(tt::overlap_with_hands_on_hips(g).has_value());
    for (const auto& earlier : taught)
    {
      CHECK_FALSE(tt::overlap_with_taught(g, earlier).has_value());
    }
    taught.push_back(g);
  }
}

TEST_CASE("every must-refuse pose is refused by some check", "[taught][separation]")
{
  const std::vector<tt::TaughtGesture> existing = {gesture_for("low_v", synthtaught::low_v())};
  for (const auto& named : synthtaught::must_refuse_poses())
  {
    const tt::TaughtGesture g = gesture_for(named.name, named.posture);
    std::optional<tt::Overlap> hit = tt::overlap_with_fixed_gestures(g);
    if (!hit)
    {
      hit = tt::overlap_with_arms_at_rest(g);
    }
    if (!hit)
    {
      hit = tt::overlap_with_taught(g, existing[0]);
    }
    INFO(named.name);
    REQUIRE(hit.has_value());
    INFO(named.name << " is refused: " << hit->message);
    if (named.name == "y_pose" || named.name == "cactus")
    {
      CHECK(hit->with == "recall");
    }
    else if (named.name == "arms_at_rest")
    {
      CHECK(hit->with == "arms_at_rest");
    }
  }
}

// ── Measured: the jitter of the features on the synthetic noise model ─────

TEST_CASE("measured: per-feature jitter on the synthetic noise model", "[taught][measured]")
{
  // The design (section 2.4) estimates about 5 degrees on the upper arm, 6 on the forearm and
  // 0.07 sw on the reach for a jitter of 0.05 sw per coordinate of each point. Measured here on
  // 4000 frames of each test pose, no dropout (the jitter alone), then with the 5% dropout of
  // the standard noise model to see how many frames are judgeable.
  constexpr int kFrames = 4000;
  std::ostringstream report;
  report << "Measured feature jitter, 0.05 sw per coordinate, " << kFrames
         << " frames per pose, 80 px person\n"
         << "  rms = root mean square deviation from the clean value; robust = 1.4826 x median absolute "
            "deviation\n";
  report << std::fixed << std::setprecision(2);

  double sum_upper = 0.0;
  double sum_fore = 0.0;
  double sum_reach = 0.0;
  int pose_count = 0;
  double worst_judgeable_low = 1.0;
  double worst_judgeable_high = 0.0;

  for (const auto& named : synthtaught::test_poses())
  {
    Rng rng(2024 + static_cast<uint64_t>(pose_count));
    synthpose::Noise clean_noise;
    clean_noise.dropout = 0.0;
    const Body body; // 80 px
    const tc::Keypoints clean = fig(named.posture, body);
    const auto truth = expected_features(named.posture, body);

    std::array<std::vector<double>, tt::kFeatureCount> dev;
    int judged = 0;
    for (int f = 0; f < kFrames; ++f)
    {
      const auto kp = synthpose::with_noise(clean, body.sw, clean_noise, rng);
      const auto x = tt::features(kp, kMinConf);
      if (!x)
      {
        continue;
      }
      ++judged;
      for (size_t i = 0; i < tt::kFeatureCount; ++i)
      {
        dev[i].push_back(tt::is_angle_feature(i) ? wrap_deg((*x)[i] - truth[i]) : (*x)[i] - truth[i]);
      }
    }
    REQUIRE(judged > kFrames * 9 / 10); // only a short segment or a turned look can lose a frame here

    const auto rms = [](const std::vector<double>& v)
    {
      double s = 0.0;
      for (double d : v)
      {
        s += d * d;
      }
      return std::sqrt(s / static_cast<double>(v.size()));
    };
    const auto robust = [](std::vector<double> v)
    {
      std::sort(v.begin(), v.end());
      const double median = v[v.size() / 2];
      for (double& d : v)
      {
        d = std::fabs(d - median);
      }
      std::sort(v.begin(), v.end());
      return 1.4826 * v[v.size() / 2];
    };

    report << "  " << named.name << " (" << judged << " judged)\n";
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      report << "    " << std::setw(16) << std::left << tt::kFeatureNames[i] << std::right << " rms "
             << std::setw(5) << rms(dev[i]) << "  robust " << std::setw(5) << robust(dev[i]) << "\n";
    }
    sum_upper += rms(dev[0]) + rms(dev[2]);
    sum_fore += rms(dev[1]) + rms(dev[3]);
    sum_reach += rms(dev[4]) + rms(dev[5]);
    ++pose_count;

    // Loose bounds only: the numbers themselves are in the report
    for (size_t i = 0; i < tt::kFeatureCount; ++i)
    {
      if (tt::is_angle_feature(i))
      {
        CHECK(rms(dev[i]) > 2.0);
        CHECK(rms(dev[i]) < 12.0);
      }
      else
      {
        CHECK(rms(dev[i]) > 0.03);
        CHECK(rms(dev[i]) < 0.25);
      }
    }

    // With the 5% dropout of the standard noise model
    Rng rng2(7000 + static_cast<uint64_t>(pose_count));
    int judgeable = 0;
    for (int f = 0; f < kFrames; ++f)
    {
      const auto kp = synthpose::with_noise(clean, body.sw, synthpose::Noise{}, rng2);
      judgeable += tt::features(kp, kMinConf).has_value() ? 1 : 0;
    }
    const double share = static_cast<double>(judgeable) / kFrames;
    report << "    judgeable with 5% dropout: " << std::setprecision(1) << 100.0 * share
           << "% (0.95^6 = 73.5%)" << std::setprecision(2) << "\n";
    worst_judgeable_low = std::min(worst_judgeable_low, share);
    worst_judgeable_high = std::max(worst_judgeable_high, share);
  }
  report << "  mean over the poses: upper arm " << sum_upper / (2.0 * pose_count) << " deg, forearm "
         << sum_fore / (2.0 * pose_count) << " deg, reach " << sum_reach / (2.0 * pose_count)
         << " sw (design estimate: 5, 6, 0.07)\n";
  WARN(report.str());

  // The arithmetic of the design (a 0.05 sw jitter on both ends of a 0.8 sw segment is
  // 5.1 degrees) fixes the order of magnitude
  CHECK(sum_upper / (2.0 * pose_count) > 3.0);
  CHECK(sum_upper / (2.0 * pose_count) < 9.0);
  CHECK(sum_fore / (2.0 * pose_count) > 3.5);
  CHECK(sum_fore / (2.0 * pose_count) < 10.0);
  CHECK(worst_judgeable_low > 0.6);
  CHECK(worst_judgeable_high < 0.9);
}
