#include "../support/synthetic_pose.hpp"
#include "perception/gesture_arm.hpp"
#include "tiercel/config.hpp"
#include "tiercel/perception.hpp"

#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <spdlog/sinks/ostream_sink.h>
#include <spdlog/spdlog.h>
#include <sstream>
#include <string>
#include <vector>

using Catch::Approx;
using Catch::Matchers::ContainsSubstring;
using synthpose::Activity;
using synthpose::Arm;
using synthpose::Body;
using synthpose::Noise;
using synthpose::Posture;
using synthpose::Rng;

namespace gs = tc::gesture;

namespace
{

// ── Postures used by the rule tests (angles as in synthetic_pose.hpp) ──────

const Arm kHang{6.0, 6.0};
const Arm kUp{165.0, 168.0};
const Arm kOut{90.0, 90.0};

const Posture kIdle{kHang, kHang};
const Posture kRecall{kUp, kUp};
const Posture kConfirm{kOut, kOut};
const Posture kPointLeft{kOut, kHang};
const Posture kPointRight{kHang, kOut};

tc::Keypoints fig(const Posture& posture, const Body& body = Body{})
{
  return synthpose::figure(body, posture);
}

std::optional<gs::Pose> classify(const Posture& posture, const Body& body = Body{})
{
  return gs::classify_pose(fig(posture, body));
}

// The same figure with the confidence of some keypoints set
tc::Keypoints with_confidence(tc::Keypoints kp, std::initializer_list<size_t> indices, float z)
{
  for (size_t i : indices)
  {
    kp.points[i].z = z;
  }
  return kp;
}

// ── A rig that feeds the state machine at a fixed frame rate (30 fps unless told) ──

using People = std::map<int, tc::Keypoints>;

class Rig
{
public:
  explicit Rig(const gs::GestureParams& params = {}, double fps = 30.0) : machine(params), fps_(fps) {}

  // One frame at the next 1/fps tick
  void frame(const People& people, std::optional<int> owner = std::nullopt,
             tc::Validity owner_validity = tc::Validity::Fresh)
  {
    at(static_cast<double>(tick_) / fps_, people, owner, owner_validity);
    ++tick_;
  }

  // One frame at an explicit time (does not move the tick)
  void at(double t, const People& people, std::optional<int> owner = std::nullopt,
          tc::Validity owner_validity = tc::Validity::Fresh)
  {
    tc::PerceptionOutput out;
    out.keypoints = people;
    out.owner_id = owner;
    out.owner_validity = owner_validity;
    machine.update(t, out);
    last_frame_intents = out.intents.size();
    intents.insert(intents.end(), out.intents.begin(), out.intents.end());
  }

  // Frames covering `seconds`
  void hold(double seconds, const People& people, std::optional<int> owner = std::nullopt,
            tc::Validity owner_validity = tc::Validity::Fresh)
  {
    const int n = static_cast<int>(std::lround(seconds * fps_));
    for (int i = 0; i < n; ++i)
    {
      frame(people, owner, owner_validity);
    }
  }

  void hold(double seconds, const tc::Keypoints& kp, std::optional<int> owner = std::nullopt)
  {
    hold(seconds, People{{1, kp}}, owner);
  }

  double now() const { return static_cast<double>(tick_) / fps_; }

  size_t count(tc::IntentKind kind) const
  {
    return static_cast<size_t>(std::count_if(intents.begin(), intents.end(),
                                             [kind](const tc::Intent& i) { return i.kind == kind; }));
  }

  gs::GestureStateMachine machine;
  std::vector<tc::Intent> intents;
  size_t last_frame_intents{0};

private:
  double fps_;
  int tick_{0};
};

gs::GestureParams no_owner_needed()
{
  gs::GestureParams p;
  p.require_owner = false;
  return p;
}

// The module on its own, with the error wrapped the way tc::Perception wraps it. Built
// directly because tc::Perception also checks the module order, and a config with gestures
// and no keypoint source is (rightly) refused there.
std::unique_ptr<tc::IPerceptionModule> build_module(const tc::PipelineConfig& config)
{
  const tc::ModuleConfig& mod = config.perception.at(0);
  try
  {
    return tc::make_gesture_arm_module(mod);
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("perception module '" + mod.name + "' (type " + mod.type + "): " + e.what());
  }
}

tc::PipelineConfig gesture_config(const std::string& params_yaml)
{
  return tc::parse_config("pipeline:\n  input:\n    type: webcam\n  perception:\n    - type: gesture_arm\n"
                          "      name: arms\n" +
                              params_yaml,
                          "test");
}

} // namespace

// ═══════════════════════════════════════════════════════════════════════════
// Geometry
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("Each of the four poses is recognised from a clean stick figure", "[gesture][geometry]")
{
  REQUIRE(classify(kRecall) == gs::Pose::Recall);
  REQUIRE(classify(kConfirm) == gs::Pose::Confirm);
  REQUIRE(classify(kPointLeft) == gs::Pose::PointLeft);
  REQUIRE(classify(kPointRight) == gs::Pose::PointRight);
}

TEST_CASE("Arms hanging and other everyday positions are no pose", "[gesture][geometry]")
{
  REQUIRE_FALSE(classify(kIdle).has_value());
  // hands on hips: elbows out, wrists at the hips
  REQUIRE_FALSE(classify(Posture{Arm{55.0, -5.0}, Arm{55.0, -5.0}}).has_value());
  // one hand at the head
  REQUIRE_FALSE(classify(Posture{Arm{65.0, 160.0}, kHang}).has_value());
  // one arm raised, the other down: not a recall
  REQUIRE_FALSE(classify(Posture{kUp, kHang}).has_value());
  // arms swinging while walking
  REQUIRE_FALSE(classify(Posture{Arm{22.0, 32.0}, Arm{-6.0, 4.0}}).has_value());
}

TEST_CASE("A mirrored figure gives the same pose and a mirrored bearing", "[gesture][geometry]")
{
  Body mirrored;
  mirrored.mirrored = true;
  REQUIRE(classify(kRecall, mirrored) == gs::Pose::Recall);
  REQUIRE(classify(kConfirm, mirrored) == gs::Pose::Confirm);
  // The person's own left arm is still the left arm, now drawn on the left of the image
  REQUIRE(classify(kPointLeft, mirrored) == gs::Pose::PointLeft);
  REQUIRE(classify(kPointRight, mirrored) == gs::Pose::PointRight);

  // Facing the camera, the person's left arm is on the right of the image: bearing 0.
  // Seen from behind (or mirrored), it is on the left: bearing 180.
  const auto left_facing = gs::pointing_bearing_deg(fig(kPointLeft), gs::Pose::PointLeft);
  const auto left_mirrored = gs::pointing_bearing_deg(fig(kPointLeft, mirrored), gs::Pose::PointLeft);
  const auto right_facing = gs::pointing_bearing_deg(fig(kPointRight), gs::Pose::PointRight);
  const auto right_mirrored = gs::pointing_bearing_deg(fig(kPointRight, mirrored), gs::Pose::PointRight);
  REQUIRE(left_facing.has_value());
  REQUIRE(left_mirrored.has_value());
  REQUIRE(right_facing.has_value());
  REQUIRE(right_mirrored.has_value());
  REQUIRE(*left_facing == Approx(0.0).margin(0.01));
  REQUIRE(std::fabs(*left_mirrored) == Approx(180.0).margin(0.01));
  REQUIRE(std::fabs(*right_facing) == Approx(180.0).margin(0.01));
  REQUIRE(*right_mirrored == Approx(0.0).margin(0.01));
}

TEST_CASE("The bearing is the image-plane angle of the arm, counter-clockwise with y up",
          "[gesture][geometry]")
{
  // Person's left arm, facing the camera: out to the image's right. 10 degrees above
  // horizontal is +10, 10 below is -10.
  const auto above = gs::pointing_bearing_deg(fig(Posture{Arm{100.0, 100.0}, kHang}), gs::Pose::PointLeft);
  const auto below = gs::pointing_bearing_deg(fig(Posture{Arm{80.0, 80.0}, kHang}), gs::Pose::PointLeft);
  REQUIRE(above.has_value());
  REQUIRE(below.has_value());
  REQUIRE(*above == Approx(10.0).margin(0.01));
  REQUIRE(*below == Approx(-10.0).margin(0.01));

  // The right arm, facing the camera, is on the image's left: 10 above horizontal is 170
  const auto right = gs::pointing_bearing_deg(fig(Posture{kHang, Arm{100.0, 100.0}}), gs::Pose::PointRight);
  REQUIRE(right.has_value());
  REQUIRE(*right == Approx(170.0).margin(0.01));

  // Only the pointing poses have one
  REQUIRE_FALSE(gs::pointing_bearing_deg(fig(kConfirm), gs::Pose::Confirm).has_value());
  REQUIRE_FALSE(gs::pointing_bearing_deg(fig(kRecall), gs::Pose::Recall).has_value());
}

TEST_CASE("The pose does not depend on the size or the position of the person", "[gesture][geometry]")
{
  for (double sw : {15.0, 40.0, 80.0, 160.0, 500.0})
  {
    for (double cx : {-200.0, 0.0, 320.0, 5000.0})
    {
      Body body;
      body.sw = sw;
      body.cx = cx;
      body.cy = sw * 2.0;
      INFO("sw " << sw << " cx " << cx);
      REQUIRE(classify(kRecall, body) == gs::Pose::Recall);
      REQUIRE(classify(kConfirm, body) == gs::Pose::Confirm);
      REQUIRE(classify(kPointLeft, body) == gs::Pose::PointLeft);
      REQUIRE(classify(kPointRight, body) == gs::Pose::PointRight);
      REQUIRE_FALSE(classify(kIdle, body).has_value());
    }
  }
}

TEST_CASE("A recall needs both wrists clearly above the shoulders and above the head", "[gesture][geometry]")
{
  // Straight arms at angle t from hanging: wrist rise above the shoulder is -1.5 cos(t) sw.
  // The nose is 0.55 sw above the shoulder line and the eyes 0.65.
  const auto straight = [](double t) { return Posture{Arm{t, t}, Arm{t, t}}; };

  // Hands only 0.45 sw above the shoulders, elbows bent: not high enough, and not a T pose
  REQUIRE_FALSE(classify(Posture{Arm{90.0, 130.0}, Arm{90.0, 130.0}}).has_value());
  // Straight arms 14 degrees above level (wrists 0.36 sw up) are a T pose, not a recall
  REQUIRE(classify(straight(104.0)) == gs::Pose::Confirm);
  REQUIRE(classify(straight(125.0)) == gs::Pose::Recall); // 0.86 sw up

  // 0.56 sw up is above the nose and above the 0.5 minimum, but below the eyes: with
  // the eyes seen it is not a recall (the arms are still level enough for a T pose)
  const tc::Keypoints between = fig(straight(112.0));
  REQUIRE(gs::classify_pose(between) == gs::Pose::Confirm);
  const tc::Keypoints eyes_lost = with_confidence(between, {synthpose::LEye, synthpose::REye}, 0.0f);
  REQUIRE(gs::classify_pose(eyes_lost) == gs::Pose::Recall);
  // Nothing known about the head: only the height above the shoulders counts
  const tc::Keypoints head_lost =
      with_confidence(between, {synthpose::Nose, synthpose::LEye, synthpose::REye}, 0.0f);
  REQUIRE(gs::classify_pose(head_lost) == gs::Pose::Recall);

  // One wrist up is not a recall
  REQUIRE_FALSE(classify(Posture{straight(150.0).left, kHang}).has_value());
}

TEST_CASE("A recall needs the elbows above the shoulders or the arms near vertical", "[gesture][geometry]")
{
  const tc::Keypoints no_head_check = [](const tc::Keypoints& kp) {
    return with_confidence(kp, {synthpose::Nose, synthpose::LEye, synthpose::REye}, 0.0f);
  }(fig(Posture{Arm{80.0, 180.0}, Arm{80.0, 180.0}}));
  // Elbows 0.14 sw below the shoulders, hands 0.56 sw above them, arms 54 degrees off vertical
  REQUIRE_FALSE(gs::classify_pose(no_head_check).has_value());

  // Elbows a little above the shoulders: hands up with bent elbows
  REQUIRE(classify(Posture{Arm{100.0, 180.0}, Arm{100.0, 180.0}}) == gs::Pose::Recall);
  // Arms close to vertical overall
  REQUIRE(classify(Posture{Arm{150.0, 175.0}, Arm{150.0, 175.0}}) == gs::Pose::Recall);
}

TEST_CASE("A T pose needs both arms straight and level and pointing outward", "[gesture][geometry]")
{
  // Elbow bend: the forearm turned away from the upper arm. 155 degrees at the elbow passes, 145 does not.
  REQUIRE(classify(Posture{Arm{90.0, 115.0}, Arm{90.0, 65.0}}) == gs::Pose::Confirm);
  REQUIRE_FALSE(classify(Posture{Arm{90.0, 125.0}, Arm{90.0, 90.0}}).has_value());
  // 20 degrees below horizontal passes, 35 degrees below does not
  REQUIRE(classify(Posture{Arm{70.0, 70.0}, Arm{70.0, 70.0}}) == gs::Pose::Confirm);
  REQUIRE_FALSE(classify(Posture{Arm{55.0, 55.0}, Arm{55.0, 55.0}}).has_value());
  // One arm of the T missing: not a confirm, and not a point either unless the other is down
  REQUIRE_FALSE(classify(Posture{kOut, Arm{40.0, 40.0}}).has_value());
  // An arm that reaches across the body is not "outward"
  REQUIRE_FALSE(classify(Posture{Arm{-90.0, -90.0}, Arm{-90.0, -90.0}}).has_value());
  // An arm that points at the camera is too short in the image to be a straight, level arm
  Body near_camera;
  tc::Keypoints kp = fig(kConfirm, near_camera);
  for (size_t wrist : {static_cast<size_t>(synthpose::LWrist), static_cast<size_t>(synthpose::RWrist)})
  {
    const size_t elbow = wrist - 2;
    kp.points[elbow].x = kp.points[wrist - 4].x + (kp.points[elbow].x - kp.points[wrist - 4].x) * 0.2f;
    kp.points[wrist].x = kp.points[elbow].x + 2.0f;
  }
  REQUIRE_FALSE(gs::classify_pose(kp).has_value());
}

TEST_CASE("A point needs exactly one straight level arm and the other arm down", "[gesture][geometry]")
{
  REQUIRE(classify(Posture{kOut, Arm{18.0, 22.0}}) == gs::Pose::PointLeft);  // other arm swung out a little
  REQUIRE(classify(Posture{Arm{-8.0, -8.0}, kOut}) == gs::Pose::PointRight); // other arm across the belly
  // Other arm on the hip, elbow out: not down
  REQUIRE_FALSE(classify(Posture{kOut, Arm{55.0, -5.0}}).has_value());
  // Other arm bent with the hand at the shoulder
  REQUIRE_FALSE(classify(Posture{kOut, Arm{20.0, 140.0}}).has_value());
  // Other arm raised
  REQUIRE_FALSE(classify(Posture{kOut, kUp}).has_value());
  // Other arm half way down, 50 degrees off vertical
  REQUIRE_FALSE(classify(Posture{kOut, Arm{50.0, 50.0}}).has_value());
  // Both arms out is the T pose, not a point
  REQUIRE(classify(Posture{kOut, kOut}) == gs::Pose::Confirm);
}

TEST_CASE("A keypoint with low confidence makes the poses that need it unclassifiable", "[gesture][geometry]")
{
  const tc::Keypoints recall = fig(kRecall);
  const tc::Keypoints confirm = fig(kConfirm);
  const tc::Keypoints point = fig(kPointLeft);

  SECTION("shoulders and wrists are needed by every pose")
  {
    for (size_t i : {static_cast<size_t>(synthpose::LShoulder), static_cast<size_t>(synthpose::RShoulder),
                     static_cast<size_t>(synthpose::LWrist), static_cast<size_t>(synthpose::RWrist)})
    {
      INFO("keypoint " << i);
      REQUIRE_FALSE(gs::classify_pose(with_confidence(recall, {i}, 0.1f)).has_value());
      REQUIRE_FALSE(gs::classify_pose(with_confidence(confirm, {i}, 0.1f)).has_value());
      REQUIRE_FALSE(gs::classify_pose(with_confidence(point, {i}, 0.1f)).has_value());
    }
  }

  SECTION("elbows are needed to judge a straight arm, not to see raised hands")
  {
    for (size_t i : {static_cast<size_t>(synthpose::LElbow), static_cast<size_t>(synthpose::RElbow)})
    {
      REQUIRE_FALSE(gs::classify_pose(with_confidence(confirm, {i}, 0.1f)).has_value());
      REQUIRE(gs::classify_pose(with_confidence(recall, {i}, 0.1f)) == gs::Pose::Recall);
    }
    // The pointing arm's elbow is needed; the lowered arm's elbow only adds a check when seen
    REQUIRE_FALSE(gs::classify_pose(with_confidence(point, {synthpose::LElbow}, 0.1f)).has_value());
    REQUIRE(gs::classify_pose(with_confidence(point, {synthpose::RElbow}, 0.1f)) == gs::Pose::PointLeft);
  }

  SECTION("the threshold is a parameter")
  {
    const tc::Keypoints dim = with_confidence(confirm, {synthpose::LWrist}, 0.5f);
    REQUIRE(gs::classify_pose(dim) == gs::Pose::Confirm);
    gs::PoseParams strict;
    strict.min_keypoint_confidence = 0.6f;
    REQUIRE_FALSE(gs::classify_pose(dim, strict).has_value());
    // exactly at the threshold counts as confident
    gs::PoseParams edge;
    edge.min_keypoint_confidence = 0.5f;
    REQUIRE(gs::classify_pose(dim, edge) == gs::Pose::Confirm);
  }
}

TEST_CASE("Keypoints that are not Fresh are never classified", "[gesture][geometry]")
{
  for (tc::Validity v :
       {tc::Validity::Predicted, tc::Validity::Stale, tc::Validity::Invalid, tc::Validity::Unavailable})
  {
    for (const Posture& posture : {kRecall, kConfirm, kPointLeft, kPointRight})
    {
      tc::Keypoints kp = fig(posture);
      kp.validity = v;
      INFO("validity " << tc::to_string(v));
      REQUIRE_FALSE(gs::classify_pose(kp).has_value());
    }
  }
}

TEST_CASE("Non-finite coordinates are never classified", "[gesture][geometry]")
{
  for (size_t i : {static_cast<size_t>(synthpose::LWrist), static_cast<size_t>(synthpose::RShoulder),
                   static_cast<size_t>(synthpose::LElbow)})
  {
    tc::Keypoints kp = fig(kConfirm);
    kp.points[i].x = std::numeric_limits<float>::quiet_NaN();
    REQUIRE_FALSE(gs::classify_pose(kp).has_value());
    kp = fig(kConfirm);
    kp.points[i].y = std::numeric_limits<float>::infinity();
    REQUIRE_FALSE(gs::classify_pose(kp).has_value());
  }
  tc::Keypoints kp = fig(kConfirm);
  kp.points[synthpose::LWrist].z = std::numeric_limits<float>::quiet_NaN();
  REQUIRE_FALSE(gs::classify_pose(kp).has_value());
}

TEST_CASE("Shoulders too close together fall back on the hips for scale, or give up", "[gesture][geometry]")
{
  // A person turned sideways: the shoulders almost overlap, the torso is 100 px long
  tc::Keypoints kp = fig(kRecall);
  const float cx = kp.points[synthpose::Nose].x;
  kp.points[synthpose::LShoulder].x = cx + 1.0f;
  kp.points[synthpose::RShoulder].x = cx - 1.0f;
  const float shoulder_y = kp.points[synthpose::LShoulder].y;
  kp.points[synthpose::LHip].x = cx + 1.0f;
  kp.points[synthpose::RHip].x = cx - 1.0f;
  kp.points[synthpose::LHip].y = shoulder_y + 100.0f;
  kp.points[synthpose::RHip].y = shoulder_y + 100.0f;
  // wrists 120 px above the shoulders, i.e. 1.6 times the hip-derived scale of 75 px
  kp.points[synthpose::LWrist] = cv::Point3f(cx + 20.0f, shoulder_y - 120.0f, 1.0f);
  kp.points[synthpose::RWrist] = cv::Point3f(cx - 20.0f, shoulder_y - 120.0f, 1.0f);
  kp.points[synthpose::LElbow] = cv::Point3f(cx + 10.0f, shoulder_y - 60.0f, 1.0f);
  kp.points[synthpose::RElbow] = cv::Point3f(cx - 10.0f, shoulder_y - 60.0f, 1.0f);
  kp.points[synthpose::Nose].y = shoulder_y - 40.0f;
  kp.points[synthpose::LEye].y = shoulder_y - 48.0f;
  kp.points[synthpose::REye].y = shoulder_y - 48.0f;

  REQUIRE(gs::classify_pose(kp) == gs::Pose::Recall);
  // without usable hips the scale is unknown
  REQUIRE_FALSE(gs::classify_pose(with_confidence(kp, {synthpose::LHip, synthpose::RHip}, 0.0f)).has_value());

  // Turned sideways, "outward" is undefined: a T pose is refused
  tc::Keypoints t = fig(kConfirm);
  t.points[synthpose::LShoulder].x = t.points[synthpose::Nose].x + 1.0f;
  t.points[synthpose::RShoulder].x = t.points[synthpose::Nose].x - 1.0f;
  t.points[synthpose::LHip].x = t.points[synthpose::Nose].x + 1.0f;
  t.points[synthpose::RHip].x = t.points[synthpose::Nose].x - 1.0f;
  REQUIRE_FALSE(gs::classify_pose(t).has_value());
}

TEST_CASE("A pose already held stays recognised a little past its threshold", "[gesture][geometry]")
{
  // An arm out level, drooping 27 degrees: past the 25 degree limit, inside the 30 degree one
  const auto drooping = [](double deg)
  {
    const double a = 90.0 - deg;
    return Posture{Arm{a, a}, Arm{a, a}};
  };
  REQUIRE(classify(drooping(24.0)) == gs::Pose::Confirm);
  REQUIRE_FALSE(classify(drooping(27.0)).has_value());
  REQUIRE(gs::classify_pose(fig(drooping(27.0)), {}, gs::Pose::Confirm) == gs::Pose::Confirm);
  REQUIRE_FALSE(gs::classify_pose(fig(drooping(33.0)), {}, gs::Pose::Confirm).has_value());
  // the previous pose only widens that pose: it does not make another pose appear
  REQUIRE_FALSE(gs::classify_pose(fig(drooping(27.0)), {}, gs::Pose::Recall).has_value());

  // Jitter across the threshold: without hysteresis the label flickers, with it it does not
  int changes_without = 0;
  int changes_with = 0;
  std::optional<gs::Pose> last_without;
  std::optional<gs::Pose> held;
  for (int i = 0; i < 40; ++i)
  {
    const tc::Keypoints kp = fig(drooping(i % 2 == 0 ? 24.0 : 27.0));
    const auto plain = gs::classify_pose(kp);
    held = gs::classify_pose(kp, {}, held);
    changes_without += plain != last_without ? 1 : 0;
    changes_with +=
        held != (i == 0 ? std::optional<gs::Pose>{} : std::optional<gs::Pose>(gs::Pose::Confirm)) ? 1 : 0;
    last_without = plain;
  }
  REQUIRE(changes_without >= 39);
  REQUIRE(changes_with == 1); // only the first frame, when nothing was held yet

  // The elbow angle has the same margin: 146 degrees passes only when already held
  const Posture bent{Arm{90.0, 124.0}, Arm{90.0, 56.0}};
  REQUIRE_FALSE(classify(bent).has_value());
  REQUIRE(gs::classify_pose(fig(bent), {}, gs::Pose::Confirm) == gs::Pose::Confirm);
}

TEST_CASE("body_frame gives the scale and the outward direction of each arm", "[gesture][geometry]")
{
  SECTION("a person facing the camera: the left arm goes outward toward +x")
  {
    Body body;
    body.sw = 80.0;
    const auto frame = gs::body_frame(fig(kConfirm, body));
    REQUIRE(frame.has_value());
    REQUIRE(frame->scale == Approx(80.0).margin(1e-3));
    REQUIRE(frame->outward_known);
    REQUIRE(frame->left_outward == 1.0);
    REQUIRE(frame->right_outward == -1.0);
  }

  SECTION("mirrored, or seen from behind: the other way round")
  {
    Body body;
    body.mirrored = true;
    const auto frame = gs::body_frame(fig(kConfirm, body));
    REQUIRE(frame.has_value());
    REQUIRE(frame->outward_known);
    REQUIRE(frame->left_outward == -1.0);
    REQUIRE(frame->right_outward == 1.0);
  }

  SECTION("the scale is the size of the person, whatever the pose or the position")
  {
    for (double sw : {15.0, 40.0, 160.0, 500.0})
    {
      Body body;
      body.sw = sw;
      body.cx = 3.0 * sw;
      body.cy = 2.0 * sw;
      for (const Posture& posture : {kIdle, kRecall, kConfirm, kPointLeft})
      {
        const auto frame = gs::body_frame(fig(posture, body));
        REQUIRE(frame.has_value());
        REQUIRE(frame->scale == Approx(sw).margin(1e-3));
        REQUIRE(frame->outward_known);
      }
    }
  }

  SECTION("turned sideways: the hips give the scale and nothing is outward")
  {
    tc::Keypoints kp = fig(kConfirm);
    const float cx = kp.points[synthpose::Nose].x;
    const float shoulder_y = kp.points[synthpose::LShoulder].y;
    kp.points[synthpose::LShoulder].x = cx + 1.0f;
    kp.points[synthpose::RShoulder].x = cx - 1.0f;
    kp.points[synthpose::LHip] = cv::Point3f(cx + 1.0f, shoulder_y + 100.0f, 1.0f);
    kp.points[synthpose::RHip] = cv::Point3f(cx - 1.0f, shoulder_y + 100.0f, 1.0f);
    const auto frame = gs::body_frame(kp);
    REQUIRE(frame.has_value());
    REQUIRE(frame->scale == Approx(75.0).margin(0.5)); // 0.75 x the 100 px torso
    REQUIRE_FALSE(frame->outward_known);
    // without usable hips the scale is unknown
    REQUIRE_FALSE(gs::body_frame(with_confidence(kp, {synthpose::LHip, synthpose::RHip}, 0.0f)).has_value());
  }

  SECTION("a shoulder that is not seen, or not a number, gives nothing")
  {
    REQUIRE_FALSE(gs::body_frame(with_confidence(fig(kConfirm), {synthpose::LShoulder}, 0.1f)).has_value());
    REQUIRE_FALSE(gs::body_frame(with_confidence(fig(kConfirm), {synthpose::RShoulder}, 0.1f)).has_value());
    tc::Keypoints kp = fig(kConfirm);
    kp.points[synthpose::RShoulder].y = std::numeric_limits<float>::infinity();
    REQUIRE_FALSE(gs::body_frame(kp).has_value());
    kp = fig(kConfirm);
    kp.points[synthpose::LShoulder].x = std::numeric_limits<float>::quiet_NaN();
    REQUIRE_FALSE(gs::body_frame(kp).has_value());
  }

  SECTION("the confidence threshold is a parameter")
  {
    const tc::Keypoints dim = with_confidence(fig(kConfirm), {synthpose::LShoulder}, 0.5f);
    REQUIRE(gs::body_frame(dim).has_value());
    gs::PoseParams strict;
    strict.min_keypoint_confidence = 0.6f;
    REQUIRE_FALSE(gs::body_frame(dim, strict).has_value());
  }

  SECTION("it looks at geometry only: whether the keypoints are fresh is the caller's business")
  {
    tc::Keypoints kp = fig(kConfirm);
    kp.validity = tc::Validity::Stale;
    REQUIRE(gs::body_frame(kp).has_value());
    REQUIRE_FALSE(gs::classify_pose(kp).has_value()); // classify_pose checks it itself
  }
}

// ═══════════════════════════════════════════════════════════════════════════
// The state machine
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("A recall is issued once its hold time has passed, not before", "[gesture][rules]")
{
  SECTION("0.6 s is too short")
  {
    Rig rig;
    rig.hold(0.6, fig(kRecall));
    REQUIRE(rig.intents.empty());
  }

  SECTION("0.8 s is enough, and the intent is stamped with the frame it fired on")
  {
    Rig rig;
    rig.hold(0.8, fig(kRecall));
    REQUIRE(rig.intents.size() == 1);
    const tc::Intent& i = rig.intents.front();
    REQUIRE(i.kind == tc::IntentKind::Recall);
    REQUIRE(i.track_id == 1);
    REQUIRE(i.timestamp_s == Approx(0.7).margin(1e-9));
    REQUIRE(i.validity == tc::Validity::Fresh);
    REQUIRE_FALSE(i.bearing_deg.has_value());
  }

  SECTION("the hold time is a parameter")
  {
    gs::GestureParams p;
    p.recall_hold_s = 0.3;
    Rig rig(p);
    rig.hold(0.5, fig(kRecall));
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(0.3).margin(1e-9));
  }
}

TEST_CASE("A confirm from the owner needs the full hold", "[gesture][rules]")
{
  Rig early;
  early.hold(0.95, fig(kConfirm), 1);
  REQUIRE(early.intents.empty());

  Rig rig;
  rig.hold(1.2, fig(kConfirm), 1);
  REQUIRE(rig.intents.size() == 1);
  REQUIRE(rig.intents.front().kind == tc::IntentKind::Confirm);
  REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
}

TEST_CASE("Holding a pose for ten seconds gives one intent", "[gesture][rules]")
{
  Rig recall;
  recall.hold(10.0, fig(kRecall), 1);
  REQUIRE(recall.intents.size() == 1);

  Rig confirm;
  confirm.hold(10.0, fig(kConfirm), 1);
  REQUIRE(confirm.intents.size() == 1);
}

TEST_CASE("The same pose issues again only after release, and other than a recall after the refractory time",
          "[gesture][rules]")
{
  SECTION("a recall released long enough issues again at its own hold time, with no refractory wait")
  {
    Rig rig;
    rig.hold(1.0, fig(kRecall)); // first intent at 0.7
    rig.hold(0.5, fig(kIdle));
    rig.hold(1.5, fig(kRecall)); // held again from 1.5 s: due at 2.2 s, inside the 2 s refractory
    REQUIRE(rig.intents.size() == 2);
    REQUIRE(rig.intents[1].kind == tc::IntentKind::Recall);
    REQUIRE(rig.intents[1].timestamp_s == Approx(1.5 + 0.7).margin(1e-9));
  }

  SECTION("however long the refractory, it does not delay a second recall")
  {
    gs::GestureParams p;
    p.refractory_s = 10.0;
    Rig rig(p);
    rig.hold(1.0, fig(kRecall));
    rig.hold(0.5, fig(kIdle));
    rig.hold(1.5, fig(kRecall));
    REQUIRE(rig.intents.size() == 2);
    REQUIRE(rig.intents[1].timestamp_s == Approx(2.2).margin(1e-9));
  }

  SECTION("released and long past the refractory: the second intent follows its own hold")
  {
    Rig rig;
    rig.hold(1.5, fig(kRecall));
    rig.hold(3.0, fig(kIdle));
    rig.hold(1.5, fig(kRecall));
    REQUIRE(rig.intents.size() == 2);
    REQUIRE(rig.intents[1].timestamp_s == Approx(4.5 + 0.7).margin(1e-9));
  }

  SECTION("a hold that never lets go does not issue again however long the refractory is")
  {
    gs::GestureParams p;
    p.refractory_s = 0.5;
    Rig rig(p);
    rig.hold(8.0, fig(kRecall));
    REQUIRE(rig.intents.size() == 1);
  }

  SECTION("a flicker out of the pose is not a release")
  {
    Rig rig;
    rig.hold(1.0, fig(kRecall));
    rig.hold(0.1, fig(kIdle)); // 3 frames
    rig.hold(5.0, fig(kRecall));
    REQUIRE(rig.intents.size() == 1);
  }

  SECTION("the refractory is a parameter, and holds back a second confirm")
  {
    gs::GestureParams p;
    p.refractory_s = 4.0;
    Rig rig(p);
    rig.hold(1.5, fig(kConfirm), 1); // confirm at 1.0
    rig.hold(0.5, fig(kIdle), 1);
    rig.hold(5.0, fig(kConfirm), 1); // from 2.0 s; allowed from 1.0 + 4.0 = 5.0 s
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 2);
    REQUIRE(rig.intents[1].timestamp_s == Approx(5.0).margin(1e-9));
  }
}

TEST_CASE("A recall is released only by enough classifiable frames out of the pose", "[gesture][rules]")
{
  const tc::Keypoints up = fig(kRecall);
  const tc::Keypoints down = fig(kIdle);
  const tc::Keypoints lost = with_confidence(up, {synthpose::LWrist, synthpose::RWrist}, 0.0f);

  SECTION("flicker out of the pose shorter than the release, again and again, gives one recall")
  {
    Rig rig;
    for (int i = 0; i < 8; ++i)
    {
      rig.hold(0.8, up);
      rig.hold(0.2, down); // breaks the hold (longer than max_gap_s) but is not a release
    }
    REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
  }

  SECTION("unclassifiable frames between holds do not count as a release")
  {
    Rig rig;
    for (int i = 0; i < 8; ++i)
    {
      rig.hold(0.8, up);
      rig.hold(0.5, lost); // the wrists are not seen: nobody knows whether the arms came down
    }
    REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
  }

  SECTION("each real release gives one recall per hold")
  {
    Rig rig;
    for (int i = 0; i < 4; ++i)
    {
      rig.hold(0.8, up);
      rig.hold(0.4, down);
    }
    REQUIRE(rig.count(tc::IntentKind::Recall) == 4);
  }

  SECTION("the release time is a parameter")
  {
    gs::GestureParams p;
    p.recall_release_s = 0.6;
    Rig rig(p);
    for (int i = 0; i < 4; ++i)
    {
      rig.hold(0.8, up);
      rig.hold(0.5, down);
    }
    REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
  }
}

TEST_CASE("A ten second recall hold with jitter and lost keypoints gives exactly one recall",
          "[gesture][rules]")
{
  for (int i = 0; i < 50; ++i)
  {
    Rng rng(41000 + static_cast<uint64_t>(i));
    const Body body = synthpose::random_body(rng);
    const synthpose::Timeline tl = synthpose::performance_timeline(Activity::Recall, rng, 10.0, 0.5, 1.0);
    const auto samples = synthpose::render(tl, body, Noise{}, rng);
    gs::GestureStateMachine machine;
    int recalls = 0;
    for (const auto& s : samples)
    {
      tc::PerceptionOutput out;
      out.keypoints.insert_or_assign(1, s.keypoints);
      machine.update(s.t_s, out);
      recalls += static_cast<int>(out.intents.size());
    }
    INFO("seed " << 41000 + i);
    REQUIRE(recalls == 1);
  }
}

TEST_CASE("A recall is accepted from anyone who is tracked, an owner or not", "[gesture][rules]")
{
  SECTION("someone who is not the owner")
  {
    Rig rig;
    rig.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kRecall)}}, 1);
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().kind == tc::IntentKind::Recall);
    REQUIRE(rig.intents.front().track_id == 2);
  }

  SECTION("no owner locked at all")
  {
    Rig rig;
    rig.hold(1.0, People{{7, fig(kRecall)}});
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().track_id == 7);
  }

  SECTION("an owner whose lock is stale or lost")
  {
    Rig rig;
    rig.hold(1.0, People{{2, fig(kRecall)}}, 1, tc::Validity::Stale);
    REQUIRE(rig.intents.size() == 1);
  }

  SECTION("the owner while the lock is only predicted")
  {
    Rig rig;
    rig.hold(1.0, People{{1, fig(kRecall)}}, 1, tc::Validity::Predicted);
    REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
    REQUIRE(rig.intents.front().track_id == 1);
  }

  SECTION("someone who is not the owner while the owner's lock is only predicted")
  {
    Rig rig;
    rig.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kRecall)}}, 1, tc::Validity::Predicted);
    REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
    REQUIRE(rig.intents.front().track_id == 2);
  }
}

TEST_CASE("A bystander who inherits the owner's track id while the lock is only held cannot point",
          "[gesture][rules][owner]")
{
  Rig rig;
  rig.hold(1.2, People{{1, fig(kConfirm)}}, 1); // the owner, tag seen: confirm at 1.0
  REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
  // The tag is no longer seen and the tracker hands id 1 to someone else crossing the owner.
  // They point well inside confirm_timeout_s and past the refractory.
  Body bystander;
  bystander.cx = 430.0;
  bystander.sw = 65.0;
  rig.hold(3.5, People{{1, fig(kPointLeft, bystander)}}, 1, tc::Validity::Predicted);
  REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
}

TEST_CASE("Confirm and point need the owner's tag seen on the track, with a short grace for a dropout",
          "[gesture][rules][owner]")
{
  SECTION("a 0.2 s predicted dropout in the middle of the hold still gives the confirm on time")
  {
    Rig rig;
    rig.hold(0.5, People{{1, fig(kConfirm)}}, 1);
    rig.hold(0.2, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    rig.hold(0.5, People{{1, fig(kConfirm)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
  }

  SECTION("a predicted stretch longer than the grace breaks the hold: it starts again when seen")
  {
    Rig rig;
    rig.hold(0.5, People{{1, fig(kConfirm)}}, 1);                          // last seen at 0.467
    rig.hold(0.4, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted); // grace out at 0.8
    rig.hold(0.6, People{{1, fig(kConfirm)}}, 1);                          // seen again from 0.9
    REQUIRE(rig.intents.empty()); // the hold that began at 0 would have issued at 1.0
    rig.hold(0.6, People{{1, fig(kConfirm)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(0.9 + 1.0).margin(1e-9));
  }

  SECTION("the grace is a parameter")
  {
    gs::GestureParams p;
    p.owner_fresh_grace_s = 0.0;
    Rig rig(p);
    rig.hold(0.5, People{{1, fig(kConfirm)}}, 1);
    rig.hold(1.0 / 30.0, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    rig.hold(0.6, People{{1, fig(kConfirm)}}, 1);
    REQUIRE(rig.intents.empty());
  }

  SECTION("a point needs the tag seen too")
  {
    Rig rig;
    rig.hold(1.2, People{{1, fig(kConfirm)}}, 1);
    rig.hold(0.2, People{{1, fig(kPointLeft)}}, 1);
    rig.hold(3.0, People{{1, fig(kPointLeft)}}, 1, tc::Validity::Predicted);
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
  }
}

TEST_CASE("A confirm waiting for its point is cleared when the owner lock moves, empties or goes unseen",
          "[gesture][rules][owner]")
{
  // Owner 1 confirms at 1.0; something happens; then id 1, seen as the owner again, points
  const auto run = [](auto&& in_between)
  {
    Rig rig;
    rig.hold(1.2, People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 1);
    in_between(rig);
    rig.hold(3.0, People{{1, fig(kPointLeft)}, {2, fig(kIdle)}}, 1);
    return rig.count(tc::IntentKind::PointLeft);
  };
  const People both_idle{{1, fig(kIdle)}, {2, fig(kIdle)}};

  // Nothing in between, or a dropout inside the grace: the point goes through
  REQUIRE(run([](Rig&) {}) == 1);
  REQUIRE(run([&](Rig& rig) { rig.hold(0.2, both_idle, 1, tc::Validity::Predicted); }) == 1);

  // One frame with the lock on someone else
  REQUIRE(run([&](Rig& rig) { rig.frame(both_idle, 2); }) == 0);
  // One frame with no lock at all
  REQUIRE(run([&](Rig& rig) { rig.frame(both_idle, std::nullopt, tc::Validity::Unavailable); }) == 0);
  // Not seen for longer than the grace, even though the same id is the owner again afterwards
  REQUIRE(run([&](Rig& rig) { rig.hold(0.5, both_idle, 1, tc::Validity::Predicted); }) == 0);
}

TEST_CASE("With require_owner off a predicted or missing lock does not matter", "[gesture][rules][owner]")
{
  Rig rig(no_owner_needed());
  rig.hold(1.2, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
  rig.hold(0.5, People{{1, fig(kIdle)}}, 2);
  rig.hold(3.0, People{{1, fig(kPointLeft)}}, std::nullopt, tc::Validity::Unavailable);
  REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
  REQUIRE(rig.count(tc::IntentKind::PointLeft) == 1);
}

TEST_CASE("A recall is not held up by the refractory of the person's confirm", "[gesture][rules]")
{
  Rig rig;
  rig.hold(1.2, fig(kConfirm), 1); // confirm at 1.0, quiet until 3.0
  REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
  rig.hold(1.0, fig(kRecall), 1); // recall held from 1.2 s: due at 1.9 s
  REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
  REQUIRE(rig.intents.back().timestamp_s == Approx(1.9).margin(1e-9));
}

TEST_CASE("A confirm from someone who is not the owner is refused", "[gesture][rules]")
{
  SECTION("another person is the owner")
  {
    Rig rig;
    rig.hold(4.0, People{{1, fig(kIdle)}, {2, fig(kConfirm)}}, 1);
    REQUIRE(rig.intents.empty());
  }

  SECTION("no owner is locked")
  {
    Rig rig;
    rig.hold(4.0, fig(kConfirm), std::nullopt);
    REQUIRE(rig.intents.empty());
  }

  SECTION("the owner lock is stale")
  {
    Rig rig;
    rig.hold(4.0, People{{1, fig(kConfirm)}}, 1, tc::Validity::Stale);
    REQUIRE(rig.intents.empty());
  }

  SECTION("a lock that is only predicted (the tag is not seen on the track) is refused")
  {
    Rig rig;
    rig.hold(4.0, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    REQUIRE(rig.intents.empty());
  }

  SECTION("with require_owner off anyone tracked may confirm")
  {
    Rig rig(no_owner_needed());
    rig.hold(1.5, People{{4, fig(kConfirm)}});
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
  }
}

TEST_CASE("A point is accepted only from the owner after that person's own confirm", "[gesture][rules]")
{
  SECTION("a point without a confirm is refused")
  {
    Rig rig;
    rig.hold(4.0, fig(kPointLeft), 1);
    REQUIRE(rig.intents.empty());
  }

  SECTION("a point after a confirm is issued, with its bearing, and is not due before the refractory ends")
  {
    Rig rig;
    rig.hold(1.2, fig(kConfirm), 1); // confirm at 1.0
    rig.hold(3.0, fig(kPointLeft), 1);
    REQUIRE(rig.intents.size() == 2);
    const tc::Intent& point = rig.intents[1];
    REQUIRE(point.kind == tc::IntentKind::PointLeft);
    REQUIRE(point.track_id == 1);
    REQUIRE(point.timestamp_s == Approx(3.0).margin(1e-9)); // 1.0 + refractory 2.0
    REQUIRE(point.validity == tc::Validity::Fresh);
    REQUIRE(point.bearing_deg.has_value());
    REQUIRE(*point.bearing_deg == Approx(0.0).margin(10.0));
  }

  SECTION("point right gives its own kind and a bearing on the other side")
  {
    Rig rig;
    rig.hold(1.2, fig(kConfirm), 1);
    rig.hold(3.0, fig(kPointRight), 1);
    REQUIRE(rig.intents.size() == 2);
    REQUIRE(rig.intents[1].kind == tc::IntentKind::PointRight);
    REQUIRE(std::fabs(*rig.intents[1].bearing_deg) == Approx(180.0).margin(10.0));
  }

  SECTION("a point uses the confirm up")
  {
    Rig rig;
    rig.hold(1.2, fig(kConfirm), 1);
    rig.hold(3.0, fig(kPointLeft), 1); // issued
    rig.hold(3.0, fig(kIdle), 1);
    rig.hold(4.0, fig(kPointLeft), 1); // no confirm left
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 1);
  }

  SECTION("a point from someone who is not the owner is refused even after the owner's confirm")
  {
    Rig rig;
    rig.hold(1.2, People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 1);
    rig.hold(4.0, People{{1, fig(kIdle)}, {2, fig(kPointLeft)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
  }

  SECTION("with require_owner off a point still needs the same person's confirm")
  {
    Rig rig(no_owner_needed());
    rig.hold(1.2, People{{1, fig(kConfirm)}, {2, fig(kIdle)}});
    rig.hold(1.5, People{{1, fig(kIdle)}, {2, fig(kPointLeft)}}); // held past its hold time
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
    rig.hold(4.0, People{{1, fig(kPointRight)}, {2, fig(kIdle)}}); // the person who did confirm
    REQUIRE(rig.count(tc::IntentKind::PointRight) == 1);
  }
}

TEST_CASE("A point after the confirm has timed out is refused", "[gesture][rules]")
{
  SECTION("long after")
  {
    Rig rig;
    rig.hold(1.2, fig(kConfirm), 1);
    rig.hold(6.0, fig(kIdle), 1);
    rig.hold(3.0, fig(kPointLeft), 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
  }

  SECTION("the timeout is a parameter: the same point is on time at 2.5 s and late at 1.5 s")
  {
    // confirm at 1.0, point held from 1.2 s and due when the refractory ends, at 3.0 s: 2.0 s after the
    // confirm
    const auto run = [](double timeout_s)
    {
      gs::GestureParams p;
      p.confirm_timeout_s = timeout_s;
      Rig rig(p);
      rig.hold(1.2, fig(kConfirm), 1);
      rig.hold(3.5, fig(kPointLeft), 1);
      return rig.count(tc::IntentKind::PointLeft);
    };
    REQUIRE(run(2.5) == 1);
    REQUIRE(run(1.5) == 0);
  }
}

TEST_CASE("A recall takes precedence over a gesture that would issue on the same frame", "[gesture][rules]")
{
  SECTION("the owner's confirm and someone else's recall come due together")
  {
    Rig rig;
    // The owner starts a T pose at frame 0 (due at frame 30), the other person starts a
    // recall at frame 9 (due at frame 30 too)
    for (int i = 0; i < 9; ++i)
    {
      rig.frame(People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 1);
    }
    for (int i = 9; i <= 30; ++i)
    {
      rig.frame(People{{1, fig(kConfirm)}, {2, fig(kRecall)}}, 1);
    }
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().kind == tc::IntentKind::Recall);
    REQUIRE(rig.intents.front().track_id == 2);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));

    // The confirm was not just delayed by a frame: its hold starts over
    rig.hold(0.9, People{{1, fig(kConfirm)}, {2, fig(kRecall)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 0);
    rig.hold(0.3, People{{1, fig(kConfirm)}, {2, fig(kRecall)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
  }

  SECTION("two people recall on the same frame: both are issued")
  {
    Rig rig;
    rig.hold(1.0, People{{1, fig(kRecall)}, {2, fig(kRecall)}});
    REQUIRE(rig.count(tc::IntentKind::Recall) == 2);
  }
}

TEST_CASE("A recall clears a confirm that is waiting for its point", "[gesture][rules]")
{
  const auto run = [](bool recall_in_between)
  {
    Rig rig;
    rig.hold(1.2, People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 1); // confirm at 1.0
    if (recall_in_between)
    {
      rig.hold(1.2, People{{1, fig(kIdle)}, {2, fig(kRecall)}}, 1); // recall due 0.7 s in
    }
    else
    {
      rig.hold(1.2, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 1);
    }
    rig.hold(3.0, People{{1, fig(kPointLeft)}, {2, fig(kIdle)}}, 1);
    return std::make_pair(rig.count(tc::IntentKind::Recall), rig.count(tc::IntentKind::PointLeft));
  };
  // Without the recall the point goes through, which is what makes the other half mean something
  REQUIRE(run(false) == std::make_pair(size_t{0}, size_t{1}));
  REQUIRE(run(true) == std::make_pair(size_t{1}, size_t{0}));
}

TEST_CASE("A short gap of unclassifiable frames does not break a hold", "[gesture][rules]")
{
  const tc::Keypoints up = fig(kRecall);
  const tc::Keypoints down = fig(kIdle);

  SECTION("three lost frames (0.13 s from the last good frame to the next)")
  {
    Rig rig;
    rig.hold(10.0 / 30.0, up);
    rig.hold(3.0 / 30.0, down);
    rig.hold(1.0, up);
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(0.7).margin(1e-9)); // counted from the first frame
  }

  SECTION("five lost frames (0.17 s) end the hold: it starts again afterwards")
  {
    Rig rig;
    rig.hold(10.0 / 30.0, up);
    rig.hold(5.0 / 30.0, down);
    rig.hold(1.0, up);
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(15.0 / 30.0 + 0.7).margin(1e-9));
  }

  SECTION("a frame in a different pose ends the hold at once")
  {
    Rig rig;
    rig.hold(12.0 / 30.0, up);
    rig.hold(1.0 / 30.0, fig(kConfirm));
    rig.hold(1.0, up);
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(13.0 / 30.0 + 0.7).margin(1e-9));
  }

  SECTION("frames with low-confidence wrists are such a gap")
  {
    Rig rig;
    const tc::Keypoints lost = with_confidence(up, {synthpose::LWrist}, 0.0f);
    rig.hold(10.0 / 30.0, up);
    rig.hold(3.0 / 30.0, lost);
    rig.hold(1.0, up);
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(0.7).margin(1e-9));
  }
}

TEST_CASE("Time that goes backwards or stops resets every hold and issues nothing", "[gesture][rules]")
{
  const tc::Keypoints up = fig(kRecall);

  SECTION("backwards")
  {
    Rig rig;
    rig.hold(0.6, up); // 18 frames, nothing yet
    rig.at(0.1, People{{1, up}});
    REQUIRE(rig.last_frame_intents == 0);
    // from the new time the full hold is needed again
    for (int i = 1; i <= 20; ++i)
    {
      rig.at(0.1 + static_cast<double>(i) / 30.0, People{{1, up}});
    }
    REQUIRE(rig.intents.empty());
    for (int i = 21; i <= 24; ++i)
    {
      rig.at(0.1 + static_cast<double>(i) / 30.0, People{{1, up}});
    }
    REQUIRE(rig.intents.size() == 1);
  }

  SECTION("a repeated timestamp is ignored: the hold neither advances nor resets")
  {
    Rig rig;
    rig.hold(0.6, up);
    rig.at(17.0 / 30.0, People{{1, up}}); // same time as the last frame
    REQUIRE(rig.last_frame_intents == 0);
    rig.hold(0.2, up);
    REQUIRE(rig.intents.size() == 1); // as if the repeated frame had not come
    REQUIRE(rig.intents.front().timestamp_s == Approx(0.7).margin(1e-9));
  }

  SECTION("not finite")
  {
    Rig rig;
    rig.hold(0.6, up);
    rig.at(std::numeric_limits<double>::quiet_NaN(), People{{1, up}});
    rig.at(std::numeric_limits<double>::infinity(), People{{1, up}});
    REQUIRE(rig.last_frame_intents == 0);
    rig.hold(0.2, up); // 0.6 + 0.2 s would have fired without the reset
    REQUIRE(rig.intents.empty());
    rig.hold(0.6, up);
    REQUIRE(rig.intents.size() == 1);
  }

  SECTION("a confirm waiting for its point does not survive a clock jump")
  {
    Rig rig;
    rig.hold(1.2, fig(kConfirm), 1);
    rig.at(-50.0, People{{1, fig(kIdle)}}, 1);
    rig.at(-49.0, People{{1, fig(kIdle)}}, 1);
    for (int i = 0; i < 150; ++i)
    {
      rig.at(-48.0 + static_cast<double>(i) / 30.0, People{{1, fig(kPointLeft)}}, 1);
    }
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
  }
}

namespace
{

// What a glitch in the timestamps does to a recall: one person, idle for 1 s, then in the recall
// pose for `pose_s`, at `fps`. Frame i is at i / fps exactly as Rig stamps it. After frame
// `after` (an index into the pose frames, counted from 1) the glitch feeds frames of its own.
// Returns the time of the first recall, if there is one.
enum class Glitch
{
  None,
  RepeatOnce,    // one frame more with the time of the frame before it
  RepeatEvery,   // every frame of the pose is fed twice with the same time (`after` unused)
  BackOneFrame,  // one frame more with the time of the frame before the last, then on as before
  RestartAtZero, // the clip starts again from 0 s, the person still in the pose, for 3 s
};

std::optional<double> first_recall_s(double fps, double pose_s, Glitch glitch, int after = 0)
{
  Rig rig({}, fps);
  const tc::Keypoints idle = fig(kIdle);
  const tc::Keypoints up = fig(kRecall);
  const int idle_frames = static_cast<int>(std::lround(fps));
  const int pose_frames = static_cast<int>(std::lround(pose_s * fps));
  const auto stamp = [fps](int i) { return static_cast<double>(i) / fps; };
  for (int i = 0; i < idle_frames; ++i)
  {
    rig.at(stamp(i), People{{1, idle}});
  }
  for (int k = 1; k <= pose_frames; ++k)
  {
    const int i = idle_frames + k - 1;
    rig.at(stamp(i), People{{1, up}});
    if (glitch == Glitch::RepeatEvery || (glitch == Glitch::RepeatOnce && k == after))
    {
      rig.at(stamp(i), People{{1, up}});
    }
    else if (glitch == Glitch::BackOneFrame && k == after)
    {
      rig.at(stamp(i - 1), People{{1, up}});
    }
    else if (glitch == Glitch::RestartAtZero && k == after)
    {
      for (int j = 0; j < static_cast<int>(std::lround(3.0 * fps)); ++j)
      {
        rig.at(stamp(j), People{{1, up}});
      }
      break;
    }
  }
  if (rig.intents.empty())
  {
    return std::nullopt;
  }
  REQUIRE(rig.intents.front().kind == tc::IntentKind::Recall);
  return rig.intents.front().timestamp_s;
}

} // namespace

TEST_CASE("A repeated timestamp is ignored, a backward one restarts a recall hold: what that costs",
          "[gesture][rules][timestamps]")
{
  // A frame that only repeats the time is ignored; a frame whose time is earlier than the last
  // one clears every hold (gesture_arm.hpp, the first rule).
  SECTION("no glitch: the recall comes 0.7 s into the pose, at 30 and at 5 frames per second")
  {
    REQUIRE(first_recall_s(30.0, 1.0, Glitch::None) == Approx(1.7).margin(1e-9));
    REQUIRE(first_recall_s(5.0, 1.0, Glitch::None) == Approx(1.8).margin(1e-9));
  }

  SECTION("one repeat half way through a 1 s recall: no cost")
  {
    REQUIRE(first_recall_s(30.0, 1.0, Glitch::RepeatOnce, 15) == Approx(1.7).margin(1e-9));
    REQUIRE(first_recall_s(5.0, 1.0, Glitch::RepeatOnce, 3) == Approx(1.8).margin(1e-9));
  }

  SECTION("one repeat in a pose held 3 s: no cost")
  {
    REQUIRE(first_recall_s(30.0, 3.0, Glitch::RepeatOnce, 16) == Approx(1.7).margin(1e-9));
    REQUIRE(first_recall_s(5.0, 3.0, Glitch::RepeatOnce, 3) == Approx(1.8).margin(1e-9));
  }

  SECTION("every frame fed twice with the same time: no cost")
  {
    REQUIRE(first_recall_s(30.0, 3.0, Glitch::RepeatEvery) == Approx(1.7).margin(1e-9));
    REQUIRE(first_recall_s(5.0, 3.0, Glitch::RepeatEvery) == Approx(1.8).margin(1e-9));
  }

  SECTION("a step back of one frame restarts the hold")
  {
    REQUIRE(first_recall_s(30.0, 3.0, Glitch::BackOneFrame, 16) == Approx(46.0 / 30.0 + 0.7).margin(1e-9));
    REQUIRE(first_recall_s(5.0, 3.0, Glitch::BackOneFrame, 3) == Approx(2.4).margin(1e-9));
  }

  SECTION("a clip that starts again from 0 s: the hold starts again on its second frame")
  {
    // 0.5 s into the pose the time goes back to 0 s; the frame at 0 s clears, the hold starts at
    // the next one and the recall is 0.7 s after that
    REQUIRE(first_recall_s(30.0, 3.0, Glitch::RestartAtZero, 16) == Approx(1.0 / 30.0 + 0.7).margin(1e-9));
    REQUIRE(first_recall_s(5.0, 3.0, Glitch::RestartAtZero, 3) == Approx(0.2 + 0.8).margin(1e-9));
  }
}

TEST_CASE("A repeated timestamp does not let the owner confirm again without a release",
          "[gesture][rules][timestamps][owner]")
{
  Rig rig;
  for (int i = 0; i < 45; ++i) // confirm issued at 1.0 s (frame 30), held on to 1.467 s
  {
    rig.at(static_cast<double>(i) / 30.0, People{{1, fig(kConfirm)}}, 1);
  }
  rig.at(44.0 / 30.0, People{{1, fig(kConfirm)}}, 1); // the same time again
  for (int i = 45; i < 165; ++i)                      // still held, for 4 s more
  {
    rig.at(static_cast<double>(i) / 30.0, People{{1, fig(kConfirm)}}, 1);
  }
  REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
}

TEST_CASE("A repeated timestamp does not end the refractory after a confirm",
          "[gesture][rules][timestamps][owner]")
{
  // confirm at 1.0 s; out of the pose from 1.2 s, released at 1.5 s; the time of the frame at
  // 1.567 s repeated; the confirm held again from 1.6 s is due at 2.6 s, inside the refractory
  Rig rig;
  const auto step = [&rig](int i, const tc::Keypoints& kp)
  { rig.at(static_cast<double>(i) / 30.0, People{{1, kp}}, 1); };
  for (int i = 0; i < 36; ++i)
  {
    step(i, fig(kConfirm));
  }
  for (int i = 36; i < 48; ++i)
  {
    step(i, fig(kIdle));
  }
  step(47, fig(kIdle)); // the same time again
  for (int i = 48; i < 150; ++i)
  {
    step(i, fig(kConfirm));
  }
  REQUIRE(rig.count(tc::IntentKind::Confirm) == 2);
  REQUIRE(rig.intents.back().timestamp_s == Approx(3.0).margin(1e-9)); // when the refractory ends
}

TEST_CASE("A repeated timestamp does not end the refractory after a point",
          "[gesture][rules][timestamps][owner]")
{
  // confirm at 1.0 s, point left held from 1.2 s and issued when the refractory ends at 3.0 s;
  // the time of the frame at 3.167 s repeated; a confirm held from 3.2 s is due at 4.2 s, inside
  // the refractory that the point began
  Rig rig;
  const auto step = [&rig](int i, const tc::Keypoints& kp)
  { rig.at(static_cast<double>(i) / 30.0, People{{1, kp}}, 1); };
  for (int i = 0; i < 36; ++i)
  {
    step(i, fig(kConfirm));
  }
  for (int i = 36; i < 96; ++i)
  {
    step(i, fig(kPointLeft));
  }
  REQUIRE(rig.count(tc::IntentKind::PointLeft) == 1);
  REQUIRE(rig.intents.back().timestamp_s == Approx(3.0).margin(1e-9));
  step(95, fig(kPointLeft)); // the same time again
  for (int i = 96; i < 180; ++i)
  {
    step(i, fig(kConfirm));
  }
  REQUIRE(rig.count(tc::IntentKind::Confirm) == 2);
  REQUIRE(rig.intents.back().timestamp_s == Approx(5.0).margin(1e-9));
}

TEST_CASE("A repeated timestamp in a recall held on does not issue a second recall, a release still does",
          "[gesture][rules][timestamps]")
{
  Rig rig;
  const auto step = [&rig](int i, const tc::Keypoints& kp)
  { rig.at(static_cast<double>(i) / 30.0, People{{1, kp}}); };
  for (int i = 0; i < 45; ++i) // recall at 0.7 s, held on to 1.467 s
  {
    step(i, fig(kRecall));
  }
  step(44, fig(kRecall)); // the same time again
  for (int i = 45; i < 120; ++i)
  {
    step(i, fig(kRecall));
  }
  REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
  // released (0.5 s out of the pose) and raised again: a recall 0.7 s into the new hold
  for (int i = 120; i < 135; ++i)
  {
    step(i, fig(kIdle));
  }
  for (int i = 135; i < 165; ++i)
  {
    step(i, fig(kRecall));
  }
  REQUIRE(rig.count(tc::IntentKind::Recall) == 2);
  REQUIRE(rig.intents.back().timestamp_s == Approx(156.0 / 30.0).margin(1e-9));
}

TEST_CASE("A repeated frame counts toward nothing: not the pose share, not the owner's tag",
          "[gesture][rules][timestamps][owner]")
{
  SECTION("the pose on 3 frames of every 4 is below the 80% share, even with each of them repeated")
  {
    Rig rig;
    for (int i = 0; i < 150; ++i)
    {
      const double t = static_cast<double>(i) / 30.0;
      const bool in_pose = i % 4 != 3;
      rig.at(t, People{{1, fig(in_pose ? kConfirm : kIdle)}}, 1);
      if (in_pose)
      {
        rig.at(t, People{{1, fig(kConfirm)}}, 1); // counted twice, 6 of 7 would pass
      }
    }
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 0);
  }

  SECTION("the tag seen only on repeated frames is never seen")
  {
    Rig rig;
    for (int i = 0; i < 90; ++i)
    {
      const double t = static_cast<double>(i) / 30.0;
      rig.at(t, People{{1, fig(kConfirm)}}, std::nullopt);
      rig.at(t, People{{1, fig(kConfirm)}}, 1);
    }
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 0);
  }

  SECTION("every frame fed twice: the confirm comes when it would without the repeats")
  {
    Rig rig;
    for (int i = 0; i < 60; ++i)
    {
      const double t = static_cast<double>(i) / 30.0;
      rig.at(t, People{{1, fig(kConfirm)}}, 1);
      rig.at(t, People{{1, fig(kConfirm)}}, 1);
    }
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.0).margin(1e-9));
  }
}

TEST_CASE("The state of a track that disappears is dropped after a second", "[gesture][rules]")
{
  SECTION("the person is forgotten")
  {
    Rig rig;
    rig.hold(0.5, People{{3, fig(kRecall)}});
    REQUIRE(rig.machine.tracked_people() == 1);
    rig.hold(0.8, People{});
    REQUIRE(rig.machine.tracked_people() == 1); // not yet
    rig.hold(0.4, People{});
    REQUIRE(rig.machine.tracked_people() == 0);
  }

  SECTION("a hold does not survive the disappearance")
  {
    Rig rig;
    rig.hold(0.5, People{{3, fig(kRecall)}});
    rig.hold(1.5, People{});
    rig.hold(0.6, People{{3, fig(kRecall)}});
    REQUIRE(rig.intents.empty());
  }

  SECTION("a waiting confirm is dropped with the person, and kept through a short absence")
  {
    const auto run = [](double absent_s)
    {
      gs::GestureParams p;
      Rig rig(p);
      rig.hold(1.2, People{{1, fig(kConfirm)}}, 1);
      rig.hold(absent_s, People{}, 1);
      rig.hold(3.5, People{{1, fig(kPointLeft)}}, 1);
      return rig.count(tc::IntentKind::PointLeft);
    };
    REQUIRE(run(0.5) == 1);
    REQUIRE(run(1.5) == 0);
  }

  SECTION("a person who comes back after losing state is a new person with no refractory")
  {
    gs::GestureParams p;
    p.refractory_s = 5.0; // would block the second recall until 5.7 s if the state had survived
    Rig rig(p);
    rig.hold(1.0, People{{3, fig(kRecall)}});
    rig.hold(1.5, People{});
    rig.hold(1.0, People{{3, fig(kRecall)}}); // due at 3.2 s
    REQUIRE(rig.intents.size() == 2);
  }

  SECTION("a track with a negative id is ignored")
  {
    Rig rig;
    rig.hold(3.0, People{{-1, fig(kRecall)}});
    REQUIRE(rig.intents.empty());
    REQUIRE(rig.machine.tracked_people() == 0);
  }
}

TEST_CASE("Keypoints that are not Fresh never start or keep a hold", "[gesture][rules]")
{
  tc::Keypoints predicted = fig(kRecall);
  predicted.validity = tc::Validity::Predicted;

  SECTION("all through")
  {
    Rig rig;
    rig.hold(4.0, predicted);
    REQUIRE(rig.intents.empty());
  }

  SECTION("half a second of them in the middle ends the hold")
  {
    Rig rig;
    rig.hold(0.5, fig(kRecall));
    rig.hold(0.5, predicted);
    rig.hold(0.6, fig(kRecall)); // would have fired at 0.7 s had the hold survived
    REQUIRE(rig.intents.empty());
    rig.hold(0.3, fig(kRecall));
    REQUIRE(rig.intents.size() == 1);
  }
}

TEST_CASE("Low-confidence keypoints through a whole hold give no intent", "[gesture][rules]")
{
  Rig rig;
  rig.hold(5.0, with_confidence(fig(kRecall), {synthpose::LWrist}, 0.1f));
  REQUIRE(rig.intents.empty());
}

TEST_CASE("The intent's confidence is the mean arm keypoint confidence over the hold", "[gesture][rules]")
{
  const std::initializer_list<size_t> arm = {synthpose::LShoulder, synthpose::RShoulder, synthpose::LElbow,
                                             synthpose::RElbow,    synthpose::LWrist,    synthpose::RWrist};
  Rig rig;
  const tc::Keypoints high = with_confidence(fig(kRecall), arm, 1.0f);
  const tc::Keypoints low = with_confidence(fig(kRecall), arm, 0.6f);
  for (int i = 0; i < 30; ++i)
  {
    rig.frame(People{{1, i % 2 == 0 ? high : low}});
  }
  REQUIRE(rig.intents.size() == 1);
  // the hold ran from frame 0 to frame 21: 11 frames at 1.0 and 11 at 0.6
  REQUIRE(rig.intents.front().confidence == Approx(0.8f).margin(0.03));

  // other keypoints (the head, the legs) do not count
  Rig rig2;
  rig2.hold(1.0, with_confidence(with_confidence(fig(kRecall), arm, 0.9f),
                                 {synthpose::LKnee, synthpose::Nose}, 0.35f));
  REQUIRE(rig2.intents.front().confidence == Approx(0.9f).margin(1e-4));
}

TEST_CASE("reset forgets every hold, refractory and waiting confirm", "[gesture][rules]")
{
  Rig rig;
  rig.hold(1.0, fig(kRecall), 1);
  REQUIRE(rig.intents.size() == 1);
  rig.machine.reset();
  REQUIRE(rig.machine.tracked_people() == 0);
  // the machine accepts earlier timestamps again after a reset
  rig.at(0.0, People{{1, fig(kRecall)}}, 1);
  for (int i = 1; i <= 21; ++i)
  {
    rig.at(static_cast<double>(i) / 30.0, People{{1, fig(kRecall)}}, 1);
  }
  REQUIRE(rig.intents.size() == 2); // no refractory left over from before

  Rig waiting;
  waiting.hold(1.2, fig(kConfirm), 1);
  waiting.machine.reset();
  waiting.hold(4.0, fig(kPointLeft), 1);
  REQUIRE(waiting.count(tc::IntentKind::PointLeft) == 0);
}

// ═══════════════════════════════════════════════════════════════════════════
// Low frame rates (B9.0)
//
// The live people chain runs at about 5 frames per second, so frames are about 0.2 s apart.
// A hold used to continue only if the pose was seen again within 0.15 s, so at that rate
// every frame started a new hold and nothing was ever issued. Every test above runs at
// 30 fps; the ones below run at 5 fps with the same rig.
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

constexpr double kLowFps = 5.0;

// One second of an idle person: enough frames for the module to know the frame rate
void warm_up(Rig& rig, std::optional<int> owner = std::nullopt)
{
  rig.hold(1.0, People{{1, fig(kIdle)}}, owner);
}

} // namespace

TEST_CASE("At 5 frames per second a recall held for two seconds is issued", "[gesture][rules][lowfps]")
{
  SECTION("with the intent stamped on the first frame at least 0.7 s into the hold")
  {
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.hold(2.0, fig(kRecall)); // from 1.0 s: frames at 1.0, 1.2, ... 1.8 is the first 0.7 s in
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().kind == tc::IntentKind::Recall);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.8).margin(1e-9));
  }

  SECTION("0.4 s of it (three frames) is too short")
  {
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.hold(0.6, fig(kRecall));
    REQUIRE(rig.intents.empty());
  }

  SECTION("held for ten seconds it is still one recall")
  {
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.hold(10.0, fig(kRecall));
    REQUIRE(rig.intents.size() == 1);
  }

  SECTION("a second recall after a real release comes at its own hold time")
  {
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.hold(2.0, fig(kRecall));
    rig.hold(1.0, fig(kIdle)); // five classifiable frames out of the pose: released
    rig.hold(2.0, fig(kRecall));
    REQUIRE(rig.count(tc::IntentKind::Recall) == 2);
  }
}

TEST_CASE("At 5 frames per second the owner's confirm and point are issued",
          "[gesture][rules][lowfps][owner]")
{
  SECTION("a confirm held for two seconds")
  {
    Rig rig({}, kLowFps);
    warm_up(rig, 1);
    rig.hold(2.0, fig(kConfirm), 1);
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().kind == tc::IntentKind::Confirm);
    REQUIRE(rig.intents.front().timestamp_s == Approx(2.0).margin(1e-9)); // 1.0 s into the hold
  }

  SECTION("a confirm of 0.8 s (four frames) is too short")
  {
    Rig rig({}, kLowFps);
    warm_up(rig, 1);
    rig.hold(0.8, fig(kConfirm), 1);
    REQUIRE(rig.intents.empty());
  }

  SECTION("a point after the owner's confirm, left and right")
  {
    for (const auto& [posture, kind] : {std::make_pair(kPointLeft, tc::IntentKind::PointLeft),
                                        std::make_pair(kPointRight, tc::IntentKind::PointRight)})
    {
      Rig rig({}, kLowFps);
      warm_up(rig, 1);
      rig.hold(2.0, fig(kConfirm), 1); // confirm at 2.0 s
      rig.hold(4.0, fig(posture), 1);  // held from 3.0 s; due when the refractory ends, at 4.0 s
      INFO("kind " << tc::to_string(kind));
      REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
      REQUIRE(rig.count(kind) == 1);
      REQUIRE(rig.intents.back().timestamp_s == Approx(4.0).margin(1e-9));
    }
  }
}

TEST_CASE("At 5 frames per second a recall bridges four lost frames, a confirm two",
          "[gesture][rules][lowfps]")
{
  // idle for 1 s; the pose for two frames (1.0 and 1.2); `lost` frames in which a wrist is not
  // seen; the pose again for two seconds. Returns when the first intent was issued, if it was.
  const auto first_intent_s =
      [](const tc::Keypoints& pose, const tc::Keypoints& lost, int lost_frames, std::optional<int> owner)
  {
    Rig rig({}, kLowFps);
    warm_up(rig, owner);
    rig.hold(0.4, People{{1, pose}}, owner);
    for (int i = 0; i < lost_frames; ++i)
    {
      rig.frame(People{{1, lost}}, owner);
    }
    rig.hold(2.0, People{{1, pose}}, owner);
    return rig.intents.empty() ? std::optional<double>{}
                               : std::optional<double>{rig.intents.front().timestamp_s};
  };

  SECTION("recall: counted from the first frame of the pose when the gap is bridged")
  {
    const tc::Keypoints up = fig(kRecall);
    const tc::Keypoints lost = with_confidence(up, {synthpose::LWrist}, 0.0f);
    for (int n : {0, 1, 2, 3, 4})
    {
      INFO(n << " lost frames");
      const auto t = first_intent_s(up, lost, n, std::nullopt);
      REQUIRE(t.has_value());
      // 0.7 s after the first frame, at 1.0 s, or the first frame after the loss if later
      REQUIRE(*t == Approx(std::max(1.8, 1.0 + 0.2 * (2 + n))).margin(1e-9));
    }
    // Five lost frames: 1.2 s from the last frame that showed the pose to the next one
    const auto broken = first_intent_s(up, lost, 5, std::nullopt);
    REQUIRE(broken.has_value());
    REQUIRE(*broken == Approx(3.2).margin(1e-9)); // the hold starts again at 2.4 s
  }

  SECTION("confirm: the gap is held below the hold time less one frame (0.8 s), so two lost frames")
  {
    const tc::Keypoints confirm = fig(kConfirm);
    const tc::Keypoints lost = with_confidence(confirm, {synthpose::LWrist}, 0.0f);
    for (int n : {0, 1, 2})
    {
      INFO(n << " lost frames");
      const auto t = first_intent_s(confirm, lost, n, 1);
      REQUIRE(t.has_value());
      REQUIRE(*t == Approx(2.0).margin(1e-9));
    }
    // three lost frames: 0.8 s from the last frame that showed the pose to the next, not below 0.8 s
    const auto broken = first_intent_s(confirm, lost, 3, 1);
    REQUIRE(broken.has_value());
    REQUIRE(*broken == Approx(3.0).margin(1e-9)); // the hold starts again at 2.0 s
  }

  SECTION("a frame in a different pose still ends the hold at once")
  {
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.hold(0.4, fig(kRecall));
    rig.frame(People{{1, fig(kConfirm)}});
    rig.hold(2.0, fig(kRecall)); // from 1.6 s
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.6 + 0.8).margin(1e-9));
  }

  SECTION("a recall is not broken by frames with the arms down: it errs toward firing")
  {
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.hold(0.4, fig(kRecall));
    rig.hold(0.8, fig(kIdle)); // four frames with the arms judged and down, 1.0 s from the last pose frame
    rig.hold(0.6, fig(kRecall));
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(2.2).margin(1e-9)); // the first frame after them
  }

  SECTION("five frames with the arms down do break a recall hold")
  {
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.hold(0.4, fig(kRecall));
    rig.hold(1.0, fig(kIdle)); // 1.2 s from the last pose frame to the next, past the 1.1 s gap
    rig.hold(0.6, fig(kRecall));
    REQUIRE(rig.intents.empty()); // 0.4 s of pose is not enough, and the earlier 0.4 s is gone
  }
}

TEST_CASE("Frames with the arms down break a confirm hold: only frames that cannot be judged are bridged",
          "[gesture][rules][lowfps][owner]")
{
  // the owner's tag is seen on every frame; one second of idle, then the letters one frame each:
  // P the confirm pose, D the arms at the sides (seen and judged), L a wrist not seen
  const auto confirms = [](double fps, const std::string& frames)
  {
    Rig rig({}, fps);
    rig.hold(1.0, People{{1, fig(kIdle)}}, 1);
    for (char c : frames)
    {
      const tc::Keypoints kp = c == 'P'   ? fig(kConfirm)
                               : c == 'D' ? fig(kIdle)
                                          : with_confidence(fig(kConfirm), {synthpose::LWrist}, 0.0f);
      rig.frame(People{{1, kp}}, 1);
    }
    return rig.count(tc::IntentKind::Confirm);
  };
  const auto repeat = [](const std::string& unit, int times)
  {
    std::string out;
    for (int i = 0; i < times; ++i)
    {
      out += unit;
    }
    return out;
  };

  for (double fps : {5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0, 30.0})
  {
    INFO("fps " << fps);
    const int one_second = static_cast<int>(std::lround(fps));
    // the pose, the arms down for a second less a frame, the pose again exactly 1 s after the first
    REQUIRE(confirms(fps, "P" + repeat("D", one_second - 1) + "P" + repeat("D", 3)) == 0);
    // the pose on every other frame for four seconds
    REQUIRE(confirms(fps, repeat("PD", 2 * one_second)) == 0);
    // two frames down in a row in the middle of a hold of one second: the first part is
    // short of the hold and the second starts again
    REQUIRE(confirms(fps, repeat("P", one_second / 2) + "DD" + repeat("P", one_second / 2)) == 0);
    // the pose on two frames in three is short of the 80% share however it is spread
    REQUIRE(confirms(fps, repeat("PPD", 3 * one_second)) == 0);
    // controls: the pose on nine frames in ten is enough, as is the pose all the way; frames that
    // cannot be judged are bridged; one frame down is tolerated in the middle of a hold
    REQUIRE(confirms(fps, repeat("PPPPPPPPPD", 4 * one_second / 5 + 4)) == 1);
    REQUIRE(confirms(fps, repeat("P", one_second + 2)) == 1);
    REQUIRE(confirms(fps, repeat("P", one_second / 3) + "L" + repeat("P", one_second + 2)) == 1);
    REQUIRE(confirms(fps, repeat("P", one_second / 2) + "D" + repeat("P", one_second + 2)) == 1);

    // a point after the owner's confirm: the pose on every other frame is no point, the pose all
    // the way is
    const auto points = [fps](bool alternate)
    {
      Rig rig({}, fps);
      rig.hold(1.0, People{{1, fig(kIdle)}}, 1);
      rig.hold(1.5, People{{1, fig(kConfirm)}}, 1);
      const int frames = static_cast<int>(std::lround(5.0 * fps));
      for (int i = 0; i < frames; ++i)
      {
        rig.frame(People{{1, alternate && i % 2 == 1 ? fig(kIdle) : fig(kPointLeft)}}, 1);
      }
      return rig.count(tc::IntentKind::PointLeft);
    };
    REQUIRE(points(true) == 0);
    REQUIRE(points(false) == 1);
  }
}

TEST_CASE("At 5 frames per second the owner's tag may be unseen for three frames, not four",
          "[gesture][rules][lowfps][owner]")
{
  // idle with the tag for 1 s; the confirm from 1.0 s, with the tag on its first frame only;
  // `unseen` frames in which the tag is not seen; the tag seen again; the confirm held for two
  // seconds in all. The grace would be 0.9 s at 5 fps, but for a confirm it is held below the hold
  // time less one frame (0.8 s): three frames without the tag (the last 0.6 s after the tag) are
  // bridged and the fourth (0.8 s after it) is not.
  const auto confirm_at = [](int unseen)
  {
    Rig rig({}, kLowFps);
    warm_up(rig, 1);
    rig.frame(People{{1, fig(kConfirm)}}, 1);
    for (int i = 0; i < unseen; ++i)
    {
      rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    }
    rig.hold(2.0, People{{1, fig(kConfirm)}}, 1);
    return rig.intents.empty() ? std::optional<double>{}
                               : std::optional<double>{rig.intents.front().timestamp_s};
  };

  for (int n : {0, 1, 2, 3})
  {
    INFO(n << " frames without the tag");
    const auto t = confirm_at(n);
    REQUIRE(t.has_value());
    REQUIRE(*t == Approx(2.0).margin(1e-9)); // the hold from 1.0 s was never broken
  }
  // Four frames without the tag: 0.8 s after it was last seen. The hold starts again when the
  // tag is seen, at 2.0 s.
  const auto broken = confirm_at(4);
  REQUIRE(broken.has_value());
  REQUIRE(*broken == Approx(3.0).margin(1e-9));
}

TEST_CASE("At 5 frames per second a bystander still cannot confirm or point",
          "[gesture][rules][lowfps][owner]")
{
  SECTION("another person is the owner")
  {
    Rig rig({}, kLowFps);
    rig.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 1);
    rig.hold(6.0, People{{1, fig(kIdle)}, {2, fig(kConfirm)}}, 1);
    REQUIRE(rig.intents.empty());

    // control: with the lock on the person who does it, it is a confirm
    Rig control({}, kLowFps);
    control.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 2);
    control.hold(6.0, People{{1, fig(kIdle)}, {2, fig(kConfirm)}}, 2);
    REQUIRE(control.count(tc::IntentKind::Confirm) == 1);
  }

  SECTION("no owner is locked, or the lock is stale or only predicted")
  {
    for (tc::Validity v : {tc::Validity::Unavailable, tc::Validity::Stale, tc::Validity::Predicted})
    {
      Rig rig({}, kLowFps);
      warm_up(rig);
      rig.hold(6.0, People{{1, fig(kConfirm)}}, 1, v);
      INFO("validity " << tc::to_string(v));
      REQUIRE(rig.intents.empty());
    }
  }

  SECTION("a bystander points after the owner's confirm")
  {
    Rig rig({}, kLowFps);
    rig.hold(2.0, People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 1);
    rig.hold(6.0, People{{1, fig(kIdle)}, {2, fig(kPointLeft)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
  }

  SECTION("a bystander who inherits the owner's track id while the lock is only held cannot point")
  {
    Rig rig({}, kLowFps);
    warm_up(rig, 1);
    rig.hold(1.2, People{{1, fig(kConfirm)}}, 1); // confirm at 2.0 s
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
    Body bystander;
    bystander.cx = 430.0;
    bystander.sw = 65.0;
    rig.hold(4.0, People{{1, fig(kPointLeft, bystander)}}, 1, tc::Validity::Predicted);
    REQUIRE(rig.count(tc::IntentKind::PointLeft) == 0);
  }

  SECTION("the tag seen on one frame and never again does not carry a whole confirm")
  {
    // The wider grace (0.9 s at 5 fps) must still be shorter than the hold (1.0 s)
    Rig rig({}, kLowFps);
    warm_up(rig);
    rig.frame(People{{1, fig(kConfirm)}}, 1);
    rig.hold(6.0, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    REQUIRE(rig.intents.empty());

    // the same pose with the tag seen all the way is a confirm
    Rig control({}, kLowFps);
    warm_up(control);
    control.hold(2.0, People{{1, fig(kConfirm)}}, 1);
    REQUIRE(control.count(tc::IntentKind::Confirm) == 1);
  }

  SECTION("the lock moving to someone else in the middle of a hold breaks it")
  {
    Rig rig({}, kLowFps);
    warm_up(rig, 1);
    rig.hold(0.8, People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 1);
    rig.frame(People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 2);
    rig.hold(0.8, People{{1, fig(kConfirm)}, {2, fig(kIdle)}}, 1);
    REQUIRE(rig.intents.empty()); // the hold from 1.0 s would be due at 2.0 s
  }
}

namespace
{

// idle for one second, the recall pose for two frames, `lost` frames in which a wrist is not
// seen, then the pose for 4 s, at `fps`. When the first recall was issued, if it was.
std::optional<double> recall_after_lost_frames(const gs::GestureParams& params, double fps, int lost)
{
  Rig rig(params, fps);
  const tc::Keypoints up = fig(kRecall);
  const tc::Keypoints unseen = with_confidence(up, {synthpose::LWrist}, 0.0f);
  const int one_second = static_cast<int>(std::lround(fps));
  for (int i = 0; i < one_second; ++i)
  {
    rig.frame(People{{1, fig(kIdle)}});
  }
  rig.frame(People{{1, up}});
  rig.frame(People{{1, up}});
  for (int i = 0; i < lost; ++i)
  {
    rig.frame(People{{1, unseen}});
  }
  rig.hold(4.0, up);
  return rig.intents.empty() ? std::optional<double>{}
                             : std::optional<double>{rig.intents.front().timestamp_s};
}

} // namespace

TEST_CASE("The allowed gap follows the frame rate the module measures", "[gesture][rules][lowfps]")
{
  SECTION("by frame rate: the most lost frames in a row that are bridged, with the default of 4")
  {
    // The allowed gap (default max_missing_frames 4, so 5.5 intervals at full strength):
    //   60 and 30 fps  0.150 s  (the floor, exactly as before the frame-rate rule: 3 lost bridged at 30)
    //   25 fps         0.178 s  (on the ramp between 30 and 20 fps)
    //   20 fps         0.275 s,  15 fps 0.367 s,  10 fps 0.550 s,  5 fps 1.100 s  (4 lost bridged)
    struct Case
    {
      double fps;
      int bridged; // most lost frames in a row that do not break the hold
    };
    for (const Case& c : {Case{60.0, 8}, Case{30.0, 3}, Case{25.0, 3}, Case{20.0, 4}, Case{15.0, 4},
                          Case{10.0, 4}, Case{5.0, 4}})
    {
      INFO("fps " << c.fps);
      const double pose_from_s = 1.0; // the pose is shown from here: the hold counts from this frame
      const double resume_s = pose_from_s + static_cast<double>(2 + c.bridged) / c.fps;
      const auto kept = recall_after_lost_frames({}, c.fps, c.bridged);
      REQUIRE(kept.has_value());
      // bridged: due 0.7 s after 1.0 s, or on the first good frame after the loss if that is later
      REQUIRE(*kept <= std::max(pose_from_s + 0.7, resume_s) + 1.0 / c.fps + 1e-6);
      const auto broken = recall_after_lost_frames({}, c.fps, c.bridged + 1);
      REQUIRE(broken.has_value());
      // one more lost frame: the hold starts again after the loss and needs its 0.7 s
      REQUIRE(*broken >= resume_s + 1.0 / c.fps + 0.7 - 1e-6);
    }
  }

  SECTION("at 30 fps exactly as before: three lost frames bridged and issued on time, four not")
  {
    const auto bridged = recall_after_lost_frames({}, 30.0, 3);
    REQUIRE(bridged.has_value());
    REQUIRE(*bridged == Approx(1.0 + 0.7).margin(1e-6));
    const auto broken = recall_after_lost_frames({}, 30.0, 4);
    REQUIRE(broken.has_value());
    REQUIRE(*broken == Approx(1.0 + 6.0 / 30.0 + 0.7).margin(1e-6)); // starts again after the loss
  }

  SECTION("max_missing_frames sets how many lost frames in a row are bridged")
  {
    for (int allowed : {0, 1, 2, 3, 4, 5})
    {
      gs::GestureParams p;
      p.max_missing_frames = allowed;
      INFO("max_missing_frames " << allowed);
      const auto bridged = recall_after_lost_frames(p, 5.0, allowed);
      const auto broken = recall_after_lost_frames(p, 5.0, allowed + 1);
      REQUIRE(bridged.has_value());
      REQUIRE(broken.has_value());
      // bridged: the hold counts from the first frame of the pose, at 1.0 s; the next good
      // frame is then at least 0.7 s into it. Broken: it starts again one frame later at least.
      const double resume_s = 1.0 + 0.2 * static_cast<double>(2 + allowed);
      REQUIRE(*bridged == Approx(std::max(1.8, resume_s)).margin(1e-6));
      REQUIRE(*broken > *bridged + 0.3);
    }
  }

  SECTION("with max_missing_frames 0 consecutive frames are still one hold")
  {
    gs::GestureParams p;
    p.max_missing_frames = 0;
    const auto t = recall_after_lost_frames(p, 5.0, 0);
    REQUIRE(t.has_value());
    REQUIRE(*t == Approx(1.8).margin(1e-6));
  }

  SECTION("before three intervals are known only max_gap_s counts")
  {
    // pose at 0.0, lost at 0.2, pose from 0.4: only two intervals are known at 0.4, so the gap
    // is 0.15 s and the hold starts again at 0.4 (due at 1.2 s). With three known it would have
    // been bridged and due at 0.8 s.
    Rig rig({}, kLowFps);
    const tc::Keypoints up = fig(kRecall);
    rig.frame(People{{1, up}});
    rig.frame(People{{1, with_confidence(up, {synthpose::LWrist}, 0.0f)}});
    rig.hold(2.0, up);
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.2).margin(1e-9));
  }

  SECTION("one long stall does not widen the gap: the median of the intervals is used")
  {
    Rig rig({}, 30.0);
    rig.hold(1.0, People{{1, fig(kIdle)}});
    const double stall_s = 3.0; // one frame after 2 s of nothing
    rig.at(stall_s, People{{1, fig(kIdle)}});
    const tc::Keypoints up = fig(kRecall);
    const tc::Keypoints unseen = with_confidence(up, {synthpose::LWrist}, 0.0f);
    const auto at_frame = [&](int k, const tc::Keypoints& kp)
    { rig.at(stall_s + static_cast<double>(k) / 30.0, People{{1, kp}}); };
    for (int k = 1; k <= 6; ++k)
    {
      at_frame(k, up);
    }
    for (int k = 7; k <= 12; ++k) // 6 lost frames: 7/30 = 0.23 s from the last good frame to the next
    {
      at_frame(k, unseen);
    }
    for (int k = 13; k <= 50; ++k)
    {
      at_frame(k, up);
    }
    REQUIRE(rig.intents.size() == 1);
    // the hold started again at frame 13 (a mean of the intervals would have bridged the gap)
    REQUIRE(rig.intents.front().timestamp_s == Approx(stall_s + 34.0 / 30.0).margin(1e-6));
  }

  SECTION("a clock step back keeps the frame rate estimate")
  {
    Rig rig({}, kLowFps);
    rig.hold(2.0, People{{1, fig(kIdle)}}); // 5 fps known
    // time starts over, now at 30 fps: the 5 fps estimate stays until the new intervals outnumber it
    const tc::Keypoints up = fig(kRecall);
    const tc::Keypoints unseen = with_confidence(up, {synthpose::LWrist}, 0.0f);
    rig.at(0.0, People{{1, up}}); // the step itself issues nothing and starts nothing
    const auto at_frame = [&](int k, const tc::Keypoints& kp)
    { rig.at(static_cast<double>(k) / 30.0, People{{1, kp}}); };
    for (int k = 1; k <= 2; ++k)
    {
      at_frame(k, up);
    }
    for (int k = 3; k <= 6; ++k) // 4 lost frames: 5/30 = 0.17 s from the last good frame to the next
    {
      at_frame(k, unseen);
    }
    for (int k = 7; k <= 40; ++k)
    {
      at_frame(k, up);
    }
    REQUIRE(rig.intents.size() == 1);
    // the loss was bridged by the kept estimate, so the hold that began at frame 1 is due at frame 22
    // (it used to start again at frame 7 and be issued at frame 28)
    REQUIRE(rig.intents.front().timestamp_s == Approx(22.0 / 30.0).margin(1e-6));
  }

  SECTION("reset() forgets the frame rate")
  {
    Rig rig({}, kLowFps);
    rig.hold(2.0, People{{1, fig(kIdle)}});
    rig.machine.reset();
    // the same two-frame start as in "before three intervals are known"
    rig.at(0.0, People{{1, fig(kRecall)}});
    rig.at(0.2, People{{1, with_confidence(fig(kRecall), {synthpose::LWrist}, 0.0f)}});
    for (int k = 2; k <= 12; ++k)
    {
      rig.at(0.2 * static_cast<double>(k), People{{1, fig(kRecall)}});
    }
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(1.2).margin(1e-9));
  }
}

TEST_CASE("Confirm and point are not issued below 3 frames per second, a recall always is",
          "[gesture][rules][lowfps][owner]")
{
  for (double fps : {1.0, 2.0, 2.5, 2.9})
  {
    INFO("fps " << fps);
    Rig rig({}, fps);
    rig.hold(10.0, People{{1, fig(kIdle)}}, 1);
    rig.hold(10.0, People{{1, fig(kConfirm)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 0);
    Rig recall({}, fps);
    recall.hold(10.0, People{{1, fig(kIdle)}}, 1);
    recall.hold(10.0, People{{1, fig(kRecall)}}, 1);
    REQUIRE(recall.count(tc::IntentKind::Recall) == 1);
  }
  for (double fps : {3.5, 4.0, 5.0})
  {
    INFO("fps " << fps);
    Rig rig({}, fps);
    rig.hold(10.0, People{{1, fig(kIdle)}}, 1);
    rig.hold(10.0, People{{1, fig(kConfirm)}}, 1);
    REQUIRE(rig.count(tc::IntentKind::Confirm) == 1);
  }
}

TEST_CASE("The owner grace at 30 fps is still the 0.3 s of before", "[gesture][rules][owner]")
{
  // 9 frames without the tag (0.3 s since it was seen) are bridged, 10 (0.33 s) are not
  const auto confirm_at = [](int unseen)
  {
    Rig rig;
    rig.hold(0.5, People{{1, fig(kConfirm)}}, 1);
    for (int i = 0; i < unseen; ++i)
    {
      rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    }
    rig.hold(2.0, People{{1, fig(kConfirm)}}, 1);
    return rig.intents.empty() ? std::optional<double>{}
                               : std::optional<double>{rig.intents.front().timestamp_s};
  };
  const auto kept = confirm_at(9);
  REQUIRE(kept.has_value());
  REQUIRE(*kept == Approx(1.0).margin(1e-9));
  const auto broken = confirm_at(10);
  REQUIRE(broken.has_value());
  REQUIRE(*broken > 1.2);
}

TEST_CASE("An owner grace set below one frame is kept on fast streams and raised on slow ones",
          "[gesture][rules][lowfps][owner]")
{
  gs::GestureParams strict;
  strict.owner_fresh_grace_s = 0.0;

  // the confirm from the first frame; one frame without the tag in the middle of it
  const auto confirm_with_one_unseen = [&strict](double fps)
  {
    Rig rig(strict, fps);
    const int warm = static_cast<int>(std::lround(fps));
    for (int i = 0; i < warm; ++i)
    {
      rig.frame(People{{1, fig(kIdle)}}, 1);
    }
    rig.frame(People{{1, fig(kConfirm)}}, 1);
    rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    rig.hold(3.0, People{{1, fig(kConfirm)}}, 1);
    return rig.intents.empty() ? std::optional<double>{}
                               : std::optional<double>{rig.intents.front().timestamp_s};
  };

  // 30 fps: a grace of 0 still means the tag must be seen on every frame, so the hold that began
  // at 1.0 s is broken by the frame at 1.033 s and starts again at 1.067 s
  const auto fast = confirm_with_one_unseen(30.0);
  REQUIRE(fast.has_value());
  REQUIRE(*fast == Approx(1.0 + 2.0 / 30.0 + 1.0).margin(1e-6));

  // 5 fps: 0.6 s, so the same one frame without the tag is bridged: due 1.0 s after 1.0 s
  const auto slow = confirm_with_one_unseen(5.0);
  REQUIRE(slow.has_value());
  REQUIRE(*slow == Approx(2.0).margin(1e-9));
}

TEST_CASE("The owner grace by frame rate: how many frames without the tag in a row are bridged",
          "[gesture][rules][lowfps][owner]")
{
  // The tag is seen on the first frame of a confirm and not on the next `n`; then it is seen
  // again. The most n for which the confirm is still issued on its own hold time (1.0 s after
  // the first frame), for an owner_fresh_grace_s of `grace`.
  const auto most_unseen_bridged = [](double grace, double fps)
  {
    int most = -1;
    for (int n = 0; n <= 12; ++n)
    {
      gs::GestureParams p;
      p.owner_fresh_grace_s = grace;
      Rig rig(p, fps);
      const int warm = std::max(5, static_cast<int>(std::lround(fps)));
      for (int i = 0; i < warm; ++i)
      {
        rig.frame(People{{1, fig(kIdle)}}, 1);
      }
      const double first_s = rig.now();
      rig.frame(People{{1, fig(kConfirm)}}, 1);
      for (int i = 0; i < n; ++i)
      {
        rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
      }
      rig.hold(3.0, People{{1, fig(kConfirm)}}, 1);
      if (rig.intents.empty() || rig.intents.front().timestamp_s >= first_s + 1.0 + 1.5 / fps)
      {
        break;
      }
      most = n;
    }
    return most;
  };

  SECTION(
      "a grace of 0: nothing at 30 fps and faster, a ramp to 20 fps, then (N + 0.5) intervals up to the hold")
  {
    // grace = (4 + 0.5) x interval, 0.072 s at 25 fps (40% of the way up the ramp), 0.225 s at 20,
    // 0.300 s at 15, 0.450 s at 10, 0.900 s at 5
    REQUIRE(most_unseen_bridged(0.0, 60.0) == 0);
    REQUIRE(most_unseen_bridged(0.0, 30.0) == 0);
    REQUIRE(most_unseen_bridged(0.0, 25.0) == 1);
    REQUIRE(most_unseen_bridged(0.0, 20.0) == 4);
    REQUIRE(most_unseen_bridged(0.0, 15.0) == 4);
    REQUIRE(most_unseen_bridged(0.0, 10.0) == 4);
    // held below the hold time less one frame: 0.8 s at 5 fps, 0.75 s at 4 fps
    REQUIRE(most_unseen_bridged(0.0, 5.0) == 3);
    REQUIRE(most_unseen_bridged(0.0, 4.0) == 2);
  }

  SECTION("the default grace of 0.3 s: as before at 30 fps, never below it, and four frames from 15 fps down")
  {
    REQUIRE(most_unseen_bridged(0.3, 30.0) == 9);
    REQUIRE(most_unseen_bridged(0.3, 20.0) == 6);
    REQUIRE(most_unseen_bridged(0.3, 15.0) == 4);
    REQUIRE(most_unseen_bridged(0.3, 10.0) == 4);
    REQUIRE(most_unseen_bridged(0.3, 5.0) == 3);
  }
}

TEST_CASE("At every frame rate a bystander still cannot confirm or point", "[gesture][rules][lowfps][owner]")
{
  for (double fps : {5.0, 10.0, 15.0, 20.0, 25.0, 30.0})
  {
    INFO("fps " << fps);

    // someone else is the owner; the control is the same movements with the lock on the person
    Rig bystander({}, fps);
    bystander.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 1);
    bystander.hold(6.0, People{{1, fig(kIdle)}, {2, fig(kConfirm)}}, 1);
    bystander.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 1);
    bystander.hold(6.0, People{{1, fig(kIdle)}, {2, fig(kPointLeft)}}, 1);
    REQUIRE(bystander.intents.empty());
    Rig owner({}, fps);
    owner.hold(1.0, People{{1, fig(kIdle)}, {2, fig(kIdle)}}, 2);
    owner.hold(3.0, People{{1, fig(kIdle)}, {2, fig(kConfirm)}}, 2);
    owner.hold(3.0, People{{1, fig(kIdle)}, {2, fig(kPointLeft)}}, 2);
    REQUIRE(owner.count(tc::IntentKind::Confirm) == 1);
    REQUIRE(owner.count(tc::IntentKind::PointLeft) == 1);

    // the tag is seen on the first frame of the pose and never again (the lock is only held,
    // for instance on someone who took over the track id): no confirm, however long. The widest
    // grace, 0.9 s at 5 fps, is still shorter than the 1 s hold.
    Rig inherited({}, fps);
    inherited.hold(1.0, People{{1, fig(kIdle)}}, 1);
    inherited.frame(People{{1, fig(kConfirm)}}, 1);
    inherited.hold(6.0, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
    REQUIRE(inherited.count(tc::IntentKind::Confirm) == 0);
    Rig seen({}, fps);
    seen.hold(1.0, People{{1, fig(kIdle)}}, 1);
    seen.hold(3.0, People{{1, fig(kConfirm)}}, 1);
    REQUIRE(seen.count(tc::IntentKind::Confirm) == 1);
  }
}

// ═══════════════════════════════════════════════════════════════════════════
// Findings of the security audit of the frame-rate rules (H1, H2, H3, M1, M2, L1)
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

// The scenario of finding H1, at `fps`. The owner starts a confirm with the tag seen on track 1
// (pose frames from 1.0 s to 1.2 s); the tracker then hands id 1 to a bystander while the lock
// is only held (owner_id stays 1, Predicted). The bystander stands with the arms down until
// 1.8 s and shows the pose for one frame at 2.0 s, a second after the owner started it. Returns
// the confirms issued.
size_t confirms_in_the_h1_scenario(double fps)
{
  Rig rig({}, fps);
  rig.hold(1.0, People{{1, fig(kIdle)}}, 1);
  while (rig.now() <= 1.2 + 1e-9)
  {
    rig.frame(People{{1, fig(kConfirm)}}, 1);
  }
  while (rig.now() < 2.0 - 1e-9)
  {
    rig.frame(People{{1, fig(kIdle)}}, 1, tc::Validity::Predicted);
  }
  rig.frame(People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
  rig.hold(3.0, People{{1, fig(kConfirm)}}, 1, tc::Validity::Predicted);
  return rig.count(tc::IntentKind::Confirm);
}

enum class Takeover
{
  ContinuesPose,    // the bystander goes on with the owner's pose
  ArmsDownThenPose, // arms down until half a frame before the hold is due, then the pose
};

struct HandoverCase
{
  gs::GestureParams params;
  double fps{5.0};
  int tagged_frames{1}; // frames of the pose with the tag seen, before the hand-over
  Takeover how{Takeover::ContinuesPose};
  bool point{false}; // a point after the owner's genuine confirm, instead of a confirm
};

// How long after the start of the pose its intent is due: the hold, or for a point the end of the
// refractory of the confirm before it
double due_after_pose_s(const HandoverCase& c)
{
  return c.point ? 1.5 : c.params.hold_s;
}

// One second of idle with the tag; for a point, the owner's genuine confirm first; then the owner
// shows the pose with the tag seen on `tagged_frames` frames; then the id goes to a bystander and
// the lock is only held (Predicted). Returns the confirms or points issued after the first frame
// without the tag, or, with `handover` false, the owner's own (the positive control).
size_t issued_after_handover(const HandoverCase& c, bool handover = true)
{
  Rig rig(c.params, c.fps);
  const tc::Keypoints pose = fig(c.point ? kPointLeft : kConfirm);
  rig.hold(1.0, People{{1, fig(kIdle)}}, 1);
  if (c.point)
  {
    rig.hold(c.params.hold_s + 0.5, People{{1, fig(kConfirm)}}, 1); // the confirm is issued in it
  }
  const double pose_from_s = rig.now();
  const int total = static_cast<int>(std::lround(4.0 * c.fps));
  double handover_s = std::numeric_limits<double>::infinity();
  for (int i = 0; i < total; ++i)
  {
    const bool tagged = !handover || i < c.tagged_frames;
    if (!tagged && handover_s == std::numeric_limits<double>::infinity())
    {
      handover_s = rig.now();
    }
    const bool arms_down = !tagged && c.how == Takeover::ArmsDownThenPose &&
                           rig.now() < pose_from_s + due_after_pose_s(c) - 0.5 / c.fps;
    rig.frame(People{{1, arms_down ? fig(kIdle) : pose}}, 1,
              tagged ? tc::Validity::Fresh : tc::Validity::Predicted);
  }
  const tc::IntentKind kind = c.point ? tc::IntentKind::PointLeft : tc::IntentKind::Confirm;
  return static_cast<size_t>(
             std::count_if(rig.intents.begin(), rig.intents.end(), [&](const tc::Intent& intent)
                           { return intent.kind == kind && intent.timestamp_s > handover_s + 1e-9; })) +
         (handover ? 0u : rig.count(kind));
}

} // namespace

TEST_CASE("H1: a bystander who takes over the owner's track id cannot finish the owner's hold",
          "[gesture][rules][lowfps][owner][audit]")
{
  // the exact scenario of the finding, at the live rate and at 30 fps
  for (double fps : {5.0, 30.0})
  {
    INFO("fps " << fps);
    REQUIRE(confirms_in_the_h1_scenario(fps) == 0);
  }

  // control: the owner does the same with the tag seen all the way
  Rig control({}, 5.0);
  control.hold(1.0, People{{1, fig(kIdle)}}, 1);
  control.hold(3.0, People{{1, fig(kConfirm)}}, 1);
  REQUIRE(control.count(tc::IntentKind::Confirm) == 1);
}

TEST_CASE(
    "H1 and H3: nothing is issued after the id is handed over, at any frame rate and any hand-over frame",
    "[gesture][rules][lowfps][owner][audit]")
{
  // default parameters, and a short hold (0.5 s) with the grace the validation allows for it
  gs::GestureParams short_hold;
  short_hold.hold_s = 0.5;
  short_hold.recall_hold_s = 0.3;
  short_hold.owner_fresh_grace_s = 0.25;

  for (const gs::GestureParams& params : {gs::GestureParams{}, short_hold})
  {
    for (double fps : {5.0, 6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0, 30.0})
    {
      for (bool point : {false, true})
      {
        HandoverCase c;
        c.params = params;
        c.fps = fps;
        c.point = point;
        INFO("hold_s " << params.hold_s << ", fps " << fps << (point ? ", point" : ", confirm"));

        // the owner doing it properly is issued, so that the zero below means something
        REQUIRE(issued_after_handover(c, false) == 1);

        const int last = static_cast<int>(std::ceil((due_after_pose_s(c) + 0.6) * fps));
        for (int tagged = 1; tagged <= last; ++tagged)
        {
          for (Takeover how : {Takeover::ContinuesPose, Takeover::ArmsDownThenPose})
          {
            c.tagged_frames = tagged;
            c.how = how;
            INFO("tag seen on " << tagged << " frames, "
                                << (how == Takeover::ContinuesPose ? "continues" : "arms down then pose"));
            REQUIRE(issued_after_handover(c) == 0);
          }
        }
      }
    }
  }
}

TEST_CASE("H3: the grace, the gap and the hold are tied together", "[gesture][module][failure][audit]")
{
  const auto valid = [](gs::GestureParams p) { gs::validate(p); };

  SECTION("the owner grace is at most half the hold time")
  {
    gs::GestureParams p;
    p.owner_fresh_grace_s = 0.5;
    REQUIRE_NOTHROW(valid(p));
    p.owner_fresh_grace_s = 0.51;
    REQUIRE_THROWS_WITH(valid(p), ContainsSubstring("owner_fresh_grace_s") && ContainsSubstring("hold_s"));

    gs::GestureParams short_hold;
    short_hold.hold_s = 0.5;
    short_hold.recall_hold_s = 0.3;
    short_hold.owner_fresh_grace_s = 0.25;
    REQUIRE_NOTHROW(valid(short_hold));
    short_hold.owner_fresh_grace_s = 0.26;
    REQUIRE_THROWS_WITH(valid(short_hold), ContainsSubstring("owner_fresh_grace_s"));
  }

  SECTION("the gap floor is shorter than the recall hold")
  {
    gs::GestureParams p;
    p.max_gap_s = 0.69;
    REQUIRE_NOTHROW(valid(p));
    p.max_gap_s = 0.7;
    REQUIRE_THROWS_WITH(valid(p), ContainsSubstring("max_gap_s") && ContainsSubstring("recall_hold_s"));
  }

  SECTION("a confidence threshold of 0 would accept every keypoint")
  {
    gs::GestureParams p;
    p.pose.min_keypoint_confidence = 0.01f;
    REQUIRE_NOTHROW(valid(p));
    p.pose.min_keypoint_confidence = 0.0f;
    REQUIRE_THROWS_WITH(valid(p), ContainsSubstring("min_keypoint_confidence"));
    REQUIRE_THROWS_WITH(build_module(gesture_config("      params:\n        min_keypoint_confidence: 0\n")),
                        ContainsSubstring("arms") && ContainsSubstring("min_keypoint_confidence"));
  }

  SECTION("the config is held to the same rules")
  {
    // the default grace of 0.3 s is more than half of a hold of 0.5 s
    REQUIRE_THROWS_WITH(
        build_module(gesture_config("      params:\n        hold_s: 0.5\n        recall_hold_s: 0.4\n")),
        ContainsSubstring("arms") && ContainsSubstring("owner_fresh_grace_s"));
    REQUIRE_NOTHROW(build_module(gesture_config("      params:\n        hold_s: 0.5\n        recall_hold_s: "
                                                "0.4\n        owner_fresh_grace_s: 0.2\n")));
  }
}

TEST_CASE("M1: the gap has an upper bound of 1.5 s, and a recall is never refused for the frame rate",
          "[gesture][rules][lowfps][audit]")
{
  SECTION("at 2 fps with the most generous setting the gap is 1.5 s, not 3.25 s")
  {
    gs::GestureParams p;
    p.max_missing_frames = 5;
    // two lost frames are 3 intervals = 1.5 s from the last pose frame to the next: bridged
    const auto kept = recall_after_lost_frames(p, 2.0, 2);
    REQUIRE(kept.has_value());
    REQUIRE(*kept <= 3.0 + 0.5 + 1e-6); // due on the first frame after the loss, at 3.0 s
    // three lost frames are 2.0 s: not bridged, the hold starts again after the loss
    const auto broken = recall_after_lost_frames(p, 2.0, 3);
    REQUIRE(broken.has_value());
    REQUIRE(*broken >= 3.5 + 0.7 - 1e-6);
  }

  SECTION("a machine that stalls (frames 2 s apart) does not get a gap of 11 s")
  {
    Rig rig({}, 0.5);
    rig.hold(8.0, People{{1, fig(kIdle)}}); // frames at 0, 2, 4, 6
    const tc::Keypoints up = fig(kRecall);
    rig.frame(People{{1, up}}); // 8 s: the hold starts
    rig.frame(People{{1, with_confidence(up, {synthpose::LWrist}, 0.0f)}});
    rig.frame(People{{1, with_confidence(up, {synthpose::LWrist}, 0.0f)}});
    rig.frame(People{{1, up}}); // 14 s: 6 s after the last pose frame, past any bridge
    rig.frame(People{{1, up}}); // 16 s
    REQUIRE(rig.intents.size() == 1);
    REQUIRE(rig.intents.front().timestamp_s == Approx(16.0).margin(1e-9)); // not 14 s
  }

  SECTION("consecutive frames far apart still continue a recall hold")
  {
    for (double fps : {1.0, 0.5})
    {
      Rig rig({}, fps);
      rig.hold(8.0, People{{1, fig(kIdle)}});
      rig.hold(8.0, People{{1, fig(kRecall)}});
      INFO("fps " << fps);
      REQUIRE(rig.count(tc::IntentKind::Recall) == 1);
    }
  }
}

TEST_CASE("M1: below 3 frames per second a confirm or point is refused, and the log says so once",
          "[gesture][rules][lowfps][owner][audit]")
{
  std::ostringstream captured;
  const auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(captured);
  const auto logger = std::make_shared<spdlog::logger>("gesture_arm_test", sink);
  const auto previous = spdlog::default_logger();
  spdlog::set_default_logger(logger);

  Rig rig({}, 2.0);
  rig.hold(10.0, People{{1, fig(kIdle)}}, 1);
  rig.hold(20.0, People{{1, fig(kConfirm)}}, 1);
  const std::string log = captured.str();
  spdlog::set_default_logger(previous);

  REQUIRE(rig.count(tc::IntentKind::Confirm) == 0);
  const size_t first = log.find("frames per second");
  REQUIRE(first != std::string::npos);
  REQUIRE(log.find("frames per second", first + 1) == std::string::npos); // once, not on every frame
}

TEST_CASE("M2: a recall bridges bursts of frames: its gap follows the slow intervals, not the median",
          "[gesture][rules][audit]")
{
  // three frames 50 ms apart, then a wait of 0.4 s, over and over: 2 of every 3 intervals are
  // 0.05 s, so the median is 0.05 s, but the hold must be bridged across the wait
  const auto run = [](const tc::Keypoints& pose, std::optional<int> owner)
  {
    Rig rig({}, 30.0);
    for (int burst = 0; burst < 20; ++burst)
    {
      for (int k = 0; k < 3; ++k)
      {
        rig.at(0.5 * burst + 0.05 * k, People{{1, burst < 6 ? fig(kIdle) : pose}}, owner);
      }
    }
    return rig.intents;
  };

  const auto recalls = run(fig(kRecall), std::nullopt);
  REQUIRE(recalls.size() == 1);
  REQUIRE(recalls.front().kind == tc::IntentKind::Recall);
  REQUIRE(recalls.front().timestamp_s <= 3.0 + 1.5);

  // a confirm uses the median: it needs frames that are not this uneven (documented, not wanted)
  REQUIRE(run(fig(kConfirm), 1).empty());
}

// ═══════════════════════════════════════════════════════════════════════════
// The module
// ═══════════════════════════════════════════════════════════════════════════

TEST_CASE("The gesture_arm module reads keypoints and the owner from earlier modules", "[gesture][module]")
{
  tc::ModuleConfig config;
  config.name = "arms";
  config.type = "gesture_arm";
  auto module = tc::make_gesture_arm_module(config);
  REQUIRE(std::string(module->name()) == "gesture_arm");

  std::vector<tc::Intent> intents;
  for (int i = 0; i < 40; ++i)
  {
    tc::Frame frame;
    frame.seq = static_cast<uint64_t>(i);
    frame.timestamp_s = static_cast<double>(i) / 30.0;
    tc::PerceptionOutput out;
    out.keypoints.insert_or_assign(5, fig(kConfirm));
    out.owner_id = 5;
    out.owner_validity = tc::Validity::Fresh;
    module->update(frame, {}, out);
    intents.insert(intents.end(), out.intents.begin(), out.intents.end());
  }
  REQUIRE(intents.size() == 1);
  REQUIRE(intents.front().kind == tc::IntentKind::Confirm);
  REQUIRE(intents.front().track_id == 5);

  module->reset();
  // after a reset the clock may start over
  tc::Frame frame;
  frame.timestamp_s = 0.0;
  tc::PerceptionOutput out;
  out.keypoints.insert_or_assign(5, fig(kConfirm));
  out.owner_id = 5;
  module->update(frame, {}, out);
  REQUIRE(out.intents.empty());
}

TEST_CASE("gesture_arm takes its parameters from the config and refuses unusable ones",
          "[gesture][module][failure]")
{
  SECTION("no parameters: the defaults")
  {
    REQUIRE(std::string(build_module(gesture_config(""))->name()) == "gesture_arm");
  }

  SECTION("every parameter is read")
  {
    REQUIRE_NOTHROW(build_module(gesture_config("      params:\n"
                                                "        hold_s: 1.5\n"
                                                "        recall_hold_s: 0.5\n"
                                                "        confirm_timeout_s: 3\n"
                                                "        refractory_s: 0\n"
                                                "        min_keypoint_confidence: 0.5\n"
                                                "        require_owner: false\n"
                                                "        owner_fresh_grace_s: 0.2\n"
                                                "        recall_release_s: 0.4\n")));
  }

  SECTION("a parameter that is read changes what the module does")
  {
    // recall_hold_s 0.2 would fire from the 7th frame: checked through the machine in the rule tests;
    // here the config path is only shown to be accepted
    REQUIRE(build_module(gesture_config("      params:\n        recall_hold_s: 0.2\n")) != nullptr);
  }

  const auto refused = [](const std::string& params, const std::string& what)
  {
    INFO(params);
    REQUIRE_THROWS_WITH(build_module(gesture_config("      params:\n" + params)),
                        ContainsSubstring("arms") && ContainsSubstring(what));
  };

  SECTION("values out of range name the parameter")
  {
    refused("        hold_s: 0\n", "hold_s");
    refused("        hold_s: -1\n", "hold_s");
    refused("        recall_hold_s: 0\n", "recall_hold_s");
    refused("        recall_hold_s: 120\n", "recall_hold_s");
    refused("        confirm_timeout_s: 0\n", "confirm_timeout_s");
    refused("        refractory_s: -0.5\n", "refractory_s");
    refused("        min_keypoint_confidence: 1.5\n", "min_keypoint_confidence");
    refused("        min_keypoint_confidence: -0.1\n", "min_keypoint_confidence");
  }

  SECTION("a recall that must be held longer than the other gestures is refused")
  {
    refused("        hold_s: 0.5\n        recall_hold_s: 0.8\n", "recall_hold_s");
  }

  SECTION("values of the wrong type name the parameter")
  {
    refused("        hold_s: slow\n", "hold_s");
    refused("        require_owner: 1\n", "require_owner");
    refused("        require_owner: sometimes\n", "require_owner");
    refused("        recall_hold_s: [1, 2]\n", "recall_hold_s");
  }

  SECTION("a misspelt parameter is refused, not silently ignored")
  {
    refused("        recal_hold_s: 0.5\n", "recal_hold_s");
    refused("        max_gap_s: 1\n", "max_gap_s"); // internal constants are not parameters
  }

  SECTION("the checks live in validate() too")
  {
    gs::GestureParams p;
    REQUIRE_NOTHROW(gs::validate(p));
    p.hold_s = std::numeric_limits<double>::quiet_NaN();
    REQUIRE_THROWS_WITH(gs::validate(p), ContainsSubstring("hold_s"));
  }

  SECTION("the owner grace and the recall release are checked")
  {
    const auto grace = [](double value)
    {
      gs::GestureParams p;
      p.owner_fresh_grace_s = value;
      gs::validate(p);
    };
    REQUIRE_NOTHROW(grace(0.0));
    REQUIRE_NOTHROW(grace(0.5)); // was 0.99; at most half the 1 s hold since the H3 fix
    for (double bad :
         {-0.1, 1.0, 5.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    {
      INFO("owner_fresh_grace_s " << bad);
      REQUIRE_THROWS_WITH(grace(bad), ContainsSubstring("owner_fresh_grace_s"));
    }

    const auto release = [](double value)
    {
      gs::GestureParams p;
      p.recall_release_s = value;
      gs::validate(p);
    };
    REQUIRE_NOTHROW(release(0.0));
    REQUIRE_NOTHROW(release(2.0));
    for (double bad :
         {-0.1, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    {
      INFO("recall_release_s " << bad);
      REQUIRE_THROWS_WITH(release(bad), ContainsSubstring("recall_release_s"));
    }
  }
}

TEST_CASE("gesture_arm reads max_missing_frames and uses it at 5 frames per second",
          "[gesture][module][lowfps]")
{
  // idle for 5 frames, the recall pose for 2, `lost` frames with a wrist unseen, the pose again,
  // all at 5 fps through the module. When the first recall was issued, if it was.
  const auto recall_at = [](const std::string& params_yaml, int lost)
  {
    auto module = build_module(gesture_config(params_yaml));
    std::vector<tc::Intent> intents;
    int k = 0;
    const auto feed = [&](const tc::Keypoints& kp)
    {
      tc::Frame frame;
      frame.seq = static_cast<uint64_t>(k);
      frame.timestamp_s = static_cast<double>(k) / 5.0;
      tc::PerceptionOutput out;
      out.keypoints.insert_or_assign(5, kp);
      module->update(frame, {}, out);
      intents.insert(intents.end(), out.intents.begin(), out.intents.end());
      ++k;
    };
    const tc::Keypoints up = fig(kRecall);
    for (int i = 0; i < 5; ++i)
    {
      feed(fig(kIdle));
    }
    feed(up);
    feed(up);
    for (int i = 0; i < lost; ++i)
    {
      feed(with_confidence(up, {synthpose::LWrist}, 0.0f));
    }
    for (int i = 0; i < 20; ++i)
    {
      feed(up);
    }
    return intents.empty() ? std::optional<double>{} : std::optional<double>{intents.front().timestamp_s};
  };

  SECTION("the default is 4: four lost frames are bridged, five are not")
  {
    REQUIRE(recall_at("", 4) == Approx(2.2).margin(1e-9)); // the first frame after the loss
    const auto broken = recall_at("", 5);
    REQUIRE(broken.has_value());
    REQUIRE(*broken > 3.0);
  }

  SECTION("a value of 2 in the config bridges two lost frames and not three")
  {
    const std::string two = "      params:\n        max_missing_frames: 2\n";
    REQUIRE(recall_at(two, 2) == Approx(1.8).margin(1e-9));
    const auto broken = recall_at(two, 3);
    REQUIRE(broken.has_value());
    REQUIRE(*broken > 2.5);
  }

  SECTION("a value in the config is used")
  {
    const std::string zero = "      params:\n        max_missing_frames: 0\n";
    const std::string five = "      params:\n        max_missing_frames: 5\n";
    REQUIRE(recall_at(zero, 0) == Approx(1.8).margin(1e-9)); // consecutive frames are still one hold
    const auto broken = recall_at(zero, 1);
    REQUIRE(broken.has_value());
    REQUIRE(*broken > 2.2);
    REQUIRE(recall_at(five, 5) == Approx(2.4).margin(1e-9)); // the first frame after the 5 lost ones
  }
}

TEST_CASE("max_missing_frames is a whole number from 0 to 5", "[gesture][module][failure]")
{
  const auto refused = [](const std::string& value)
  {
    INFO("max_missing_frames: " << value);
    REQUIRE_THROWS_WITH(
        build_module(gesture_config("      params:\n        max_missing_frames: " + value + "\n")),
        ContainsSubstring("arms") && ContainsSubstring("max_missing_frames"));
  };
  for (const char* ok : {"0", "1", "2", "5", "3.0"})
  {
    REQUIRE_NOTHROW(
        build_module(gesture_config(std::string("      params:\n        max_missing_frames: ") + ok + "\n")));
  }
  for (const char* bad : {"6", "-1", "1.5", "100000000000", "slow", "true", "[1, 2]"})
  {
    refused(bad);
  }

  SECTION("the default is 4")
  {
    REQUIRE(gs::GestureParams{}.max_missing_frames == 4);
  }

  SECTION("validate() checks it too")
  {
    const auto check = [](int value)
    {
      gs::GestureParams p;
      p.max_missing_frames = value;
      gs::validate(p);
    };
    REQUIRE_NOTHROW(check(0));
    REQUIRE_NOTHROW(check(5));
    for (int bad : {-1, 6, 1000})
    {
      INFO("max_missing_frames " << bad);
      REQUIRE_THROWS_WITH(check(bad), ContainsSubstring("max_missing_frames"));
    }
  }
}

TEST_CASE("gesture_arm beside a controller is still refused", "[gesture][module][safety]")
{
  const auto c = tc::parse_config("pipeline:\n  input:\n    type: webcam\n"
                                  "  modules:\n    - type: pid_velocity\n      params:\n"
                                  "        desired_offset_m: [-3, 0, 0]\n        kp: [1, 1, 1]\n"
                                  "        max_speed_mps: 2.0\n"
                                  "  perception:\n    - type: gesture_arm\n      name: arms\n",
                                  "test");
  REQUIRE_THROWS_WITH(tc::Perception(c, true), ContainsSubstring("produces intents"));
  // Without a controller that check passes; the order check then refuses gestures that have
  // no keypoint source
  REQUIRE_THROWS_WITH(tc::Perception(c, false), ContainsSubstring("needs keypoints"));
}

// ═══════════════════════════════════════════════════════════════════════════
// Measurements on synthetic stick figures
//
// 30 fps, Gaussian jitter of 0.05 shoulder widths on every point, 5% of the points lost
// (low confidence) on any frame, random size, position and mirroring. Every number printed
// here comes from these tests; nothing is tuned to make them pass.
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

std::vector<tc::Intent> run_samples(const std::vector<synthpose::Sample>& samples,
                                    const gs::GestureParams& params, std::optional<int> owner, int id = 1)
{
  gs::GestureStateMachine machine(params);
  std::vector<tc::Intent> all;
  for (const auto& s : samples)
  {
    tc::PerceptionOutput out;
    out.keypoints.insert_or_assign(id, s.keypoints);
    out.owner_id = owner;
    out.owner_validity = owner ? tc::Validity::Fresh : tc::Validity::Unavailable;
    machine.update(s.t_s, out);
    all.insert(all.end(), out.intents.begin(), out.intents.end());
  }
  return all;
}

struct Stats
{
  std::vector<double> v;
  void add(double x) { v.push_back(x); }
  double percentile(double p) const
  {
    if (v.empty())
    {
      return std::numeric_limits<double>::quiet_NaN();
    }
    std::vector<double> s = v;
    std::sort(s.begin(), s.end());
    const size_t i = static_cast<size_t>(std::lround(p * static_cast<double>(s.size() - 1)));
    return s[i];
  }
  double mean() const
  {
    double sum = 0.0;
    for (double x : v)
    {
      sum += x;
    }
    return v.empty() ? std::numeric_limits<double>::quiet_NaN() : sum / static_cast<double>(v.size());
  }
};

std::string describe(const Stats& s)
{
  std::ostringstream o;
  o << std::fixed << std::setprecision(2) << "n=" << s.v.size() << " mean " << s.mean() << " s, median "
    << s.percentile(0.5) << " s, 95th " << s.percentile(0.95) << " s, max " << s.percentile(1.0) << " s";
  return o.str();
}

} // namespace

TEST_CASE("Two hundred recall performances with jitter and lost keypoints: none is missed",
          "[gesture][measure]")
{
  constexpr int kPerformances = 200;
  int missed = 0;
  int duplicates = 0;
  int other_intents = 0;
  Stats latency;
  for (int i = 0; i < kPerformances; ++i)
  {
    Rng rng(1000 + static_cast<uint64_t>(i));
    const Body body = synthpose::random_body(rng);
    const synthpose::Timeline tl = synthpose::performance_timeline(Activity::Recall, rng, 2.0, 0.5, 1.0);
    const auto samples = synthpose::render(tl, body, Noise{}, rng);
    // owner locked on this person: nothing but a recall may come out of a recall
    const auto intents = run_samples(samples, {}, 1);
    const double reached = 0.5 + synthpose::kTransitionS;

    int recalls = 0;
    for (const auto& intent : intents)
    {
      if (intent.kind == tc::IntentKind::Recall)
      {
        ++recalls;
        if (recalls == 1)
        {
          latency.add(intent.timestamp_s - reached);
        }
      }
      else
      {
        ++other_intents;
      }
    }
    missed += recalls == 0 ? 1 : 0;
    duplicates += recalls > 1 ? 1 : 0;
  }
  std::ostringstream report;
  report << "[measure] recall, " << kPerformances << " performances of 2 s: missed " << missed
         << ", performances with more than one recall " << duplicates << ", other intents " << other_intents
         << "; latency from the pose being reached: " << describe(latency);
  WARN(report.str());
  REQUIRE(missed == 0);
  REQUIRE(duplicates == 0);
  REQUIRE(other_intents == 0);
}

namespace
{

struct DistractorResult
{
  double minutes{0.0};
  std::map<std::string, double> minutes_by_activity;
  std::map<std::string, int> episodes_by_activity;
  std::map<std::string, std::map<std::string, int>> intents_by_activity; // activity -> kind -> count
  std::map<std::string, int> intents_by_kind;
};

DistractorResult run_distractors(int sessions, double seconds_each, const gs::GestureParams& params,
                                 double fps = 30.0)
{
  DistractorResult result;
  for (int i = 0; i < sessions; ++i)
  {
    Rng rng(5000 + static_cast<uint64_t>(i));
    const Body body = synthpose::random_body(rng);
    const synthpose::Timeline tl = synthpose::distractor_timeline(rng, seconds_each);
    const auto samples = synthpose::render(tl, body, Noise{}, rng, fps);
    // The owner is the person: the most permissive case, since confirm and point are then
    // limited only by the pose and by the confirm-first rule
    const auto intents = run_samples(samples, params, 1);
    result.minutes += tl.end_s() / 60.0;
    for (const auto& seg : tl.segments)
    {
      result.minutes_by_activity[synthpose::name(seg.perf.activity)] += seg.perf.duration_s / 60.0;
      ++result.episodes_by_activity[synthpose::name(seg.perf.activity)];
    }
    for (const auto& intent : intents)
    {
      const std::string activity =
          synthpose::name(tl.segments[synthpose::segment_at(tl, intent.timestamp_s)].perf.activity);
      ++result.intents_by_activity[activity][tc::to_string(intent.kind)];
      ++result.intents_by_kind[tc::to_string(intent.kind)];
    }
  }
  return result;
}

std::string describe(const DistractorResult& r)
{
  std::ostringstream o;
  o << std::fixed << std::setprecision(3) << "[measure] distractors, " << std::setprecision(1) << r.minutes
    << " min of simulated activity\n";
  for (const auto& [activity, minutes] : r.minutes_by_activity)
  {
    int total = 0;
    std::ostringstream kinds;
    const auto it = r.intents_by_activity.find(activity);
    if (it != r.intents_by_activity.end())
    {
      for (const auto& [kind, n] : it->second)
      {
        kinds << " " << kind << "=" << n;
        total += n;
      }
    }
    o << "  " << std::setw(14) << std::left << activity << std::right << std::setprecision(1) << std::setw(6)
      << minutes << " min, " << r.episodes_by_activity.at(activity) << " episodes  false triggers " << total
      << std::setprecision(3) << "  (" << (minutes > 0.0 ? static_cast<double>(total) / minutes : 0.0)
      << " per min)" << kinds.str() << "\n";
  }
  int total = 0;
  for (const auto& [kind, n] : r.intents_by_kind)
  {
    total += n;
  }
  o << "  overall: " << total << " false triggers, " << std::setprecision(3)
    << static_cast<double>(total) / r.minutes << " per min";
  for (const auto& [kind, n] : r.intents_by_kind)
  {
    o << "; " << kind << " " << n;
  }
  return o.str();
}

int total_intents(const DistractorResult& r)
{
  int total = 0;
  for (const auto& [kind, n] : r.intents_by_kind)
  {
    total += n;
  }
  return total;
}

} // namespace

TEST_CASE("Everyday movement never produces a point or a confirm", "[gesture][measure]")
{
  // 24 sessions of 60 s: 24 minutes
  const DistractorResult r = run_distractors(24, 60.0, {});
  WARN(describe(r));
  REQUIRE(r.minutes >= 20.0);
  REQUIRE(r.intents_by_kind.count("point_left") == 0);
  REQUIRE(r.intents_by_kind.count("point_right") == 0);
  REQUIRE(r.intents_by_kind.count("confirm") == 0);
}

TEST_CASE("Everyday movement other than stretching produces no false trigger", "[gesture][measure]")
{
  const DistractorResult r = run_distractors(24, 60.0, {});
  int without_stretch = 0;
  for (const auto& [activity, kinds] : r.intents_by_activity)
  {
    if (activity == "stretch")
    {
      continue;
    }
    for (const auto& [kind, n] : kinds)
    {
      without_stretch += n;
    }
  }
  INFO("false triggers outside stretching: " << without_stretch);
  REQUIRE(static_cast<double>(without_stretch) / r.minutes <= 0.1);
}

TEST_CASE("False triggers over all everyday movement stay at or below 0.1 per minute",
          "[gesture][measure][!mayfail]")
{
  // The requirement. It is allowed to fail here because overhead stretching can hold both
  // arms in the recall pose for longer than the recall hold time; see the next test and the
  // milestone report. Do not make this pass by changing the data.
  const DistractorResult r = run_distractors(24, 60.0, {});
  REQUIRE(static_cast<double>(total_intents(r)) / r.minutes <= 0.1);
}

namespace
{

struct GestureCase
{
  Activity activity;
  const char* label;
  tc::IntentKind kind;
};

const GestureCase kGestureCases[] = {{Activity::Recall, "recall", tc::IntentKind::Recall},
                                     {Activity::Confirm, "confirm", tc::IntentKind::Confirm},
                                     {Activity::PointLeft, "point left", tc::IntentKind::PointLeft},
                                     {Activity::PointRight, "point right", tc::IntentKind::PointRight}};

bool is_point(tc::IntentKind kind)
{
  return kind == tc::IntentKind::PointLeft || kind == tc::IntentKind::PointRight;
}

// One performance of a gesture held for `hold_s`, after an owner's confirm held for
// `confirm_hold_s` when the gesture is a point. Returns the latency from the pose being
// reached to the intent, or nothing if it was missed.
std::optional<double> perform(const GestureCase& c, uint64_t seed, double hold_s, double confirm_hold_s,
                              const gs::GestureParams& params = {}, double fps = 30.0)
{
  Rng rng(seed);
  const Body body = synthpose::random_body(rng);
  synthpose::Timeline tl;
  tl.add(synthpose::make_performance(Activity::Idle, rng, 0.5));
  if (is_point(c.kind))
  {
    tl.add(synthpose::make_performance(Activity::Confirm, rng, confirm_hold_s));
  }
  const double reached = tl.end_s() + synthpose::kTransitionS;
  tl.add(synthpose::make_performance(c.activity, rng, hold_s));
  tl.add(synthpose::make_performance(Activity::Idle, rng, 1.0));
  const auto samples = synthpose::render(tl, body, Noise{}, rng, fps);
  const auto intents = run_samples(samples, params, 1);
  const auto it = std::find_if(intents.begin(), intents.end(),
                               [&c](const tc::Intent& intent) { return intent.kind == c.kind; });
  if (it == intents.end())
  {
    return std::nullopt;
  }
  return it->timestamp_s - reached;
}

} // namespace

TEST_CASE("The latency of each gesture from the pose being reached to its intent", "[gesture][measure]")
{
  constexpr int kPerformances = 100;
  for (const GestureCase& c : kGestureCases)
  {
    Stats latency;
    int missed = 0;
    for (int i = 0; i < kPerformances; ++i)
    {
      // 4 s holds; a point follows an owner's confirm held for 2.5 s
      const auto l = perform(c, 9000 + static_cast<uint64_t>(i), 4.0, 2.5);
      if (l)
      {
        latency.add(*l);
      }
      else
      {
        ++missed;
      }
    }
    std::ostringstream report;
    report << "[measure] latency " << c.label << (is_point(c.kind) ? " (after a confirm)" : "") << ": missed "
           << missed << " of " << kPerformances << "; " << describe(latency);
    WARN(report.str());
    if (c.kind == tc::IntentKind::Recall)
    {
      REQUIRE(missed == 0);
    }
    else
    {
      // A guard against regressions, not a requirement: see the hold-length test for why
      // confirm and point miss more often than recall
      REQUIRE(missed <= 5);
    }
  }
}

TEST_CASE("How often each gesture is recognised, by how long the person holds it", "[gesture][measure]")
{
  // Recall needs 4 keypoints seen on every frame, confirm and point need 6, and 5% of the
  // keypoints are lost on any frame. A pose that has to be held for a full second therefore
  // breaks more often than one held for 0.7 s. This test shows how much, so that the
  // hold lengths in the gesture vocabulary can be chosen with the numbers in view.
  constexpr int kPerformances = 200;
  for (const GestureCase& c : kGestureCases)
  {
    std::ostringstream report;
    report << "[measure] recognised " << c.label << ", held for:";
    for (double hold_s : {1.2, 1.6, 2.0, 2.5, 4.0})
    {
      int recognised = 0;
      for (int i = 0; i < kPerformances; ++i)
      {
        // the confirm before a point is held for 4 s so that only the point is in question
        recognised += perform(c, 31000 + static_cast<uint64_t>(i), hold_s, 4.0).has_value() ? 1 : 0;
      }
      report << std::fixed << std::setprecision(1) << "  " << hold_s << " s "
             << 100.0 * static_cast<double>(recognised) / kPerformances << "%";
      REQUIRE(recognised > 0);
    }
    WARN(report.str());
  }
}

TEST_CASE("Stretching: a pass through the T pose is too short to confirm", "[gesture][measure]")
{
  // The arms swing through the T position (level, straight) on the way up and again on the
  // way down. At the slowest natural stretch in the generator (1.6 s from down to overhead) the
  // arms are within 25 degrees of level for about 0.4 s: well short of the 1 s confirm hold.
  // The longest dwell is measured here rather than assumed.
  double longest_in_t = 0.0;
  for (int i = 0; i < 200; ++i)
  {
    Rng rng(20000 + static_cast<uint64_t>(i));
    Body body = synthpose::random_body(rng);
    const synthpose::Performance perf = synthpose::make_performance(Activity::Stretch, rng, 0.0);
    double run = 0.0;
    for (double t = 0.0; t < perf.duration_s; t += 1.0 / 300.0)
    {
      const auto kp = synthpose::figure(body, perf.at(t));
      if (gs::classify_pose(kp) == gs::Pose::Confirm)
      {
        run += 1.0 / 300.0;
        longest_in_t = std::max(longest_in_t, run);
      }
      else
      {
        run = 0.0;
      }
    }
  }
  std::ostringstream report;
  report << std::fixed << std::setprecision(2) << "[measure] stretching: longest time in the T pose on one "
         << "pass, clean figure: " << longest_in_t << " s (confirm hold 1.0 s)";
  WARN(report.str());
  REQUIRE(longest_in_t < 0.6);
}

TEST_CASE("Stretching overhead: how long the arms stay in the recall pose", "[gesture][measure]")
{
  // The recall pose is "both hands above the head". A stretch ends in exactly that. What
  // separates the two is time alone: the dwell in the recall pose on a stretch is measured
  // here, on clean figures, and compared with the 0.7 s recall hold.
  Stats dwell;
  int at_least_hold = 0;
  constexpr int kStretches = 200;
  for (int i = 0; i < kStretches; ++i)
  {
    Rng rng(20000 + static_cast<uint64_t>(i));
    Body body = synthpose::random_body(rng);
    const synthpose::Performance perf = synthpose::make_performance(Activity::Stretch, rng, 0.0);
    double run = 0.0;
    double longest = 0.0;
    for (double t = 0.0; t < perf.duration_s; t += 1.0 / 300.0)
    {
      const auto kp = synthpose::figure(body, perf.at(t));
      if (gs::classify_pose(kp) == gs::Pose::Recall)
      {
        run += 1.0 / 300.0;
        longest = std::max(longest, run);
      }
      else
      {
        run = 0.0;
      }
    }
    dwell.add(longest);
    at_least_hold += longest >= 0.7 ? 1 : 0;
  }
  std::ostringstream report;
  report << "[measure] stretching: time with both hands in the recall pose per stretch (clean): "
         << describe(dwell) << "; stretches at or above the 0.7 s recall hold: " << at_least_hold << " of "
         << kStretches;
  WARN(report.str());
  // A characterisation, not a requirement: it records that a stretch CAN hold the recall pose
  // long enough to fire it. If this ever reads 0 the classifier changed and the report is stale.
  REQUIRE(dwell.percentile(1.0) > 0.0);
}

// ═══════════════════════════════════════════════════════════════════════════
// The same measurements at 5 frames per second (B9.0)
//
// Same figures, noise (jitter 0.05 sw, 5% of the points lost on any frame, random size,
// position and mirroring) and seeds as above; only the frame rate differs. Every number
// printed here comes from these tests.
// ═══════════════════════════════════════════════════════════════════════════

namespace
{

struct RecallMeasure
{
  int missed{0};
  int duplicates{0};
  int other_intents{0};
  Stats latency;
};

// The 200 performances of the recall test above (same seeds), at `fps`
RecallMeasure measure_recall(double fps, const gs::GestureParams& params = {})
{
  RecallMeasure m;
  for (int i = 0; i < 200; ++i)
  {
    Rng rng(1000 + static_cast<uint64_t>(i));
    const Body body = synthpose::random_body(rng);
    const synthpose::Timeline tl = synthpose::performance_timeline(Activity::Recall, rng, 2.0, 0.5, 1.0);
    const auto samples = synthpose::render(tl, body, Noise{}, rng, fps);
    const auto intents = run_samples(samples, params, 1);
    const double reached = 0.5 + synthpose::kTransitionS;
    int recalls = 0;
    for (const auto& intent : intents)
    {
      if (intent.kind == tc::IntentKind::Recall)
      {
        ++recalls;
        if (recalls == 1)
        {
          m.latency.add(intent.timestamp_s - reached);
        }
      }
      else
      {
        ++m.other_intents;
      }
    }
    m.missed += recalls == 0 ? 1 : 0;
    m.duplicates += recalls > 1 ? 1 : 0;
  }
  return m;
}

std::string describe(const char* what, const RecallMeasure& m)
{
  std::ostringstream o;
  o << what << ": missed " << m.missed << " of 200, performances with more than one recall " << m.duplicates
    << ", other intents " << m.other_intents
    << "; latency from the pose being reached: " << describe(m.latency);
  return o.str();
}

} // namespace

TEST_CASE("At 5 frames per second: two hundred recall performances held for 2 s",
          "[gesture][measure][lowfps]")
{
  const RecallMeasure slow = measure_recall(5.0);
  const RecallMeasure fast = measure_recall(30.0);
  WARN("[measure] recall at 5 fps, " + describe("200 performances of 2 s", slow));
  WARN("[measure] recall at 30 fps (the same seeds), " + describe("200 performances of 2 s", fast));
  // The design's target is none missed, and none was measured with max_missing_frames 4 (6 of 200
  // with 2: see the sweep below). The bounds leave a margin and catch a regression; they are not
  // counts to hit. Latency measured: median 0.75 s, 95th 1.15 s.
  REQUIRE(slow.missed <= 4);
  REQUIRE(slow.duplicates == 0);
  REQUIRE(slow.other_intents == 0);
  REQUIRE(slow.latency.percentile(0.5) <= 1.0);
  REQUIRE(slow.latency.percentile(0.95) <= 1.6);
  // and 30 fps is what it was
  REQUIRE(fast.missed == 0);
  REQUIRE(fast.duplicates == 0);
  REQUIRE(fast.other_intents == 0);
}

TEST_CASE("At 5 frames per second: how often each gesture is recognised, by how long it is held",
          "[gesture][measure][lowfps]")
{
  constexpr int kPerformances = 200;
  for (const GestureCase& c : kGestureCases)
  {
    std::ostringstream report;
    report << "[measure] recognised " << c.label << ", 5 fps (30 fps in brackets), held for:";
    for (double hold_s : {1.2, 1.6, 2.0, 2.5, 4.0})
    {
      int slow = 0;
      int fast = 0;
      for (int i = 0; i < kPerformances; ++i)
      {
        // the same seeds as the 30 fps test above; the confirm before a point is held for 4 s
        slow += perform(c, 31000 + static_cast<uint64_t>(i), hold_s, 4.0, {}, 5.0).has_value() ? 1 : 0;
        fast += perform(c, 31000 + static_cast<uint64_t>(i), hold_s, 4.0, {}, 30.0).has_value() ? 1 : 0;
      }
      report << std::fixed << std::setprecision(1) << "  " << hold_s << " s "
             << 100.0 * static_cast<double>(slow) / kPerformances << "% ("
             << 100.0 * static_cast<double>(fast) / kPerformances << "%)";
      REQUIRE(slow > 0);
      // Measured at 5 fps: 88.5% to 100% from a 1.6 s hold, 99% to 100% from 2.0 s; at 30 fps
      // 97% to 100% from 2.0 s. The bounds leave a margin.
      if (hold_s >= 1.6)
      {
        REQUIRE(slow >= kPerformances * 75 / 100);
      }
      if (hold_s >= 2.0)
      {
        REQUIRE(slow >= kPerformances * 93 / 100);
        REQUIRE(fast >= kPerformances * 93 / 100);
      }
    }
    WARN(report.str());
  }
}

namespace
{

int stretch_triggers(const DistractorResult& r)
{
  int total = 0;
  const auto it = r.intents_by_activity.find("stretch");
  if (it != r.intents_by_activity.end())
  {
    for (const auto& [kind, n] : it->second)
    {
      total += n;
    }
  }
  return total;
}

int triggers_outside_stretching(const DistractorResult& r)
{
  int total = 0;
  for (const auto& [activity, kinds] : r.intents_by_activity)
  {
    if (activity != "stretch")
    {
      for (const auto& [kind, n] : kinds)
      {
        total += n;
      }
    }
  }
  return total;
}

} // namespace

TEST_CASE("At 5 frames per second: recalls missed and false recalls on stretching, by max_missing_frames",
          "[gesture][measure][lowfps]")
{
  std::ostringstream report;
  report << "[measure] 5 fps by max_missing_frames: recalls missed of 200 performances of 2 s | stretches "
         << "(of the 32 in 25 min of everyday movement) that gave a false recall:";
  std::map<int, int> missed_by;
  for (int allowed = 0; allowed <= 5; ++allowed)
  {
    gs::GestureParams p;
    p.max_missing_frames = allowed;
    const RecallMeasure m = measure_recall(5.0, p);
    const DistractorResult r = run_distractors(24, 60.0, p, 5.0);
    missed_by[allowed] = m.missed;
    report << "\n  " << allowed << ": missed " << std::setw(3) << m.missed << " | stretches " << std::setw(2)
           << stretch_triggers(r) << " of " << r.episodes_by_activity.at("stretch")
           << "; other false triggers " << triggers_outside_stretching(r) << "; median latency " << std::fixed
           << std::setprecision(2) << m.latency.percentile(0.5) << " s" << std::defaultfloat;
  }
  WARN(report.str());
  // A wider allowance never misses more recalls than a narrower one
  REQUIRE(missed_by[2] <= missed_by[0]);
  REQUIRE(missed_by[4] <= missed_by[2]);
  REQUIRE(missed_by[5] <= missed_by[4] + 2);
  // the default (4) misses none that were measured; 0 misses a large share
  REQUIRE(missed_by[4] <= 4);
  REQUIRE(missed_by[0] >= 20);
}

TEST_CASE("At 10, 15, 20 and 25 frames per second, next to 5 and 30: the same measurements",
          "[gesture][measure][lowfps]")
{
  // Covers both sides of the frame-rate-aware rule (it is off at 30 fps and faster, on from 20)
  constexpr int kPerformances = 200;
  std::ostringstream report;
  report << "[measure] by frame rate: recall missed of 200 (2 s holds), median latency | recognised at a "
         << "2.0 s hold (recall, confirm, point left, point right) | stretches with a false recall of 32, "
         << "other false triggers in 25 min:";
  std::map<int, RecallMeasure> recall_by;
  std::map<int, int> other_triggers_by;
  for (int fps : {5, 10, 15, 20, 25, 30})
  {
    const double rate = static_cast<double>(fps);
    const RecallMeasure m = measure_recall(rate);
    recall_by[fps] = m;
    const DistractorResult r = run_distractors(24, 60.0, {}, rate);
    other_triggers_by[fps] = triggers_outside_stretching(r);
    report << "\n  " << std::setw(2) << fps << " fps: missed " << std::setw(3) << m.missed << ", latency "
           << std::fixed << std::setprecision(2) << m.latency.percentile(0.5) << " s | recognised";
    for (const GestureCase& c : kGestureCases)
    {
      int recognised = 0;
      for (int i = 0; i < kPerformances; ++i)
      {
        recognised += perform(c, 31000 + static_cast<uint64_t>(i), 2.0, 4.0, {}, rate).has_value() ? 1 : 0;
      }
      report << " " << std::setprecision(1) << 100.0 * static_cast<double>(recognised) / kPerformances << "%";
      // measured 97% to 100% at every rate from a 2.0 s hold
      INFO(fps << " fps, " << c.label);
      REQUIRE(recognised >= kPerformances * 90 / 100);
    }
    report << " | stretches " << stretch_triggers(r) << " of " << r.episodes_by_activity.at("stretch")
           << ", other false triggers " << triggers_outside_stretching(r) << std::defaultfloat;
  }
  WARN(report.str());
  for (int fps : {5, 10, 15, 20, 25, 30})
  {
    INFO(fps << " fps");
    REQUIRE(recall_by[fps].missed <= 4); // measured 0 at every rate
    REQUIRE(recall_by[fps].duplicates == 0);
    REQUIRE(recall_by[fps].other_intents == 0);
    REQUIRE(other_triggers_by[fps] == 0);
  }
  REQUIRE(recall_by[30].missed == 0); // exactly as it was
}

TEST_CASE("At 5 frames per second everyday movement never produces a point or a confirm",
          "[gesture][measure][lowfps]")
{
  const DistractorResult r = run_distractors(24, 60.0, {}, 5.0);
  const DistractorResult r30 = run_distractors(24, 60.0, {}, 30.0);
  WARN(describe(r));
  std::ostringstream stretch;
  stretch << "[measure] stretching, false recalls per stretch: 5 fps " << stretch_triggers(r) << " of "
          << r.episodes_by_activity.at("stretch") << " stretches; 30 fps " << stretch_triggers(r30) << " of "
          << r30.episodes_by_activity.at("stretch") << " stretches";
  WARN(stretch.str());
  REQUIRE(r.minutes >= 20.0);
  REQUIRE(r.intents_by_kind.count("point_left") == 0);
  REQUIRE(r.intents_by_kind.count("point_right") == 0);
  REQUIRE(r.intents_by_kind.count("confirm") == 0);
}

TEST_CASE("At 5 frames per second everyday movement other than stretching produces no false trigger",
          "[gesture][measure][lowfps]")
{
  const DistractorResult r = run_distractors(24, 60.0, {}, 5.0);
  const int without_stretch = triggers_outside_stretching(r);
  INFO("false triggers outside stretching at 5 fps: " << without_stretch);
  REQUIRE(static_cast<double>(without_stretch) / r.minutes <= 0.1);
}

TEST_CASE("At 5 frames per second false triggers over all everyday movement stay at or below 0.1 per minute",
          "[gesture][measure][lowfps][!mayfail]")
{
  // The requirement, with the same exception as at 30 fps: stretching overhead is, geometrically,
  // a recall, and the hold time is what separates them. Reported, not tuned.
  const DistractorResult r = run_distractors(24, 60.0, {}, 5.0);
  REQUIRE(static_cast<double>(total_intents(r)) / r.minutes <= 0.1);
}

namespace
{

// A recall at 5 fps whose frame timestamps are off by up to +-`jitter_s` (a webcam read is
// not on a metronome): idle 5 frames, the pose for 2, `lost` frames with a wrist unseen, the
// pose for 12. True when the hold bridged the loss, i.e. the recall was issued within one frame
// of the end of the loss rather than 0.8 s after the pose came back.
bool bridged_with_jittered_stamps(uint64_t seed, double jitter_s, int lost)
{
  Rng rng(seed);
  gs::GestureStateMachine machine;
  const tc::Keypoints up = fig(kRecall);
  const tc::Keypoints unseen = with_confidence(up, {synthpose::LWrist}, 0.0f);
  std::vector<double> stamps;
  std::optional<double> issued;
  const int frames = 5 + 2 + lost + 12;
  for (int k = 0; k < frames; ++k)
  {
    // a separate statement for each random number: the order of evaluation of arguments
    // differs between compilers
    const double offset = rng.uniform(-jitter_s, jitter_s);
    const double t = 0.2 * static_cast<double>(k) + offset;
    stamps.push_back(t);
    const tc::Keypoints& kp = k < 5 ? fig(kIdle) : (k < 7 || k >= 7 + lost) ? up : unseen;
    tc::PerceptionOutput out;
    out.keypoints.insert_or_assign(1, kp);
    machine.update(t, out);
    if (!issued && !out.intents.empty())
    {
      issued = t;
    }
  }
  // bridged: issued by the first frame at least 0.7 s into the hold that began at frame 5, which
  // is no later than the frame after the loss (7 + lost) or the one after it
  return issued && *issued <= stamps[static_cast<size_t>(7 + lost + 1)] + 1e-9;
}

} // namespace

TEST_CASE("At 5 frames per second with uneven frame times, how many lost frames are bridged",
          "[gesture][measure][lowfps]")
{
  // The gap is (max_missing_frames + 1.5) x the median interval, so that N lost frames, which
  // take N + 1 intervals, are bridged with half an interval to spare when the frame times are
  // not even. This measures how often each number of lost frames is bridged.
  constexpr int kRuns = 200;
  std::ostringstream report;
  report << "[measure] runs of 200 in which N lost frames in a row were bridged at 5 fps, frame times "
         << "off by up to +-X ms (default max_missing_frames 4):";
  std::map<std::pair<int, int>, int> bridged; // (jitter in ms, lost) -> runs bridged
  for (int jitter_ms : {0, 10, 20, 30, 40})
  {
    report << "\n  +-" << std::setw(2) << jitter_ms << " ms:";
    for (int lost : {1, 2, 3, 4, 5})
    {
      int count = 0;
      for (int i = 0; i < kRuns; ++i)
      {
        count += bridged_with_jittered_stamps(77000 + static_cast<uint64_t>(i),
                                              static_cast<double>(jitter_ms) / 1000.0, lost)
                     ? 1
                     : 0;
      }
      bridged[{jitter_ms, lost}] = count;
      report << "  " << lost << " lost: " << std::setw(3) << count;
    }
  }
  WARN(report.str());
  // Without jitter exactly the rule: four lost frames are bridged and five are not
  for (int lost : {1, 2, 3, 4})
  {
    REQUIRE(bridged[{0, lost}] == kRuns);
  }
  REQUIRE(bridged[{0, 5}] == 0);
  // With uneven frame times (measured: one to four lost frames bridged in every run up to +-40 ms):
  // bounds with a margin
  for (int jitter_ms : {10, 20, 30, 40})
  {
    INFO("+-" << jitter_ms << " ms");
    for (int lost : {1, 2, 3})
    {
      REQUIRE(bridged[{jitter_ms, lost}] >= kRuns * 95 / 100);
    }
    REQUIRE(bridged[{jitter_ms, 4}] >= kRuns * 95 / 100);
  }
  // A recall's gap follows the 75th percentile of the intervals (it errs toward firing), so with
  // uneven frame times a fifth lost frame is bridged in some runs: none up to +-10 ms, 61 of 200
  // at +-20 ms, 169 at +-40 ms. Bounded by the 1.5 s cap: never six.
  for (int jitter_ms : {0, 10})
  {
    REQUIRE(bridged[{jitter_ms, 5}] == 0);
  }
}

TEST_CASE("Arms down: what tolerating judged frames out of the pose and a minimum pose share cost",
          "[gesture][measure][lowfps][audit]")
{
  // Confirm and point recognised (of 200 performances each, held 1.6 s and 2.0 s, confirm held 4 s
  // before a point), with 0, 1 or 2 judged frames out of the pose in a row tolerated and with the
  // pose required on 0 or 80% of the judged frames. 30 fps first, then 5 fps. The synthetic figures
  // never leave the pose for a frame while it is held (hysteresis and the 0.05 sw jitter see to
  // that), so the settings cost nothing here: the default (1 and 80%) is a hedge for real keypoints,
  // not a tuned value.
  constexpr int kPerformances = 200;
  std::map<std::string, int> recognised; // "fps/misses/share/gesture/hold" -> count
  std::ostringstream report;
  report << "[measure] confirm and point recognised, % of 200 (confirm | point left), held 1.6 s and 2.0 s:";
  for (double fps : {30.0, 5.0})
  {
    for (int misses : {0, 1, 2})
    {
      for (double share : {0.0, 0.8})
      {
        gs::GestureParams p;
        p.max_not_in_pose_frames = misses;
        p.min_pose_share = share;
        report << "\n  " << std::fixed << std::setprecision(0) << fps << " fps, tolerate " << misses
               << ", share " << std::setprecision(1) << share << ":";
        for (double hold_s : {1.6, 2.0})
        {
          for (size_t g : {size_t{1}, size_t{2}}) // confirm, point left
          {
            int n = 0;
            for (int i = 0; i < kPerformances; ++i)
            {
              n +=
                  perform(kGestureCases[g], 31000 + static_cast<uint64_t>(i), hold_s, 4.0, p, fps).has_value()
                      ? 1
                      : 0;
            }
            report << "  " << std::setprecision(1) << 100.0 * static_cast<double>(n) / kPerformances;
          }
        }
        report << "  | false triggers in 25 min: ";
        const DistractorResult r = run_distractors(24, 60.0, p, fps);
        report << (r.intents_by_kind.count("confirm") ? r.intents_by_kind.at("confirm") : 0) << " confirm, "
               << (r.intents_by_kind.count("point_left") ? r.intents_by_kind.at("point_left") : 0) +
                      (r.intents_by_kind.count("point_right") ? r.intents_by_kind.at("point_right") : 0)
               << " point";
      }
    }
  }
  WARN(report.str());
  // The default row (tolerate 1, share 0.8) recognises what strictness does: measured 91 to 97%
  // at 5 fps and 94 to 97% at 30 fps from a 1.6 s hold, bounds with a margin
  for (double fps : {30.0, 5.0})
  {
    gs::GestureParams defaults;
    int n = 0;
    for (int i = 0; i < kPerformances; ++i)
    {
      n += perform(kGestureCases[1], 31000 + static_cast<uint64_t>(i), 2.0, 4.0, defaults, fps).has_value()
               ? 1
               : 0;
    }
    INFO("fps " << fps);
    REQUIRE(n >= kPerformances * 88 / 100);
  }
}

// Hidden (run it by name or with "[explore]"): what the two things that could separate a
// stretch from a recall would cost, on the same synthetic data. It asserts nothing; the
// numbers are in the milestone report as exploration, not as a tuned result: the generator
// was not changed to produce them, but the same data is used to judge the change.
TEST_CASE("Exploration: stretching against recall hold time and required wrist height", "[.][explore]")
{
  std::ostringstream report;
  report << "[explore] recall hold (s) x wrist height above the shoulders (shoulder widths):\n";
  for (double rise : {0.5, 1.0, 1.3})
  {
    for (double hold : {0.7, 1.0, 1.3, 1.6})
    {
      gs::GestureParams params;
      params.recall_hold_s = hold;
      params.hold_s = std::max(1.0, hold);
      params.pose.recall_wrist_rise = rise;
      int missed = 0;
      for (int i = 0; i < 200; ++i)
      {
        missed +=
            perform(kGestureCases[0], 1000 + static_cast<uint64_t>(i), 2.0, 0.0, params).has_value() ? 0 : 1;
      }
      const DistractorResult r = run_distractors(24, 60.0, params);
      const auto stretch = r.intents_by_activity.find("stretch");
      int stretch_triggers = 0;
      if (stretch != r.intents_by_activity.end())
      {
        for (const auto& [kind, n] : stretch->second)
        {
          stretch_triggers += n;
        }
      }
      report << "  rise " << rise << " hold " << hold << ": missed recalls " << missed
             << " of 200, stretch triggers " << stretch_triggers << " of "
             << r.episodes_by_activity.at("stretch") << " stretches, overall " << std::fixed
             << std::setprecision(3) << static_cast<double>(total_intents(r)) / r.minutes << " per min"
             << std::defaultfloat << "\n";
    }
  }
  WARN(report.str());
  SUCCEED();
}
