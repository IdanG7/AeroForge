// Writes synthetic logs for the headless teaching tests (B9.6): the keypoints of stick figures
// as a perception log (the format `keypoint_replay` reads), a blank video of the same number of
// frames at 30 per second (the app needs frames to step through, the log supplies the people),
// and, for the scoring run, the windows in which each gesture is made.
//
// Usage:
//   tc_make_taught_log teach <pose> <log.jsonl> <video.avi>
//       One person, the owner, who follows the teaching schedule of the app (a lead of 2 s,
//       then for each of 5 demonstrations 3 s to get ready, 2 s of capture, 2 s of rest) and
//       holds <pose> through every capture. 40 s, 1200 frames.
//   tc_make_taught_log score <log.jsonl> <video.avi> <truth.jsonl>
//       The owner confirms and then makes `wing_up_left` and `fore_cross` three times each,
//       raises both arms for recall twice, and does everyday things; a bystander makes the same
//       confirm and `wing_up_left` while the owner stands still. The truth file has a window for
//       every confirm, recall and taught pose of the owner and none for the bystander.
//   tc_make_taught_log poses
//       Prints the names <pose> may have.
//
// Everything comes from seeded generators used through their raw output (tests/support/
// synthetic_pose.hpp), so a name gives the same file on every platform. Poses that teach well on
// this noise: wing_up_left and fore_cross. Poses the teaching refuses: y_pose, cactus (they
// overlap recall), arms_at_rest.

#include "../support/synthetic_pose.hpp"
#include "../support/synthetic_taught.hpp"
#include "tiercel/evaluation.hpp"
#include "tiercel/perception.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <string>
#include <vector>

namespace
{

using synthpose::Activity;
using synthpose::Body;
using synthpose::Noise;
using synthpose::Performance;
using synthpose::Posture;
using synthpose::Rng;
using synthpose::Timeline;

constexpr double kFps = 30.0;
constexpr int kOwnerId = 1;
constexpr int kBystanderId = 2;

struct NamedPose
{
  std::string name;
  Posture posture;
};

std::vector<NamedPose> all_poses()
{
  std::vector<NamedPose> poses;
  for (const auto& p : synthtaught::test_poses())
  {
    poses.push_back({p.name, p.posture});
  }
  for (const auto& p : synthtaught::must_refuse_poses())
  {
    poses.push_back({p.name, p.posture});
  }
  poses.push_back({"shallow_v", synthtaught::shallow_v()});
  return poses;
}

uint64_t seed_of(const std::string& text, uint64_t salt)
{
  uint64_t h = 1469598103934665603ULL ^ salt; // FNV-1a
  for (const char c : text)
  {
    h ^= static_cast<unsigned char>(c);
    h *= 1099511628211ULL;
  }
  return h;
}

// One person at rest, with a pose in place of the usual hanging arms: the figure sways a degree
// or two as a person does
Performance holding(const Posture& pose, double duration_s, Rng& rng)
{
  Performance p = synthpose::make_performance(Activity::Idle, rng, duration_s);
  p.base = pose;
  return p;
}

// A pose never repeats exactly: every angle moves by up to `degrees` from one demonstration to
// the next. The draws are made one statement at a time.
Posture varied(const Posture& pose, double degrees, Rng& rng)
{
  Posture p = pose;
  p.left.upper_deg += rng.uniform(-degrees, degrees);
  p.left.fore_deg += rng.uniform(-degrees, degrees);
  p.right.upper_deg += rng.uniform(-degrees, degrees);
  p.right.fore_deg += rng.uniform(-degrees, degrees);
  return p;
}

Body standard_body(Rng& rng)
{
  Body b = synthpose::random_body(rng);
  b.upper_len = 0.8; // the proportions of the canonical figure: random limb lengths move the reach
  b.fore_len = 0.7;
  return b;
}

// A person's frames, 30 per second
struct Person
{
  int id{0};
  std::vector<synthpose::Sample> samples;
};

size_t frames_of(const std::vector<Person>& people)
{
  size_t frames = people.front().samples.size();
  for (const Person& p : people)
  {
    frames = std::min(frames, p.samples.size());
  }
  return frames;
}

bool write_log(const std::string& path, const std::vector<Person>& people, int owner_id)
{
  const size_t frames = frames_of(people);
  std::ofstream out(path, std::ios::out | std::ios::trunc | std::ios::binary);
  if (!out)
  {
    std::fprintf(stderr, "cannot open %s for writing\n", path.c_str());
    return false;
  }
  for (size_t i = 0; i < frames; ++i)
  {
    tc::PerceptionOutput frame;
    for (const Person& p : people)
    {
      frame.keypoints.insert_or_assign(p.id, p.samples[i].keypoints);
    }
    frame.owner_id = owner_id;
    frame.owner_validity = tc::Validity::Fresh;
    out << tc::perception_json_line(i, frame) << "\n";
  }
  return static_cast<bool>(out);
}

bool write_video(const std::string& path, size_t frames)
{
  cv::VideoWriter writer(path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), kFps, cv::Size(160, 120));
  if (!writer.isOpened())
  {
    std::fprintf(stderr, "cannot open %s for writing\n", path.c_str());
    return false;
  }
  const cv::Mat blank = cv::Mat::zeros(120, 160, CV_8UC3);
  for (size_t i = 0; i < frames; ++i)
  {
    writer.write(blank);
  }
  return true;
}

// ── teach ─────────────────────────────────────────────────────────────────

int make_teach(const std::string& pose_name, const std::string& log_path, const std::string& video_path)
{
  const auto poses = all_poses();
  const auto found =
      std::find_if(poses.begin(), poses.end(), [&](const NamedPose& p) { return p.name == pose_name; });
  if (found == poses.end())
  {
    std::fprintf(stderr, "unknown pose '%s'; run with 'poses' to list them\n", pose_name.c_str());
    return 2;
  }

  Rng rng(seed_of(pose_name, 1));
  const Body body = standard_body(rng);

  // Seconds after the first frame: the lead is 0 to 2 and the first demonstration's preparation
  // 2 to 5, so the person is already in the pose when its capture begins at 5. The pose is held
  // through the capture and half a second of the rest, then dropped; the next preparation starts
  // 4.5 s... 3 s after the end of the pose: capture k is [5 + 7k, 7 + 7k).
  Timeline tl;
  tl.add(synthpose::make_performance(Activity::Idle, rng, 3.5));
  for (int k = 0; k < 5; ++k)
  {
    const Posture shown = varied(found->posture, 2.0, rng);
    tl.add(holding(shown, 4.0, rng));
    if (k < 4)
    {
      tl.add(synthpose::make_performance(Activity::Idle, rng, 3.0));
    }
  }
  tl.add(synthpose::make_performance(Activity::Idle, rng, 40.0 - tl.end_s()));

  Person owner;
  owner.id = kOwnerId;
  owner.samples = synthpose::render(tl, body, Noise{}, rng, kFps);
  const std::vector<Person> people = {owner};
  if (!write_log(log_path, people, kOwnerId) || !write_video(video_path, frames_of(people)))
  {
    return 1;
  }
  std::printf("wrote %zu frames of %s to %s and %s\n", frames_of(people), pose_name.c_str(), log_path.c_str(),
              video_path.c_str());
  return 0;
}

// ── score ─────────────────────────────────────────────────────────────────

// A person's timeline with the windows of the gestures the owner makes
class Plan
{
public:
  explicit Plan(uint64_t seed) : rng_(seed) {}

  Rng& rng() { return rng_; }
  Timeline& timeline() { return tl_; }
  const std::vector<tc::GestureWindow>& windows() const { return windows_; }

  void idle(double seconds) { tl_.add(synthpose::make_performance(Activity::Idle, rng_, seconds)); }

  // `kind` is the intent a window is made for; the frames are those of the whole performance
  void gesture(Activity activity, double seconds, tc::IntentKind kind)
  {
    window(kind, "", tl_.add(synthpose::make_performance(activity, rng_, seconds)), seconds);
  }
  void taught(const std::string& name, const Posture& pose, double seconds, bool with_window)
  {
    const Posture shown = varied(pose, 2.0, rng_);
    const double start = tl_.add(holding(shown, seconds, rng_));
    if (with_window)
    {
      window(tc::IntentKind::Taught, name, start, seconds);
    }
  }
  // Something everyday: no window, whatever it looks like
  void activity(Activity activity, double seconds)
  {
    tl_.add(synthpose::make_performance(activity, rng_, seconds));
  }

private:
  void window(tc::IntentKind kind, const std::string& name, double start_s, double seconds)
  {
    tc::GestureWindow w;
    w.kind = kind;
    w.name = name;
    w.start = static_cast<uint64_t>(std::ceil(start_s * kFps - 1e-9));
    w.end = static_cast<uint64_t>(std::ceil((start_s + seconds) * kFps - 1e-9)) - 1;
    windows_.push_back(w);
  }

  Rng rng_;
  Timeline tl_;
  std::vector<tc::GestureWindow> windows_;
};

int make_score(const std::string& log_path, const std::string& video_path, const std::string& truth_path)
{
  const Posture wing = synthtaught::wing_up_left();
  const Posture cross = synthtaught::fore_cross();

  // The owner. A confirm comes first because the taught gestures follow the owner's confirm by
  // default (`require_confirm`): 1.5 s of it is enough to be read, and the pose that follows is
  // held 3.5 s, so that it is held for its 1 s after the quiet time that follows the confirm.
  Plan owner(seed_of("owner", 2));
  const Body owner_body = standard_body(owner.rng());
  owner.idle(3.0);
  for (int round = 0; round < 3; ++round)
  {
    owner.gesture(Activity::Confirm, 1.5, tc::IntentKind::Confirm);
    owner.taught("wing_up_left", wing, 3.5, true);
    owner.idle(3.0);
    owner.gesture(Activity::Confirm, 1.5, tc::IntentKind::Confirm);
    owner.taught("fore_cross", cross, 3.5, true);
    owner.idle(3.0);
  }
  owner.gesture(Activity::Recall, 2.5, tc::IntentKind::Recall);
  owner.idle(3.0);
  // The owner stands still while the bystander makes the gestures
  const double bystander_at = owner.timeline().end_s();
  owner.idle(9.0);
  owner.gesture(Activity::Recall, 2.5, tc::IntentKind::Recall);
  owner.idle(3.0);
  // Everyday movement, none of it a gesture. The stretch (from 91.0 s) takes both hands overhead
  // for about 1.1 s, longer than the 0.7 s recall hold, so it issues one recall outside every
  // window (frame 2778): the "stretching triggers recall" behaviour the owner accepted (decision 2
  // in plans/stage-b-perception.md). It has no window on purpose and is left in.
  owner.activity(Activity::Walk, 8.0);
  owner.activity(Activity::Wave, 5.0);
  owner.idle(2.0);
  owner.activity(Activity::HandsOnHips, 5.0);
  owner.activity(Activity::Stretch, 0.0);
  owner.idle(2.0);
  owner.activity(Activity::ScratchHead, 0.0);
  owner.idle(3.0);

  // The bystander: the same confirm and wing_up_left, while the owner is idle
  Plan bystander(seed_of("bystander", 3));
  Body bystander_body = standard_body(bystander.rng());
  bystander_body.cx = 520.0 - bystander_body.sw; // somewhere else in the picture
  bystander.idle(bystander_at + 0.5);
  bystander.activity(Activity::Confirm, 1.5);
  bystander.taught("wing_up_left", wing, 3.5, false);
  bystander.idle(owner.timeline().end_s() - bystander.timeline().end_s());

  Person owner_person;
  owner_person.id = kOwnerId;
  Rng render_rng(seed_of("render", 4));
  owner_person.samples = synthpose::render(owner.timeline(), owner_body, Noise{}, render_rng, kFps);
  Person bystander_person;
  bystander_person.id = kBystanderId;
  bystander_person.samples =
      synthpose::render(bystander.timeline(), bystander_body, Noise{}, render_rng, kFps);
  const std::vector<Person> people = {owner_person, bystander_person};

  if (!write_log(log_path, people, kOwnerId) || !write_video(video_path, frames_of(people)))
  {
    return 1;
  }
  tc::save_gesture_truth(owner.windows(), truth_path);
  std::printf("wrote %zu frames and %zu windows to %s, %s and %s\n", frames_of(people),
              owner.windows().size(), log_path.c_str(), video_path.c_str(), truth_path.c_str());
  return 0;
}

} // namespace

int main(int argc, char** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  try
  {
    if (mode == "poses" && argc == 2)
    {
      for (const NamedPose& p : all_poses())
      {
        std::printf("%s\n", p.name.c_str());
      }
      return 0;
    }
    if (mode == "teach" && argc == 5)
    {
      return make_teach(argv[2], argv[3], argv[4]);
    }
    if (mode == "score" && argc == 5)
    {
      return make_score(argv[2], argv[3], argv[4]);
    }
  }
  catch (const std::exception& e)
  {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
  std::fprintf(stderr,
               "usage: %s teach <pose> <log.jsonl> <video.avi>\n"
               "       %s score <log.jsonl> <video.avi> <truth.jsonl>\n"
               "       %s poses\n",
               argv[0], argv[0], argv[0]);
  return 2;
}
