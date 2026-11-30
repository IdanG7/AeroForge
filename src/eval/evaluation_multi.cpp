// Scoring of several people (matching, identity, count, owner) and of gestures, plus the
// ground truth files and editing helpers they need. See evaluation.hpp.

#include "tiercel/assignment.hpp"
#include "tiercel/evaluation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fmt/format.h>
#include <fstream>
#include <functional>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <system_error>

namespace tc
{

namespace
{

namespace fs = std::filesystem;
using Json = nlohmann::ordered_json;

constexpr double kMatchIou = 0.5; // a true person and a track pair up only at this IoU or more

// Limits on ground truth files, which are read from disk and may not be ours
constexpr std::uintmax_t kMaxFileBytes = 64ull * 1024 * 1024;
constexpr size_t kMaxLineBytes = 1024 * 1024;
constexpr double kMaxBoxValue = 1e6; // pixels; a box value beyond this is a typo or garbage

[[noreturn]] void fail_at(const char* what, const std::string& path, size_t line_no, const std::string& why)
{
  throw std::runtime_error(std::string(what) + ": " + path + " line " + std::to_string(line_no) + ": " + why);
}

// Calls `handle(json)` for every non-empty line of a JSON Lines file; anything it throws is
// reported with the file and line.
void for_each_json_line(const char* what, const std::string& path,
                        const std::function<void(const Json&)>& handle)
{
  std::ifstream in(path);
  if (!in)
  {
    throw std::runtime_error(std::string(what) + ": cannot open " + path);
  }
  std::error_code size_error;
  const std::uintmax_t size = fs::file_size(path, size_error);
  if (!size_error && size > kMaxFileBytes)
  {
    throw std::runtime_error(std::string(what) + ": " + path + " is too large (" + std::to_string(size) +
                             " bytes; the limit is " + std::to_string(kMaxFileBytes) + ")");
  }
  size_t line_no = 0;
  for (std::string line; std::getline(in, line);)
  {
    ++line_no;
    if (line.empty())
    {
      continue;
    }
    if (line.size() > kMaxLineBytes)
    {
      fail_at(what, path, line_no,
              "line is too long (the limit is " + std::to_string(kMaxLineBytes) + " bytes)");
    }
    try
    {
      const Json j = Json::parse(line);
      if (!j.is_object())
      {
        throw std::runtime_error("expected a JSON object");
      }
      handle(j);
    }
    catch (const std::exception& e)
    {
      fail_at(what, path, line_no, e.what());
    }
  }
}

uint64_t unsigned_field(const Json& j, const char* key)
{
  const Json& v = j.at(key);
  if (!v.is_number_unsigned())
  {
    throw std::runtime_error(std::string("\"") + key + "\" must be a whole number >= 0");
  }
  return v.get<uint64_t>();
}

int int_field(const Json& v, const char* key)
{
  if (!v.is_number_integer())
  {
    throw std::runtime_error(std::string("\"") + key + "\" must be a whole number");
  }
  const auto n = v.get<int64_t>();
  if (n < 0 || n > std::numeric_limits<int>::max())
  {
    throw std::runtime_error(std::string("\"") + key + "\" must be between 0 and 2147483647");
  }
  return static_cast<int>(n);
}

// Whole numbers are written without a fraction, anything else to 0.01
Json number(float v)
{
  const double d = static_cast<double>(v);
  if (d == std::floor(d) && std::fabs(d) < 1e9)
  {
    return static_cast<int64_t>(d);
  }
  return std::round(d * 100.0) / 100.0;
}

// Writes to <path>.tmp, then renames over <path>, so a failed write never destroys the old file.
void write_atomically(const std::string& path, const std::string& text)
{
  const fs::path out(path);
  std::error_code ec;
  if (out.has_parent_path())
  {
    fs::create_directories(out.parent_path(), ec);
  }
  fs::path tmp = out;
  tmp += ".tmp";
  {
    std::ofstream file(tmp, std::ios::binary | std::ios::trunc);
    if (!file)
    {
      throw std::runtime_error("cannot write " + tmp.string());
    }
    file << text;
    file.flush();
    if (!file)
    {
      file.close();
      fs::remove(tmp, ec);
      throw std::runtime_error("write error on " + tmp.string());
    }
  }
  fs::rename(tmp, out, ec);
  if (ec)
  {
    const std::string why = ec.message();
    fs::remove(tmp, ec);
    throw std::runtime_error("cannot rename " + tmp.string() + " to " + path + ": " + why);
  }
}

// 0 for any box that is not made of finite numbers, so one bad box cannot disturb a pairing
double iou(const cv::Rect2f& a, const cv::Rect& b_int)
{
  const cv::Rect2f b(static_cast<float>(b_int.x), static_cast<float>(b_int.y),
                     static_cast<float>(b_int.width), static_cast<float>(b_int.height));
  const auto finite = [](const cv::Rect2f& r)
  { return std::isfinite(r.x) && std::isfinite(r.y) && std::isfinite(r.width) && std::isfinite(r.height); };
  if (!finite(a) || !finite(b))
  {
    return 0.0;
  }
  const double inter = static_cast<double>((a & b).area());
  const double uni = static_cast<double>(a.area()) + static_cast<double>(b.area()) - inter;
  const double value = uni > 0.0 ? inter / uni : 0.0;
  return std::isfinite(value) ? value : 0.0;
}

// Pairs each true person with at most one track (optimal on 1 - IoU, at least kMatchIou);
// one entry per person: the index into `tracks`, or -1.
std::vector<int> match_people(const std::vector<PersonTruth>& people,
                              const std::vector<const Detection*>& tracks)
{
  std::vector<std::vector<double>> cost(people.size(), std::vector<double>(tracks.size(), 1.0));
  for (size_t r = 0; r < people.size(); ++r)
  {
    for (size_t c = 0; c < tracks.size(); ++c)
    {
      cost[r][c] = 1.0 - iou(people[r].box, tracks[c]->bbox);
    }
  }
  return solve_assignment(cost, 1.0 - kMatchIou);
}

struct GestureNameEntry
{
  IntentKind kind;
  const char* name;
};

// IntentKind::Taught is not here yet: scoring a taught gesture needs its name (B9.5). Until
// then a "taught" window in a ground-truth file is an unknown gesture, and a taught intent is
// counted nowhere.
constexpr std::array<GestureNameEntry, 4> kGestureNames = {{
    {IntentKind::Recall, "recall"},
    {IntentKind::Confirm, "confirm"},
    {IntentKind::PointLeft, "point_left"},
    {IntentKind::PointRight, "point_right"},
}};

std::string gesture_names_list()
{
  std::string names;
  for (const auto& entry : kGestureNames)
  {
    names += (names.empty() ? "" : ", ") + std::string(entry.name);
  }
  return names;
}

double ratio(uint64_t a, uint64_t b)
{
  return b > 0 ? static_cast<double>(a) / static_cast<double>(b) : 0.0;
}

} // namespace

// ──────────────────────────────────────────────────────────────────────────
// TrackingScore: metrics for gates
// ──────────────────────────────────────────────────────────────────────────

std::map<std::string, double> TrackingScore::metrics() const
{
  return {
      {"frames_scored", static_cast<double>(frames_scored)},
      {"frames_present", static_cast<double>(frames_present)},
      {"frames_absent", static_cast<double>(frames_absent)},
      {"tracked_fraction", tracked_fraction},
      {"mean_iou", mean_iou},
      {"success_auc", success_auc},
      {"precision_20px", precision_20px},
      {"mean_center_error_px", mean_center_error_px},
      {"p95_center_error_px", p95_center_error_px},
      {"losses", static_cast<double>(losses)},
      {"false_when_absent", static_cast<double>(false_when_absent)},
  };
}

std::set<std::string> TrackingScore::metric_names()
{
  std::set<std::string> names;
  for (const auto& entry : TrackingScore().metrics())
  {
    names.insert(entry.first);
  }
  return names;
}

// ──────────────────────────────────────────────────────────────────────────
// People ground truth
// ──────────────────────────────────────────────────────────────────────────

PeopleTruthMap load_people_truth(const std::string& path)
{
  PeopleTruthMap truth;
  for_each_json_line(
      "people ground truth", path,
      [&](const Json& j)
      {
        const uint64_t index = unsigned_field(j, "index");
        const Json& list = j.at("people");
        if (!list.is_array())
        {
          throw std::runtime_error("\"people\" must be a list");
        }

        PeopleTruth frame;
        for (const Json& p : list)
        {
          PersonTruth person;
          person.id = int_field(p.at("id"), "id");
          const Json& b = p.at("box");
          if (!b.is_array() || b.size() != 4)
          {
            throw std::runtime_error("\"box\" must be four numbers [x, y, w, h]");
          }
          for (const Json& n : b)
          {
            if (!n.is_number())
            {
              throw std::runtime_error("\"box\" must be four numbers [x, y, w, h]");
            }
            const double v = n.get<double>();
            if (!std::isfinite(v) || std::fabs(v) > kMaxBoxValue)
            {
              throw std::runtime_error("\"box\" values must be finite and at most 1e6 in size");
            }
          }
          person.box = cv::Rect2f(b[0].get<float>(), b[1].get<float>(), b[2].get<float>(), b[3].get<float>());
          if (!(person.box.width > 0.0f) || !(person.box.height > 0.0f))
          {
            throw std::runtime_error("box width and height must be > 0");
          }
          const bool repeated = std::any_of(frame.people.begin(), frame.people.end(),
                                            [&](const PersonTruth& q) { return q.id == person.id; });
          if (repeated)
          {
            throw std::runtime_error("person id " + std::to_string(person.id) +
                                     " appears twice in this frame");
          }
          frame.people.push_back(person);
        }

        if (j.contains("owner") && !j.at("owner").is_null())
        {
          const int owner = int_field(j.at("owner"), "owner");
          const bool present = std::any_of(frame.people.begin(), frame.people.end(),
                                           [&](const PersonTruth& q) { return q.id == owner; });
          if (!present)
          {
            throw std::runtime_error("owner " + std::to_string(owner) + " is not in \"people\"");
          }
          frame.owner = owner;
        }

        if (!truth.emplace(index, std::move(frame)).second)
        {
          throw std::runtime_error("frame index " + std::to_string(index) + " appears twice");
        }
      });
  if (truth.empty())
  {
    throw std::runtime_error("people ground truth: " + path + " contains no annotated frames");
  }
  return truth;
}

void save_people_truth(const PeopleTruthMap& truth, const std::string& path)
{
  std::string text;
  for (const auto& [index, frame] : truth)
  {
    Json line = Json::object();
    line["index"] = index;
    Json people = Json::array();
    for (const PersonTruth& p : frame.people)
    {
      Json entry = Json::object();
      entry["id"] = p.id;
      entry["box"] =
          Json::array({number(p.box.x), number(p.box.y), number(p.box.width), number(p.box.height)});
      people.push_back(std::move(entry));
    }
    line["people"] = std::move(people);
    if (frame.owner)
    {
      line["owner"] = *frame.owner;
    }
    text += line.dump() + "\n";
  }
  write_atomically(path, text);
}

std::optional<uint64_t> previous_people_frame(const PeopleTruthMap& truth, uint64_t frame)
{
  for (auto it = truth.lower_bound(frame); it != truth.begin();)
  {
    --it;
    if (!it->second.people.empty())
    {
      return it->first;
    }
  }
  return std::nullopt;
}

void copy_people_frame(PeopleTruthMap& truth, uint64_t from, uint64_t frame)
{
  const auto it = truth.find(from);
  if (it == truth.end())
  {
    throw std::invalid_argument("frame " + std::to_string(from) + " has no annotation to copy");
  }
  const PeopleTruth copy = it->second;
  truth[frame] = copy;
}

bool remove_person(PeopleTruthMap& truth, int id, uint64_t frame)
{
  const auto it = truth.find(frame);
  if (it == truth.end())
  {
    return false;
  }
  auto& people = it->second.people;
  const auto found =
      std::find_if(people.begin(), people.end(), [id](const PersonTruth& p) { return p.id == id; });
  if (found == people.end())
  {
    return false;
  }
  people.erase(found);
  if (it->second.owner == id)
  {
    it->second.owner.reset();
  }
  return true;
}

void set_person_box(PeopleTruthMap& truth, int id, uint64_t frame, const cv::Rect2f& box)
{
  auto& people = truth[frame].people;
  const auto found =
      std::find_if(people.begin(), people.end(), [id](const PersonTruth& p) { return p.id == id; });
  if (found != people.end())
  {
    found->box = box;
    return;
  }
  PersonTruth added;
  added.id = id;
  added.box = box;
  people.push_back(added);
}

void set_owner_from(PeopleTruthMap& truth, int id, uint64_t frame)
{
  for (auto it = truth.lower_bound(frame); it != truth.end(); ++it)
  {
    const auto& people = it->second.people;
    const bool present =
        std::any_of(people.begin(), people.end(), [id](const PersonTruth& p) { return p.id == id; });
    if (present)
    {
      it->second.owner = id;
    }
    else
    {
      it->second.owner.reset();
    }
  }
}

std::optional<uint64_t> previous_frame_with_person(const PeopleTruthMap& truth, int id, uint64_t frame)
{
  for (auto it = truth.lower_bound(frame); it != truth.begin();)
  {
    --it;
    const auto& people = it->second.people;
    if (std::any_of(people.begin(), people.end(), [id](const PersonTruth& p) { return p.id == id; }))
    {
      return it->first;
    }
  }
  return std::nullopt;
}

size_t interpolate_person(PeopleTruthMap& truth, int id, uint64_t from, uint64_t to)
{
  if (from >= to)
  {
    throw std::invalid_argument("interpolation needs a start frame before the end frame");
  }
  const auto box_at = [&](uint64_t frame) -> cv::Rect2f
  {
    const auto it = truth.find(frame);
    if (it != truth.end())
    {
      for (const PersonTruth& p : it->second.people)
      {
        if (p.id == id)
        {
          return p.box;
        }
      }
    }
    throw std::invalid_argument("person " + std::to_string(id) + " has no box on frame " +
                                std::to_string(frame));
  };
  const cv::Rect2f a = box_at(from);
  const cv::Rect2f b = box_at(to);

  const double span = static_cast<double>(to - from);
  const auto lerp = [](double x, double y, double t)
  { return static_cast<float>(std::round(x + (y - x) * t)); };
  for (uint64_t frame = from + 1; frame < to; ++frame)
  {
    const double t = static_cast<double>(frame - from) / span;
    const cv::Rect2f box(lerp(a.x, b.x, t), lerp(a.y, b.y, t), lerp(a.width, b.width, t),
                         lerp(a.height, b.height, t));
    set_person_box(truth, id, frame, box);
  }
  return static_cast<size_t>(to - from - 1);
}

int next_free_person_id(const PeopleTruthMap& truth)
{
  int next = 1;
  for (const auto& entry : truth)
  {
    for (const PersonTruth& p : entry.second.people)
    {
      next = std::max(next, p.id + 1);
    }
  }
  return next;
}

// ──────────────────────────────────────────────────────────────────────────
// MultiTrackEvaluator
// ──────────────────────────────────────────────────────────────────────────

void MultiTrackEvaluator::add(const PeopleTruth& truth, const std::vector<Detection>& tracked,
                              std::optional<int> reported_owner)
{
  const uint64_t frame_no = totals_.frames++;

  std::vector<const Detection*> tracks;
  for (const Detection& d : tracked)
  {
    if (d.id >= 0 && d.validity == Validity::Fresh)
    {
      tracks.push_back(&d);
    }
  }

  const std::vector<int> match = match_people(truth.people, tracks);

  uint64_t matched_count = 0;
  for (size_t r = 0; r < truth.people.size(); ++r)
  {
    PersonState& state = people_[truth.people[r].id];
    const bool matched = match[r] >= 0;
    if (matched)
    {
      ++matched_count;
      ++totals_.true_positives;
      const int track_id = tracks[static_cast<size_t>(match[r])]->id;
      if (state.last_track && *state.last_track != track_id)
      {
        ++totals_.id_switches;
      }
      state.last_track = track_id;
    }
    else
    {
      ++totals_.false_negatives;
      if (state.matched_last_frame)
      {
        ++totals_.fragmentations;
      }
    }
    state.matched_last_frame = matched;
  }
  totals_.false_positives += tracks.size() - matched_count;

  // A person who is not in this frame cannot fragment: forget that they were matched
  for (auto& [id, state] : people_)
  {
    const bool present = std::any_of(truth.people.begin(), truth.people.end(),
                                     [id = id](const PersonTruth& p) { return p.id == id; });
    if (!present)
    {
      state.matched_last_frame = false;
    }
  }

  // Owner
  if (truth.owner && !owner_ever_visible_)
  {
    owner_ever_visible_ = true;
    owner_first_visible_ = frame_no;
  }
  if (reported_owner)
  {
    owner_reported_ = true;

    // A lock on a coasting (Predicted) track still counts, so the owner is matched against
    // those tracks too; precision, recall and identity above stay on measured tracks.
    std::vector<const Detection*> lockable;
    for (const Detection& d : tracked)
    {
      if (d.id >= 0 && (d.validity == Validity::Fresh || d.validity == Validity::Predicted))
      {
        lockable.push_back(&d);
      }
    }
    const std::vector<int> owner_match = match_people(truth.people, lockable);

    bool correct = false;
    if (truth.owner)
    {
      for (size_t r = 0; r < truth.people.size(); ++r)
      {
        if (truth.people[r].id == *truth.owner && owner_match[r] >= 0)
        {
          correct = lockable[static_cast<size_t>(owner_match[r])]->id == *reported_owner;
        }
      }
    }
    if (correct)
    {
      ++totals_.owner_correct_frames;
      if (!owner_first_correct_)
      {
        owner_first_correct_ = frame_no;
      }
    }
    else
    {
      ++totals_.owner_wrong_frames;
    }
  }
  else if (truth.owner && owner_first_correct_)
  {
    // The lock was held before and has been lost while the owner is in view
    ++totals_.owner_missing_frames;
  }
}

void MultiTrackEvaluator::set_count(const PeopleCount& reported)
{
  count_ = reported;
}

MultiTrackScore MultiTrackEvaluator::score() const
{
  MultiTrackScore s = totals_;
  s.precision = ratio(s.true_positives, s.true_positives + s.false_positives);
  s.recall = ratio(s.true_positives, s.true_positives + s.false_negatives);
  s.unique_true = people_.size();

  if (count_)
  {
    const int n = static_cast<int>(s.unique_true);
    s.count_reported = true;
    s.count_low = count_->low;
    s.count_high = count_->high;
    s.count_error = n < count_->low ? count_->low - n : (n > count_->high ? n - count_->high : 0);
    s.count_in_range = s.count_error == 0;
  }

  s.owner_scored = owner_ever_visible_ || owner_reported_;
  if (owner_ever_visible_)
  {
    s.owner_acquired = owner_first_correct_.has_value();
    s.owner_acquire_frames = (owner_first_correct_ ? *owner_first_correct_ : s.frames) - owner_first_visible_;
  }
  return s;
}

std::string MultiTrackScore::json() const
{
  std::string out = fmt::format("{{\"frames\": {}, \"true_positives\": {}, \"false_positives\": {}, "
                                "\"false_negatives\": {}, \"precision\": {:.4f}, \"recall\": {:.4f}, "
                                "\"id_switches\": {}, \"fragmentations\": {}, \"unique_true\": {}",
                                frames, true_positives, false_positives, false_negatives, precision, recall,
                                id_switches, fragmentations, unique_true);
  if (count_reported)
  {
    out += fmt::format(", \"count_low\": {}, \"count_high\": {}, \"count_in_range\": {}, \"count_error\": {}",
                       count_low, count_high, count_in_range ? "true" : "false", count_error);
  }
  if (owner_scored)
  {
    out += fmt::format(", \"owner_correct_frames\": {}, \"owner_wrong_frames\": {}, "
                       "\"owner_missing_frames\": {}, \"owner_acquire_frames\": {}, \"owner_acquired\": {}",
                       owner_correct_frames, owner_wrong_frames, owner_missing_frames, owner_acquire_frames,
                       owner_acquired ? "true" : "false");
  }
  return out + "}";
}

std::map<std::string, double> MultiTrackScore::metrics() const
{
  std::map<std::string, double> m = {
      {"frames", static_cast<double>(frames)},
      {"true_positives", static_cast<double>(true_positives)},
      {"false_positives", static_cast<double>(false_positives)},
      {"false_negatives", static_cast<double>(false_negatives)},
      {"precision", precision},
      {"recall", recall},
      {"id_switches", static_cast<double>(id_switches)},
      {"fragmentations", static_cast<double>(fragmentations)},
      {"unique_true", static_cast<double>(unique_true)},
  };
  if (count_reported)
  {
    m["count_in_range"] = count_in_range ? 1.0 : 0.0;
    m["count_error"] = static_cast<double>(count_error);
    m["count_width"] = static_cast<double>(count_high - count_low);
  }
  if (owner_scored)
  {
    m["owner_correct_frames"] = static_cast<double>(owner_correct_frames);
    m["owner_wrong_frames"] = static_cast<double>(owner_wrong_frames);
    m["owner_missing_frames"] = static_cast<double>(owner_missing_frames);
    m["owner_acquire_frames"] = static_cast<double>(owner_acquire_frames);
    m["owner_acquired"] = owner_acquired ? 1.0 : 0.0;
  }
  return m;
}

std::set<std::string> MultiTrackScore::metric_names()
{
  MultiTrackScore everything;
  everything.count_reported = true;
  everything.owner_scored = true;
  std::set<std::string> names;
  for (const auto& entry : everything.metrics())
  {
    names.insert(entry.first);
  }
  return names;
}

// ──────────────────────────────────────────────────────────────────────────
// Gestures
// ──────────────────────────────────────────────────────────────────────────

const char* gesture_name(IntentKind kind)
{
  for (const auto& entry : kGestureNames)
  {
    if (entry.kind == kind)
    {
      return entry.name;
    }
  }
  return "unknown";
}

std::optional<IntentKind> gesture_from_name(const std::string& name)
{
  for (const auto& entry : kGestureNames)
  {
    if (name == entry.name)
    {
      return entry.kind;
    }
  }
  return std::nullopt;
}

std::vector<GestureWindow> load_gesture_truth(const std::string& path)
{
  std::vector<GestureWindow> windows;
  for_each_json_line("gesture ground truth", path,
                     [&](const Json& j)
                     {
                       GestureWindow w;
                       w.start = unsigned_field(j, "start");
                       w.end = unsigned_field(j, "end");
                       if (w.start > w.end)
                       {
                         throw std::runtime_error("\"start\" is after \"end\"");
                       }
                       const std::string name = j.at("gesture").get<std::string>();
                       const auto kind = gesture_from_name(name);
                       if (!kind)
                       {
                         throw std::runtime_error("unknown gesture '" + name +
                                                  "' (use one of: " + gesture_names_list() + ")");
                       }
                       w.kind = *kind;
                       windows.push_back(w);
                     });
  std::stable_sort(windows.begin(), windows.end(),
                   [](const GestureWindow& a, const GestureWindow& b) { return a.start < b.start; });
  return windows;
}

void save_gesture_truth(const std::vector<GestureWindow>& windows, const std::string& path)
{
  std::string text;
  for (const GestureWindow& w : windows)
  {
    Json line = Json::object();
    line["start"] = w.start;
    line["end"] = w.end;
    line["gesture"] = gesture_name(w.kind);
    text += line.dump() + "\n";
  }
  write_atomically(path, text);
}

void add_gesture_window(std::vector<GestureWindow>& windows, const GestureWindow& window)
{
  if (window.start > window.end)
  {
    throw std::invalid_argument("a gesture window cannot start after it ends");
  }
  const auto at =
      std::upper_bound(windows.begin(), windows.end(), window,
                       [](const GestureWindow& a, const GestureWindow& b) { return a.start < b.start; });
  windows.insert(at, window);
}

size_t remove_gesture_windows_at(std::vector<GestureWindow>& windows, uint64_t frame)
{
  const auto contains = [frame](const GestureWindow& w) { return w.start <= frame && frame <= w.end; };
  const auto removed = std::remove_if(windows.begin(), windows.end(), contains);
  const size_t count = static_cast<size_t>(windows.end() - removed);
  windows.erase(removed, windows.end());
  return count;
}

GestureEvaluator::GestureEvaluator(std::vector<GestureWindow> windows, double fps, uint64_t grace_frames)
    : fps_(fps), grace_frames_(grace_frames)
{
  if (!(fps > 0.0))
  {
    throw std::invalid_argument("gesture scoring needs a frame rate above 0");
  }
  for (const GestureWindow& w : windows)
  {
    events_.push_back(Event{w, std::nullopt});
  }
}

void GestureEvaluator::add(uint64_t frame_index, const std::vector<Intent>& intents)
{
  ++frames_;
  last_frame_ = frame_index;

  for (const Intent& intent : intents)
  {
    bool matched = false;
    for (Event& e : events_)
    {
      if (e.window.kind == intent.kind && frame_index >= e.window.start &&
          frame_index <= e.window.end + grace_frames_)
      {
        matched = true;
        if (!e.first_hit)
        {
          e.first_hit = frame_index;
        }
      }
    }
    if (matched)
    {
      continue;
    }
    // False intents of one kind from one person, starting within a second of the first of
    // them, are one false trigger. The run does not move on with each intent, so a steady
    // stream of them is a new trigger every second.
    const auto key = std::make_pair(static_cast<int>(intent.kind), intent.track_id);
    const auto run = false_run_start_.find(key);
    const bool same_run = run != false_run_start_.end() && frame_index >= run->second &&
                          static_cast<double>(frame_index - run->second) <= fps_;
    if (same_run)
    {
      continue;
    }
    false_run_start_[key] = frame_index;
    switch (intent.kind)
    {
      case IntentKind::Recall:
        ++false_recall_;
        break;
      case IntentKind::Confirm:
        ++false_confirm_;
        break;
      case IntentKind::PointLeft:
      case IntentKind::PointRight:
        ++false_point_;
        break;
      case IntentKind::Taught:
        // Not a fixed gesture: counted by none of the fixed false-trigger measures.
        // B9.5 adds real scoring of taught intents.
        break;
    }
  }
}

GestureScore GestureEvaluator::score() const
{
  GestureScore s;
  s.frames = frames_;
  s.duration_s = static_cast<double>(frames_) / fps_;
  s.false_recall = false_recall_;
  s.false_confirm = false_confirm_;
  s.false_point = false_point_;
  s.false_triggers = false_recall_ + false_confirm_ + false_point_;
  s.false_triggers_per_min =
      s.duration_s > 0.0 ? static_cast<double>(s.false_triggers) / (s.duration_s / 60.0) : 0.0;

  double latency_sum = 0.0;
  for (const Event& e : events_)
  {
    // A window that starts after the last processed frame was never put to the test
    if (frames_ == 0 || e.window.start > last_frame_)
    {
      continue;
    }
    GestureKindScore& kind = s.by_kind[gesture_name(e.window.kind)];
    ++kind.events;
    ++s.events;
    if (e.first_hit)
    {
      ++kind.detected;
      ++s.detected_events;
      latency_sum += static_cast<double>(*e.first_hit - e.window.start);
    }
    else if (e.window.kind == IntentKind::Recall)
    {
      ++s.missed_recall;
    }
  }
  for (auto& entry : s.by_kind)
  {
    entry.second.recall = ratio(entry.second.detected, entry.second.events);
  }
  s.gesture_recall = ratio(s.detected_events, s.events);
  s.mean_latency_frames = s.detected_events > 0 ? latency_sum / static_cast<double>(s.detected_events) : 0.0;
  return s;
}

std::string GestureScore::json() const
{
  std::string kinds;
  for (const auto& [name, k] : by_kind)
  {
    kinds += fmt::format("{}\"{}\": {{\"events\": {}, \"detected\": {}, \"recall\": {:.4f}}}",
                         kinds.empty() ? "" : ", ", name, k.events, k.detected, k.recall);
  }
  return fmt::format(
      "{{\"frames\": {}, \"duration_s\": {:.3f}, \"events\": {}, \"detected_events\": {}, "
      "\"gesture_recall\": {:.4f}, \"false_triggers\": {}, \"false_recall\": {}, \"false_confirm\": {}, "
      "\"false_point\": {}, \"false_triggers_per_min\": {:.3f}, "
      "\"missed_recall\": {}, \"mean_latency_frames\": {:.2f}, \"by_kind\": {{{}}}}}",
      frames, duration_s, events, detected_events, gesture_recall, false_triggers, false_recall,
      false_confirm, false_point, false_triggers_per_min, missed_recall, mean_latency_frames, kinds);
}

std::map<std::string, double> GestureScore::metrics() const
{
  std::map<std::string, double> m = {
      {"events", static_cast<double>(events)},
      {"detected_events", static_cast<double>(detected_events)},
      {"false_triggers", static_cast<double>(false_triggers)},
      {"false_recall", static_cast<double>(false_recall)},
      {"false_confirm", static_cast<double>(false_confirm)},
      {"false_point", static_cast<double>(false_point)},
      {"false_triggers_per_min", false_triggers_per_min},
      {"missed_recall", static_cast<double>(missed_recall)},
  };
  // Ratios and means exist only where there is something to divide
  if (events > 0)
  {
    m["gesture_recall"] = gesture_recall;
  }
  if (detected_events > 0)
  {
    m["mean_latency_frames"] = mean_latency_frames;
  }
  for (const auto& [name, k] : by_kind)
  {
    m[name + "_recall"] = k.recall;
  }
  return m;
}

std::set<std::string> GestureScore::metric_names()
{
  GestureScore everything;
  everything.events = 1;
  everything.detected_events = 1;
  for (const auto& entry : kGestureNames)
  {
    everything.by_kind[entry.name].events = 1;
  }
  std::set<std::string> names;
  for (const auto& entry : everything.metrics())
  {
    names.insert(entry.first);
  }
  return names;
}

} // namespace tc
