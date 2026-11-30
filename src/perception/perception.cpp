#include "tiercel/perception.hpp"

#include "gesture_arm.hpp"
#include "gesture_taught.hpp"

#include <stdexcept>

namespace tc
{
namespace
{

// A number parameter, or nothing when it is missing or not a number (the module that owns it
// reports a wrong type when it is built)
std::optional<double> number_param(const ConfigMap& params, const std::string& key)
{
  const auto it = params.find(key);
  if (it == params.end())
  {
    return std::nullopt;
  }
  if (const double* value = std::get_if<double>(&it->second))
  {
    return *value;
  }
  if (const int* value = std::get_if<int>(&it->second))
  {
    return static_cast<double>(*value);
  }
  return std::nullopt;
}

const char* kKnownTypes =
    "pose_rtmpose, owner_aruco, people_count, gesture_arm, gesture_taught, keypoint_replay";

std::unique_ptr<IPerceptionModule> make_module(const ModuleConfig& mod, const PerceptionSetup& setup)
{
  const std::string& type = mod.type;
  if (type == "pose_rtmpose")
  {
    return make_pose_module(mod);
  }
  if (type == "owner_aruco")
  {
    return make_owner_aruco_module(mod);
  }
  if (type == "people_count")
  {
    return make_people_count_module(mod);
  }
  if (type == "gesture_arm")
  {
    return make_gesture_arm_module(mod);
  }
  if (type == "gesture_taught")
  {
    return make_gesture_taught_module(mod, setup);
  }
  if (type == "keypoint_replay")
  {
    return make_keypoint_replay_module(mod);
  }
  throw std::runtime_error(std::string("unknown type (") + kKnownTypes + ")");
}

} // namespace

PerceptionSetup perception_setup(const PipelineConfig& config)
{
  PerceptionSetup setup;
  setup.input_mirrored = config.input.mirror.value_or(config.input.type == "webcam");
  for (const auto& mod : config.perception)
  {
    if (mod.type == "pose_rtmpose")
    {
      setup.pose_model = get_param<std::string>(mod.params, "model", "mediapipe_pose");
    }
    else if (mod.type == "keypoint_replay")
    {
      setup.pose_model = "keypoint_replay";
      setup.keypoints_replayed = true;
    }
  }
  return setup;
}

const std::vector<PerceptionType>& perception_types()
{
  // Adding a module that issues Intents? Mark it true here: that is what keeps it from
  // being configured beside a controller.
  static const std::vector<PerceptionType> types = {{"pose_rtmpose", false},  {"owner_aruco", false},
                                                    {"people_count", false},  {"gesture_arm", true},
                                                    {"gesture_taught", true}, {"keypoint_replay", false}};
  return types;
}

const char* to_string(IntentKind kind)
{
  switch (kind)
  {
    case IntentKind::Recall:
      return "recall";
    case IntentKind::Confirm:
      return "confirm";
    case IntentKind::PointLeft:
      return "point_left";
    case IntentKind::PointRight:
      return "point_right";
    case IntentKind::Taught:
      return "taught";
  }
  return "unknown";
}

bool produces_intents(const std::string& perception_type)
{
  for (const auto& known : perception_types())
  {
    if (perception_type == known.type && known.produces_intents)
    {
      return true;
    }
  }
  return perception_type.rfind("gesture_", 0) == 0 || perception_type.rfind("voice_", 0) == 0;
}

void require_intents_isolated(const PipelineConfig& config, bool pipeline_has_controller)
{
  if (!pipeline_has_controller)
  {
    return;
  }
  for (const auto& mod : config.perception)
  {
    if (produces_intents(mod.type))
    {
      throw std::runtime_error(
          "perception module '" + mod.name + "' (type " + mod.type +
          ") produces intents and the pipeline has a controller. Gestures and voice are "
          "not connected to control in this version: remove the controller or the module");
    }
  }
}

void require_perception_order(const PipelineConfig& config)
{
  // What has been listed so far
  bool keypoints_from_model = false;
  bool keypoints_from_replay = false;
  bool owner_source = false;
  bool gesture_arm_listed = false;
  bool gesture_taught_listed = false;
  ConfigMap arm_params; // the parameters of the gesture_arm module listed

  for (const auto& mod : config.perception)
  {
    const auto fail = [&mod](const std::string& why)
    { throw std::runtime_error("perception module '" + mod.name + "' (type " + mod.type + "): " + why); };

    // A module that writes the keypoints or the intents is listed once: the last one would win
    if ((mod.type == "keypoint_replay" && keypoints_from_replay) ||
        (mod.type == "pose_rtmpose" && keypoints_from_model) ||
        (mod.type == "gesture_arm" && gesture_arm_listed))
    {
      fail("can be listed only once: a second one would overwrite the first");
    }

    if (mod.type == "keypoint_replay")
    {
      if (keypoints_from_model)
      {
        fail("cannot be combined with pose_rtmpose: both write the keypoints");
      }
      if (owner_source)
      {
        fail("must be listed before owner_aruco: a replayed log would overwrite the owner");
      }
      keypoints_from_replay = true;
    }
    else if (mod.type == "pose_rtmpose")
    {
      if (keypoints_from_replay)
      {
        fail("cannot be combined with keypoint_replay: both write the keypoints");
      }
      keypoints_from_model = true;
    }
    else if (mod.type == "owner_aruco")
    {
      if (keypoints_from_model)
      {
        fail("must be listed before pose_rtmpose: the pose module gives the owner a keypoint slot "
             "first, and can only do that when it knows who the owner is");
      }
      owner_source = true;
    }
    else if (mod.type == "gesture_arm")
    {
      if (!keypoints_from_model && !keypoints_from_replay)
      {
        fail("needs keypoints: list pose_rtmpose or keypoint_replay before it");
      }
      // A replayed log may carry the owner; a pose model never does
      if (get_param<bool>(mod.params, "require_owner", true) && !owner_source && !keypoints_from_replay)
      {
        fail("needs an owner: list owner_aruco before it, or set require_owner: false");
      }
      gesture_arm_listed = true;
      arm_params = mod.params;
    }
    else if (mod.type == "gesture_taught")
    {
      if (!keypoints_from_model && !keypoints_from_replay)
      {
        fail("needs keypoints: list pose_rtmpose or keypoint_replay before it");
      }
      // Taught gestures are always owner-only (no require_owner); a replayed log may carry it
      if (!owner_source && !keypoints_from_replay)
      {
        fail("needs an owner: list owner_aruco before it");
      }
      if (!gesture_arm_listed)
      {
        fail("must be listed after gesture_arm: a recall has to be seen first on the same frame");
      }
      if (gesture_taught_listed)
      {
        fail("can be listed only once");
      }
      // A taught pose is held at least as long as a recall: it must not be quicker than the
      // gesture that stops everything. Needs both modules' parameters, so it is checked here.
      const double taught_hold_s = number_param(mod.params, "hold_s").value_or(taught::ModuleParams{}.hold_s);
      const double recall_hold_s =
          number_param(arm_params, "recall_hold_s").value_or(gesture::GestureParams{}.recall_hold_s);
      if (taught_hold_s < recall_hold_s)
      {
        fail("parameter 'hold_s' (" + std::to_string(taught_hold_s) +
             ") must be at least the recall_hold_s of gesture_arm (" + std::to_string(recall_hold_s) + ")");
      }
      gesture_taught_listed = true;
    }
  }
}

Perception::Perception(const PipelineConfig& config, bool pipeline_has_controller)
{
  require_intents_isolated(config, pipeline_has_controller);
  require_perception_order(config);
  const PerceptionSetup setup = perception_setup(config);
  for (const auto& mod : config.perception)
  {
    try
    {
      modules_.push_back(make_module(mod, setup));
    }
    catch (const std::exception& e)
    {
      throw std::runtime_error("perception module '" + mod.name + "' (type " + mod.type + "): " + e.what());
    }
  }
}

Perception::~Perception() = default;

PerceptionOutput Perception::update(const Frame& frame, const std::vector<Detection>& tracked)
{
  PerceptionOutput out;
  for (auto& module : modules_)
  {
    module->update(frame, tracked, out);
  }
  return out;
}

void Perception::reset()
{
  for (auto& module : modules_)
  {
    module->reset();
  }
}

bool Perception::empty() const
{
  return modules_.empty();
}

std::vector<std::string> Perception::module_names() const
{
  std::vector<std::string> names;
  for (const auto& module : modules_)
  {
    names.emplace_back(module->name());
  }
  return names;
}

} // namespace tc
