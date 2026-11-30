#include "aeroforge/perception.hpp"

#include <stdexcept>

namespace af
{
namespace
{

const char* kKnownTypes = "pose_rtmpose, owner_aruco, people_count, gesture_arm, keypoint_replay";

std::unique_ptr<IPerceptionModule> make_module(const ModuleConfig& mod)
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
  if (type == "keypoint_replay")
  {
    return make_keypoint_replay_module(mod);
  }
  throw std::runtime_error(std::string("unknown type (") + kKnownTypes + ")");
}

} // namespace

const std::vector<PerceptionType>& perception_types()
{
  // Adding a module that issues Intents? Mark it true here: that is what keeps it from
  // being configured beside a controller.
  static const std::vector<PerceptionType> types = {{"pose_rtmpose", false},
                                                    {"owner_aruco", false},
                                                    {"people_count", false},
                                                    {"gesture_arm", true},
                                                    {"keypoint_replay", false}};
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

Perception::Perception(const PipelineConfig& config, bool pipeline_has_controller)
{
  require_intents_isolated(config, pipeline_has_controller);
  for (const auto& mod : config.perception)
  {
    try
    {
      modules_.push_back(make_module(mod));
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

} // namespace af
