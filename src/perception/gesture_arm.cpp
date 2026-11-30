// Whole-arm gestures from body keypoints. Produces intents; connects to nothing.
//
// Not implemented yet: this file is the placeholder for milestone B7 of
// plans/stage-b-perception.md. Configuring type `gesture_arm` fails with a clear message.

#include "aeroforge/perception.hpp"

#include <stdexcept>

namespace af
{

std::unique_ptr<IPerceptionModule> make_gesture_arm_module(const ModuleConfig& /*config*/)
{
  throw std::runtime_error("not implemented yet (planned as stage B milestone B7)");
}

} // namespace af
