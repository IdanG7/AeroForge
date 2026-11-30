// Keypoints replayed from a perception log instead of a model.
//
// Not implemented yet: this file is the placeholder for milestone B7 of
// plans/stage-b-perception.md. Configuring type `keypoint_replay` fails with a clear message.

#include "aeroforge/perception.hpp"

#include <stdexcept>

namespace af
{

std::unique_ptr<IPerceptionModule> make_keypoint_replay_module(const ModuleConfig& /*config*/)
{
  throw std::runtime_error("not implemented yet (planned as stage B milestone B7)");
}

} // namespace af
