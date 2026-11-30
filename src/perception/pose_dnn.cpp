// Body keypoints for tracked people.
//
// Not implemented yet: this file is the placeholder for milestone B6 of
// plans/stage-b-perception.md. Configuring type `pose_rtmpose` fails with a clear message.

#include "aeroforge/perception.hpp"

#include <stdexcept>

namespace af
{

std::unique_ptr<IPerceptionModule> make_pose_module(const ModuleConfig& /*config*/)
{
  throw std::runtime_error("not implemented yet (planned as stage B milestone B6)");
}

} // namespace af
