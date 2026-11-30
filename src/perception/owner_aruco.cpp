// Owner lock: the tracked person wearing a known ArUco tag.
//
// Not implemented yet: this file is the placeholder for milestone B5 of
// plans/stage-b-perception.md. Configuring type `owner_aruco` fails with a clear message.

#include "aeroforge/perception.hpp"

#include <stdexcept>

namespace af
{

std::unique_ptr<IPerceptionModule> make_owner_aruco_module(const ModuleConfig& /*config*/)
{
  throw std::runtime_error("not implemented yet (planned as stage B milestone B5)");
}

} // namespace af
