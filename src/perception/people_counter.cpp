// People count as a range, from track ids and boxes only (never pixels).
//
// Not implemented yet: this file is the placeholder for milestone B4 of
// plans/stage-b-perception.md. Configuring type `people_count` fails with a clear message.

#include "aeroforge/perception.hpp"

#include <stdexcept>

namespace af
{

std::unique_ptr<IPerceptionModule> make_people_count_module(const ModuleConfig& /*config*/)
{
  throw std::runtime_error("not implemented yet (planned as stage B milestone B4)");
}

} // namespace af
