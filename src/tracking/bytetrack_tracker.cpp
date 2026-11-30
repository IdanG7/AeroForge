// Multi-person tracking by detection and association (ByteTrack-style, native).
//
// Not implemented yet: this file is the placeholder for milestone B3 of
// plans/stage-b-perception.md. Configuring type `bytetrack` fails with a clear message.

#include "aeroforge/modules.hpp"

#include <stdexcept>

namespace af
{

std::unique_ptr<ITracker> make_bytetrack_tracker(const ModuleConfig& /*config*/)
{
  throw std::runtime_error("not implemented yet (planned as stage B milestone B3)");
}

} // namespace af
