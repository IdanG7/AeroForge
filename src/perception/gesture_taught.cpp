#include "gesture_taught.hpp"

#include <stdexcept>

namespace tc
{

// Stub: B9.4 replaces this with the module.
std::unique_ptr<IPerceptionModule> make_gesture_taught_module(const ModuleConfig&)
{
  throw std::logic_error("make_gesture_taught_module: not implemented yet (B9.4)");
}

} // namespace tc
