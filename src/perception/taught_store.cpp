#include "tiercel/taught_gestures.hpp"

#include <stdexcept>

namespace tc::taught
{

// Stubs: B9.3 replaces these with loading, validation and atomic saving.

TaughtFile load_taught_file(const std::string&)
{
  throw std::logic_error("tc::taught::load_taught_file: not implemented yet (B9.3)");
}

void save_taught_file(const std::string&, const TaughtFile&)
{
  throw std::logic_error("tc::taught::save_taught_file: not implemented yet (B9.3)");
}

std::string default_taught_path()
{
  throw std::logic_error("tc::taught::default_taught_path: not implemented yet (B9.3)");
}

} // namespace tc::taught
