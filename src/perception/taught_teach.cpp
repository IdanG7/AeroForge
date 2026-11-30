#include "tiercel/taught_gestures.hpp"

#include <stdexcept>

namespace tc::taught
{

// Stubs: B9.2 replaces these with the teaching session.

struct TeachSession::Impl
{
};

TeachSession::TeachSession(std::string, Setup, TaughtFile)
{
  throw std::logic_error("tc::taught::TeachSession: not implemented yet (B9.2)");
}

TeachSession::~TeachSession() = default;

void TeachSession::start_demonstration(double)
{
  throw std::logic_error("tc::taught::TeachSession::start_demonstration: not implemented yet (B9.2)");
}

void TeachSession::add(double, const PerceptionOutput&)
{
  throw std::logic_error("tc::taught::TeachSession::add: not implemented yet (B9.2)");
}

void TeachSession::end_demonstration()
{
  throw std::logic_error("tc::taught::TeachSession::end_demonstration: not implemented yet (B9.2)");
}

void TeachSession::discard_last()
{
  throw std::logic_error("tc::taught::TeachSession::discard_last: not implemented yet (B9.2)");
}

TeachReport TeachSession::report() const
{
  throw std::logic_error("tc::taught::TeachSession::report: not implemented yet (B9.2)");
}

} // namespace tc::taught
