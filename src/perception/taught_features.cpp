#include "tiercel/taught_gestures.hpp"

#include <stdexcept>

namespace tc::taught
{

// Stubs: B9.1 replaces these with the feature vector and the distance.

std::optional<std::array<double, kFeatureCount>> features(const Keypoints&, double)
{
  throw std::logic_error("tc::taught::features: not implemented yet (B9.1)");
}

double distance(const TaughtGesture&, const std::array<double, kFeatureCount>&)
{
  throw std::logic_error("tc::taught::distance: not implemented yet (B9.1)");
}

} // namespace tc::taught
