#include "tiercel/taught_gestures.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using Catch::Matchers::ContainsSubstring;

// Placeholder until B9.1: replace this file's contents with the real feature tests.
TEST_CASE("Taught features are not implemented yet", "[taught][stub]")
{
  REQUIRE_THROWS_WITH(tc::taught::features(tc::Keypoints{}, 0.3),
                      ContainsSubstring("not implemented yet (B9.1)"));
  REQUIRE_THROWS_WITH(tc::taught::distance(tc::taught::TaughtGesture{}, tc::taught::FeatureVector{}),
                      ContainsSubstring("not implemented yet (B9.1)"));
}
