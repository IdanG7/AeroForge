#include "perception/gesture_taught.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using Catch::Matchers::ContainsSubstring;

// Placeholder until B9.4: replace this file's contents with the real module tests.
TEST_CASE("The taught-gesture module is not implemented yet", "[taught][stub]")
{
  REQUIRE_THROWS_WITH(tc::make_gesture_taught_module(tc::ModuleConfig{}),
                      ContainsSubstring("not implemented yet (B9.4)"));
}
