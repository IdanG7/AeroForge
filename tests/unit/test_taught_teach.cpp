#include "tiercel/taught_gestures.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using Catch::Matchers::ContainsSubstring;

// Placeholder until B9.2: replace this file's contents with the real teaching tests.
TEST_CASE("Teaching is not implemented yet", "[taught][stub]")
{
  REQUIRE_THROWS_WITH(tc::taught::TeachSession("wing_up_left", tc::taught::Setup{}),
                      ContainsSubstring("not implemented yet (B9.2)"));
}
