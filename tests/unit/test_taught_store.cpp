#include "tiercel/taught_gestures.hpp"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

using Catch::Matchers::ContainsSubstring;

// Placeholder until B9.3: replace this file's contents with the real file tests.
TEST_CASE("The taught-gesture file is not implemented yet", "[taught][stub]")
{
  REQUIRE_THROWS_WITH(tc::taught::load_taught_file("unused.json"),
                      ContainsSubstring("not implemented yet (B9.3)"));
  REQUIRE_THROWS_WITH(tc::taught::save_taught_file("unused.json", tc::taught::TaughtFile{}),
                      ContainsSubstring("not implemented yet (B9.3)"));
  REQUIRE_THROWS_WITH(tc::taught::default_taught_path(), ContainsSubstring("not implemented yet (B9.3)"));
}
