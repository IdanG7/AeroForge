#include "aeroforge/assignment.hpp"

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace
{

using Matrix = std::vector<std::vector<double>>;

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

// Best (pair count, total cost) over every partial matching of allowed pairs.
void search(const Matrix& cost, double max_cost, size_t row, std::vector<bool>& used, int pairs, double total,
            std::pair<int, double>& best)
{
  if (row == cost.size())
  {
    if (pairs > best.first || (pairs == best.first && total < best.second))
    {
      best = {pairs, total};
    }
    return;
  }
  search(cost, max_cost, row + 1, used, pairs, total, best);
  for (size_t c = 0; c < cost[row].size(); ++c)
  {
    if (used[c] || !(cost[row][c] <= max_cost))
    {
      continue;
    }
    used[c] = true;
    search(cost, max_cost, row + 1, used, pairs + 1, total + cost[row][c], best);
    used[c] = false;
  }
}

std::pair<int, double> brute_force(const Matrix& cost, double max_cost)
{
  const size_t cols = cost.empty() ? 0 : cost.front().size();
  std::vector<bool> used(cols, false);
  std::pair<int, double> best{-1, 0.0};
  search(cost, max_cost, 0, used, 0, 0.0, best);
  return best;
}

} // namespace

TEST_CASE("an empty matrix gives an empty assignment", "[assignment]")
{
  CHECK(af::solve_assignment({}, 1.0).empty());
}

TEST_CASE("rows with zero columns are all unpaired", "[assignment]")
{
  const Matrix cost(3);
  CHECK(af::solve_assignment(cost, 1.0) == std::vector<int>{-1, -1, -1});
}

TEST_CASE("a single allowed cell is paired", "[assignment]")
{
  CHECK(af::solve_assignment({{0.5}}, 1.0) == std::vector<int>{0});
  CHECK(af::solve_assignment({{1.0}}, 1.0) == std::vector<int>{0});
}

TEST_CASE("a single forbidden cell is left unpaired", "[assignment]")
{
  CHECK(af::solve_assignment({{1.5}}, 1.0) == std::vector<int>{-1});
}

TEST_CASE("a 3x3 case where the greedy choice is wrong is solved optimally", "[assignment]")
{
  // Greedy takes (0,0)=1 first, then (2,2)=3 and (1,1)=9: total 13.
  // Optimal is (0,1)+(1,0)+(2,2) = 2 + 2 + 3 = 7.
  const Matrix cost = {{1.0, 2.0, 9.0}, {2.0, 9.0, 9.0}, {9.0, 9.0, 3.0}};
  CHECK(af::solve_assignment(cost, 100.0) == std::vector<int>{1, 0, 2});
}

TEST_CASE("more rows than columns leaves the worst row unpaired", "[assignment]")
{
  const Matrix cost = {{4.0, 1.0}, {2.0, 3.0}, {5.0, 6.0}};
  // Best two pairs: (0,1)=1 and (1,0)=2.
  CHECK(af::solve_assignment(cost, 100.0) == std::vector<int>{1, 0, -1});
}

TEST_CASE("more columns than rows pairs every row", "[assignment]")
{
  const Matrix cost = {{5.0, 1.0, 6.0}, {5.0, 2.0, 0.5}};
  // Best: (0,1)=1 and (1,2)=0.5.
  CHECK(af::solve_assignment(cost, 100.0) == std::vector<int>{1, 2});
}

TEST_CASE("a row with no allowed column is unpaired and the rest stay optimal", "[assignment]")
{
  const Matrix cost = {{0.9, 0.9, 0.9}, {0.4, 0.1, 0.5}, {0.2, 0.3, 0.6}};
  // Row 0 has nothing at or below 0.5. Rows 1 and 2: (1,1)+(2,0)=0.3 beats (1,0)+(2,1)=0.7.
  CHECK(af::solve_assignment(cost, 0.5) == std::vector<int>{-1, 1, 0});
}

TEST_CASE("more pairs win over a lower total cost", "[assignment]")
{
  // One pair (0,0)=0.0 costs less than two pairs, but two pairs must win.
  const Matrix cost = {{0.0, 0.5}, {0.5, 2.0}};
  CHECK(af::solve_assignment(cost, 1.0) == std::vector<int>{1, 0});
}

TEST_CASE("NaN and infinite costs are treated as forbidden", "[assignment]")
{
  const Matrix cost = {{kNaN, 0.2}, {kInf, kNaN}};
  CHECK(af::solve_assignment(cost, kInf) == std::vector<int>{1, -1});
  CHECK(af::solve_assignment({{-kInf}}, kInf) == std::vector<int>{-1});
}

TEST_CASE("a ragged matrix throws", "[assignment]")
{
  const Matrix cost = {{0.1, 0.2}, {0.3}};
  CHECK_THROWS_AS(af::solve_assignment(cost, 1.0), std::invalid_argument);
}

TEST_CASE("random matrices match a brute-force search", "[assignment]")
{
  std::mt19937 rng(12345);
  std::uniform_int_distribution<int> size_dist(1, 6);
  std::uniform_real_distribution<double> cost_dist(0.0, 1.0);
  const double max_cost = 0.7;

  for (int iteration = 0; iteration < 300; ++iteration)
  {
    const size_t rows = static_cast<size_t>(size_dist(rng));
    const size_t cols = static_cast<size_t>(size_dist(rng));
    Matrix cost(rows, std::vector<double>(cols));
    for (auto& row : cost)
    {
      for (double& c : row)
      {
        c = cost_dist(rng);
      }
    }

    const std::vector<int> result = af::solve_assignment(cost, max_cost);
    REQUIRE(result.size() == rows);

    std::vector<bool> used(cols, false);
    int pairs = 0;
    double total = 0.0;
    for (size_t r = 0; r < rows; ++r)
    {
      if (result[r] < 0)
      {
        continue;
      }
      REQUIRE(static_cast<size_t>(result[r]) < cols);
      const size_t c = static_cast<size_t>(result[r]);
      REQUIRE_FALSE(used[c]);
      REQUIRE(cost[r][c] <= max_cost);
      used[c] = true;
      ++pairs;
      total += cost[r][c];
    }

    const std::pair<int, double> expected = brute_force(cost, max_cost);
    CHECK(pairs == expected.first);
    CHECK(std::abs(total - expected.second) < 1e-9);
  }
}

TEST_CASE("Negative costs are matched optimally too", "[assignment]")
{
  // Row 0 prefers column 0 (-5), but giving it column 1 lets row 1 take -9: total -10 < -6
  const std::vector<std::vector<double>> cost = {{-5.0, -1.0}, {-9.0, -1.0}};
  const std::vector<int> got = af::solve_assignment(cost, 0.0);
  REQUIRE(got == std::vector<int>{1, 0});
}

TEST_CASE("Costs too large to add up are refused instead of looping forever", "[assignment][failure]")
{
  const double huge = std::numeric_limits<double>::max() / 2.0;
  const std::vector<std::vector<double>> cost = {{huge, 1.0}, {1.0, huge}};
  REQUIRE_THROWS_AS(af::solve_assignment(cost, std::numeric_limits<double>::infinity()),
                    std::invalid_argument);
}

TEST_CASE("A limit that is not a number forbids every pair", "[assignment]")
{
  const std::vector<std::vector<double>> cost = {{0.1, 0.2}, {0.3, 0.4}};
  const std::vector<int> got = af::solve_assignment(cost, std::numeric_limits<double>::quiet_NaN());
  REQUIRE(got == std::vector<int>{-1, -1});
}
