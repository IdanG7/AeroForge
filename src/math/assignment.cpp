#include "aeroforge/assignment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace af
{

namespace
{

constexpr double kLargestCost = 1e100;

bool is_allowed(double c, double max_cost)
{
  return std::isfinite(c) && c <= max_cost;
}

// O(n^3) Hungarian algorithm with row/column potentials on a square matrix.
// Returns col_of_row[r] for every row r (0-based).
std::vector<size_t> hungarian(const std::vector<std::vector<double>>& a)
{
  const size_t n = a.size();
  const double inf = std::numeric_limits<double>::infinity();

  // 1-based working arrays; index 0 is a sentinel column.
  std::vector<double> u(n + 1, 0.0);
  std::vector<double> v(n + 1, 0.0);
  std::vector<size_t> p(n + 1, 0);   // p[j] = row matched to column j (1-based, 0 = none)
  std::vector<size_t> way(n + 1, 0); // previous column on the alternating path

  for (size_t i = 1; i <= n; ++i)
  {
    p[0] = i;
    size_t j0 = 0;
    std::vector<double> minv(n + 1, inf);
    std::vector<bool> used(n + 1, false);
    do
    {
      used[j0] = true;
      const size_t i0 = p[j0];
      double delta = inf;
      size_t j1 = 0;
      for (size_t j = 1; j <= n; ++j)
      {
        if (used[j])
        {
          continue;
        }
        const double cur = a[i0 - 1][j - 1] - u[i0] - v[j];
        if (cur < minv[j])
        {
          minv[j] = cur;
          way[j] = j0;
        }
        if (minv[j] < delta)
        {
          delta = minv[j];
          j1 = j;
        }
      }
      for (size_t j = 0; j <= n; ++j)
      {
        if (used[j])
        {
          u[p[j]] += delta;
          v[j] -= delta;
        }
        else
        {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);

    do
    {
      const size_t j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0);
  }

  std::vector<size_t> col_of_row(n, 0);
  for (size_t j = 1; j <= n; ++j)
  {
    col_of_row[p[j] - 1] = j - 1;
  }
  return col_of_row;
}

} // namespace

std::vector<int> solve_assignment(const std::vector<std::vector<double>>& cost, double max_cost)
{
  const size_t rows = cost.size();
  const size_t cols = rows == 0 ? 0 : cost.front().size();
  for (const auto& row : cost)
  {
    if (row.size() != cols)
    {
      throw std::invalid_argument("solve_assignment: rows have different lengths");
    }
  }

  std::vector<int> result(rows, -1);
  const size_t n = std::max(rows, cols);
  if (rows == 0 || cols == 0)
  {
    return result;
  }

  // Largest magnitude among allowed costs, to size the penalty for forbidden cells.
  double largest = 0.0;
  for (const auto& row : cost)
  {
    for (const double c : row)
    {
      if (is_allowed(c, max_cost))
      {
        largest = std::max(largest, std::abs(c));
      }
    }
  }
  // The solver adds and subtracts up to n penalties; beyond this size those sums stop being
  // finite and the search would not end
  if (largest > kLargestCost)
  {
    throw std::invalid_argument("solve_assignment: allowed costs must not exceed 1e100 in magnitude");
  }
  // Any total of allowed costs lies in [-n * largest, n * largest], so one forbidden cell
  // must cost more than the whole span of that range.
  const double big = 2.0 * (static_cast<double>(n) * largest + 1.0);

  std::vector<std::vector<double>> square(n, std::vector<double>(n, big));
  for (size_t r = 0; r < rows; ++r)
  {
    for (size_t c = 0; c < cols; ++c)
    {
      if (is_allowed(cost[r][c], max_cost))
      {
        square[r][c] = cost[r][c];
      }
    }
  }

  const std::vector<size_t> col_of_row = hungarian(square);
  for (size_t r = 0; r < rows; ++r)
  {
    const size_t c = col_of_row[r];
    if (c < cols && is_allowed(cost[r][c], max_cost))
    {
      result[r] = static_cast<int>(c);
    }
  }
  return result;
}

} // namespace af
