#pragma once

#include <vector>

namespace tc
{

// Minimum-cost assignment of rows to columns (Hungarian / Kuhn-Munkres).
//
// cost[r][c] is the cost of pairing row r with column c. All rows must have the same length;
// otherwise std::invalid_argument is thrown. The matrix may be rectangular or empty.
//
// A pair is allowed only if its cost is finite and not greater than max_cost. Pairs with a
// NaN or infinite cost, or a cost greater than max_cost, are forbidden. Each row and each
// column is used at most once. Among all sets of allowed pairs, the result has the largest
// number of pairs, and among those the smallest total cost.
//
// A max_cost that is NaN forbids every pair. Allowed costs larger than 1e100 in magnitude
// cannot be summed reliably and throw std::invalid_argument.
//
// Returns one entry per row: the column that row is paired with, or -1 if it is unpaired.
std::vector<int> solve_assignment(const std::vector<std::vector<double>>& cost, double max_cost);

} // namespace tc
