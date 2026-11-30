#pragma once

// Helpers shared by the taught-gestures sources (teaching and the file). Internal: not installed,
// not part of the public contract in include/tiercel/taught_gestures.hpp.

#include "tiercel/taught_gestures.hpp"

#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace tc::taught::detail
{

// The factors of section 2.4: raw tolerance = max(1.5 * spread, 3 * jitter)
inline constexpr double kSpreadFactor = 1.5;
inline constexpr double kJitterFactor = 3.0;

// Difference of one feature, wrapped when it is an angle
inline double feature_difference(size_t index, double a, double b)
{
  return is_angle_feature(index) ? wrap_degrees(a - b) : a - b;
}

// Median of a non-empty list; the mean of the two middle values when the count is even
inline double median_of(std::vector<double> v)
{
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 == 1 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

// How much of a text from outside goes into a message
inline constexpr size_t kMaxQuotedBytes = 48;

// Text from the file or from the caller, made safe to put in a message (and so in a log line):
// printable ASCII only, and short
inline std::string quoted(const std::string& text, size_t limit = kMaxQuotedBytes)
{
  std::string out;
  for (size_t i = 0; i < text.size() && i < limit; ++i)
  {
    const auto c = static_cast<unsigned char>(text[i]);
    out += (c >= 0x20 && c <= 0x7e) ? static_cast<char>(c) : '?';
  }
  if (text.size() > limit)
  {
    out += "...";
  }
  return "'" + out + "'";
}

// Creates `path` as a new file holding `bytes`. Never opens a name that is already there: a file, a
// folder, or a symbolic link (also a dangling one) at `path` is left alone, and false is returned.
// True when the file was created and written. Throws std::runtime_error for any other failure,
// after removing what it had created.
bool write_new_file(const std::filesystem::path& path, const std::string& bytes);

// Moves the file `from` to the name `to` only if nothing is at `to`, as one step of the file
// system, so that of two processes moving to the same free name one gets false. False, with
// both names left as they were, when `to` is taken (by a file, a folder or a symbolic link).
// Throws std::runtime_error for any other failure.
bool move_to_free_name(const std::filesystem::path& from, const std::filesystem::path& to);

} // namespace tc::taught::detail
