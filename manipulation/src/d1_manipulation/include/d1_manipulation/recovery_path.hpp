#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace d1_manipulation
{
// Sampling is for validation, not a requirement to dispatch every sample.
inline std::vector<std::vector<double>> sampleRecoveryLeg(
  const std::vector<double>& start, const std::vector<double>& end, double step)
{
  if (start.empty() || start.size() != end.size() || !std::isfinite(step) || step <= 0.0)
    throw std::invalid_argument("invalid recovery leg dimensions or sampling step");
  double delta = 0.0;
  for (std::size_t i = 0; i < start.size(); ++i) {
    if (!std::isfinite(start[i]) || !std::isfinite(end[i]))
      throw std::invalid_argument("non-finite recovery joint position");
    delta = std::max(delta, std::abs(end[i] - start[i]));
  }
  const auto count = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(delta / step)));
  std::vector<std::vector<double>> result;
  result.push_back(start);
  for (std::size_t n = 1; n <= count; ++n) {
    auto sample = end;
    if (n != count) {
      for (std::size_t i = 0; i < start.size(); ++i)
        sample[i] = start[i] + (end[i] - start[i]) * static_cast<double>(n) / count;
    }
    result.push_back(std::move(sample));
  }
  return result;
}

// Only skip waypoints when the SAME native joint interpolation is validated.
// A failed shortcut keeps the original detour; there is no endpoint fallback.
template<typename Validate>
inline std::vector<std::vector<double>> compactRecoveryPath(
  const std::vector<double>& initial,
  const std::vector<std::vector<double>>& waypoints, double max_delta,
  Validate validate)
{
  if (!std::isfinite(max_delta) || max_delta <= 0.0 || initial.empty())
    throw std::invalid_argument("invalid recovery shortcut bound");
  for (const auto& waypoint : waypoints)
    (void)sampleRecoveryLeg(initial, waypoint, max_delta);
  std::vector<std::vector<double>> result;
  auto from = initial;
  std::size_t next = 0;
  while (next < waypoints.size()) {
    bool found = false;
    for (std::size_t end = waypoints.size(); end > next; --end) {
      const auto& target = waypoints[end - 1];
      double delta = 0.0;
      for (std::size_t j = 0; j < from.size(); ++j)
        delta = std::max(delta, std::abs(target[j] - from[j]));
      if (delta > max_delta || !validate(from, target)) continue;
      result.push_back(target);
      from = target;
      next = end;
      found = true;
      break;
    }
    if (!found) throw std::runtime_error("no collision-free bounded recovery leg");
  }
  return result;
}
}  // namespace d1_manipulation
