#pragma once
#include <chrono>

namespace d1_ros2_control
{
// A near-target feedback sample is not an acknowledgement that the native
// timed segment has finished. In particular, small recovery waypoints are
// already inside the endpoint tolerance before the servo starts moving.
inline int endpointStableSamples(
  bool reached, bool native_duration_complete, bool fresh_sample, int previous)
{
  if (!native_duration_complete || !reached) return 0;
  return fresh_sample ? previous + 1 : previous;
}
}  // namespace d1_ros2_control
