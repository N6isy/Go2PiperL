from pathlib import Path
import subprocess

PACKAGE = Path(__file__).parents[1]


def test_native_duration_and_distinct_samples_gate_completion(tmp_path):
    source = tmp_path / "completion.cpp"
    source.write_text('''
#include <cassert>
#include "d1_ros2_control/segment_completion.hpp"
int main() {
  using d1_ros2_control::endpointStableSamples;
  assert(endpointStableSamples(true, false, true, 9) == 0);
  assert(endpointStableSamples(true, true, true, 0) == 1);
  assert(endpointStableSamples(true, true, false, 1) == 1);
  assert(endpointStableSamples(false, true, true, 2) == 0);
  assert(endpointStableSamples(true, true, true, 2) == 3);
}
''')
    binary = tmp_path / "completion"
    subprocess.run(["g++", "-std=c++17", "-I", str(PACKAGE / "include"),
                    str(source), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)


def test_controller_resets_native_clock_on_resend():
    source = (PACKAGE / "src" / "d1_joint_segment_controller.cpp").read_text()
    assert "latestFeedback(current, velocity, &endpoint_sequence)" in source
    assert "reached, now >= native_completion_time" in source
    assert "native_completion_time = now + std::chrono::milliseconds(duration_ms)" in source
