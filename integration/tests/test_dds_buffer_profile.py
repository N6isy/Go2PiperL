"""Validate the profile without creating DDS participants or ROS nodes."""
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "manipulation/deploy/fastdds_robot.xml"


def test_profile_keeps_builtin_transports_and_bounded_buffers():
    root = ET.parse(PROFILE).getroot()
    ns = {"dds": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    participant = root.find("dds:participant", ns)
    assert participant.attrib["is_default_profile"] == "true"
    rtps = participant.find("dds:rtps", ns)
    assert int(rtps.find("dds:sendSocketBufferSize", ns).text) == 1048576
    assert int(rtps.find("dds:listenSocketBufferSize", ns).text) == 4194304
    assert rtps.find("dds:useBuiltinTransports", ns) is None
    assert root.find("dds:transport_descriptors", ns) is None


def test_humble_fastdds_actually_loads_default_buffers(tmp_path):
    include = Path("/opt/ros/humble/include/fastrtps")
    if not shutil.which("g++") or not include.exists():
        pytest.skip("ROS Humble development headers/compiler not installed")
    source = tmp_path / "validate.cpp"
    source.write_text('''
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <cstdlib>
int main(int argc, char** argv) {
  using namespace eprosima::fastdds::dds;
  if (argc != 2) return 2;
  setenv("FASTRTPS_DEFAULT_PROFILES_FILE", argv[1], 1);
  auto* factory = DomainParticipantFactory::get_instance();
  if (factory->load_profiles() != ReturnCode_t::RETCODE_OK) return 3;
  const auto& qos = factory->get_default_participant_qos();
  return qos.transport().send_socket_buffer_size == 1048576 &&
         qos.transport().listen_socket_buffer_size == 4194304 ? 0 : 4;
}
''')
    binary = tmp_path / "validate"
    subprocess.run(["g++", "-std=c++17", f"-I{include}",
                    "-I/opt/ros/humble/include/fastcdr", str(source),
                    "-L/opt/ros/humble/lib", "-Wl,-rpath,/opt/ros/humble/lib",
                    "-lfastrtps", "-lfastcdr", "-o", str(binary)], check=True)
    subprocess.run([str(binary), str(PROFILE)], check=True, timeout=10)
