import importlib.util
from pathlib import Path
import struct

spec=importlib.util.spec_from_file_location('relay',Path(__file__).resolve().parents[1]/'hardware/wifi/spdp_test_relay.py')
relay=importlib.util.module_from_spec(spec);spec.loader.exec_module(relay)

def packet(writer):
    body=b'\x00'*8+writer
    return b'RTPS'+b'\x00'*16+b'\x15\x01'+struct.pack('<H',len(body))+body

def test_discovery_only():
    assert relay.is_spdp(packet(b'\x00\x01\x00\xc2'))
    assert not relay.is_spdp(packet(b'\x00\x00\x01\xc2'))
    assert not relay.is_spdp(b'command')
    assert not relay.is_spdp(packet(b'\x00\x01\x00\xc2')+packet(b'\x00\x00\x01\xc2')[20:])
