import importlib.util
from pathlib import Path
import socket
import struct
import sys

root=Path(__file__).resolve().parents[1]/'hardware/wifi'
sys.path.insert(0,str(root))
spec=importlib.util.spec_from_file_location('spdp',root/'spdp_discovery_relay.py')
relay=importlib.util.module_from_spec(spec);spec.loader.exec_module(relay)

def packet(writer=relay.SPDP_WRITER,ip='192.168.123.110',port=7458):
    loc=struct.pack('<iI',1,port)+b'\x00'*12+socket.inet_aton(ip)
    parameters=struct.pack('<HH',0x32,24)+loc+struct.pack('<HH',1,0)
    body=b'\x00\x00\x10\x00'+b'\x00'*4+writer+b'\x00'*8+b'\x00\x03\x00\x00'+parameters
    return b'RTPS'+b'\x00'*16+b'\x15\x05'+struct.pack('<H',len(body))+body

def test_locators():
    assert relay.spdp_locators(packet(),'192.168.123.110')=={7458}
    assert relay.spdp_locators(packet(),'192.168.123.111')==set()

def test_application_and_malformed_rejected():
    assert relay.spdp_locators(packet(writer=b'\x00\x00\x01\xc2'),'192.168.123.110') is None
    assert relay.spdp_locators(packet()[:-1],'192.168.123.110') is None
    assert relay.spdp_locators(b'command','192.168.123.110') is None
