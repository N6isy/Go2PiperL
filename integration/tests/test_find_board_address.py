import importlib.util
import ipaddress
from pathlib import Path
import pytest

spec=importlib.util.spec_from_file_location('find_board',Path(__file__).resolve().parents[1]/'hardware/wifi/find_board_address.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def address(prefix=24):return [{'addr_info':[dict(family='inet',scope='global',local='192.168.123.111',prefixlen=prefix)]}]


def test_no_automatic_wide_or_ambiguous_discovery():
    assert str(m.lan(address()).network)=='192.168.123.0/24'
    for records in (address(16),[],address()+address()):
        with pytest.raises(ValueError):m.lan(records)


def test_only_requested_mac_in_same_network_can_match():
    rows=[dict(dst='192.168.123.120',lladdr='90:DE:80:4E:33:B7',state=['REACHABLE']),
          dict(dst='192.168.123.117',lladdr='90:de:80:4e:33:b7',state=['FAILED']),
          dict(dst='192.168.124.120',lladdr='90:de:80:4e:33:b7',state=['STALE']),
          dict(dst='192.168.123.1',lladdr='00:11:22:33:44:55',state=['REACHABLE'])]
    assert m.matches(rows,'90:de:80:4e:33:b7',ipaddress.ip_network('192.168.123.0/24'))==[
        dict(ip='192.168.123.120',state=['REACHABLE'])]
