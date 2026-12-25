import importlib.util
from pathlib import Path

path=Path(__file__).resolve().parents[1]/'wireless_preflight.py'
spec=importlib.util.spec_from_file_location('wireless_check',path)
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def valid():
    return dict(wireless_ips=['192.168.123.117'],link='Connected to aa\nfreq: 5180',
        reply_route=[{'dev':'wlan0'}],ccm=[{'driver':'ccm-aes-ce','priority':'2000'},
                                      {'driver':'ccm-aes-tegra','priority':'1000'}])


def test_valid_transport_not_motion():
    assert all(module.assess(valid(),'192.168.123.117').values())


def test_wrong_route_or_old_address_refused():
    record=valid(); record['reply_route']=[{'dev':'eth0'}]
    assert not all(module.assess(record,'192.168.123.117').values())
    assert not all(module.assess(valid(),'192.168.123.118').values())


def test_hardware_ccm_or_tied_priority_refused():
    record=valid(); record['ccm'][0]['priority']='300'
    assert not module.assess(record,'192.168.123.117')['cpu_ccm_selected']
    record=valid(); record['ccm'][1]['priority']='2000'
    assert not module.assess(record,'192.168.123.117')['cpu_ccm_selected']


def test_disconnected_refused():
    record=valid(); record['link']='Not connected.'
    assert not module.assess(record,'192.168.123.117')['associated_5ghz']
