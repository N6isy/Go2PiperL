import importlib.util
import json
from pathlib import Path
import pytest

root=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('routing',root/'hardware/wifi/routing_lease.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

def config():return json.loads((root/'hardware/wifi/routing.json').read_text())

def test_board_route_is_one_host_no_gateway_change():
    pairs=module.route_pairs(config(),'board')
    assert pairs==[(['ip','route','add','192.168.123.111/32','dev','wlan0'],
                    ['ip','route','del','192.168.123.111/32','dev','wlan0'])]

def test_laptop_route_only_internal_peer():
    pairs=module.route_pairs(config(),'laptop')
    assert pairs[0][0]==['ip','route','add','192.168.123.161/32','via','192.168.123.117','dev','wlp4s0']
    assert 'default' not in repr(pairs)

def test_board_arp_separates_same_subnet_nics_and_restores_original_values():
    pairs=module.arp_pairs(config(),'board',lambda key:'0')
    assert len(pairs)==4
    assert all('conf.all.'not in repr(pair)for pair in pairs)
    assert (['sysctl','-w','net.ipv4.conf.eth0.arp_ignore=1'],
            ['sysctl','-w','net.ipv4.conf.eth0.arp_ignore=0'])in pairs
    assert module.arp_pairs(config(),'laptop',lambda key:pytest.fail('laptop unchanged'))==[]
    assert module.arp_pairs(config(),'board',lambda key:'8'if key.endswith('arp_ignore')else'2')==[]

@pytest.mark.parametrize('bad',['127.0.0.1','239.255.0.1','8.8.8.8','192.168.123.117'])
def test_invalid_internal_peer_refused(bad):
    c=config();c['internal_peers']=[bad]
    with pytest.raises(ValueError):module.validate(c)
