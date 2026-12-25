import importlib.util
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]/'hardware/wifi'
sys.path.insert(0,str(root))
spec=importlib.util.spec_from_file_location('installer',root/'install_runtime.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)

def test_order_crypto_before_association_and_routing():
    units=module.units('board')
    assert 'Requires=go2-wireless-ccm.service' in units['go2-wireless-link.service']
    assert 'Requires=go2-wireless-link.service' in units['go2-wireless-board-routing.service']
    assert 'Requires=go2-wireless-board-routing.service' in units['go2-wireless-discovery.service']
    assert 'Type=notify' in units['go2-wireless-board-routing.service']

def test_laptop_installs_no_board_or_movement_services():
    units=module.units('laptop')
    assert list(units)==['go2-wireless-laptop-routing.service']
    assert '--role laptop --service' in next(iter(units.values()))
    assert all('D1' not in value and 'Sport' not in value and 'mission' not in value for value in units.values())
