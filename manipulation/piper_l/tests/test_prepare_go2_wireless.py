import json
import subprocess
from types import SimpleNamespace

import pytest

from tools import prepare_go2_system as prepare


@pytest.fixture
def config():
    return {
        'routing': {'laptop_ip': '192.168.123.111', 'laptop_interface': 'wlp4s0',
                    'board_wifi_ip': '192.168.123.117'},
        'host_key_alias': '192.168.123.18',
        'board_user': 'lzq',
    }


def test_wrong_dhcp_lease_blocks_before_ssh(monkeypatch, config):
    address = [{'addr_info': [{'local': '192.168.123.110'}]}]
    monkeypatch.setattr(subprocess, 'check_output', lambda *_a, **_k: json.dumps(address))
    monkeypatch.setattr(subprocess, 'run', lambda *_a, **_k: pytest.fail('SSH should not run'))
    with pytest.raises(ValueError, match='192.168.123.110'):
        prepare.check_wireless(config)


@pytest.mark.parametrize('interface', ['wlp4s0', 'enp3s0'])
def test_wireless_requires_wifi_route_and_verified_ssh(monkeypatch, config, interface):
    replies = iter([
        [{'addr_info': [{'local': '192.168.123.111'}]}],
        [{'dev': interface, 'prefsrc': '192.168.123.111'}],
    ])
    monkeypatch.setattr(subprocess, 'check_output', lambda *_a, **_k: json.dumps(next(replies)))
    calls = []
    monkeypatch.setattr(subprocess, 'run',
                        lambda argv, **_k: calls.append(argv) or SimpleNamespace(returncode=0))
    if interface != 'wlp4s0':
        with pytest.raises(ValueError, match='路由'):
            prepare.check_wireless(config)
        assert not calls
        return
    prepare.check_wireless(config)
    assert len(calls) == 1
    assert 'StrictHostKeyChecking=yes' in calls[0]
    assert calls[0][-2:] == ['lzq@192.168.123.117', 'true']


def test_wifi_boot_retry_does_not_retry_host_key_failure(monkeypatch, config):
    checks=iter([[{'addr_info':[{'local':'192.168.123.111'}]}],
                 [{'dev':'wlp4s0','prefsrc':'192.168.123.111'}]])
    replies=iter([SimpleNamespace(returncode=255,stderr='No route to host'),
                  SimpleNamespace(returncode=255,stderr='Host key verification failed.')])
    monkeypatch.setattr(subprocess,'check_output',lambda *_a,**_k:json.dumps(next(checks)))
    monkeypatch.setattr(subprocess,'run',lambda *_a,**_k:next(replies))
    waits=[]
    monkeypatch.setattr(prepare.time,'sleep',waits.append)
    with pytest.raises(ValueError,match='Host key verification failed'):
        prepare.check_wireless(config)
    assert waits==[3]
