import importlib.util,json,sys,hashlib,subprocess
from pathlib import Path
from types import SimpleNamespace
import pytest

ROOT=Path(__file__).resolve().parents[1]/'hardware/wifi';sys.path.insert(0,str(ROOT))
from routing_lease import validate
spec=importlib.util.spec_from_file_location('update_routes',ROOT/'update_routing_config.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def profile():
    d=json.loads((ROOT/'routing.json').read_text());d['laptop_ip']='192.168.123.110';return d


def test_address_change_requires_live_address_and_preserves_peers():
    old=profile();new={**old,'laptop_ip':'192.168.123.111'}
    assert set(m.plan(old,new,'laptop',['192.168.123.111'],validate))=={'laptop_ip'}
    with pytest.raises(ValueError,match='live'):m.plan(old,new,'laptop',['192.168.123.110'],validate)
    with pytest.raises(ValueError,match='only verified'):
        m.plan(old,{**new,'internal_peers':['192.168.123.162']},'laptop',['192.168.123.111'],validate)


def test_stale_or_unprivileged_apply_has_zero_service_calls(tmp_path):
    (tmp_path/'routing.json').write_text(json.dumps(profile()));calls=[]
    with pytest.raises(RuntimeError,match='sudo'):
        m.apply_profile(profile(),expected_sha='x',confirm='WIRED_RECOVERY_PRESENT',prefix=tmp_path,run=lambda *a,**k:calls.append(a),euid=lambda:1000)
    with pytest.raises(RuntimeError,match='changed'):
        m.apply_profile(profile(),expected_sha='x',confirm='WIRED_RECOVERY_PRESENT',prefix=tmp_path,run=lambda *a,**k:calls.append(a),euid=lambda:0)
    assert not calls


def test_failed_start_restores_original_config_and_active_service(tmp_path):
    prefix=tmp_path/'runtime';prefix.mkdir();old=(json.dumps(profile())+'\n').encode()
    (prefix/'routing.json').write_bytes(old)
    (prefix/'managed-install.json').write_text(json.dumps(dict(role='laptop',units=['go2-wireless-laptop-routing.service'])))
    calls=[];fail=[True]
    def run(argv,**kw):
        calls.append(argv)
        if argv[:2]==['systemctl','start']and fail[0]:
            fail[0]=False;raise subprocess.CalledProcessError(1,argv)
        return SimpleNamespace(returncode=0)
    with pytest.raises(subprocess.CalledProcessError):
        m.apply_profile({**profile(),'laptop_ip':'192.168.123.111'},expected_sha=hashlib.sha256(old).hexdigest(),
            confirm='WIRED_RECOVERY_PRESENT',prefix=prefix,run=run,euid=lambda:0)
    assert (prefix/'routing.json').read_bytes()==old
    assert len(list((tmp_path/'go2-wireless-backups').glob('*/routing.json')))==1
    assert calls[-1]==['systemctl','start','go2-wireless-laptop-routing.service']
    assert all(cmd[0]=='systemctl'for cmd in calls)
