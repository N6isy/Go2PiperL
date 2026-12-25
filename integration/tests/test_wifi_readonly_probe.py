import importlib.util
from pathlib import Path

ROOT=Path(__file__).parents[1]
spec=importlib.util.spec_from_file_location('wifi_probe',ROOT/'hardware/wifi/readonly_probe.py')
probe=importlib.util.module_from_spec(spec);spec.loader.exec_module(probe)


def test_missing_usb_and_fake_mt7612u_are_reported_without_settings(tmp_path):
    assert probe.usb_devices(tmp_path) == []
    dev=tmp_path/'1-2';dev.mkdir()
    (dev/'idVendor').write_text('0e8d');(dev/'idProduct').write_text('7612')
    (dev/'speed').write_text('480')
    devices=probe.usb_devices(tmp_path)
    assert devices[0]['id']=='0e8d:7612' and devices[0]['speed_mbps']=='480'


def test_collect_uses_only_readonly_commands(monkeypatch):
    calls=[]
    def fake(argv):
        calls.append(argv)
        return {'stdout':'','returncode':0}
    monkeypatch.setattr(probe,'command',fake)
    monkeypatch.setattr(probe,'usb_devices',lambda:[])
    result=probe.collect()
    assert result['settings_applied'] is False and result['hardware_motion_sent'] is False
    for argv in calls:
        assert argv[0] in ('modinfo','modprobe','lsusb','ip','nmcli','iw','rfkill')
        if argv[0]=='modprobe':assert '-n' in argv
        if argv[0]=='nmcli':assert argv[-2:]==['device','status']
        assert not any(word in argv for word in ('connect','modify','down','off','sudo'))


def test_no_overwrite_report(tmp_path):
    target=tmp_path/'data.json';target.write_text('old')
    assert probe.main(['--output',str(target)]) == 1
    assert target.read_text() == 'old'
