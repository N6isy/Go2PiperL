import importlib.util
from pathlib import Path
from types import SimpleNamespace
import pytest

spec=importlib.util.spec_from_file_location('boot',Path(__file__).resolve().parents[1]/'hardware/wifi/boot_ccm.py')
boot=importlib.util.module_from_spec(spec);spec.loader.exec_module(boot)

def result(code=0,out='Not connected.',err=''):
    return SimpleNamespace(returncode=code,stdout=out,stderr=err)

def test_waits_for_usb_enumeration():
    replies=iter([result(237,err='No such device (-19)'),result()])
    sleeps=[]
    boot.wait_disconnected(run=lambda *a,**k:next(replies),clock=lambda:0,sleep=sleeps.append)
    assert sleeps==[.5]

def test_refuses_already_associated():
    with pytest.raises(RuntimeError,match='disconnect'):
        boot.wait_disconnected(run=lambda *a,**k:result(out='Connected to AP'),clock=lambda:0)

def test_wait_is_bounded():
    clocks=iter([0,121])
    with pytest.raises(RuntimeError,match='deadline'):
        boot.wait_disconnected(run=lambda *a,**k:result(237,err='No such device'),clock=lambda:next(clocks))

def test_cold_boot_accepts_usb_enumeration_after_previous_deadline():
    clocks=iter([0,70])
    replies=iter([result(237,err='No such device (-19)'),result()])
    boot.wait_disconnected(run=lambda *a,**k:next(replies),
                           clock=lambda:next(clocks),sleep=lambda delay:None)
