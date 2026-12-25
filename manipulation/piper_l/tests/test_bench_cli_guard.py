from pathlib import Path
import subprocess
import sys
import pytest


@pytest.mark.parametrize('stage,speed', [('home','1'),('prepare','5'),('incremental','5')])
def test_uncommissioned_execute_paths_rejected_before_sdk_and_can(stage,speed,tmp_path):
    script = Path(__file__).resolve().parents[1]/'tools'/'run_bench_home.py'
    output = tmp_path/'must_not_exist.jsonl'
    result = subprocess.run([sys.executable,str(script),'--channel','can0',
                             '--stage',stage,'--speed-percent',speed,'--execute',
                             '--confirm','SUPERVISED_PIPER_L_ZERO_HOLD',
                             '--output',str(output)],capture_output=True,text=True,timeout=3.)
    assert result.returncode == 2
    assert 'only 1% prepare/incremental paths commissioned' in result.stderr
    assert not output.exists()


def test_restart_zero_requires_checked_path_before_opening_can(tmp_path):
    script=Path(__file__).resolve().parents[1]/'tools'/'run_bench_home.py'
    output=tmp_path/'no_write.jsonl'
    result=subprocess.run([sys.executable,str(script),'--channel','can0','--stage','restart-zero',
        '--execute','--confirm','SUPERVISED_PIPER_L_ZERO_HOLD','--output',str(output)],
        capture_output=True,text=True,timeout=3)
    assert result.returncode==2 and 'self-collision report' in result.stderr
    assert not output.exists()
