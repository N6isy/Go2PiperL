from pathlib import Path
import subprocess
import sys
import pytest
from piper_l_task.analysis_worker import AnalysisDaemon, AnalysisWorker


def test_worker_reuses_process_but_requires_success_for_every_new_analysis(tmp_path):
    script=tmp_path/'worker.py'
    script.write_text('''import json,sys
print(json.dumps(dict(ready=True,target=sys.argv[2])),flush=True)
n=0
for line in sys.stdin:
 r=json.loads(line)
 if r.get('close'):break
 n+=1
 print(json.dumps(dict(returncode=2 if r['argv']==['fail'] else 0,output=str(n))),flush=True)
''')
    worker=AnalysisWorker(sys.executable,script,'bowl',tmp_path/'vision.log')
    try:
        pid=worker.process.pid
        worker.analyze(['frame1'])
        with pytest.raises(RuntimeError,match='fresh visual analysis failed'):worker.analyze(['fail'])
        worker.analyze(['frame3'])
        assert worker.process.pid==pid
    finally:worker.close()
    assert worker.process.poll() is not None


def test_wrong_object_readiness_fails_closed_and_terminates_child(tmp_path):
    script=tmp_path/'worker.py'
    script.write_text('import json,time\nprint(json.dumps(dict(ready=True,target="wrong")),flush=True)\ntime.sleep(10)\n')
    with pytest.raises(RuntimeError,match='readiness mismatch'):
        AnalysisWorker(sys.executable,script,'bowl',tmp_path/'vision.log')


def test_daemon_socket_roundtrip_with_delegate_and_shared_worker(tmp_path, monkeypatch):
    root = Path(__file__).resolve().parents[1]
    stub_dir = tmp_path / 'tools'
    stub_dir.mkdir()
    script = stub_dir / 'stub_analyze.py'
    script.write_text(f'''import sys
sys.path.insert(0, {str(root / "tools")!r})
import analyze_tabletop as at

class DummyRuntime:
    def __init__(self, target):
        self.target = target

at._prepare_runtime = lambda target: DummyRuntime(target)
def fake_main(argv=None, runtime=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv == ['fail']:
        print('boom', file=sys.stderr)
        return 2
    print(f'ok:{{runtime.target if runtime else "cold"}}:{{",".join(argv)}}')
    return 0
at.main = fake_main

if __name__ == '__main__':
    if len(sys.argv) == 4 and sys.argv[1] == '--daemon-socket':
        at.daemon_socket(sys.argv[2], sys.argv[3])
    else:
        delegated = at._try_delegate_socket(sys.argv[1:])
        raise SystemExit(delegated if delegated is not None else fake_main())
''')
    sock_path = tmp_path / 'vision.sock'
    daemon = AnalysisDaemon(sys.executable, script, 'zucchini', sock_path, tmp_path / 'daemon.log')
    try:
        assert daemon.wait_ready(timeout=10.)
        env = {'PIPER_VISION_WORKER_SOCK': str(sock_path)}
        ok = subprocess.run([sys.executable, str(script), '--stage', 'coarse'], capture_output=True, text=True, env=env)
        assert ok.returncode == 0
        assert 'ok:zucchini:--stage,coarse' in ok.stdout

        bad = subprocess.run([sys.executable, str(script), 'fail'], capture_output=True, text=True, env=env)
        assert bad.returncode == 2
        assert 'boom' in bad.stderr

        monkeypatch.setenv('PIPER_VISION_WORKER_SOCK', str(sock_path))
        worker = AnalysisWorker(sys.executable, script, 'zucchini', tmp_path / 'worker.log')
        try:
            worker.analyze(['--stage', 'fine'])
            with pytest.raises(RuntimeError, match='fresh visual analysis failed'):
                worker.analyze(['fail'])
        finally:
            worker.close()
    finally:
        daemon.close()
    assert not sock_path.exists()

