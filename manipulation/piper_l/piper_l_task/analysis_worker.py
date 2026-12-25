"""One read-only vision process per task/fine-tune; bounded JSON protocol."""
import json
import os
from pathlib import Path
import selectors
import socket
import subprocess
import time


class AnalysisDaemon:
    """Background task-level read-only vision preload over a local Unix socket."""
    def __init__(self, python, script, target, sock_path, log_path, env=None):
        self.sock_path = Path(sock_path)
        self.sock_path.unlink(missing_ok=True)
        self.log = open(log_path, 'a', encoding='utf-8', buffering=1)
        self.process = subprocess.Popen(
            [str(python), str(script), '--daemon-socket', str(self.sock_path), str(target)],
            cwd=str(Path(script).resolve().parents[1]),
            stdin=subprocess.DEVNULL, stdout=self.log, stderr=self.log,
            text=True, env=env, start_new_session=True,
        )

    def wait_ready(self, timeout=60.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                return False
            if self.sock_path.exists():
                try:
                    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as cli:
                        cli.settimeout(5.)
                        cli.connect(str(self.sock_path))
                        with cli.makefile('rw', encoding='utf-8') as f:
                            f.write('{"ping":true}\n')
                            f.flush()
                            line = f.readline()
                        if line and json.loads(line).get('ready') is True:
                            return True
                except OSError:
                    pass
            time.sleep(0.15)
        return False

    def close(self):
        if self.sock_path.exists():
            try:
                with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as cli:
                    cli.settimeout(2.)
                    cli.connect(str(self.sock_path))
                    cli.sendall(b'{"close":true}\n')
            except OSError:
                pass
        if self.process is not None and self.process.poll() is None:
            try:
                self.process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
        self.sock_path.unlink(missing_ok=True)
        self.log.close()


class AnalysisWorker:
    def __init__(self,python,script,target,log,*,defer_ready=False):
        self.log=open(log,'x')
        self.process=None
        self.target=target
        self.ready=False
        self.sock_path=None
        shared_sock=os.environ.get('PIPER_VISION_WORKER_SOCK','')
        if shared_sock and Path(shared_sock).exists():
            self.sock_path=shared_sock
            if not defer_ready:self.wait_ready()
            return
        try:
            self.process=subprocess.Popen([str(python),str(script),'--worker',target],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,text=True,bufsize=1)
            if not defer_ready:self.wait_ready()
        except BaseException:
            self.close();raise

    def wait_ready(self):
        if self.ready:
            return
        if self.sock_path is not None:
            deadline = time.monotonic() + 45.
            while time.monotonic() < deadline:
                try:
                    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as cli:
                        cli.settimeout(5.)
                        cli.connect(self.sock_path)
                        with cli.makefile('rw', encoding='utf-8') as f:
                            f.write('{"ping":true}\n');f.flush()
                            resp = json.loads(f.readline() or '{}')
                        if resp == {'ready': True, 'target': self.target}:
                            self.ready = True
                            return
                        break
                except OSError:
                    time.sleep(0.1)
            raise RuntimeError('vision daemon readiness mismatch')
        if self.response(45.)!={'ready':True,'target':self.target}:
            raise RuntimeError('vision worker readiness mismatch')
        self.ready=True

    def response(self,timeout):
        with selectors.DefaultSelector() as selector:
            selector.register(self.process.stdout,selectors.EVENT_READ)
            if not selector.select(timeout):raise TimeoutError('read-only vision worker response timeout')
        line=self.process.stdout.readline()
        if not line:raise RuntimeError('read-only vision worker exited; see vision_worker.log')
        return json.loads(line)

    def analyze(self,args):
        self.wait_ready()
        if self.sock_path is not None:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as cli:
                cli.settimeout(30.)
                cli.connect(self.sock_path)
                with cli.makefile('rw', encoding='utf-8') as f:
                    f.write(json.dumps(dict(argv=list(map(str, args)))) + '\n');f.flush()
                    line = f.readline()
                if not line:
                    raise RuntimeError('read-only vision daemon closed unexpectedly')
                response = json.loads(line)
            print(response['output'], end='', flush=True)
            if response['returncode'] != 0:
                raise RuntimeError('fresh visual analysis failed; see observation/analysis/report.json')
            return
        self.process.stdin.write(json.dumps(dict(argv=list(map(str,args))))+'\n');self.process.stdin.flush()
        response=self.response(30.)
        print(response['output'],end='',flush=True)
        if response['returncode']!=0:raise RuntimeError('fresh visual analysis failed; see observation/analysis/report.json')

    def close(self):
        if self.process is not None:
            if self.process.poll() is None:
                try:
                    self.process.stdin.write('{"close":true}\n');self.process.stdin.flush()
                    self.process.wait(timeout=2.)
                except (BrokenPipeError,subprocess.TimeoutExpired):
                    self.process.terminate()
                    try:self.process.wait(timeout=2.)
                    except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
            self.process.stdin.close();self.process.stdout.close()
        self.log.close()
