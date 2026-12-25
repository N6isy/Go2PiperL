#!/usr/bin/env python3
"""User-terminal preparation: sudo remains interactive; no robot control."""
import argparse
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json,os,secrets,subprocess,threading,time
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.go2_runtime import load,endpoint,remote_command


def check_wireless(config):
    routing=config['routing']
    interface=routing['laptop_interface']
    address=routing['laptop_ip']
    raw=subprocess.check_output(['ip','-j','-4','address','show','dev',interface],text=True,timeout=5)
    actual=[entry['local'] for link in json.loads(raw) for entry in link.get('addr_info',[])]
    if address not in actual:
        raise ValueError(f'开发机无线接口 {interface} 当前 IPv4 {actual}，项目要求 {address}。'
                         '请核对路由器 DHCP 预约并重新关联 Wi-Fi。')
    board=routing['board_wifi_ip']
    routes=json.loads(subprocess.check_output(['ip','-j','route','get',board],text=True,timeout=5))
    if not routes or routes[0].get('dev')!=interface or routes[0].get('prefsrc')!=address:
        raise ValueError(f'到板端 {board} 的路由未使用约定的 Wi-Fi 接口及源地址。')
    command=remote_command(config,'wireless',['true'])
    print(f'等待板端无线 SSH（{board}，冷启动最长约 3 分钟）。',flush=True)
    deadline=time.monotonic()+180
    transient=('Connection timed out','No route to host','Connection refused','Network is unreachable')
    while True:
        result=subprocess.run(command,text=True,capture_output=True,timeout=8,
                              env={**os.environ,'LC_ALL':'C'})
        if result.returncode==0:return
        error=result.stderr.strip()
        if not any(reason in error for reason in transient):
            raise ValueError(f'无线 SSH 校验失败（{board}）：{error}')
        if time.monotonic()>=deadline:
            raise ValueError(f'等待无线 SSH 超时（{board}）：{error}。请按手册检查板端启动服务。')
        time.sleep(3)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,required=True)
    p.add_argument('--transport',choices=('wired','wireless'),default='wireless')
    a=p.parse_args(argv)
    c=load(a.config);arm=str(Path(c['board_repo'])/'manipulation/piper_l')
    if a.transport=='wireless':
        try:
            check_wireless(c)
        except (ValueError,OSError,subprocess.SubprocessError) as exc:
            print(f'无线准备未开始：{exc}',file=sys.stderr)
            return 2
    token=secrets.token_urlsafe(24)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def do_GET(self):
            if self.path!='/'+token:self.send_error(404);return
            body=json.dumps(dict(utc_s=time.time())).encode()
            self.send_response(200);self.send_header('Content-Length',str(len(body)))
            self.end_headers();self.wfile.write(body)
    # Loopback only, carried through SSH; no LAN time endpoint or credentials.
    server=ThreadingHTTPServer(('127.0.0.1',18869),Handler)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    import shlex
    command=shlex.join(['sudo','bash',arm+'/tools/prepare_go2_host.sh',
        '--utc-epoch',str(int(time.time())),'--clock-url','http://127.0.0.1:18869/'+token,
        '--confirm','NO_MOTION_HOST_PREPARE'])
    try:
        print('板端准备：以下 sudo 提示输入板端 lzq 密码。',flush=True)
        result=subprocess.call(['ssh','-S','none','-t','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
            '-o','ExitOnForwardFailure=yes','-o','ConnectTimeout=5','-o','HostKeyAlias='+c['host_key_alias'],
            '-R','127.0.0.1:18869:127.0.0.1:18869',endpoint(c,a.transport),command])
        if result:return result
    finally:server.shutdown();server.server_close()
    if subprocess.call(['systemctl','is-active','--quiet','go2-wireless-laptop-routing.service']):
        print('开发机路由准备：以下 sudo 提示输入开发机 liuzeqi 密码。',flush=True)
        result=subprocess.call(['sudo','systemctl','start','go2-wireless-laptop-routing.service'])
        if result:return result
    print('两端系统准备完成；没有使能或移动机器人。',flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())
