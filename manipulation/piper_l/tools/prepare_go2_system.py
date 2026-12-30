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
    board=routing['board_wifi_ip']
    routes=json.loads(subprocess.check_output(['ip','-j','route','get',board],text=True,timeout=5))
    if not routes or not routes[0].get('dev') or not routes[0].get('prefsrc'):
        raise ValueError(f'本机未找到通往板端 {board} 的有效网络路由，请先连接实验室 Wi-Fi。')
    actual_dev=str(routes[0]['dev'])
    actual_ip=str(routes[0]['prefsrc'])
    if actual_dev=='lo' or actual_ip=='127.0.0.1':
        raise ValueError(f'到板端 {board} 的路由指向环回口 lo，请检查本机 Wi-Fi 连接。')
    print(f'本机无线出接口: {actual_dev} ({actual_ip}) -> 板端 {board}',flush=True)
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
            raise ValueError(f'无线 SSH 校验失败（{board}）：{error}（首次接入请先运行 ./go2piper.sh setup 配置免密与指纹）')
        if time.monotonic()>=deadline:
            raise ValueError(f'等待无线 SSH 超时（{board}）：{error}。请检查板端开机状态或确认板端已部署通用多机 Wi-Fi 路由（./go2piper.sh board-net-setup）。')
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
    has_laptop_unit=subprocess.run(
        ['systemctl','list-unit-files','go2-wireless-laptop-routing.service'],
        text=True,capture_output=True,check=False
    )
    if 'go2-wireless-laptop-routing.service' in (has_laptop_unit.stdout or ''):
        if subprocess.call(['systemctl','is-active','--quiet','go2-wireless-laptop-routing.service']):
            print('开发机可选旧版路由服务准备：以下 sudo 提示输入本机密码。',flush=True)
            result=subprocess.call(['sudo','systemctl','start','go2-wireless-laptop-routing.service'])
            if result:return result
    else:
        print('本机未安装旧版 SportMode 路由服务（RL 主力模式无需安装），跳过本机路由服务启动。',flush=True)
    print('两端系统准备完成；没有使能或移动机器人。',flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())
