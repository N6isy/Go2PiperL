"""PiPER-specific Go2 deployment profile, command construction and DDS roles.

Pure helpers; no SDK, networking, subprocesses or motion on import.
Wireless setup remains owned by the existing integration/wireless runtime.
"""
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import re
import shlex
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
PRESERVED=('config/tcp_nominal_stock.json','config/grasp_sensor_calibration.json',
    'config/hand_eye_20261024.json','config/side_observation.json','config/fixed_carry.json',
    'config/d1_model_profiles.json','config/piper_l_finetune_overrides.json')


def clock_alignment(board_wall,before_wall,after_wall,elapsed):
    """Bound host offset over a measured SSH round trip, never assert NTP."""
    import math
    values=[board_wall,before_wall,after_wall,elapsed]
    if not all(math.isfinite(x)for x in values):return dict(verified=False,reason='invalid clock sample')
    offset_bounds=[before_wall-board_wall,after_wall-board_wall]
    good=(0<=elapsed<=1 and 0<=after_wall-before_wall<=1
        and abs((after_wall-before_wall)-elapsed)<.05
        and max(map(abs,offset_bounds))<=1)
    return dict(verified=good,offset_bounds_s=offset_bounds,roundtrip_s=elapsed,
        source='independent_ssh_clock_interval',ntp_synchronized=False)


def load(path=None):
    path=Path(path or ROOT/'config/go2_runtime.json').resolve();config=json.loads(path.read_text())
    if (config.get('schema_version')!=1 or config.get('arm_model')!='PIPER_L'
        or config.get('execution_location')!='board_local_can'):
        raise ValueError('PiPER-L board-local CAN profile required; no D1 backend or wireless CAN forwarding')
    root=path.parent.parent
    route=(root/config['routing_profile']).resolve()
    config['routing']=json.loads(route.read_text());config['_routing_file']=str(route)
    # 支持多同学通过环境变量（或 .env.local）动态覆盖本机网卡、本机IP、板端IP与ROS2路径，兼容旧配置零破坏
    if os.environ.get('GO2_BOARD_USER'):
        config['board_user']=os.environ['GO2_BOARD_USER'].strip()
    if os.environ.get('GO2_BOARD_IP'):
        config['routing']['board_wifi_ip']=os.environ['GO2_BOARD_IP'].strip()
    if os.environ.get('GO2_DEV_IP'):
        config['routing']['laptop_ip']=os.environ['GO2_DEV_IP'].strip()
    if os.environ.get('GO2_WIFI_IFACE'):
        config['routing']['laptop_interface']=os.environ['GO2_WIFI_IFACE'].strip()
    if os.environ.get('GO2_HOST_KEY_ALIAS'):
        config['host_key_alias']=os.environ['GO2_HOST_KEY_ALIAS'].strip()
    nav_override=os.environ.get('GO2_NAV_SETUP') or os.environ.get('GO2_SETUP')
    if nav_override:
        config['nav_setup']=nav_override.strip()
    config['_root']=str(root);config['_file']=str(path)
    for k in ('laptop_ip','board_wifi_ip'):
        ipaddress.IPv4Address(config['routing'][k])
    ipaddress.IPv4Address(config['wired_board_ip'])
    if not re.fullmatch(r'[A-Za-z0-9_-]+',config['board_user']):raise ValueError('invalid board user')
    if (config['ros_domain']!=0 or config['planner_domain']!=51
        or config['wrist_serial']!='233622079350' or not .5<=config['lease_timeout_s']<=2.):
        raise ValueError('reviewed domains, camera identity and bounded task lease required')
    if (config['wrist_port'],config['monitor_port'],config['front_port'])!=(8766,8768,5601):
        raise ValueError('existing camera API ports required; remote viewers use separate laptop forward ports')
    return config


def endpoint(config,link):
    if link not in ('wired','wireless'):raise ValueError('link must be wired/wireless')
    return config['board_user']+'@'+(config['routing']['board_wifi_ip']if link=='wireless'else config['wired_board_ip'])


def ssh(config,link,*,tty=False):
    return ['ssh','-S','none','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
        '-o','HostKeyAlias='+config['host_key_alias'],'-o','ConnectTimeout=5',
        '-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2']+(['-tt']if tty else [])+[endpoint(config,link)]


def remote_command(config,link,args,*,tty=False):
    return ssh(config,link,tty=tty)+[shlex.join([str(x)for x in args])]


def worker_argv(config,args,*,stdin=False,tty=False):
    runtime=config.get('board_runtime',{'kind':'host'})
    if runtime['kind']=='host':return list(map(str,args))
    if runtime['kind']!='docker'or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,62}',runtime.get('container')or ''):
        raise ValueError('explicit existing PiPER container required; no fallback to a D1 entrypoint/image')
    return ['docker','exec']+(['-i']if stdin else [])+(['-t']if tty else [])+[runtime['container'],*map(str,args)]


def cyclone_xml(config,link):
    route=config['routing'];interface=route['laptop_interface']if link=='wireless'else config['wired_laptop_interface']
    root=ET.Element('CycloneDDS');domain=ET.SubElement(root,'Domain',Id=str(config['ros_domain']))
    general=ET.SubElement(domain,'General');interfaces=ET.SubElement(general,'Interfaces')
    ET.SubElement(interfaces,'NetworkInterface',name=interface)
    ET.SubElement(general,'AllowMulticast').text='spdp'if link=='wireless'else 'true'
    discovery=ET.SubElement(domain,'Discovery');ET.SubElement(discovery,'ParticipantIndex').text='auto'
    ET.SubElement(discovery,'MaxAutoParticipantIndex').text='120'
    peers=ET.SubElement(discovery,'Peers')
    if link=='wireless':ET.SubElement(peers,'Peer',Address=route['board_wifi_ip']+':17400')
    ET.SubElement(peers,'Peer',Address='127.0.0.1')
    return ET.tostring(root,encoding='unicode')+'\n'


def require_diagnostic_route(config,link,interfaces,routes):
    expected=config['routing']['laptop_interface']if link=='wireless'else config['wired_laptop_interface']
    ready=any(i.get('ifname')==expected and 'UP'in i.get('flags',[])and any(
        a.get('family')=='inet'for a in i.get('addr_info',[]))for i in interfaces)
    if not ready:raise ValueError('诊断接口'+expected+'未启用或无IPv4：未执行对照，不能判断雷达/无线故障')
    if not routes or routes[0].get('dev')!=expected:
        raise ValueError('实际Go2路由不走所选'+link+'接口，未执行错误标记的对照')
    if link=='wired'and routes[0].get('gateway')==config['routing']['board_wifi_ip']:
        raise ValueError('有线对照仍经无线板端网关，先核对现有无线/32租约；不自动改路由')


def child_command(config,link,uri,args,*,role='go2'):
    """Source vendor setup FIRST, then apply the role's DDS configuration."""
    if not args:raise ValueError('child command required')
    if role=='go2':
        interface=config['routing']['laptop_interface']if link=='wireless'else config['wired_laptop_interface']
        script='set -eo pipefail; set +u; source "$1"; set -u; shift; export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID="$1" UNITREE_NET_IFACE="$2" CYCLONEDDS_URI="$3"; unset ROS_LOCALHOST_ONLY; shift 3; exec "$@"'
        return ['/bin/bash','--noprofile','--norc','-c',script,'go2-child',config['nav_setup'],
            str(config['ros_domain']),interface,str(uri),*map(str,args)]
    if role=='piper-plan':
        script='set -eo pipefail; set +u; source /opt/ros/humble/setup.bash; set -u; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID="$1" ROS_LOCALHOST_ONLY=1; unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; shift; exec "$@"'
        return ['/bin/bash','--noprofile','--norc','-c',script,'piper-planner',str(config['planner_domain']),*map(str,args)]
    raise ValueError('unknown DDS child role')


def preserved_hashes(root=ROOT):
    return {name:hashlib.sha256((Path(root)/name).read_bytes()).hexdigest()for name in PRESERVED}


def algorithm_hashes(root=ROOT):
    root=Path(root)
    files=[*root.glob('piper_l_task/*.py'),*root.glob('tools/*.py'),*root.glob('*.sh')]
    return {str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()for p in sorted(files)}


def require_mount(config):
    root=Path(config['_root']);q=json.loads((root/config['mount_qualification']).read_text())
    if q.get('kind')!='PIPER_L_GO2_INSTALLATION_QUALIFICATION' or q.get('verified')is not True:
        raise ValueError('Go2安装场景、机身碰撞与故障保持尚未验收；禁止沿用桌面场景自动运动。通信准备和只读检查可继续。')
    if q.get('preserved_sha256')!=preserved_hashes(root)or not q.get('evidence'):
        raise ValueError('Go2安装验收未绑定当前PiPER几何/标定/姿态及实测证据')
    if type(q.get('base_mode'))is not int or not {'go2_body_collision','mount_transform','fault_hold','stationary_grasp'}<=set(q.get('validated_items',[])):
        raise ValueError('Go2安装必须包含机身碰撞、安装关系、故障保持、静止抓取及对应基座模式的独立验收')
    # Evidence must be real files on this machine, never a bare permission bool.
    for entry in q['evidence']:
        p=(root/entry['file']).resolve();p.relative_to(root)
        if hashlib.sha256(p.read_bytes()).hexdigest()!=entry['sha256']:raise ValueError('Go2安装证据变化')
