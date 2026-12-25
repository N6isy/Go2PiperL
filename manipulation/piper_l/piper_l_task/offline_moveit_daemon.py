#!/usr/bin/env python3
"""Task-scoped isolated MoveIt (ROS_DOMAIN_ID=51) keep-alive & clean-scene reuse.

Eliminates repeated 9s cold-starts of ros2 launch offline_moveit.launch.py
within one task when the exact (URDF, SRDF) robot/camera/Go2 model signature
matches. Resets world/attached collision objects and restores the clean initial
AllowedCollisionMatrix before every lease, gated by an atomic lease barrier so
clients never connect to a retiring MoveIt instance.
"""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _parse_launch_args(argv):
    tcp_profile = ''
    camera_profile = ''
    visualize = 'false'
    for item in argv:
        if item.startswith('tcp_profile:='):
            tcp_profile = item.split(':=', 1)[1]
        elif item.startswith('camera_profile:='):
            camera_profile = item.split(':=', 1)[1]
        elif item.startswith('visualize:='):
            visualize = item.split(':=', 1)[1]
    return tcp_profile, camera_profile, visualize


def _model_signature(tcp_profile, camera_profile):
    tcp = json.loads(Path(tcp_profile).read_text())['flange_from_tcp'] if tcp_profile else None
    cam = None
    if camera_profile:
        raw_cam = json.loads(Path(camera_profile).read_text())
        meshes = []
        for m in raw_cam.get('meshes', []):
            mc = dict(m)
            mf = Path(mc['mesh_file'])
            if not mf.is_absolute():
                mf = ROOT / mf
            mc['mesh_file'] = str(mf.resolve())
            meshes.append(mc)
        cam = dict(
            boxes=raw_cam.get('boxes', []),
            meshes=meshes,
            base_obstacles=raw_cam.get('base_obstacles', []),
        )
    payload = json.dumps(dict(tcp=tcp, camera=cam), sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(payload.encode('utf-8')).hexdigest()


def _proc_alive(pid, start_ticks=None):
    try:
        stat = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        if stat[0] == 'Z':
            return False
        if start_ticks is not None and stat[19] != str(start_ticks):
            return False
        return True
    except OSError:
        return False


def _proc_start_ticks(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]
    except OSError:
        return None


def wait_for_active_lease(timeout=35.0):
    """Block MoveIt ROS2 clients until the current wrapper's `hold` lease is ready."""
    raw_dir = os.environ.get('PIPER_OFFLINE_MOVEIT_DIR', '').strip()
    if not raw_dir:
        return
    lease_file = Path(raw_dir) / 'lease_ready.json'
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if lease_file.is_file():
            try:
                info = json.loads(lease_file.read_text())
                if (_proc_alive(int(info['hold_pid']), info.get('hold_ticks'))
                        and _proc_alive(int(info['daemon_pid']), info.get('daemon_ticks'))):
                    return
            except (OSError, ValueError, KeyError):
                pass
        time.sleep(0.03)
    raise TimeoutError('offline MoveIt daemon lease did not become ready within timeout')


def _kill_daemon(state_dir):
    (state_dir / 'lease_ready.json').unlink(missing_ok=True)
    state_file = state_dir / 'state.json'
    if not state_file.is_file():
        return
    try:
        st = json.loads(state_file.read_text())
        pid = int(st['pid'])
        ticks = st.get('start_ticks')
    except (OSError, ValueError, KeyError):
        state_file.unlink(missing_ok=True)
        return
    if _proc_alive(pid, ticks):
        for sig, wait_s in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            if not _proc_alive(pid, ticks):
                break
            try:
                os.killpg(pid, sig)
            except OSError:
                break
            deadline = time.monotonic() + wait_s
            while time.monotonic() < deadline and _proc_alive(pid, ticks):
                time.sleep(0.05)
    state_file.unlink(missing_ok=True)
    (state_dir / 'initial_acm.json').unlink(missing_ok=True)


_ROS_HELPER = r"""
import json, os, sys, time
from pathlib import Path
if os.environ.get('ROS_DOMAIN_ID') != '51' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('offline_moveit_daemon requires ROS_DOMAIN_ID=51 and localhost')
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import PlanningSceneComponents, CollisionObject, AttachedCollisionObject, AllowedCollisionEntry
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene, GetStateValidity

mode = sys.argv[1]
acm_file = Path(sys.argv[2])

rclpy.init()
node = rclpy.create_node('piper_l_offline_moveit_daemon_ctl')
try:
    samples = []
    sub = node.create_subscription(JointState, '/piper_l/control/joint_states', lambda m: samples.append(m), qos_profile_sensor_data)
    act = ActionClient(node, MoveGroup, '/piper_l/move_action')
    get_sc = node.create_client(GetPlanningScene, '/piper_l/get_planning_scene')
    app_sc = node.create_client(ApplyPlanningScene, '/piper_l/apply_planning_scene')
    val_sc = node.create_client(GetStateValidity, '/piper_l/check_state_validity')

    def spin_wait(fut, timeout=5.0):
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        if not fut.done() or fut.result() is None:
            raise TimeoutError('MoveIt daemon service call timeout')
        return fut.result()

    deadline = time.monotonic() + (12.0 if mode == 'init' else 3.0)
    while not samples and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not samples:
        raise RuntimeError('mock joint_states unavailable')
    svc_timeout = 8.0 if mode == 'init' else 2.0
    if (not act.wait_for_server(timeout_sec=svc_timeout)
            or not get_sc.wait_for_service(timeout_sec=svc_timeout)
            or not app_sc.wait_for_service(timeout_sec=svc_timeout)
            or not val_sc.wait_for_service(timeout_sec=svc_timeout)):
        raise RuntimeError('MoveIt offline services unavailable')

    if mode == 'init':
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        acm = spin_wait(get_sc.call_async(req)).scene.allowed_collision_matrix
        acm_file.write_text(json.dumps(dict(
            entry_names=list(acm.entry_names),
            entry_values=[list(v.enabled) for v in acm.entry_values],
        )) + '\n')
    else:
        saved = json.loads(acm_file.read_text())
        req = GetPlanningScene.Request()
        req.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        )
        cur = spin_wait(get_sc.call_async(req)).scene
        upd = ApplyPlanningScene.Request()
        upd.scene.is_diff = True
        upd.scene.robot_state.is_diff = True
        world_ids = set(getattr(cur.world, 'collision_object_names', ()))
        for obj in getattr(cur.world, 'collision_objects', ()):
            world_ids.add(obj.id)
        attached_ids = set()
        for att in cur.robot_state.attached_collision_objects:
            rm_att = AttachedCollisionObject()
            rm_att.link_name = att.link_name
            rm_att.object.id = att.object.id
            rm_att.object.operation = CollisionObject.REMOVE
            upd.scene.robot_state.attached_collision_objects.append(rm_att)
            attached_ids.add(att.object.id)
        for wid in sorted(world_ids | attached_ids):
            rm_w = CollisionObject()
            rm_w.id = wid
            rm_w.operation = CollisionObject.REMOVE
            upd.scene.world.collision_objects.append(rm_w)
        upd.scene.allowed_collision_matrix.entry_names = list(saved['entry_names'])
        upd.scene.allowed_collision_matrix.entry_values = [
            AllowedCollisionEntry(enabled=list(row)) for row in saved['entry_values']
        ]
        if not spin_wait(app_sc.call_async(upd)).success:
            raise RuntimeError('failed resetting offline MoveIt planning scene')
finally:
    try:
        node.destroy_node()
    except Exception:
        pass
    if rclpy.ok():
        rclpy.shutdown()
"""


def _run_ros_ctl(mode, acm_file):
    env = dict(os.environ)
    for k in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        env.pop(k, None)
    env.update(ROS_DOMAIN_ID='51', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    r = subprocess.run(
        ['/bin/bash', '--noprofile', '--norc', '-c',
         'set -eo pipefail; set +u; source /opt/ros/humble/setup.bash; set -u; exec /usr/bin/python3 -c "$1" "$2" "$3"',
         'moveit-daemon-ctl', _ROS_HELPER, mode, str(acm_file)],
        cwd=ROOT, env=env, capture_output=True, text=True, timeout=25,
    )
    if r.returncode != 0:
        raise RuntimeError(f'offline MoveIt {mode} failed: {(r.stderr or r.stdout)[-800:]}')


def _write_atomic(path, payload):
    tmp = path.with_name(f'.{path.name}.{os.getpid()}.tmp')
    tmp.write_text(json.dumps(payload) + '\n')
    os.replace(tmp, path)


def _ensure_daemon(state_dir, launch_args):
    tcp_profile, camera_profile, _ = _parse_launch_args(launch_args)
    sig = _model_signature(tcp_profile, camera_profile)
    state_file = state_dir / 'state.json'
    acm_file = state_dir / 'initial_acm.json'

    if state_file.is_file() and acm_file.is_file():
        try:
            st = json.loads(state_file.read_text())
            if st.get('signature') == sig and _proc_alive(int(st['pid']), st.get('start_ticks')):
                _run_ros_ctl('reset', acm_file)
                return st, True
        except Exception as exc:
            print(f'offline_moveit_daemon reset fallback: {exc!r}', file=sys.stderr, flush=True)

    _kill_daemon(state_dir)
    env = dict(os.environ)
    for k in ('CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        env.pop(k, None)
    env.pop('PIPER_OFFLINE_MOVEIT_DIR', None)
    env.update(
        ROS_DOMAIN_ID='51', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        PYTHONPATH=str(ROOT) + os.pathsep + env.get('PYTHONPATH', ''),
    )
    log_path = state_dir / 'daemon_moveit.log'
    with log_path.open('a', encoding='utf-8') as log:
        proc = subprocess.Popen(
            ['/bin/bash', '--noprofile', '--norc', '-c',
             'set -eo pipefail; set +u; source /opt/ros/humble/setup.bash; set -u; exec ros2 launch "$1" "${@:2}"',
             'moveit-daemon-launch', str(ROOT / 'offline_moveit.launch.py'), *launch_args],
            cwd=ROOT, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    ticks = _proc_start_ticks(proc.pid)
    st = dict(pid=proc.pid, start_ticks=ticks, signature=sig, started_wall_s=time.time())
    state_file.write_text(json.dumps(st) + '\n')
    try:
        _run_ros_ctl('init', acm_file)
    except Exception:
        _kill_daemon(state_dir)
        raise
    return st, False


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in ('warmup', 'hold', 'stop'):
        raise SystemExit('usage: offline_moveit_daemon.py {warmup|hold|stop} [launch_args...]')
    cmd, rest = argv[0], argv[1:]
    raw_dir = os.environ.get('PIPER_OFFLINE_MOVEIT_DIR', '').strip()
    if not raw_dir:
        raise RuntimeError('PIPER_OFFLINE_MOVEIT_DIR required')
    state_dir = Path(raw_dir)
    state_dir.mkdir(parents=True, exist_ok=True)
    lock_f = (state_dir / 'daemon.lock').open('a')
    if cmd == 'stop':
        fcntl.flock(lock_f, fcntl.LOCK_EX)
        try:
            _kill_daemon(state_dir)
        finally:
            lock_f.close()
        return 0

    if cmd == 'warmup':
        fcntl.flock(lock_f, fcntl.LOCK_EX)
        try:
            _ensure_daemon(state_dir, rest)
        finally:
            lock_f.close()
        return 0

    # cmd == 'hold': clear stale barrier, ensure matching clean daemon, publish barrier, hold until SIGINT/SIGTERM
    done = False

    def _finish(*_):
        nonlocal done
        done = True

    signal.signal(signal.SIGINT, _finish)
    signal.signal(signal.SIGTERM, _finish)

    lease_file = state_dir / 'lease_ready.json'
    my_pid = os.getpid()
    my_ticks = _proc_start_ticks(my_pid)

    fcntl.flock(lock_f, fcntl.LOCK_EX)
    try:
        lease_file.unlink(missing_ok=True)
        st, reused = _ensure_daemon(state_dir, rest)
        _write_atomic(lease_file, dict(
            hold_pid=my_pid, hold_ticks=my_ticks,
            daemon_pid=st['pid'], daemon_ticks=st.get('start_ticks'),
            signature=st['signature'],
        ))
        print(json.dumps(dict(offline_moveit_daemon_reused=reused, pid=st['pid'], signature=st['signature'])), flush=True)
    finally:
        fcntl.flock(lock_f, fcntl.LOCK_UN)
        lock_f.close()

    try:
        while not done:
            if not _proc_alive(int(st['pid']), st.get('start_ticks')):
                return 1
            time.sleep(0.04)
        return 0
    finally:
        try:
            if lease_file.is_file() and json.loads(lease_file.read_text()).get('hold_pid') == my_pid:
                lease_file.unlink(missing_ok=True)
        except Exception:
            lease_file.unlink(missing_ok=True)


if __name__ == '__main__':
    raise SystemExit(main())
