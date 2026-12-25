#!/usr/bin/env python3
"""Read-only Go2 base/localization observer; no publishers, clients or actions."""
import argparse
import json
import math
import os
from pathlib import Path
import time

RL_STATE_DEFAULT_PATH = Path('/tmp/go2_rl_bridge_state.json')
RL_CALF_INDICES = (2, 5, 8, 11)


def evaluate_rl_prone_stationary(
    bridge_state,
    lowstate_snapshot,
    now_mono,
    now_wall,
    *,
    base_mode=7,
    max_age_s=0.5,
    max_calf_rad=-2.40,
    max_dq_rps=0.20,
):
    """Dual-verified RL prone gate: all 5 checks must pass before lease_ready can succeed."""
    if not isinstance(bridge_state, dict) or not isinstance(lowstate_snapshot, dict):
        return (False, None)
    wall_ts = bridge_state.get('wall_ts')
    fsm = bridge_state.get('fsm')
    if wall_ts is None or not math.isfinite(float(wall_ts)):
        return (False, None)
    if not (0.0 <= float(now_wall) - float(wall_ts) <= float(max_age_s)):
        return (False, None)
    if fsm is None or int(fsm) != 0:
        return (False, None)
    rx_mono = lowstate_snapshot.get('rx_mono')
    if rx_mono is None or not math.isfinite(float(rx_mono)):
        return (False, None)
    if not (0.0 <= float(now_mono) - float(rx_mono) <= float(max_age_s)):
        return (False, None)
    calf_q = lowstate_snapshot.get('calf_q', [])
    leg_dq = lowstate_snapshot.get('leg_dq', [])
    if len(calf_q) != 4 or len(leg_dq) < 12:
        return (False, None)
    vals = [float(x) for x in list(calf_q) + list(leg_dq[:12])]
    if not all(math.isfinite(v) for v in vals):
        return (False, None)
    if not all(float(q) <= float(max_calf_rad) for q in calf_q):
        return (False, None)
    if max(abs(float(d)) for d in leg_dq[:12]) > float(max_dq_rps):
        return (False, None)
    sport = dict(mode=int(base_mode), error_code=0, velocity=[0.0, 0.0, 0.0], yaw_speed=0.0)
    return (True, sport)


def stationary(state):
    if state is None:return False
    v=state.get('velocity',[]);yaw=state.get('yaw_speed')
    return (state.get('error_code')==0 and len(v)>=3 and yaw is not None
        and all(math.isfinite(x)for x in v[:3]+[yaw])
        and abs(v[0])<=.02 and abs(v[1])<=.02 and abs(v[2])<=.05 and abs(yaw)<=.05)


def lease_ready(record,now,base_mode,*,min_steady_s=2.0,max_age_s=0.5):
    at=record.get('observed_mono');state=record.get('sport')
    modes=base_mode if isinstance(base_mode,(tuple,list,set,frozenset)) else (base_mode,)
    return (at is not None and 0<=now-at<=float(max_age_s) and record.get('sport_fresh')is True
        and record.get('steady_s',0)>=float(min_steady_s) and stationary(state)and state.get('mode') in modes)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=3);p.add_argument('--min-steady',type=float,default=2.08)
    p.add_argument('--watch',action='store_true');a=p.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseWithCovarianceStamped
    backend=os.environ.get('GO2_MOTION_BACKEND','').strip().lower()
    use_rl=(backend=='rl')
    rl_state_path=Path(os.environ.get('GO2_RL_BRIDGE_STATE_FILE',str(RL_STATE_DEFAULT_PATH)))
    rclpy.init();node=rclpy.create_node('piper_go2_readonly_observer');latest={};received={};since=None
    def pose(m):
        latest['localization']=dict(frame=m.header.frame_id,x=m.pose.pose.position.x,y=m.pose.pose.position.y,
            note='topic reception only; map alignment/accuracy not certified');received['localization']=time.monotonic()
    subscriptions=[node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',pose,10)]
    if use_rl:
        from unitree_go.msg import LowState
        def lowstate(m):
            try:
                latest['lowstate']=dict(
                    rx_mono=time.monotonic(),
                    calf_q=[float(m.motor_state[i].q) for i in RL_CALF_INDICES],
                    leg_dq=[float(m.motor_state[i].dq) for i in range(12)],
                )
                received['lowstate']=latest['lowstate']['rx_mono']
            except Exception:
                return
        subscriptions.append(node.create_subscription(LowState,'/lf/lowstate',lowstate,qos_profile_sensor_data))
    else:
        from unitree_go.msg import SportModeState
        def sport(m):
            latest['sport']=dict(mode=int(m.mode),error_code=int(m.error_code),velocity=[float(x)for x in m.velocity],yaw_speed=float(m.yaw_speed));received['sport']=time.monotonic()
        subscriptions.append(node.create_subscription(SportModeState,'/lf/sportmodestate',sport,qos_profile_sensor_data))
    start=time.monotonic();a.output.parent.mkdir(parents=True,exist_ok=True)
    try:
        while rclpy.ok()and(a.watch or time.monotonic()-start<a.seconds):
            rclpy.spin_once(node,timeout_sec=.1);now=time.monotonic()
            if use_rl:
                bridge_state=None
                if rl_state_path.is_file():
                    try:
                        bridge_state=json.loads(rl_state_path.read_text(encoding='utf-8'))
                    except Exception:
                        bridge_state=None
                ok,rl_sport=evaluate_rl_prone_stationary(bridge_state,latest.get('lowstate'),now,time.time(),base_mode=7)
                fresh=ok
                if ok:
                    latest['sport']=rl_sport
                else:
                    latest.pop('sport',None)
            else:
                fresh='sport'in received and now-received['sport']<=.5
            if not fresh or not stationary(latest.get('sport')):since=None
            elif since is None:since=now
            record=dict(latest,observed_mono=now,sport_fresh=fresh,steady_s=0 if since is None else now-since,
                localization_fresh='localization'in received and now-received['localization']<=1.,motion_commands_sent=False)
            temp=a.output.with_suffix('.new');temp.write_text(json.dumps(record)+'\n');temp.replace(a.output)
            if not a.watch and record['sport_fresh'] and record['steady_s']>=float(a.min_steady):
                break
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':raise SystemExit(main())
