"""Offline raw-CAN evidence. Never grants motion or corrects feedback values."""
import bisect
import math
import struct


def analyze_first_target(rows):
    frames = sorted((r for r in rows if r.get('kind') == 'can_rx'),
                    key=lambda r: r['kernel_wall'])
    def selected(can_id):
        return [r for r in frames if int(r['id'], 16) == can_id
                and not any(r.get(k, False) for k in ('error', 'remote', 'extended', 'fd'))
                and len(bytes.fromhex(r['data'])) == 8]
    commands = [selected(i) for i in (0x155, 0x156, 0x157)]
    if any(not group for group in commands):
        raise ValueError('three captured joint command IDs required; API log is insufficient')
    command = [group[0] for group in commands]
    if not all(r.get('received') is False for r in command):
        raise ValueError('joint commands must be identified as local CAN echo')
    start = min(r['kernel_wall'] for r in command)
    end = max(r['kernel_wall'] for r in command)
    if end-start > .02:
        raise ValueError('first command batch spans more than20ms')
    stop = next((r for r in selected(0x150) if r['kernel_wall'] > start
                 and bytes.fromhex(r['data'])[0] == 1), None)
    deadline = min(start+.2, stop['kernel_wall'] if stop else start+.2)
    axes = []
    for axis in range(6):
        qframes = [r for r in selected(0x2A5+axis//2) if r.get('received') is True]
        motor = [r for r in selected(0x251+axis) if r.get('received') is True]
        prior = [r for r in qframes if r['kernel_wall'] < start]
        if not prior or not motor:
            raise ValueError('pre-command controller and motor feedback required')
        before = prior[-1]
        if start-before['kernel_wall'] > .02:
            raise ValueError('pre-command controller feedback older than20ms')
        def angle(r):
            return struct.unpack('>ii', bytes.fromhex(r['data']))[axis % 2]*.001
        candidates = [r for r in qframes if end <= r['kernel_wall'] < deadline]
        if not candidates:
            raise ValueError('no controller feedback between target and stop')
        event = max(candidates, key=lambda r: abs(angle(r)-angle(before)))
        mtimes = [r['kernel_wall'] for r in motor]
        def motor_at(t):
            index = bisect.bisect_right(mtimes, t)-1
            if index < 0 or t-mtimes[index] > .02:
                raise ValueError('motor feedback not time-aligned within20ms')
            return motor[index]
        mb, ma = motor_at(before['kernel_wall']), motor_at(event['kernel_wall'])
        def position(r):
            return math.degrees(struct.unpack('>hhi', bytes.fromhex(r['data']))[2]*.001)
        qdelta, mdelta = angle(event)-angle(before), position(ma)-position(mb)
        axes.append(dict(joint=axis+1, controller_before_deg=angle(before),
            controller_after_deg=angle(event), controller_delta_deg=qdelta,
            motor_delta_deg=mdelta, delta_disagreement_deg=qdelta-mdelta,
            event_after_first_command_ms=(event['kernel_wall']-start)*1000,
            motor_age_at_event_ms=(event['kernel_wall']-ma['kernel_wall'])*1000,
            controller_raw_before=before['data'], controller_raw_after=event['data'],
            motor_raw_before=mb['data'], motor_raw_after=ma['data']))
    targets = [v*.001 for r in command
               for v in struct.unpack('>ii', bytes.fromhex(r['data']))]
    modes = [dict(after_command_ms=(r['kernel_wall']-start)*1000, data=r['data'])
             for r in selected(0x151) if start-.8 <= r['kernel_wall'] < deadline]
    return dict(status='OFFLINE_EVIDENCE_ONLY_NOT_MOTION_ACCEPTANCE',
        target_from_local_can_echo_deg=targets, command_batch_span_ms=(end-start)*1000,
        damped_stop_after_command_ms=(stop['kernel_wall']-start)*1000 if stop else None,
        axes=axes, mode_frames=modes,
        error_frames=sum(bool(r.get('error')) for r in frames),
        physical_motion_measured=False, root_cause_confirmed=False,
        note='Motor telemetry is a second reported signal, not independent optical metrology. '
             'Local CAN echo proves host transmission, not firmware interpretation. '
             'Each axis uses its largest pre-stop controller departure, not a common instant.')
