"""Reject occasional unsynchronized/duplicate pairs without killing acquisition."""
import math
from collections import deque


STATIONARY_RANGE_RAD = math.radians(.15)
# Motor encoder CAN feedback is quantized to 0.001 rad (~0.0573 deg);
# 3-LSB stationary servo jitter (0.003 rad ~= 0.1719 deg) on J6 occurs even when
# all six joint angles are 0.000 deg. Keep the 0.15 deg joint gate strict while
# allowing up to 0.25 deg (~4 LSB) on raw motor feedback.
MOTOR_STATIONARY_RANGE_RAD = math.radians(.25)


def exposure_motion(trace):
    import numpy as np
    ranges = np.ptp(np.asarray(trace),axis=0)
    if np.max(ranges[:6]) > STATIONARY_RANGE_RAD:
        return 'joint_range_exceeded', ranges
    if np.max(ranges[6:]) > MOTOR_STATIONARY_RANGE_RAD:
        return 'motor_range_exceeded', ranges
    return None, ranges


def stationary_history_span(camera_status):
    """Keep the original exposure/stationarity limits at a slower USB rate."""
    fps=camera_status.get('stream',{}).get('fps')
    if fps is None:return .4
    if not isinstance(fps,(int,float))or not math.isfinite(fps)or fps<=0:
        raise ValueError('invalid camera frame rate')
    # Existing max exposure age(.5) plus required stationary span(.4).
    return .5+.4 if fps<15 else .4


def validate_snapshot_frame_timing(metadata, received_wall_s, *, max_source_skew_s=.5, max_transfer_s=5.):
    """Distinguish RealSense/host clock alignment from snapshot HTTP transfer.

    The camera process records frame_received_wall_s when it actually obtains
    the pixels, *before* the HTTP handler serializes/copies the NPZ payload.
    Using the HTTP client's receive completion time as a frame timestamp can
    reject genuinely synchronized RGB-D on the slow Go2 board.  Keep the
    original strict half-second sensor-vs-host skew and an independent bound
    on transport, then still match against the actual CAN exposure history.
    """
    stamp = metadata.get('frame_stamp_s')
    from_camera = metadata.get('frame_received_wall_s')
    if from_camera is None:
        # Older camera services have no independently trusted receipt time.
        # Do not silently relax the earlier half-second rule for them.
        from_camera = received_wall_s
        independent = False
    else:
        independent = True
    if not all(isinstance(x, (int, float)) and math.isfinite(x)
               for x in (stamp, from_camera, received_wall_s)):
        raise ValueError('camera timestamp metadata missing or non-finite')
    source_skew = from_camera - stamp
    transfer_s = received_wall_s - from_camera
    if not -.05 <= source_skew <= max_source_skew_s:
        raise ValueError('camera frame timestamp is stale or not host-synchronized: '
                         f'source_skew_s={source_skew:.3f}; transport_s={transfer_s:.3f}')
    if independent and not -.05 <= transfer_s <= max_transfer_s:
        raise ValueError('camera snapshot transfer wall-clock interval invalid: '
                         f'transport_s={transfer_s:.3f}')
    return dict(camera_source_skew_s=source_skew, snapshot_transport_s=transfer_s,
                camera_server_receipt_verified=independent)


class SavedCameraFrame:
    """Own pixels before buffering; never pin RealSense SDK frame-pool slots."""
    def __init__(self,frame):
        import numpy as np
        self.pixels=np.asanyarray(frame.get_data()).copy()
        self.stamp=frame.get_timestamp();self.domain=str(frame.get_frame_timestamp_domain())
        self.profile=frame.profile
    def get_data(self):return self.pixels
    def get_timestamp(self):return self.stamp
    def get_frame_timestamp_domain(self):return self.domain


class PairingGuard:
    def __init__(self,started,max_gap_s=.03,max_invalid_s=2.):
        self.last_good=started;self.last_color=-math.inf;self.rejected=0
        self.max_gap=max_gap_s;self.max_invalid=max_invalid_s

    def accept(self,color_s,depth_s,color_domain,depth_domain,now):
        valid=(math.isfinite(color_s) and math.isfinite(depth_s) and min(color_s,depth_s)>=0
            and color_domain==depth_domain and abs(color_s-depth_s)<=self.max_gap
            and color_s>self.last_color)
        if valid:
            self.last_good=now;self.last_color=color_s;return True
        self.rejected+=1
        if now-self.last_good>=self.max_invalid:
            raise RuntimeError('no new synchronized RGB-D pair for2s; acquisition stopped')
        return False


class D1CapturePairing:
    """Reuse D1's actual fresh-pair selector for its USB2 capture profile.

    Preview phase pairing is recorded explicitly; this does not establish
    stationary arm history or authorize a hardware perception observation.
    """
    def __init__(self,started,parameters):
        from d1_perception_adapter.rgbd_pairing import TimedFrame,select_fresh_rgbd_pair
        self.Frame=TimedFrame;self.select_pair=select_fresh_rgbd_pair
        self.parameters=parameters;self.started=started;self.last_good=started
        self.colors=deque(maxlen=8);self.depths=deque(maxlen=8)
        self.last_color=-math.inf;self.last_depth=-math.inf;self.rejected=0
        self.evidence=None

    def select(self,color,depth,now):
        c=color.get_timestamp()*.001;d=depth.get_timestamp()*.001
        if (str(color.get_frame_timestamp_domain())!=str(depth.get_frame_timestamp_domain())
                or not all(math.isfinite(x)for x in (c,d))):return None
        if c>self.last_color and(not self.colors or c>self.colors[-1].stamp_s):self.colors.append(self.Frame(now,c,color))
        if d>self.last_depth and(not self.depths or d>self.depths[-1].stamp_s):self.depths.append(self.Frame(now,d,depth))
        p=self.parameters
        pair=self.select_pair([x for x in self.colors if x.stamp_s>self.last_color],
            [x for x in self.depths if x.stamp_s>self.last_depth],started_s=self.started,
            strict_tolerance_s=p['sync_tolerance_s'],phase_tolerance_s=p['phase_pairing_tolerance_s'],
            arrival_tolerance_s=p['phase_pairing_arrival_tolerance_s'],minimum_phase_pairs=p['phase_pairing_min_pairs'],
            phase_consistency_s=p['phase_pairing_consistency_s'])
        if pair:
            self.last_color=pair.color.get_timestamp()*.001;self.last_depth=pair.depth.get_timestamp()*.001
            self.last_good=now
            self.evidence=dict(policy='D1',mode=pair.mode,stamp_delta_s=pair.stamp_delta_s,
                arrival_delta_s=pair.arrival_delta_s,phase_pair_count=pair.phase_pair_count,
                stationary_arm_verified=False)
            # D1 starts a fresh request window for every observation. Do not
            # carry the leftover candidates into the next preview selection.
            self.colors.clear();self.depths.clear();self.started=now
            return pair.color,pair.depth
        self.rejected+=1
        if now-self.last_good>p['fresh_frame_timeout_s']:
            raise RuntimeError('D1 fresh RGB-D pairing timed out; '+str(dict(color_s=c,depth_s=d,
                signed_phase_s=c-d,last_color_s=self.last_color,last_depth_s=self.last_depth)))
        return None
