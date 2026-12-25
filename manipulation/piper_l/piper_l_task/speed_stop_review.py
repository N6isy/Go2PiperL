"""Offline review of speed-fault stop options. Never sends or authorizes motion.

A positionally quiet history is evidence for a *candidate* hold response, not
proof that the reported speed is false or that a hardware hold will succeed.
"""
import math


def review_speed_stop(history,now):
    result=dict(task_must_stop=True,next_target_permitted=False,hardware_execution_permitted=False,
                hold_candidate=False,reason='insufficient recent physical feedback')
    recent=[s for s in history if now-.15<=min(s.source_times[1:4])<=now]
    if len(recent)<6:return result
    try:
        for s in recent:
            if (len(s.source_times)!=16 or any(not 0<=now-t<=.3 for t in s.source_times)
                or not all(s.enabled) or s.driver_fault or s.joint_fault
                or (s.ctrl_mode,s.arm_status,s.motion_mode,s.teach_status)!=(1,0,1,0)
                or any(not math.isfinite(v) for v in s.joints+s.motors+s.velocities)):
                result['reason']='fresh healthy enabled CAN/J required';return result
        span=min(recent[-1].source_times[1:4])-min(recent[0].source_times[1:4])
        if span<.1 or now-max(recent[-1].source_times[1:4])>.03:return result
        spread=max(max(s.joints[i] for s in recent)-min(s.joints[i] for s in recent) for i in range(6))
        motor_spread=max(max(s.motors[i] for s in recent)-min(s.motors[i] for s in recent) for i in range(6))
        result.update(controller_range_deg=math.degrees(spread),motor_range_deg=math.degrees(motor_spread),span_s=span)
        if max(spread,motor_spread)>math.radians(.15):
            result['reason']='position change rules out stationary hold precondition';return result
        if max(abs(v) for v in recent[-1].velocities)<=math.radians(25):
            result['reason']='not a reported-speed limit event';return result
        result.update(hold_candidate=True,reason='reported speed exceeded limit while both position sources stayed within0.15deg; hold response still requires protected hardware validation')
        return result
    except (ValueError,IndexError,TypeError):return result
