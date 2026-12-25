"""Normal power-on eligibility, distinct from outgoing target limits."""
import math
from .bench_restart import restart_start


def normal_boot(state, width_m):
    """Only a quiet, fully disabled, healthy folded standby is a normal boot."""
    if (list(state.get('enabled',())) != [False]*6
        or state.get('ctrl_mode') != 0 or state.get('arm_status') != 0
        or state.get('motion_mode') not in (0, 1, 255) or state.get('teach_status') != 0
        or state.get('driver_fault') is not False or state.get('joint_fault') is not False):
        raise RuntimeError('不属于正常上电失能状态；电子停止、示教、混合使能或故障不自动复位重试')
    _quiet_folded_feedback(state,width_m)


def stopped_recovery(state,width_m):
    """Explicit recover may reset a quiet folded electronic stop, not drive faults."""
    enabled=list(state.get('enabled',()))
    if (enabled not in ([False]*6,[True]*6)
        or state.get('ctrl_mode') not in (0, 1) or state.get('arm_status') != 1
        or state.get('motion_mode') not in (0, 1, 255) or state.get('teach_status') != 0
        or state.get('driver_fault')is not False or state.get('joint_fault')is not False):
        raise RuntimeError('电子停止恢复需要无驱动/关节故障、无示教且使能状态一致；不清除其他故障')
    _quiet_folded_feedback(state,width_m)


def _quiet_folded_feedback(state,width_m):
    joints=state.get('joints',());motors=state.get('motors',());velocity=state.get('velocities',())
    if (any(len(v)!=6 for v in (joints,motors,velocity))
        or any(not math.isfinite(x) for v in (joints,motors,velocity) for x in v)
        or max(abs(v) for v in velocity)>math.radians(.5)):
        raise RuntimeError('恢复需要完整、静止的关节和电机反馈')
    restart_start(joints)
    # The recorded folded boot includes negative J2 / positive J3. These are
    # measured starts, not SDK targets. recovery_segments generates legal
    # targets from this exact pose; the complete path is checked separately.
    if not isinstance(width_m,(int,float)) or not math.isfinite(width_m) or width_m<0:
        raise RuntimeError('恢复需要有效夹爪开度反馈，用于实际路径几何；不操作夹爪')


def preparation_healthy(state, *, reset_wait=False):
    """Configuration may change standby/enable, but may never clear a fault."""
    if reset_wait:
        # Only the existing bounded reset wait owns transient 0/1/5 states.
        # Driver protection and every transport/watchdog check remain active.
        if state.driver_fault or state.arm_status not in (0,1,5):
            raise RuntimeError('unexpected protection during reset')
        return
    if (state.arm_status!=0 or state.teach_status!=0 or state.ctrl_mode not in (0,1)
        or state.driver_fault or state.joint_fault):
        raise RuntimeError('正常上电准备出现故障或示教状态；不复位、不自动重试')
