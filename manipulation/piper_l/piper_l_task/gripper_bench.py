"""Restricted empty-jaw commissioning plan; metres, SDK force parameter in N."""
import math


def check_status(mode, width, flags):
    if mode != 'width' or not math.isfinite(width) or not 0 <= width <= .105:
        raise ValueError('width mode and finite plausible feedback required')
    if flags & 0x3F or not flags & 0x40 or flags & 0x80:
        raise ValueError('gripper protection/disabled/homing state')


def make_plan(mode, width, flags, maximum):
    check_status(mode,width,flags)
    if not math.isfinite(maximum) or not math.isclose(maximum,.1,abs_tol=1e-6):
        raise ValueError('verified original 100mm gripper required')
    if not .095 <= width <= .105:
        raise ValueError('start must be empty, near-open gripper; no automatic recovery')
    return ((.09,1.),(.095,1.))


def supported_cube_plan(mode, width, flags, maximum):
    """Nominal 60mm cube on a support; never a lift/force certification."""
    check_status(mode, width, flags)
    if not math.isfinite(maximum) or not math.isclose(maximum,.1,abs_tol=1e-6):
        raise ValueError('verified original 100mm gripper required')
    if not .09 <= width <= .105:
        raise ValueError('supported cube test requires near-open starting jaws')
    return ((.058, 1.), (.095, 1.))


def cube_contact_candidate(width):
    # A stopped jaw above the requested 58mm is only a contact candidate.
    # Operator observation is still required to establish an actual grasp.
    return math.isfinite(width) and .059 <= width <= .065
