"""Raw Sport diagnostics only; never selects or publishes motion commands."""
import math


def finite(value):
    try:
        number = float(value)
    except (ValueError, TypeError):
        return None
    return number if math.isfinite(number) else None


def vector(values):
    return [finite(value) for value in values]


def sport_feedback_record(state):
    imu = state.imu_state
    q = vector(imu.quaternion)
    rpy = vector(imu.rpy)
    yaw = None
    if len(q) == 4 and all(v is not None for v in q):
        norm = math.sqrt(sum(v*v for v in q))
        if norm > 1e-6:
            w, x, y, z = (v/norm for v in q)
            yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    difference = (math.atan2(math.sin(yaw-rpy[2]), math.cos(yaw-rpy[2]))
                  if yaw is not None and len(rpy) == 3 and rpy[2] is not None else None)
    stamp = getattr(state, 'stamp', None)
    return {
        'sport_state_stamp': ([int(stamp.sec), int(stamp.nanosec)] if stamp else None),
        'sport_position_xyz': vector(state.position),
        # Keep raw values, not a projection assumed to be true displacement.
        'sport_velocity_raw_mps': vector(state.velocity),
        'sport_rpy_rad': rpy,
        'sport_quaternion_wxyz': q,
        'sport_quaternion_yaw_rad': yaw,
        'sport_yaw_difference_rad': difference,
        'sport_yaw_speed_raw_rps': finite(state.yaw_speed),
        'sport_mode': int(state.mode),
        'sport_gait_type': int(state.gait_type),
        'sport_error_code': int(state.error_code),
        'sport_foot_force_raw': vector(state.foot_force),
    }
