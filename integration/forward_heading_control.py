"""Pure heading correction for the fixed post-lateral forward segment."""
import math


def forward_heading_command(yaw_error_rad, speed_mps, yaw_gain=.8, max_yaw_rate=.08):
    """Keep the existing forward speed; turn against signed heading error.

    Distance, obstacles, timeout and drift guards belong to the caller and
    must run before this function. No lateral translation is introduced.
    """
    if (not all(math.isfinite(v) for v in
                (yaw_error_rad, speed_mps, yaw_gain, max_yaw_rate))
            or min(speed_mps, yaw_gain, max_yaw_rate) <= 0):
        raise ValueError('invalid forward heading correction settings')
    error = math.copysign(max(0., abs(yaw_error_rad)-math.radians(.5)), yaw_error_rad)
    yaw_rate = max(-max_yaw_rate, min(max_yaw_rate, -yaw_gain*error))
    return speed_mps, 0., yaw_rate
