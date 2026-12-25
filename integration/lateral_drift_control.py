"""Bounded staging correction in the body frame anchored at turn completion."""
import math


def lateral_command(forward_error_m, yaw_error_rad, side_sign, lateral_speed,
                    forward_gain=.5, yaw_gain=.8,
                    max_forward=.025, max_yaw=.08):
    values=(forward_error_m,yaw_error_rad,side_sign,lateral_speed,
            forward_gain,yaw_gain,max_forward,max_yaw)
    if not all(math.isfinite(v) for v in values) or min(
            lateral_speed,forward_gain,yaw_gain,max_forward,max_yaw)<=0 or side_sign not in (-1,1):
        return 0.,0.,0.
    def outside_deadband(error, deadband):
        return math.copysign(max(0.,abs(error)-deadband),error)
    def clamp(value, limit):
        return max(-limit,min(limit,value))
    forward_anchor=clamp(-forward_gain*outside_deadband(forward_error_m,.005),max_forward)
    lateral_anchor=side_sign*lateral_speed
    # Sport Move is in the CURRENT body frame, while drift/progress are
    # measured in the START body frame. Rotate the desired anchored vector.
    c,s=math.cos(yaw_error_rad),math.sin(yaw_error_rad)
    vx=clamp(c*forward_anchor+s*lateral_anchor,max_forward)
    vy=clamp(-s*forward_anchor+c*lateral_anchor,lateral_speed)
    wz=clamp(-yaw_gain*outside_deadband(yaw_error_rad,math.radians(.5)),max_yaw)
    return vx,vy,wz
