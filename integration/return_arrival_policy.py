"""Pure, bounded map-arrival checks; no ROS or motion requests."""
import math


def validated_xy_tolerance(value):
    tolerance = float(value)
    if not math.isfinite(tolerance) or not .05 <= tolerance <= .25:
        raise ValueError('map arrival tolerance must be finite and within 0.05..0.25 m')
    return tolerance


def basket_arrival_verified(distance_m, heading_error_rad, tolerance_m=.25):
    tolerance = validated_xy_tolerance(tolerance_m)
    return (math.isfinite(distance_m) and math.isfinite(heading_error_rad)
            and 0.0 <= distance_m <= tolerance
            and 0.0 <= heading_error_rad <= .35)
