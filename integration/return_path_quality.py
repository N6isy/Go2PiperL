"""Motion-independent measurements for a map-frame SE(2) return path."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RouteProfile:
    length_m: float
    reverse_m: float
    direction_switches: int
    first_direction: str


def profile_route(samples: list[tuple[float, float, float]]) -> RouteProfile:
    """Measure path travel from (x, y, yaw_rad) samples.

    Ignore sub-5-mm steps and nearly sideways tangents: those do not give a
    reliable forward/reverse classification after Nav2 smoothing.
    """
    length = reverse = 0.0
    switches = previous = 0
    first = "unknown"
    for (x, y, yaw), (next_x, next_y, _) in zip(samples, samples[1:]):
        dx, dy = next_x - x, next_y - y
        distance = math.hypot(dx, dy)
        length += distance
        if distance < 0.005:
            continue
        alignment = (dx * math.cos(yaw) + dy * math.sin(yaw)) / distance
        direction = -1 if alignment < -0.2 else 1 if alignment > 0.2 else 0
        if direction == 0:
            continue
        if first == "unknown":
            first = "reverse" if direction < 0 else "forward"
        if previous and direction != previous:
            switches += 1
        if direction < 0:
            reverse += distance
        previous = direction
    return RouteProfile(length, reverse, switches, first)


def pose_samples(path) -> list[tuple[float, float, float]]:
    """Extract orientation-aware samples from nav_msgs/Path without ROS imports."""
    samples = []
    for stamped in path.poses:
        pose = stamped.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        samples.append((float(pose.position.x), float(pose.position.y), yaw))
    return samples


def holonomic_forward_samples(path) -> list[tuple[float, float, float]]:
    """Extract (x, y, yaw) samples, assigning forward tangents when a 2-D planner leaves intermediate orientations unpopulated."""
    poses = list(path.poses)
    if len(poses) < 2:
        return pose_samples(path)
    intermediate_unoriented = all(
        abs(float(p.pose.orientation.x)) < 1e-6
        and abs(float(p.pose.orientation.y)) < 1e-6
        and abs(float(p.pose.orientation.z)) < 1e-6
        and abs(abs(float(p.pose.orientation.w)) - 1.0) < 1e-6
        for p in poses[:-1]
    )
    if not intermediate_unoriented:
        return pose_samples(path)
    result: list[tuple[float, float, float]] = []
    last_yaw = 0.0
    for idx, stamped in enumerate(poses):
        x = float(stamped.pose.position.x)
        y = float(stamped.pose.position.y)
        if idx + 1 < len(poses):
            nx = float(poses[idx + 1].pose.position.x)
            ny = float(poses[idx + 1].pose.position.y)
            if math.hypot(nx - x, ny - y) >= 1e-4:
                last_yaw = math.atan2(ny - y, nx - x)
        result.append((x, y, last_yaw))
    return result


def reverse_start_clearance_ok(
    route: RouteProfile, rear_clearance_m: float | None, required_m: float
) -> bool:
    if route.first_direction != "reverse":
        return True
    return (rear_clearance_m is not None
            and math.isfinite(rear_clearance_m)
            and rear_clearance_m >= required_m)
