import subprocess
import threading

import numpy as np

from trajsim2d_core.calculations import Trajectory
from trajectory_msgs.msg import JointTrajectory


def ping_trajectory_start() -> None:
    """Play the desktop bell without delaying simulation or requiring audio support."""
    def play():
        try:
            subprocess.run(
                ["paplay", "/usr/share/sounds/freedesktop/stereo/bell.oga"],
                stderr=subprocess.DEVNULL, timeout=3, check=False,
            )
        except (OSError, subprocess.TimeoutExpired):
            pass

    threading.Thread(target=play, daemon=True).start()


def trajectory_from_message(message: JointTrajectory, joint_count: int, base_transform, *, direction=1.0) -> Trajectory:
    """Convert a ROS trajectory to simulator coordinates, retaining supplied knot derivatives."""
    expected = [f"joint_{index + 1}" for index in range(joint_count)]
    if list(message.joint_names) != expected:
        raise ValueError("JointTrajectory joint names must be joint_1, joint_2, etc. in order")
    if not message.points:
        raise ValueError("JointTrajectory must contain at least one point")

    def read_field(point, name, *, optional=False):
        values = np.asarray(getattr(point, name), dtype=float)
        if optional and values.size == 0:
            return None
        if values.shape != (joint_count,) or not np.isfinite(values).all():
            raise ValueError(f"JointTrajectory {name} must contain one finite value per joint when supplied")
        return direction * values

    times, positions, velocities, accelerations = [], [], [], []
    for point in message.points:
        stamp = point.time_from_start
        time = stamp.sec + stamp.nanosec * 1e-9
        if time < 0 or (times and time <= times[-1]):
            raise ValueError("JointTrajectory point times must be nonnegative and strictly increasing")
        times.append(time)
        positions.append(read_field(point, "positions"))
        velocities.append(read_field(point, "velocities", optional=True))
        accelerations.append(read_field(point, "accelerations", optional=True))

    return Trajectory(np.asarray(times), np.asarray(positions), base_transform, attachment_end=1,
                      waypoint_velocities=velocities, waypoint_accelerations=accelerations)
