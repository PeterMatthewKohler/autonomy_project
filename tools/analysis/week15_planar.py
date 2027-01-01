"""Week 15: predict a synthetic Nova Carter turn without ROS or a bag."""

import argparse
from dataclasses import dataclass
import math

if __package__:
    from .imu_odom.heading import wrap_angle
else:
    from imu_odom.heading import wrap_angle


@dataclass(frozen=True)
class Pose:
    """Position of base_link in odom; positive yaw is counterclockwise."""

    x_m: float
    y_m: float
    yaw_rad: float


def predict_pose(pose: Pose, speed_m_s: float, rate_rad_s: float, dt_s: float) -> Pose:
    """Return a new odom pose after one positive interval; no slip or correction."""
    # TODO(you): Take one forward Euler step with base_link forward speed
    # (m/s) and signed yaw rate (rad/s). Use the start heading for translation.
    # Return x, y (m) and wrapped yaw (rad). wrap_angle is available above.
    theta_rad = wrap_angle(pose.yaw_rad + rate_rad_s * dt_s)
    dx_m = speed_m_s * math.cos(pose.yaw_rad) * dt_s
    dy_m = speed_m_s * math.sin(pose.yaw_rad) * dt_s
    return Pose(pose.x_m + dx_m,
                pose.y_m + dy_m,
                theta_rad)

@dataclass(frozen=True)
class Turn:
    dt_s: float
    speed_m_s: float
    rate_rad_s: float
    target: Pose


def quarter_turn(steps: int, direction: int) -> Turn:
    """Independent circle geometry, used for scoring only. Left +1, right -1."""
    duration_s = 4.0
    speed = 1.0
    sweep = direction * math.pi / 2
    radius = speed * duration_s / abs(sweep)
    return Turn(duration_s / steps, speed, sweep / duration_s, Pose(radius, direction * radius, sweep))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--right", action="store_true", help="Mirror the turn about odom x.")
    args = parser.parse_args()
    direction = -1 if args.right else 1
    print("Synthetic quarter-turn | 4 s at 1 m/s | dt = 0.50 s and 0.10 s")
    print("Errors = prediction minus exact endpoint in odom")
    for steps in (8, 40):
        case = quarter_turn(steps, direction)
        pose = Pose(0.0, 0.0, 0.0)
        try:
            for _ in range(steps):
                pose = predict_pose(pose, case.speed_m_s, case.rate_rad_s, case.dt_s)
        except NotImplementedError as exc:
            print(exc)
            return
        dx = pose.x_m - case.target.x_m
        dy = pose.y_m - case.target.y_m
        dyaw = wrap_angle(pose.yaw_rad - case.target.yaw_rad)
        print(f"dt={case.dt_s:.2f} s | dx={dx:+.6f} m | dy={dy:+.6f} m | "
              f"distance={math.hypot(dx, dy):.6f} m | yaw error={dyaw:+.3e} rad")


if __name__ == "__main__":
    main()
