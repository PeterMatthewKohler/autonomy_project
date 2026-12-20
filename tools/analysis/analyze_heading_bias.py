#!/usr/bin/env python3
"""Compare the Week 13 turn estimate with a stationary gyro bias proxy."""

import argparse
from pathlib import Path
from statistics import fmean

if __package__:
    from .imu_odom import bag, heading, two_state, two_state_replay
else:
    from imu_odom import bag, heading, two_state, two_state_replay


def print_report(
    result: two_state_replay.ReplayResult,
    interval: heading.HeadingInterval,
    stationary_mean_rad_s: float,
) -> None:
    """Print the Week 13 measurements as a Markdown table."""
    if not result.trace:
        raise ValueError("The replay trace is empty. Log states to report the midpoint bias.")
    midpoint_ns = (interval.start_ns + interval.end_ns) // 2
    midpoint = min(result.trace, key=lambda row: abs(row.timestamp_ns - midpoint_ns))
    final = result.final_state
    difference = final.bias_rad_s - stationary_mean_rad_s
    error = heading.calculate_heading_error(final.heading_rad, interval.odom_end.yaw)

    print("| Measurement | Value |")
    print("|---|---:|")
    print(f"| Stationary mean gyro z bias proxy | {stationary_mean_rad_s:+.8f} rad/s |")
    print(f"| Estimated bias at turn midpoint | {midpoint.state.bias_rad_s:+.8f} rad/s |")
    print(f"| Final estimated turn bias | {final.bias_rad_s:+.8f} rad/s |")
    print(f"| Final bias minus stationary proxy | {difference:+.8f} rad/s |")
    print(f"| Final heading | {final.heading_rad:+.8f} rad |")
    print(f"| Final `Pθθ` | {final.covariance.p00:.8f} rad² |")
    print(f"| Final `Pbb` | {final.covariance.p11:.8f} rad²/s² |")
    print(f"| Final wrapped heading error versus odometry | {error:+.8f} rad |")
    print(f"| Accepted odometry updates | {result.accepted_observations} |")
    print(f"| Stale odometry updates | {result.stale_observations} |")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stationary_bag", type=Path, help="Recording for the gyro mean only")
    parser.add_argument("turn_bag", type=Path, help="Positive-yaw recording to replay")
    args = parser.parse_args()
    for path in (args.stationary_bag, args.turn_bag):
        if not path.is_dir():
            parser.error(f"Bag directory does not exist: {path}")

    try:
        stationary = bag.read_bag(args.stationary_bag, "/chassis/imu", "/chassis/odom", "")
        stationary_mean = fmean(sample.angular_velocity_z for sample in stationary.imu)

        turn = bag.read_bag(args.turn_bag, "/chassis/imu", "/chassis/odom", "")
        interval = heading.select_heading_interval(turn)
        matches = heading.match_heading_observations(interval.imu, turn.odom)
        result = two_state_replay.replay(
            matches, two_state.FilterConfig(), max_observation_age_s=0.10
        )
        print_report(result, interval, stationary_mean)
    except (RuntimeError, ValueError) as exc:
        parser.exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    main()
