#!/usr/bin/env python3
"""Report turn bias, the stationary gyro proxy, and accepted innovation statistics."""

import argparse
from pathlib import Path
from statistics import fmean
import numpy as np

if __package__:
    from .imu_odom import bag, heading, two_state, two_state_replay
else:
    from imu_odom import bag, heading, two_state, two_state_replay


def normalized_innovation_squared(innovation_rad: float, innovation_variance_rad2: float) -> float:
    """Return the dimensionless NIS for one accepted observation."""
    return (innovation_rad ** 2) / innovation_variance_rad2

def predicted_innovation_std_rad(innovation_variance_rad2: float) -> float:
    return np.sqrt(innovation_variance_rad2)

def rms_innovation_rad(innovations_rad: list[float]) -> float:
    inno_arr = np.array(innovations_rad)
    return np.sqrt(np.mean(inno_arr**2))


def fraction_above_threshold(nis_values: list[float], threshold: float) -> float:
    above = 0
    for val in nis_values:
        if val > threshold:
            above += 1
    return above / len(nis_values)

def print_innovation_report(trace: list[two_state_replay.TraceSample]) -> None:
    """Append Week 14 diagnostics for accepted updates to the Markdown table."""
    accepted = [row for row in trace if row.innovation_rad is not None]
    print(f"| Accepted innovation count | {len(accepted)} |")
    if not accepted:
        print("| Innovation statistics | unavailable (no accepted updates) |")
        return

    ages = [row.observation_age_s for row in accepted]
    if None in ages:
        raise ValueError("Missing observation age for an accepted update.")
    innovations = [row.innovation_rad for row in accepted]
    print(f"| Accepted observation age min / mean / max (header stamps) | "
          f"{min(ages):.9f} / {fmean(ages):.9f} / {max(ages):.9f} s |")
    print(f"| Mean signed innovation | {fmean(innovations):+.9g} rad |")

    standard_deviations = []
    nis_by_time = {}
    for row in accepted:
        variance = row.innovation_variance_rad2
        if variance is None:
            raise NotImplementedError("Complete innovation_variance_rad2 in two_state.update().")
        if variance <= 0:
            raise ValueError(f"Invalid innovation variance at {row.timestamp_ns} ns.")
        nis_by_time[row.timestamp_ns] = normalized_innovation_squared(row.innovation_rad, variance)
        standard_deviations.append(predicted_innovation_std_rad(variance))

    rms = rms_innovation_rad(innovations)
    nis = list(nis_by_time.values())
    fraction_above = fraction_above_threshold(nis, 3.84)
    peak_ns = max(nis_by_time, key=nis_by_time.get)
    print(f"| RMS innovation | {rms:.9g} rad |")
    print(f"| Mean predicted innovation standard deviation | {fmean(standard_deviations):.9g} rad |")
    print(f"| Mean NIS | {fmean(nis):.9g} |")
    print(f"| Fraction of NIS values above 3.84 | {fraction_above:.9g} |")
    print(f"| Maximum NIS and IMU timestamp | {nis_by_time[peak_ns]:.9g} at {peak_ns} ns |")


def print_report(
    result: two_state_replay.ReplayResult,
    interval: heading.HeadingInterval,
    stationary_mean_rad_s: float,
    turn: bag.BagSamples | None = None,
) -> None:
    """Print the bias comparison and innovation diagnostics as a Markdown table."""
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
    try:
        print_innovation_report(result.trace)
    except NotImplementedError as exc:
        print(f"| Week 14 diagnostics pending | {exc} |")
    if turn is not None:
        # Use the full turn streams, as in the Week 7 sensor summary.
        yaw_rates = heading.calculate_odom_yaw_rates(turn.odom)
        rate_difference = "unavailable"
        if yaw_rates:
            imu_mean = fmean(sample.angular_velocity_z for sample in turn.imu)
            rate_difference = f"{imu_mean - fmean(yaw_rates):+.8f} rad/s"
        print(f"| Mean IMU rate minus mean odometry-derived yaw rate | {rate_difference} |")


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
        print_report(result, interval, stationary_mean, turn)
    except (RuntimeError, ValueError) as exc:
        parser.exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    main()
