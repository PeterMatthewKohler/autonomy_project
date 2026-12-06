#!/usr/bin/env python3

import argparse
import math
from pathlib import Path

if __package__:
    from .imu_odom import bag, heading, report, scalar
else:
    from imu_odom import bag, heading, report, scalar

# Keep the original imports available for earlier exercises and callers.
ImuSample = bag.ImuSample
OdomSample = bag.OdomSample
BagSamples = bag.BagSamples
read_bag = bag.read_bag

HeadingInterval = heading.HeadingInterval
MatchedHeadingSample = heading.MatchedHeadingSample
HeadingTraceSample = heading.HeadingTraceSample
CorrectedHeadingResult = heading.CorrectedHeadingResult
select_heading_interval = heading.select_heading_interval
wrap_angle = heading.wrap_angle
propagate_imu_heading = heading.propagate_imu_heading
calculate_heading_error = heading.calculate_heading_error
match_heading_observations = heading.match_heading_observations
correct_heading = heading.correct_heading
estimate_corrected_heading = heading.estimate_corrected_heading
calculate_acceleration_magnitude = heading.calculate_acceleration_magnitude
calculate_odom_yaw_rates = heading.calculate_odom_yaw_rates
compare_yaw_rate_signs = heading.compare_yaw_rate_signs

print_summary = report.print_summary
print_heading_comparison = report.print_heading_comparison
print_topic_periods = report.print_topic_periods
print_corrected_comparison = report.print_corrected_comparison
print_replay_checkpoints = report.print_replay_checkpoints
print_replay_checkpoint = report.print_replay_checkpoint

ScalarHeadingConfig = scalar.ScalarHeadingConfig
ScalarHeadingState = scalar.ScalarHeadingState
ScalarHeadingUpdate = scalar.ScalarHeadingUpdate
predict_scalar_heading = scalar.predict_scalar_heading
update_scalar_heading = scalar.update_scalar_heading
estimate_scalar_heading = scalar.estimate_scalar_heading


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stationary_bag", type=Path, nargs="?", help="Optional stationary bag directory")
    parser.add_argument("positive_yaw_bag", type=Path, help="Positive-yaw bag directory")
    parser.add_argument("--imu-topic", default="/chassis/imu")
    parser.add_argument("--odom-topic", default="/chassis/odom")
    parser.add_argument("--estimator", choices=("fixed-gain", "scalar-kalman"), default="fixed-gain",
                        help="Heading replay mode (default: fixed-gain)")
    parser.add_argument("--correction-gain", type=float, default=0.05)
    parser.add_argument("--max-observation-age-s", type=float, default=None,
                        help="Your chosen maximum observation age in seconds")
    parser.add_argument("--gyro-bias-rad-s", type=float, default=0.0,
                        help="Gyro z bias in rad/s (default: 0)")
    parser.add_argument("--dropout-window-s", type=float, nargs=2, metavar=("START", "END"),
                        help="Replay checkpoints in seconds from the shared interval start")
    parser.add_argument("--suppress-odometry", action="store_true",
                        help="Enable the dropout exercise within the checkpoint window")
    parser.add_argument("--trace-csv", type=Path, metavar="PATH",
                        help="Save the scalar Kalman replay trace as CSV")
    parser.add_argument(
        "--storage-id", default="", help="Storage plugin; default: detect from metadata"
    )
    args = parser.parse_args()
    if not math.isfinite(args.correction_gain) or not 0 <= args.correction_gain <= 1:
        parser.error("Correction gain must be finite and between 0 and 1.")
    if args.max_observation_age_s is not None and (
        not math.isfinite(args.max_observation_age_s) or args.max_observation_age_s <= 0
    ):
        parser.error("Observation-age limit must be finite and positive.")
    if not math.isfinite(args.gyro_bias_rad_s):
        parser.error("Gyro bias must be finite.")
    if args.dropout_window_s is not None:
        start_s, end_s = args.dropout_window_s
        if not (math.isfinite(end_s) and 0 <= start_s < end_s):
            parser.error("Dropout window must have finite offsets with 0 <= START < END.")
    if args.suppress_odometry and args.dropout_window_s is None:
        parser.error("--suppress-odometry requires --dropout-window-s.")
    scalar_config = ScalarHeadingConfig() if args.estimator == "scalar-kalman" else None
    if args.trace_csv is not None and scalar_config is None:
        parser.error("--trace-csv requires --estimator scalar-kalman.")
    replay_requested = args.gyro_bias_rad_s != 0.0 or args.dropout_window_s is not None
    if args.max_observation_age_s is None:
        if scalar_config is not None:
            parser.error("Week 11 scalar Kalman replay requires --max-observation-age-s.")
        if replay_requested:
            parser.error("Week 10 replay requires --max-observation-age-s.")
    for bag in (args.stationary_bag, args.positive_yaw_bag):
        if bag is not None and not bag.is_dir():
            parser.error(f"Bag directory does not exist: {bag}")
    if args.imu_topic == args.odom_topic:
        parser.error("IMU and odometry topics must be different.")

    try:
        stationary = None if args.stationary_bag is None else read_bag(
            args.stationary_bag, args.imu_topic, args.odom_topic, args.storage_id
        )
        positive_yaw = read_bag(
            args.positive_yaw_bag, args.imu_topic, args.odom_topic, args.storage_id
        )
    except (RuntimeError, ValueError) as exc:
        parser.exit(1, f"Error: {exc}\n")

    if stationary is not None:
        print_summary("Week 7 sensor summary — Stationary", stationary, stationary=True)
    print_summary("Week 7 sensor summary — Positive yaw", positive_yaw, stationary=False)
    print_heading_comparison(positive_yaw)
    try:
        print_corrected_comparison(
            positive_yaw, args.correction_gain, args.max_observation_age_s,
            gyro_bias_rad_s=args.gyro_bias_rad_s,
            dropout_window_s=args.dropout_window_s,
            suppress_odometry=args.suppress_odometry,
            scalar_config=scalar_config,
            trace_csv=args.trace_csv,
        )
    except (ValueError, NotImplementedError, OSError) as exc:
        parser.exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    main()
