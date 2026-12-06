"""Report sensor summaries, heading comparisons, and replay checkpoints."""

from bisect import bisect_right
import csv
import math
from pathlib import Path
from statistics import fmean, pstdev

from . import scalar
from .bag import BagSamples, OdomSample
from .heading import (
    CorrectedHeadingResult,
    HeadingTraceSample,
    calculate_acceleration_magnitude,
    calculate_heading_error,
    calculate_odom_yaw_rates,
    compare_yaw_rate_signs,
    estimate_corrected_heading,
    match_heading_observations,
    propagate_imu_heading,
    select_heading_interval,
)


def print_summary(label: str, samples: BagSamples, stationary: bool) -> None:
    print(f"\n{label}")
    print(f"Samples: IMU={len(samples.imu)}, odometry={len(samples.odom)}")
    print(f"IMU frame_id(s): {sorted(samples.imu_frames)!r}")
    print(f"Odometry (frame_id, child_frame_id): {sorted(samples.odom_frames)!r}")
    print("Timestamps: message header.stamp (nanoseconds)")
    gyro_z = [sample.angular_velocity_z for sample in samples.imu]
    imu_mean = fmean(gyro_z)
    print(f"Mean IMU angular_velocity.z: {imu_mean:.6f} rad/s")

    if stationary:
        print(f"IMU angular_velocity.z population stddev: {pstdev(gyro_z):.6f} rad/s")
        try:
            accel_mean = fmean(
                calculate_acceleration_magnitude(sample.ax, sample.ay, sample.az)
                for sample in samples.imu
            )
        except NotImplementedError as exc:
            print(f"Mean acceleration magnitude: {exc}")
        else:
            print(f"Mean acceleration magnitude: {accel_mean:.6f} m/s^2")
        return

    try:
        yaw_rates = calculate_odom_yaw_rates(samples.odom)
    except NotImplementedError as exc:
        print(f"Mean odometry-derived yaw rate: {exc}")
        return
    if not yaw_rates:
        print("Mean odometry-derived yaw rate: unavailable (no valid sample pairs).")
        print("Sign agreement: unavailable without odometry yaw rates.")
        return
    odom_mean = fmean(yaw_rates)
    print(f"Mean odometry-derived yaw rate: {odom_mean:.6f} rad/s")
    try:
        agreement = compare_yaw_rate_signs(imu_mean, odom_mean)
    except NotImplementedError as exc:
        print(f"Sign agreement: {exc}")
    else:
        print(f"Sign agreement: {agreement}")


def print_heading_comparison(samples: BagSamples) -> None:
    print("\nWeek 8 heading comparison")
    try:
        interval = select_heading_interval(samples)
    except ValueError as exc:
        print(f"Heading comparison unavailable: {exc}")
        return
    print(f"Comparison duration: {(interval.end_ns - interval.start_ns) * 1e-9:.6f} s")
    print(f"Starting odometry yaw: {interval.odom_start.yaw:.6f} rad")
    print(f"Final odometry yaw: {interval.odom_end.yaw:.6f} rad")
    print(f"Shared interval header timestamps: {interval.start_ns} to {interval.end_ns} ns")
    print(f"Selected IMU timestamps: {interval.imu[0].timestamp_ns} to {interval.imu[-1].timestamp_ns} ns")
    print(f"Reference odometry timestamps: {interval.odom_start.timestamp_ns} to {interval.odom_end.timestamp_ns} ns")
    try:
        heading, count = propagate_imu_heading(interval.imu, interval.odom_start.yaw)
        print(f"Raw integrated IMU final heading: {heading:.6f} rad")
        print(f"IMU intervals integrated: {count}")
        error = calculate_heading_error(heading, interval.odom_end.yaw)
    except NotImplementedError as exc:
        print(f"Heading comparison incomplete: {exc}")
        return
    print(f"Wrapped final heading error: {error:.6f} rad ({math.degrees(error):.6f} deg)")


def print_topic_periods(label: str, samples: list) -> None:
    differences = [
        (b.timestamp_ns - a.timestamp_ns) * 1e-9
        for a, b in zip(samples, samples[1:])
    ]
    positive = [dt for dt in differences if dt > 0]
    print(f"{label} nonpositive timestamp intervals: {sum(dt <= 0 for dt in differences)}")
    if positive:
        print(f"{label} header period min/mean/max: "
              f"{min(positive):.6f}/{fmean(positive):.6f}/{max(positive):.6f} s")
    else:
        print(f"{label} header period: unavailable (no positive intervals)")


def print_corrected_comparison(
    samples: BagSamples, correction_gain: float, max_observation_age_s: float | None,
    *, gyro_bias_rad_s: float = 0.0, dropout_window_s: tuple[float, float] | None = None,
    suppress_odometry: bool = False, scalar_config: scalar.ScalarHeadingConfig | None = None,
    trace_csv: Path | None = None,
) -> None:
    mode = "Week 11 scalar Kalman" if scalar_config is not None else "Week 10"
    replay_requested = (
        scalar_config is not None or dropout_window_s is not None or gyro_bias_rad_s != 0.0
    )
    if suppress_odometry and dropout_window_s is None:
        raise ValueError("Odometry suppression requires a dropout window.")
    if trace_csv is not None and scalar_config is None:
        raise ValueError("CSV trace export requires scalar Kalman mode.")
    print("\nTopic timing (header timestamps)")
    print_topic_periods("IMU", samples.imu)
    print_topic_periods("Odometry", samples.odom)

    if suppress_odometry:
        case = "Biased dropout" if gyro_bias_rad_s != 0.0 else "Unbiased dropout"
    else:
        case = "Biased control" if gyro_bias_rad_s != 0.0 else "Baseline"
    print(f"\n{mode} — {case}")
    print("Run settings")
    print(f"Gyro bias: {gyro_bias_rad_s:.6f} rad/s")
    if scalar_config is None:
        print(f"Correction gain: {correction_gain:.6f}")
    else:
        print(f"Initial heading variance P₀: {scalar_config.initial_variance_rad2:.6f} rad²")
        print(f"Process variance rate q: {scalar_config.process_variance_rate_rad2_per_s:.6f} rad²/s")
        print(f"Odometry measurement variance R: {scalar_config.measurement_variance_rad2:.6f} rad²")
    correction_mode = "suppressed inside checkpoint window" if suppress_odometry else "enabled throughout"
    print(f"Odometry corrections: {correction_mode}")
    if (max_observation_age_s is None or
        not math.isfinite(max_observation_age_s) or
        max_observation_age_s <= 0):
        if replay_requested:
            raise ValueError(f"{mode} replay requires a finite, positive observation-age limit.")
        print(f"Observation-age limit: {max_observation_age_s}, must be finite and positive")
        return
    print(f"Observation-age limit: {max_observation_age_s:.6f} s")
    window_ns = None
    try:
        interval = select_heading_interval(samples)
        if dropout_window_s is not None:
            start_s, end_s = dropout_window_s
            duration_s = (interval.end_ns - interval.start_ns) * 1e-9
            if not 0 <= start_s < end_s <= duration_s:
                raise ValueError("The dropout window must fit within the shared heading interval.")
            start_ns = round(start_s * 1e9)
            end_ns = round(end_s * 1e9)
            if start_ns >= end_ns:
                raise ValueError("The dropout window must span at least one nanosecond.")
            window_ns = (interval.start_ns + start_ns, interval.start_ns + end_ns)
        matches = match_heading_observations(interval.imu, samples.odom)
        print(f"Comparison duration: {(interval.end_ns - interval.start_ns) * 1e-9:.6f} s")
        print(f"Initial heading anchor: {interval.odom_start.yaw:.6f} rad "
              f"at IMU timestamp {interval.imu[0].timestamp_ns} ns")
        if window_ns is not None:
            start_ns, end_ns = window_ns
            print(f"Checkpoint window: {start_ns} to {end_ns} ns "
                  f"({(end_ns - start_ns) * 1e-9:.6f} s)")
        suppressed_window_ns = window_ns if suppress_odometry else None
        if scalar_config is None:
            result = estimate_corrected_heading(
                matches, interval.odom_start.yaw, correction_gain, max_observation_age_s,
                collect_trace=window_ns is not None,
                gyro_bias_rad_s=gyro_bias_rad_s,
                dropout_window_ns=suppressed_window_ns,
            )
        else:
            result = scalar.estimate_scalar_heading(
                matches, interval.odom_start.yaw, max_observation_age_s, scalar_config,
                collect_trace=True,
                gyro_bias_rad_s=gyro_bias_rad_s,
                dropout_window_ns=suppressed_window_ns,
            )
    except (ValueError, NotImplementedError) as exc:
        if replay_requested:
            raise
        print(f"Corrected comparison unavailable: {exc}")
        return
    print("\nObservation updates")
    print(f"Accepted observations: {result.accepted_observations}")
    print(f"Stale observations: {result.stale_observations}")
    print(f"Suppressed observations: {result.suppressed_observations}")
    if result.innovations:
        print(f"Mean absolute wrapped innovation: {fmean(abs(x) for x in result.innovations):.6f} rad")
    else:
        print("Mean absolute wrapped innovation: unavailable (no accepted observations)")
    if window_ns is None:
        print("\nFinal estimate")
        print(f"Reference final odometry yaw: {interval.odom_end.yaw:.6f} rad")
        print(f"Corrected final heading: {result.final_heading:.6f} rad")
        error = calculate_heading_error(result.final_heading, interval.odom_end.yaw)
        print(f"Corrected final error: {error:.6f} rad ({math.degrees(error):.6f} deg)")
        if scalar_config is not None and result.trace:
            print(f"Final heading variance: {format_variance(result.trace[-1])}")
    else:
        print_replay_checkpoints(result, samples.odom, window_ns)
        if scalar_config is not None:
            print_scalar_window_updates(result.trace, window_ns)
    if trace_csv is not None:
        write_trace_csv(trace_csv, result.trace)
        print(f"Saved scalar trace to {trace_csv}")


def print_replay_checkpoints(
    result: CorrectedHeadingResult, odom: list[OdomSample], window_ns: tuple[int, int]
) -> None:
    start_ns, end_ns = window_ns
    trace = result.trace
    max_gap = max(
        (row.time_since_correction_s for row in trace if row.time_since_correction_s is not None),
        default=None,
    )
    print("Maximum time since last accepted correction: "
          + (f"{max_gap:.6f} s" if max_gap is not None else "unavailable"))
    print("\nCheckpoint errors")
    # The end checkpoint precedes the first timestamp eligible to resume corrections.
    for label, cutoff_ns in (("Window start", start_ns), ("Window end", end_ns - 1)):
        row = max(
            (row for row in trace if row.timestamp_ns <= cutoff_ns),
            key=lambda row: row.timestamp_ns,
            default=None,
        )
        print_replay_checkpoint(label, row, odom)
    print_replay_checkpoint("Final sample", trace[-1] if trace else None, odom, final=True)


def print_replay_checkpoint(
    label: str, row: HeadingTraceSample | None, odom: list[OdomSample], *, final: bool = False
) -> None:
    if row is None:
        print(f"{label}: no IMU sample at or before the checkpoint")
        return
    reference_index = bisect_right(odom, row.timestamp_ns, key=lambda sample: sample.timestamp_ns) - 1
    reference = "reference unavailable"
    error_text = "unavailable"
    if reference_index >= 0:
        sample = odom[reference_index]
        age_s = (row.timestamp_ns - sample.timestamp_ns) * 1e-9
        reference = (f"reference={sample.timestamp_ns} ns, reference yaw={sample.yaw:.6f} rad, "
                     f"reference age={age_s:.6f} s")
        error = calculate_heading_error(row.heading, sample.yaw)
        error_text = f"{error:.6f} rad"
        if final:
            error_text += f" ({math.degrees(error):.6f} deg)"
    sample_details = f"correction accepted={row.correction_accepted}"
    if row.variance_rad2 is not None:
        sample_details += f", P={format_variance(row)}"
    sample_details += f" | {reference}"
    if final:
        print("\nFinal estimate")
        print(f"Corrected final heading: {row.heading:.6f} rad")
        print(f"Corrected final error: {error_text}")
        print(f"{label}: IMU={row.timestamp_ns} ns, {sample_details}")
    else:
        print(f"{label}: heading error={error_text} | IMU={row.timestamp_ns} ns, "
              f"estimated yaw={row.heading:.6f} rad, {sample_details}")


def format_variance(row: HeadingTraceSample) -> str:
    return "unavailable" if row.variance_rad2 is None else f"{row.variance_rad2:.6f} rad²"


def print_scalar_window_updates(
    trace: list[HeadingTraceSample], window_ns: tuple[int, int]
) -> None:
    start_ns, end_ns = window_ns
    before = next(
        (row for row in reversed(trace) if row.correction_accepted and row.timestamp_ns < start_ns),
        None,
    )
    after = next(
        (row for row in trace if row.correction_accepted and row.timestamp_ns >= end_ns),
        None,
    )
    before_gain = "unavailable" if before is None or before.gain is None else f"{before.gain:.6f}"
    print(f"Last accepted gain before window: {before_gain}")
    if after is None:
        print("First accepted update after window: unavailable")
    else:
        after_gain = "unavailable" if after.gain is None else f"{after.gain:.6f}"
        print(f"First accepted update after window: IMU={after.timestamp_ns} ns, "
              f"gain={after_gain}, P={format_variance(after)}")


def write_trace_csv(path: Path, trace: list[HeadingTraceSample]) -> None:
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow((
            "timestamp_ns", "heading_rad", "variance_rad2", "correction_accepted", "gain",
            "time_since_correction_s",
        ))
        for row in trace:
            writer.writerow((
                row.timestamp_ns, row.heading, row.variance_rad2, row.correction_accepted,
                row.gain, row.time_since_correction_s,
            ))
