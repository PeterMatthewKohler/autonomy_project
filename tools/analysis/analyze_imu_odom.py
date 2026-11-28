#!/usr/bin/env python3

import argparse
from bisect import bisect_right
from dataclasses import dataclass, field
from pathlib import Path
from statistics import fmean, pstdev
import math


@dataclass
class ImuSample:
    timestamp_ns: int
    angular_velocity_z: float
    ax: float
    ay: float
    az: float


@dataclass
class OdomSample:
    timestamp_ns: int
    yaw: float


@dataclass
class BagSamples:
    imu: list[ImuSample] = field(default_factory=list)
    odom: list[OdomSample] = field(default_factory=list)
    imu_frames: set[str] = field(default_factory=set)
    odom_frames: set[tuple[str, str]] = field(default_factory=set)


@dataclass
class HeadingInterval:
    start_ns: int
    end_ns: int
    imu: list[ImuSample]
    odom_start: OdomSample
    odom_end: OdomSample


def select_heading_interval(samples: BagSamples) -> HeadingInterval:
    if not samples.imu or not samples.odom:
        raise ValueError("Heading comparison requires both IMU and odometry samples.")
    start = max(samples.imu[0].timestamp_ns, samples.odom[0].timestamp_ns)
    end = min(samples.imu[-1].timestamp_ns, samples.odom[-1].timestamp_ns)
    if end <= start:
        raise ValueError("IMU and odometry have no positive shared time interval.")
    imu = [sample for sample in samples.imu if start <= sample.timestamp_ns <= end]
    if len(imu) < 2:
        raise ValueError("Shared time interval contains fewer than two IMU samples.")
    # Search the original odometry stream, including samples just outside overlap.
    # Equal-distance ties select the first sample in recorded order.
    return HeadingInterval(
        start, end, imu,
        min(samples.odom, key=lambda sample: abs(sample.timestamp_ns - start)),
        min(samples.odom, key=lambda sample: abs(sample.timestamp_ns - end)),
    )

def wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))

def propagate_imu_heading(
    samples: list[ImuSample], initial_heading: float
) -> tuple[float, int]:
    """Return (final heading in radians, number of intervals integrated)."""
    intervals = 0
    imu_heading = initial_heading
    prev_sample: ImuSample | None = None
    for sample in samples:
        if prev_sample is None:
            prev_sample = sample
            continue
        dt = (sample.timestamp_ns - prev_sample.timestamp_ns) * 1e-9
        if (dt > 0):
            imu_heading = wrap_angle(imu_heading + sample.angular_velocity_z * dt)
            intervals += 1
            prev_sample = sample
    return (imu_heading, intervals)


def calculate_heading_error(imu_heading: float, odom_yaw: float) -> float:
    """Return your wrapped final comparison error in radians."""
    return wrap_angle(imu_heading - odom_yaw)


@dataclass
class MatchedHeadingSample:
    imu: ImuSample
    observation: OdomSample | None
    observation_age_s: float | None


@dataclass
class HeadingTraceSample:
    timestamp_ns: int
    heading: float
    correction_accepted: bool
    time_since_correction_s: float | None


@dataclass
class CorrectedHeadingResult:
    final_heading: float
    accepted_observations: int
    stale_observations: int
    innovations: list[float]
    trace: list[HeadingTraceSample] = field(default_factory=list)
    suppressed_observations: int = 0


def match_heading_observations(
    imu: list[ImuSample], odom: list[OdomSample]
) -> list[MatchedHeadingSample]:
    """Offer each latest causal observation once; leave age acceptance to you.

    Older observations superseded between IMU samples are not offered. Equal
    odometry timestamps are treated as one observation (last recorded wins).
    Duplicate/backward IMU times cannot offer an observation a second time.
    """
    if any(b.timestamp_ns < a.timestamp_ns for a, b in zip(odom, odom[1:])):
        raise ValueError("Odometry header timestamps decrease; inspect clock ordering.")
    matches = []
    index = 0
    last_offered_stamp = None
    for sample in imu:
        latest = None
        while index < len(odom) and odom[index].timestamp_ns <= sample.timestamp_ns:
            latest = odom[index]
            index += 1
        if latest is not None and latest.timestamp_ns == last_offered_stamp:
            latest = None
        age = None
        if latest is not None:
            last_offered_stamp = latest.timestamp_ns
            age = (sample.timestamp_ns - latest.timestamp_ns) * 1e-9
        matches.append(MatchedHeadingSample(sample, latest, age))
    return matches


def correct_heading(
    predicted_heading: float, observed_yaw: float, correction_gain: float
) -> tuple[float, float]:
    """Return (corrected heading, wrapped innovation), both in radians."""
    innovation = wrap_angle(observed_yaw - predicted_heading)
    corrected_heading = predicted_heading + correction_gain * innovation
    return wrap_angle(corrected_heading), innovation

def estimate_corrected_heading(
    matches: list[MatchedHeadingSample], initial_heading: float,
    correction_gain: float, max_observation_age_s: float,
    *, collect_trace: bool = False, gyro_bias_rad_s: float = 0.0,
    dropout_window_ns: tuple[int, int] | None = None,
) -> CorrectedHeadingResult:
    """Run your prediction/correction loop on the matched stream."""
    # Week 10 exercise: wire bias into prediction and implement the dropout
    # gate before removing this guard. Record the suppressed count in the result.

    accepted = 0
    rejected = 0
    suppressed = 0
    innovations = []
    trace = []
    last_correction_ns = None

    corrected_heading = initial_heading
    prev_match : MatchedHeadingSample | None = None
    for match in matches:
        if prev_match is None:
            prev_match = match
            if collect_trace:
                trace.append(HeadingTraceSample(
                    match.imu.timestamp_ns, corrected_heading, False, None
                ))
            continue
        # Propagate raw heading forward via IMU sample
        dt_imu_s = (match.imu.timestamp_ns - prev_match.imu.timestamp_ns) * 1e-9
        if (dt_imu_s <= 0):
            continue

        gyro_update = dt_imu_s * (match.imu.angular_velocity_z + gyro_bias_rad_s)
        corrected_heading = wrap_angle(
            corrected_heading + gyro_update
        )
        correction_accepted = False
        # If we have an odometry sample, apply a correction
        if (match.observation is not None and
            match.observation_age_s is not None):
            # Apply suppression if supplied a dropout window
            if (dropout_window_ns is None or
                dropout_window_ns is not None and
                (match.imu.timestamp_ns < dropout_window_ns[0] or
                 match.imu.timestamp_ns >= dropout_window_ns[1])):
                if (match.observation_age_s <= max_observation_age_s):
                    corrected_heading, wrapped_inno = correct_heading(
                        corrected_heading,
                        match.observation.yaw,
                        correction_gain
                    )
                    accepted += 1
                    innovations.append(wrapped_inno)
                    correction_accepted = True
                    last_correction_ns = match.imu.timestamp_ns
                else:
                    rejected += 1
            elif (dropout_window_ns is not None and
                  (match.imu.timestamp_ns >= dropout_window_ns[0] and
                   match.imu.timestamp_ns < dropout_window_ns[1])):
                suppressed += 1
        if collect_trace:
            timestamp_ns = match.imu.timestamp_ns
            time_since_correction_s = (
                None if last_correction_ns is None
                else (timestamp_ns - last_correction_ns) * 1e-9
            )
            trace.append(HeadingTraceSample(
                timestamp_ns, corrected_heading, correction_accepted, time_since_correction_s
            ))
        # Advance
        prev_match = match
    return CorrectedHeadingResult(
        corrected_heading,
        accepted,
        rejected,
        innovations,
        trace=trace,
        suppressed_observations=suppressed
    )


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
    print_replay_checkpoint("Final sample", trace[-1], odom, final=True)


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
    sample_details = f"correction accepted={row.correction_accepted} | {reference}"
    if final:
        print("\nFinal estimate")
        print(f"Corrected final heading: {row.heading:.6f} rad")
        print(f"Corrected final error: {error_text}")
        print(f"{label}: IMU={row.timestamp_ns} ns, {sample_details}")
    else:
        print(f"{label}: heading error={error_text} | IMU={row.timestamp_ns} ns, "
              f"estimated yaw={row.heading:.6f} rad, {sample_details}")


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
    suppress_odometry: bool = False,
) -> None:
    replay_requested = dropout_window_s is not None or gyro_bias_rad_s != 0.0
    if suppress_odometry and dropout_window_s is None:
        raise ValueError("Odometry suppression requires a dropout window.")
    print("\nTopic timing (header timestamps)")
    print_topic_periods("IMU", samples.imu)
    print_topic_periods("Odometry", samples.odom)

    if suppress_odometry:
        case = "Biased dropout" if gyro_bias_rad_s != 0.0 else "Unbiased dropout"
    else:
        case = "Biased control" if gyro_bias_rad_s != 0.0 else "Baseline"
    print(f"\nWeek 10 — {case}")
    print("Run settings")
    print(f"Gyro bias: {gyro_bias_rad_s:.6f} rad/s")
    print(f"Correction gain: {correction_gain:.6f}")
    correction_mode = "suppressed inside checkpoint window" if suppress_odometry else "enabled throughout"
    print(f"Odometry corrections: {correction_mode}")
    if (max_observation_age_s is None or
        not math.isfinite(max_observation_age_s) or
        max_observation_age_s <= 0):
        if replay_requested:
            raise ValueError("Week 10 replay requires a finite, positive observation-age limit.")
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
        result = estimate_corrected_heading(
            matches, interval.odom_start.yaw, correction_gain, max_observation_age_s,
            collect_trace=window_ns is not None,
            gyro_bias_rad_s=gyro_bias_rad_s,
            dropout_window_ns=window_ns if suppress_odometry else None,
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
    else:
        print_replay_checkpoints(result, samples.odom, window_ns)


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


def calculate_acceleration_magnitude(ax: float, ay: float, az: float) -> float:
    return math.sqrt(ax**2 + ay**2 + az**2)

def calculate_odom_yaw_rates(samples: list[OdomSample]) -> list[float]:
    yaw_rates = []
    prev_sample = None

    for odom_sample in samples:
        if prev_sample is None:
            prev_sample = odom_sample
            continue

        delta_yaw = wrap_angle(odom_sample.yaw - prev_sample.yaw)

        dt = (odom_sample.timestamp_ns - prev_sample.timestamp_ns) * 1e-9
        prev_sample = odom_sample
        if dt > 0:
            yaw_rates.append(delta_yaw / dt)
    return yaw_rates
        


def compare_yaw_rate_signs(imu_mean: float, odom_mean: float) -> bool:
    # and sign agreement, as specified in the plan.
    # Noise on a zero mean sample could say their signs don't agree, we don't really care about that
    IMU_THRESHOLD = 0.01
    if (abs(imu_mean) < IMU_THRESHOLD and abs(odom_mean) < IMU_THRESHOLD):
        return True
    elif (abs(imu_mean) < IMU_THRESHOLD or abs(odom_mean) < IMU_THRESHOLD):
        return False

    if (imu_mean > 0 and odom_mean > 0) or (imu_mean < 0 and odom_mean < 0):
        return True
    else:
        return False


def read_bag(
    bag: Path, imu_topic: str, odom_topic: str, storage_id: str
) -> BagSamples:
    # Lazy imports keep --help usable outside a ROS shell.
    try:
        import rosbag2_py
        from nav_msgs.msg import Odometry
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Imu
    except ImportError as exc:
        raise RuntimeError(
            "ROS 2 Python imports failed. Source your ROS 2 setup.bash and use "
            f"its compatible Python interpreter.\n{exc}"
        ) from exc

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    topics = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    expected = {imu_topic: "sensor_msgs/msg/Imu", odom_topic: "nav_msgs/msg/Odometry"}
    for topic, message_type in expected.items():
        if topics.get(topic) != message_type:
            raise ValueError(
                f"{bag}: expected {topic} with type {message_type}; "
                f"found {topics.get(topic, 'no such topic')}. "
                "Check your topic arguments or record a bag containing both "
                f"{imu_topic} and {odom_topic}."
            )

    try:
        from tf_transformations import euler_from_quaternion
    except ImportError as exc:
        raise RuntimeError(
            "The quaternion helper tf_transformations is missing. On ROS 2 "
            "Humble, install ros-humble-tf-transformations and source setup.bash."
        ) from exc

    reader.set_filter(rosbag2_py.StorageFilter(topics=[imu_topic, odom_topic]))
    samples = BagSamples()
    while reader.has_next():
        topic, serialized_data, _bag_timestamp_ns = reader.read_next()
        message_type = Imu if topic == imu_topic else Odometry
        message = deserialize_message(serialized_data, message_type)
        stamp = message.header.stamp
        # Use measurement timestamps consistently, never bag receipt timestamps.
        timestamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if topic == imu_topic:
            acceleration = message.linear_acceleration
            samples.imu.append(
                ImuSample(
                    timestamp_ns,
                    message.angular_velocity.z,
                    acceleration.x,
                    acceleration.y,
                    acceleration.z,
                )
            )
            samples.imu_frames.add(message.header.frame_id)
        else:
            q = message.pose.pose.orientation
            # tf expects quaternion components in x, y, z, w order.
            _roll, _pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            samples.odom.append(OdomSample(timestamp_ns, yaw))
            samples.odom_frames.add((message.header.frame_id, message.child_frame_id))

    for topic, values in ((imu_topic, samples.imu), (odom_topic, samples.odom)):
        if not values:
            raise ValueError(f"{bag}: no messages found on {topic}; check ros2 bag info.")
    return samples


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


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stationary_bag", type=Path, nargs="?", help="Optional stationary bag directory")
    parser.add_argument("positive_yaw_bag", type=Path, help="Positive-yaw bag directory")
    parser.add_argument("--imu-topic", default="/chassis/imu")
    parser.add_argument("--odom-topic", default="/chassis/odom")
    parser.add_argument("--correction-gain", type=float, default=0.05)
    parser.add_argument("--max-observation-age-s", type=float, default=None,
                        help="Your chosen maximum observation age in seconds")
    parser.add_argument("--gyro-bias-rad-s", type=float, default=0.0,
                        help="Gyro z bias in rad/s (default: 0)")
    parser.add_argument("--dropout-window-s", type=float, nargs=2, metavar=("START", "END"),
                        help="Replay checkpoints in seconds from the shared interval start")
    parser.add_argument("--suppress-odometry", action="store_true",
                        help="Enable the dropout exercise within the checkpoint window")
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
    replay_requested = args.gyro_bias_rad_s != 0.0 or args.dropout_window_s is not None
    if replay_requested and args.max_observation_age_s is None:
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
        )
    except (ValueError, NotImplementedError) as exc:
        parser.exit(1, f"Error: {exc}\n")


if __name__ == "__main__":
    main()
