"""Heading calculations and observation matching for offline replay."""

from dataclasses import dataclass, field
import math

from .bag import BagSamples, ImuSample, OdomSample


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
    variance_rad2: float | None = None
    gain: float | None = None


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
