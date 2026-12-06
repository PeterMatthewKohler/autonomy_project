"""Interfaces for the Week 11 scalar heading exercise."""

from dataclasses import dataclass

from .heading import CorrectedHeadingResult, MatchedHeadingSample, HeadingTraceSample, wrap_angle


@dataclass(frozen=True)
class ScalarHeadingConfig:
    """Illustrative Week 11 variance assumptions."""

    initial_variance_rad2: float = 0.01
    process_variance_rate_rad2_per_s: float = 0.001
    measurement_variance_rad2: float = 0.01


@dataclass(frozen=True)
class ScalarHeadingState:
    heading_rad: float
    variance_rad2: float


@dataclass(frozen=True)
class ScalarHeadingUpdate:
    state: ScalarHeadingState
    innovation_rad: float
    gain: float


def predict_scalar_heading(
    state: ScalarHeadingState,
    gyro_z_rad_s: float,
    dt_s: float,
    process_variance_rate_rad2_per_s: float,
) -> ScalarHeadingState:
    """Return the predicted wrapped heading and variance."""
    pred_heading_rad = wrap_angle(state.heading_rad + gyro_z_rad_s * dt_s)
    pred_var_rad2 = state.variance_rad2 + process_variance_rate_rad2_per_s * dt_s
    return ScalarHeadingState(pred_heading_rad, pred_var_rad2)


def update_scalar_heading(
    predicted: ScalarHeadingState,
    observed_yaw_rad: float,
    measurement_variance_rad2: float,
) -> ScalarHeadingUpdate:
    """Return the corrected state, wrapped innovation, and applied gain."""
    K = predicted.variance_rad2 / (predicted.variance_rad2 + measurement_variance_rad2) # K = P^- / (P^- + R)
    y = wrap_angle(observed_yaw_rad - predicted.heading_rad) # y = wrap(z - theta^-)
    corrected_heading_rad = wrap_angle(predicted.heading_rad + K*y) # theta^+
    corrected_var_rad2 = (1 - K)*predicted.variance_rad2 
    state = ScalarHeadingState(corrected_heading_rad, corrected_var_rad2)
    return ScalarHeadingUpdate(state, y, K)


def estimate_scalar_heading(
    matches: list[MatchedHeadingSample],
    initial_heading: float,
    max_observation_age_s: float,
    config: ScalarHeadingConfig,
    *,
    collect_trace: bool = False,
    gyro_bias_rad_s: float = 0.0,
    dropout_window_ns: tuple[int, int] | None = None,
) -> CorrectedHeadingResult:
    """Replay the matched stream with scalar uncertainty and optional trace rows.

    The dropout window uses absolute header timestamps, with an inclusive
    start and exclusive end as in the fixed-gain replay.
    """
    accepted = 0
    rejected = 0
    suppressed = 0
    innovations = []
    trace = []
    last_correction_ns = None


    curr_state = ScalarHeadingState(initial_heading, config.initial_variance_rad2)
    prev_match : MatchedHeadingSample | None = None
    for match in matches:
        if prev_match is None: # Initialization
            prev_match = match
            if collect_trace:
                trace.append(HeadingTraceSample(
                    match.imu.timestamp_ns, curr_state.heading_rad, False, None, curr_state.variance_rad2, None
                ))
            continue
        # Prediction step
        dt_imu_s = (match.imu.timestamp_ns - prev_match.imu.timestamp_ns) * 1e-9
        if (dt_imu_s <= 0):
            continue
        scalar_pred = predict_scalar_heading(curr_state, 
                                             match.imu.angular_velocity_z + gyro_bias_rad_s,
                                             dt_imu_s,
                                             config.process_variance_rate_rad2_per_s)
        curr_state = ScalarHeadingState(scalar_pred.heading_rad, scalar_pred.variance_rad2)
        # If we have an odometry sample, apply a correction
        correction_accepted = False
        if (match.observation is not None and
            match.observation_age_s is not None):
            # Apply suppression if supplied a dropout window
            if (dropout_window_ns is None or
                dropout_window_ns is not None and
                (match.imu.timestamp_ns < dropout_window_ns[0] or
                 match.imu.timestamp_ns >= dropout_window_ns[1])):
                if (match.observation_age_s <= max_observation_age_s):
                    scalar_update = update_scalar_heading(
                        scalar_pred, match.observation.yaw, config.measurement_variance_rad2
                    )
                    accepted += 1
                    innovations.append(scalar_update.innovation_rad)
                    correction_accepted = True
                    last_correction_ns = match.imu.timestamp_ns
                    curr_state = scalar_update.state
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
            gain = None
            if correction_accepted:
                gain = scalar_update.gain
            trace.append(HeadingTraceSample(
                timestamp_ns,
                curr_state.heading_rad,
                correction_accepted,
                time_since_correction_s,
                curr_state.variance_rad2,
                gain
            ))
        # Advance
        prev_match = match
    return CorrectedHeadingResult(
        curr_state.heading_rad,
        accepted,
        rejected,
        innovations,
        trace,
        suppressed
    )