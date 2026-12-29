"""Week 13 exercise: apply the Week 12 filter to matched IMU and odometry samples."""

from dataclasses import dataclass

from . import two_state
from .heading import MatchedHeadingSample


@dataclass(frozen=True)
class TraceSample:
    """One IMU timestamp and the state you chose to log at that step.
    
    Stores the posterior when an observation is accepted,
    otherwise the prediction. Only accepted updates carry an innovation,
    its variance, and the observation age from the message header stamps.
    """

    timestamp_ns: int
    state: two_state.State
    innovation_rad: float | None = None
    innovation_variance_rad2: float | None = None
    observation_age_s: float | None = None


@dataclass(frozen=True)
class ReplayResult:
    """The final state includes heading, bias and their covariance."""

    final_state: two_state.State
    accepted_observations: int
    stale_observations: int
    trace: list[TraceSample]


def replay(
    matches: list[MatchedHeadingSample],
    config: two_state.FilterConfig,
    max_observation_age_s: float,
) -> ReplayResult:
    """Replay in recorded order. The first odometry anchor is not an update."""
    # TODO (you): Initialize two_state.State from the first causal odometry
    # anchor with zero bias. Choose which IMU timestamp starts the clock.
    # For each subsequent match:
    #   1. Compute dt from header stamps. Reject duplicates and backward
    #      stamps without moving the clock. Predict with the current gyro.
    #   2. Distinguish missing, stale and usable observations. Apply the
    #      inclusive age limit, call two_state.update and track both counts.
    #   3. Carry the state forward. Log a TraceSample for each valid step,
    #      documenting whether you chose the prior or posterior for the trace.
    # Return a ReplayResult with the final state, counts and trace.
    curr_state = None
    prev_match = None
    accepted = 0
    stale = 0
    trace = []

    for match in matches:
        # Wait for the first imu+odom sample
        if (curr_state is None and match.observation is None):
            continue
        # Init
        if prev_match is None:
            prev_match = match
            curr_state = two_state.State(heading_rad=prev_match.observation.yaw)
            continue
        # Propagate state forward with prediction
        dt_imu_s = (match.imu.timestamp_ns - prev_match.imu.timestamp_ns) * 1e-9
        if (dt_imu_s <= 0):
            continue

        predicted_state = two_state.predict(curr_state, match.imu.angular_velocity_z, dt_imu_s, config)

        # Update state with correction
        if (match.observation is not None and
            match.observation_age_s is not None):
            if (match.observation_age_s <= max_observation_age_s):
                updated_state = two_state.update(predicted_state, match.observation.yaw, config)
                curr_state = updated_state.state
                accepted += 1
                # Log posterior
                trace.append(TraceSample(
                    timestamp_ns=match.imu.timestamp_ns,
                    state=updated_state.state,
                    innovation_rad=updated_state.innovation_rad,
                    innovation_variance_rad2=updated_state.innovation_variance_rad2,
                    observation_age_s=match.observation_age_s,
                ))
                prev_match = match
                continue
            else:
                stale += 1
        # If no correction just use the predicted state
        curr_state = predicted_state
        trace.append(TraceSample(match.imu.timestamp_ns, predicted_state, None))
        prev_match = match

    return ReplayResult(curr_state, accepted, stale, trace)
