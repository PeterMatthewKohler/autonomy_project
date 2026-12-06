"""Interfaces for the Week 11 scalar heading exercise."""

from dataclasses import dataclass

from .heading import CorrectedHeadingResult, MatchedHeadingSample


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
    raise NotImplementedError("TODO (you): implement Week 11 scalar prediction.")


def update_scalar_heading(
    predicted: ScalarHeadingState,
    observed_yaw_rad: float,
    measurement_variance_rad2: float,
) -> ScalarHeadingUpdate:
    """Return the corrected state, wrapped innovation, and applied gain."""
    raise NotImplementedError("TODO (you): implement Week 11 scalar correction.")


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
    raise NotImplementedError("TODO (you): integrate your scalar equations into the Week 11 replay.")
