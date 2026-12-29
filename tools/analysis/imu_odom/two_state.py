"""Week 12 heading and gyro-bias estimator exercise."""

from dataclasses import dataclass, field
from .heading import wrap_angle
import numpy as np


@dataclass(frozen=True)
class FilterConfig:
    """Fixed variance assumptions for the synthetic experiment."""

    heading_variance_rate_rad2_per_s: float = 0.001  # qθ
    bias_variance_rate_rad2_per_s3: float = 0.00001  # qb
    measurement_variance_rad2: float = 0.01  # R


@dataclass(frozen=True)
class Covariance:
    """Rows and columns follow the state order [heading, bias]."""

    p00: float = 0.01    # Pθθ, rad²
    p01: float = 0.0     # Pθb, rad²/s
    p10: float = 0.0     # Pbθ, rad²/s
    p11: float = 0.0025  # Pbb, rad²/s²
    def to_matrix(self) -> np.ndarray:
        return np.array([
            [self.p00, self.p01],
            [self.p10, self.p11]
        ])


@dataclass(frozen=True)
class State:
    heading_rad: float = 0.0
    bias_rad_s: float = 0.0
    covariance: Covariance = field(default_factory=Covariance)



@dataclass(frozen=True)
class Update:
    """Posterior state and diagnostics from one heading observation."""

    state: State
    innovation_rad: float
    heading_gain: float  # dimensionless
    bias_gain_per_s: float
    innovation_variance_rad2: float | None


def predict(
    state: State, gyro_z_rad_s: float, dt_s: float, config: FilterConfig
) -> State:
    """Return the predicted heading, bias, and all four covariance entries."""
    # Pred heading & bias
    pred_heading_rad = wrap_angle(
        state.heading_rad + (gyro_z_rad_s - state.bias_rad_s) * dt_s
    )
    pred_bias_rad_s = state.bias_rad_s # Pass bias right through
    # Pred covariance
    F = np.array([[1, -dt_s],
                  [0, 1]]) # State transition matrix (F)
    Q = np.array([[config.heading_variance_rate_rad2_per_s * dt_s, 0],
                  [0, config.bias_variance_rate_rad2_per_s3 * dt_s]])
    p = state.covariance
    P = np.array([[p.p00, p.p01],
                  [p.p10, p.p11]])
    P_pred = F @ P @ F.T + Q
    covariance = Covariance(*P_pred.flatten())
    return State(pred_heading_rad, pred_bias_rad_s, covariance)



def update(predicted: State, observed_yaw_rad: float, config: FilterConfig) -> Update:
    """Return the corrected state, wrapped innovation, and both gains."""
    H = np.array([[1, 0]])
    P_minus = predicted.covariance.to_matrix()
    y = wrap_angle(observed_yaw_rad - predicted.heading_rad)
    # Innovation covariance S
    R = config.measurement_variance_rad2
    S = H @ P_minus @ H.T + R
    K = P_minus @ H.T @ np.linalg.inv(S)
    heading_corrected = wrap_angle(predicted.heading_rad + K[0, 0] * y)
    bias_corrected = predicted.bias_rad_s + (K[1, 0] * y)
    cov_corrected = (np.identity(2) - K @ H) @ P_minus
    state = State(heading_corrected, bias_corrected, Covariance(*cov_corrected.flatten()))
    return Update(state, y, K[0, 0], K[1, 0], innovation_variance_rad2=S.item(0, 0))
