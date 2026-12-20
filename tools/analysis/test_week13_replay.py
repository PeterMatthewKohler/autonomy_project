"""Week 13 replay exercise. No ROS installation or recordings required."""

import unittest

from imu_odom import two_state, two_state_replay
from imu_odom.bag import ImuSample, OdomSample
from imu_odom.heading import MatchedHeadingSample


def sample(time_ms, gyro_rad_s, yaw_rad=None, age_ms=0):
    timestamp_ns = time_ms * 1_000_000
    imu = ImuSample(timestamp_ns, gyro_rad_s, 0.0, 0.0, 0.0)
    if yaw_rad is None:
        return MatchedHeadingSample(imu, None, None)
    odom = OdomSample(timestamp_ns - age_ms * 1_000_000, yaw_rad)
    return MatchedHeadingSample(imu, odom, age_ms / 1000)


class HeadingBiasReplayTests(unittest.TestCase):
    def test_bias_learning_and_rejected_samples(self):
        config = two_state.FilterConfig()
        yaw = 0.4
        bias = 0.02
        # The first observation anchors heading. The next 50 lie exactly
        # on the age limit, with a stationary rover and a biased gyro.
        matches = [sample(0, bias, yaw)]
        matches.extend(sample(i * 200, bias, yaw, age_ms=100) for i in range(1, 51))
        learned = two_state_replay.replay(matches, config, max_observation_age_s=0.10)
        self.assertAlmostEqual(learned.final_state.bias_rad_s, bias, delta=0.002)
        self.assertAlmostEqual(learned.final_state.heading_rad, yaw, delta=0.002)
        self.assertEqual(learned.accepted_observations, 50)
        self.assertEqual(learned.stale_observations, 0)

        # Only the last row advances time. Its stale yaw must have no effect,
        # but the current gyro measurement must still drive a 0.2 s prediction.
        tail = [
            sample(10_000, 9.0),  # duplicate
            sample(9_950, 9.0),   # backward
            sample(10_200, 0.32, -2.0, age_ms=101),
        ]
        result = two_state_replay.replay(matches + tail, config, max_observation_age_s=0.10)
        expected = two_state.predict(learned.final_state, 0.32, 0.2, config)
        self.assertAlmostEqual(result.final_state.heading_rad, expected.heading_rad)
        self.assertAlmostEqual(result.final_state.bias_rad_s, expected.bias_rad_s)
        self.assertAlmostEqual(result.final_state.covariance.p00, expected.covariance.p00)
        self.assertAlmostEqual(result.final_state.covariance.p11, expected.covariance.p11)
        self.assertEqual(result.accepted_observations, 50)
        self.assertEqual(result.stale_observations, 1)
        self.assertIn(5_000_000_000, [row.timestamp_ns for row in learned.trace])
        self.assertEqual(
            [row.timestamp_ns for row in result.trace],
            [row.timestamp_ns for row in learned.trace] + [10_200_000_000],
        )


if __name__ == "__main__":
    unittest.main()
