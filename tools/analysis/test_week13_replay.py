"""Week 13 replay and Week 14 diagnostics on synthetic samples."""

from contextlib import redirect_stdout
from io import StringIO
import unittest

import analyze_heading_bias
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
    def test_missing_odometry_still_predicts_and_advances_time(self):
        matches = [
            sample(0, 0.0, yaw_rad=0.0),
            sample(100, 1.0),
            sample(200, 2.0, yaw_rad=0.3),
        ]
        result = two_state_replay.replay(matches, two_state.FilterConfig(), max_observation_age_s=0.10)

        self.assertEqual([row.timestamp_ns for row in result.trace], [100_000_000, 200_000_000])
        missing, accepted = result.trace
        self.assertAlmostEqual(missing.state.heading_rad, 0.1)
        self.assertIsNone(missing.innovation_rad)
        # The second rate contributes 0.2 rad over just the last 100 ms.
        self.assertAlmostEqual(accepted.innovation_rad, 0.0)
        self.assertAlmostEqual(accepted.state.heading_rad, 0.3)
        self.assertEqual(result.accepted_observations, 1)
        self.assertEqual(result.stale_observations, 0)

    def test_accepted_update_exposes_innovation_variance(self):
        matches = [sample(0, 0.0, yaw_rad=0.0), sample(100, 1.0, yaw_rad=-0.2)]
        result = two_state_replay.replay(matches, two_state.FilterConfig(), max_observation_age_s=0.10)
        accepted, = result.trace
        self.assertIsInstance(accepted.innovation_variance_rad2, float)
        self.assertAlmostEqual(accepted.innovation_variance_rad2, 0.020125)

    def test_observation_age_is_logged_only_for_accepted_updates(self):
        config = two_state.FilterConfig()
        matches = [
            sample(0, 0.0, yaw_rad=0.0),
            sample(100, 0.0, yaw_rad=0.0),
            sample(200, 1.0, yaw_rad=-0.2, age_ms=50),
            sample(300, 0.0),
            sample(400, 0.0, yaw_rad=1.0, age_ms=101),
        ]
        result = two_state_replay.replay(matches, config, max_observation_age_s=0.10)
        zero, accepted, missing, stale = result.trace
        self.assertEqual(zero.innovation_rad, 0.0)
        self.assertEqual(zero.observation_age_s, 0.0)
        self.assertAlmostEqual(accepted.observation_age_s, 0.05)
        for row in (missing, stale):
            self.assertIsNone(row.innovation_rad)
            self.assertIsNone(row.innovation_variance_rad2)
            self.assertIsNone(row.observation_age_s)

    def test_innovation_report_uses_only_accepted_updates(self):
        state = two_state.State()
        trace = [
            two_state_replay.TraceSample(100_000_000, state, innovation_rad=0.0,
                                         innovation_variance_rad2=0.04, observation_age_s=0.0),
            two_state_replay.TraceSample(200_000_000, state, innovation_rad=-0.3,
                                         innovation_variance_rad2=0.01, observation_age_s=0.05),
            two_state_replay.TraceSample(300_000_000, state),
        ]
        output = StringIO()
        with redirect_stdout(output):
            analyze_heading_bias.print_innovation_report(trace)
        table = dict(line.strip("| ").split(" | ") for line in output.getvalue().splitlines())
        self.assertEqual(table["Accepted innovation count"], "2")
        mean_nis = float(table["Mean NIS"])
        self.assertGreaterEqual(mean_nis, 0.0)
        self.assertAlmostEqual(mean_nis, 4.5)
        self.assertAlmostEqual(float(table["RMS innovation"].split()[0]), 0.212132034)
        self.assertAlmostEqual(float(table["Mean predicted innovation standard deviation"].split()[0]), 0.15)
        self.assertEqual(float(table["Fraction of NIS values above 3.84"]), 0.5)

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
