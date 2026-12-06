import contextlib
import csv
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import analyze_imu_odom as analysis

M_PI = analysis.math.pi

def imu_at(*times):
    return [analysis.ImuSample(t, 0.0, 0.0, 0.0, 0.0) for t in times]


class StreamMatchingTests(unittest.TestCase):
    def test_latest_causal_observation_is_offered_once(self):
        odom = [analysis.OdomSample(t, 0.0) for t in (5, 15, 18, 40)]
        matches = analysis.match_heading_observations(imu_at(0, 10, 20, 30), odom)
        self.assertEqual(
            [m.observation.timestamp_ns if m.observation else None for m in matches],
            [None, 5, 18, None],
        )
        self.assertAlmostEqual(matches[2].observation_age_s, 2e-9)

    def test_repeated_timestamp_is_not_a_new_observation(self):
        odom = [analysis.OdomSample(t, 0.0) for t in (5, 5, 20)]
        matches = analysis.match_heading_observations(imu_at(10, 10, 9, 25), odom)
        self.assertEqual([m.observation is not None for m in matches], [True, False, False, True])

    def test_decreasing_odometry_timestamps_are_reported(self):
        with self.assertRaisesRegex(ValueError, 'timestamps decrease'):
            analysis.match_heading_observations(imu_at(20), [
                analysis.OdomSample(10, 0.0), analysis.OdomSample(5, 0.0)
            ])

    def test_age_policy_is_not_silently_selected(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            analysis.print_corrected_comparison(
                analysis.BagSamples(imu=imu_at(0, 10)), 0.05, None
            )
        printed = output.getvalue()
        self.assertIn("Observation-age limit: None", printed)
        self.assertIn('IMU header period', printed)
        self.assertNotIn('Corrected final heading:', printed)


class ReplayScaffoldTests(unittest.TestCase):
    def test_trace_distinguishes_anchor_accepted_correction_and_prediction(self):
        second = 1_000_000_000
        matches = analysis.match_heading_observations(
            imu_at(0, second, 2 * second), [analysis.OdomSample(second, 0.5)]
        )
        result = analysis.estimate_corrected_heading(
            matches, 0.0, 1.0, 0.5, collect_trace=True
        )

        self.assertEqual(
            [(row.timestamp_ns, row.correction_accepted, row.time_since_correction_s)
             for row in result.trace],
            [(0, False, None), (second, True, 0.0), (2 * second, False, 1.0)],
        )
        self.assertAlmostEqual(result.trace[-1].heading, 0.5)

    def test_checkpoint_report_uses_causal_reference_and_pre_resume_sample(self):
        second = 1_000_000_000
        samples = analysis.BagSamples(
            imu=imu_at(0, second, 2 * second, 3 * second, 4 * second),
            odom=[
                analysis.OdomSample(0, 0.0),
                analysis.OdomSample(second, 0.5),
                analysis.OdomSample(2 * second + 100_000_000, 1.0),
                analysis.OdomSample(4 * second, 1.5),
            ],
        )
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            analysis.print_corrected_comparison(
                samples, 1.0, 1.0, dropout_window_s=(1.0, 3.0)
            )

        end_line = next(
            line for line in output.getvalue().splitlines()
            if line.startswith("Window end")
        )
        self.assertIn("IMU=2000000000 ns", end_line)
        self.assertIn("reference=1000000000 ns", end_line)
        self.assertIn("reference age=1.000000 s", end_line)


class YourWeek9EquationTests(unittest.TestCase):
    def test_nonzero_propagation(self):
        step_ns = 400_000_000  # 0.4 seconds
        samples = [
            analysis.ImuSample(i * step_ns, 0.5, 0.0, 0.0, 0.0)
            for i in range(6)
        ]
        heading, intervals = analysis.propagate_imu_heading(samples, 0.0)
        self.assertEqual(intervals, 5)
        self.assertAlmostEqual(heading, 1.0)

    def test_nonpositive_time(self):
        step_ns = 400_000_000  # 0.4 seconds
        samples = [
            analysis.ImuSample(0 * step_ns, 0.5, 0.0, 0.0, 0.0),
            analysis.ImuSample(0 * step_ns, 0.5, 0.0, 0.0, 0.0),
            analysis.ImuSample(-1 * step_ns, 0.5, 0.0, 0.0, 0.0),
            analysis.ImuSample(1 * step_ns, 0.5, 0.0, 0.0, 0.0),
        ]
        heading, intervals = analysis.propagate_imu_heading(samples, 0.0)
        self.assertEqual(intervals, 1)
        self.assertAlmostEqual(heading, 0.2)

    def test_wrapped_innovation(self):
        predicted = M_PI - 0.1
        observed = -M_PI + 0.1
        gain = 0.75
        corrected_heading, wrapped_innovation = analysis.correct_heading(
            predicted,
            observed,
            gain
        )
        self.assertAlmostEqual(corrected_heading, -M_PI + 0.05)
        self.assertAlmostEqual(wrapped_innovation, 0.2)

    def test_gain_endpoints(self):
        heading, _ = analysis.correct_heading(
            0.5,
            0.6,
            0.0
        )
        self.assertEqual(heading, 0.5)
        heading, _ = analysis.correct_heading(
            0.5,
            0.6,
            1.0
        )
        self.assertEqual(heading, 0.6)


class Week11ScaffoldTests(unittest.TestCase):
    def test_cli_passes_shared_replay_inputs_and_reports_scalar_trace(self):
        second = 1_000_000_000
        samples = analysis.BagSamples(
            imu=imu_at(0, second, 2 * second, 3 * second, 4 * second),
            odom=[analysis.OdomSample(t, 0.25) for t in (0, second, 3 * second, 4 * second)],
        )
        trace = [
            analysis.HeadingTraceSample(0, 0.25, False, None, variance_rad2=0.01),
            analysis.HeadingTraceSample(second, 0.25, True, 0.0, variance_rad2=0.002, gain=0.2),
            analysis.HeadingTraceSample(2 * second, 0.5, False, 1.0, variance_rad2=0.003),
            analysis.HeadingTraceSample(3 * second, 0.4, True, 0.0, variance_rad2=0.0025, gain=0.3),
            analysis.HeadingTraceSample(4 * second, 0.4, False, 1.0, variance_rad2=0.0035),
        ]
        result = analysis.CorrectedHeadingResult(0.4, 2, 0, [], trace, 0)
        output = io.StringIO()
        with TemporaryDirectory() as directory:
            path = Path(directory) / "trace.csv"
            args = [
                "analyze_imu_odom.py", directory, "--estimator", "scalar-kalman",
                "--max-observation-age-s", "0.05", "--gyro-bias-rad-s", "0.02",
                "--dropout-window-s", "2", "3", "--suppress-odometry",
                "--trace-csv", str(path),
            ]
            with (patch("sys.argv", args), patch.object(analysis, "read_bag", return_value=samples),
                  patch.object(analysis.scalar, "estimate_scalar_heading", return_value=result) as replay,
                  contextlib.redirect_stdout(output)):
                analysis.main()
            with path.open(encoding="utf-8", newline="") as stream:
                rows = list(csv.DictReader(stream))

        matches, anchor, max_age, config = replay.call_args.args
        self.assertEqual(matches, analysis.match_heading_observations(samples.imu, samples.odom))
        self.assertEqual((anchor, max_age), (0.25, 0.05))
        self.assertEqual(config, analysis.ScalarHeadingConfig())
        self.assertEqual(replay.call_args.kwargs, {
            "collect_trace": True,
            "gyro_bias_rad_s": 0.02,
            "dropout_window_ns": (2 * second, 3 * second),
        })
        self.assertIn("Week 11", output.getvalue())
        self.assertIn("Last accepted gain before window: 0.200000", output.getvalue())
        self.assertIn("First accepted update after window: IMU=3000000000 ns, "
                      "gain=0.300000, P=0.002500 rad²", output.getvalue())
        self.assertEqual(rows[2], {
            "timestamp_ns": "2000000000", "heading_rad": "0.5", "variance_rad2": "0.003",
            "correction_accepted": "False", "gain": "", "time_since_correction_s": "1.0",
        })

    def test_scalar_cli_requires_an_age_limit(self):
        args = ["analyze_imu_odom.py", ".", "--estimator", "scalar-kalman"]
        output = io.StringIO()
        with (patch("sys.argv", args), contextlib.redirect_stderr(output),
              self.assertRaises(SystemExit) as error):
            analysis.main()
        self.assertEqual(error.exception.code, 2)
        self.assertIn("Week 11 scalar Kalman replay requires --max-observation-age-s.", output.getvalue())


@unittest.skip("Enable when beginning the Week 11 equation exercise.")
class YourWeek11EquationTests(unittest.TestCase):
    def test_prediction_wraps_heading_and_adds_process_variance(self):
        state = analysis.ScalarHeadingState(M_PI - 0.1, 0.01)
        prediction = analysis.predict_scalar_heading(state, 0.4, 0.5, 0.001)
        self.assertAlmostEqual(prediction.heading_rad, -M_PI + 0.1)
        self.assertAlmostEqual(prediction.variance_rad2, 0.0105)

    def test_equal_variances_give_half_gain(self):
        predicted = analysis.ScalarHeadingState(0.1, 0.01)
        update = analysis.update_scalar_heading(predicted, 0.5, 0.01)
        self.assertAlmostEqual(update.gain, 0.5)
        self.assertAlmostEqual(update.state.variance_rad2, 0.005)
        self.assertAlmostEqual(update.innovation_rad, 0.4)
        self.assertAlmostEqual(update.state.heading_rad, 0.3)

    def test_innovation_takes_short_direction_across_pi(self):
        predicted = analysis.ScalarHeadingState(M_PI - 0.1, 0.03)
        update = analysis.update_scalar_heading(predicted, -M_PI + 0.1, 0.01)
        self.assertAlmostEqual(update.innovation_rad, 0.2)
        self.assertAlmostEqual(update.state.heading_rad, -M_PI + 0.05)

    def test_prediction_preserves_or_increases_variance_and_update_reduces_it(self):
        state = analysis.ScalarHeadingState(0.0, 0.01)
        for process_rate in (0.0, 0.001):
            with self.subTest(process_rate=process_rate):
                prediction = analysis.predict_scalar_heading(state, 0.0, 1.0, process_rate)
                self.assertGreaterEqual(prediction.variance_rad2, state.variance_rad2)
                update = analysis.update_scalar_heading(prediction, 0.0, 0.01)
                self.assertGreater(update.gain, 0.0)
                self.assertLess(update.gain, 1.0)
                self.assertLess(update.state.variance_rad2, prediction.variance_rad2)


if __name__ == '__main__':
    unittest.main()
