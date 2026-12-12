"""Week 12 exercises. Remove each skip decorator as you start that part."""

import math
import unittest
import numpy as np

from imu_odom import two_state

class TwoStateTests(unittest.TestCase):
    def setUp(self):
        self.config = two_state.FilterConfig()
        self.initial = two_state.State()

    def test_first_stationary_prediction(self):
        predicted = two_state.predict(
            self.initial, gyro_z_rad_s=0.02, dt_s=0.1, config=self.config
        )
        self.assertAlmostEqual(predicted.heading_rad, 0.002)
        self.assertAlmostEqual(predicted.bias_rad_s, 0.0)
        p = predicted.covariance
        self.assertAlmostEqual(p.p00, 0.010125)
        self.assertAlmostEqual(p.p01, -0.00025)
        self.assertAlmostEqual(p.p10, -0.00025)
        self.assertAlmostEqual(p.p11, 0.002501)
        self.assertAlmostEqual(p.p01, p.p10)

    def test_wrapped_negative_innovation_increases_bias(self):
        # The observation lies just across the -pi/+pi boundary.
        initial = two_state.State(heading_rad=-math.pi + 0.1)
        predicted = two_state.predict(initial, gyro_z_rad_s=0.0, dt_s=0.1, config=self.config)
        update = two_state.update(predicted, observed_yaw_rad=math.pi - 0.1, config=self.config)

        self.assertAlmostEqual(update.innovation_rad, -0.2)
        self.assertGreater(update.heading_gain, 0.0)
        self.assertLess(update.heading_gain, 1.0)
        self.assertLess(update.bias_gain_per_s, 0.0)
        self.assertGreater(update.state.bias_rad_s, predicted.bias_rad_s)
        p = update.state.covariance
        self.assertLess(p.p00, predicted.covariance.p00)
        self.assertAlmostEqual(p.p01, p.p10)


    def test_stationary_bias_converges_in_20_seconds(self):
        true_bias_rad_s = 0.02
        state = self.initial
        # TODO (you): Run 200 steps of 0.1 s with a +0.02 rad/s gyro reading
        # and a 0 rad heading observation each step. Carry the state forward.
        # Record heading, bias, P00, P11 and both gains at 0, 5, 10 and 20 s.
        # At 0 s there has been no update, so both gains are unavailable.

        heading_rad = 0.0
        gyro_reading_rad_s = 0.02
        heading_obsv_rad = 0.0
        init_heading_bias = 0.0
        dt_s = 0.1
        total_time_s = 20.0
        curr_time_s = 0.0

        init_cov = np.array([[0.01, 0],
                             [0, 0.0025]])
        curr_state = two_state.State(0.0, # Init heading
                                     0.0, # Init bias estimate
                                     two_state.Covariance(*init_cov.flatten()))

        def print_results(state: two_state.Update):
            print(f"Heading(rad): {state.state.heading_rad}, Bias(rad/s): {state.state.bias_rad_s}")
            with np.printoptions(precision=8, suppress=True, floatmode="fixed"):
                print(state.state.covariance.to_matrix())
            print(f"Heading gain: {state.heading_gain}, bias gain: {state.bias_gain_per_s}")
        
        itr_count = 0
        itr_print = [1, 50, 100, 200]
        while(curr_time_s < 20.0):
            itr_count += 1
            pred_state = two_state.predict(curr_state,
                                           gyro_reading_rad_s,
                                           dt_s,
                                           self.config)
            updated_state = two_state.update(
                pred_state, heading_obsv_rad, self.config
            )
            if (itr_count in itr_print):
                print_results(updated_state)
            curr_state = updated_state.state
            curr_time_s += dt_s            


        self.assertLess(
            abs(curr_state.bias_rad_s - true_bias_rad_s),
            abs(self.initial.bias_rad_s - true_bias_rad_s),
        )
        self.assertAlmostEqual(curr_state.bias_rad_s, true_bias_rad_s, delta=0.002)


if __name__ == "__main__":
    unittest.main()
