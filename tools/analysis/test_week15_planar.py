"""Week 15: the fixture is supplied; the one-step regression is yours."""

import math
import unittest

from week15_planar import Pose, predict_pose, quarter_turn


class PlanarTests(unittest.TestCase):
    def test_fixture_changes_resolution_not_motion(self):
        for count in (8, 40):
            for direction in (-1, 1):
                with self.subTest(count=count, direction=direction):
                    case = quarter_turn(count, direction)
                    self.assertAlmostEqual(count * case.dt_s, 4.0)
                    self.assertAlmostEqual(case.speed_m_s, 1.0)
                    self.assertAlmostEqual(case.rate_rad_s * 4, direction * math.pi / 2)
                    self.assertAlmostEqual(case.target.x_m, 2.54647908947)
                    self.assertAlmostEqual(case.target.y_m, direction * 2.54647908947)
                    self.assertAlmostEqual(case.target.yaw_rad, direction * math.pi / 2)

    @unittest.skip("Week 15: write the three assertions, then remove this decorator")
    def test_rotated_step(self):
        # Deliberately large synthetic turn to expose update order and wrapping.
        start = Pose(1.0, -2.0, math.pi / 2)
        end = predict_pose(start, speed_m_s=0.8, rate_rad_s=math.pi, dt_s=0.75)
        # TODO(you): hand-check both odom coordinates (m) and wrapped yaw (rad).
        # Replace this guard with three independent approximate assertions.
        self.fail("Add your expected one-step pose")


if __name__ == "__main__":
    unittest.main()
