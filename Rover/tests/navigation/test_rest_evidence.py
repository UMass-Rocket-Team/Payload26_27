"""Pure offline tests. No node startup, publishers or simulator dependency."""
import math
import unittest

from analyze_rest_evidence import (
    G, LINEAR, MS, fixed_velocity, force_window, observation,
    ticks, wheel_bound, yaw_velocity,
)


class RestEvidence(unittest.TestCase):
    def test_magnitude_cannot_detect_horizontal_sign(self):
        for sign in (-1, 1):
            a = {t: (sign * .05, 0, G) for t in ticks(0, 273 * MS)}
            _, _, quiet = force_window(a, 0, 273 * MS)
            self.assertTrue(quiet)
            self.assertGreater(list(fixed_velocity(a, 0, 273 * MS))[-1][1], LINEAR)

    def test_steady_cruise_and_rest_are_indistinguishable_to_imu(self):
        a = {t: (0, 0, G) for t in ticks(0, 273 * MS)}
        self.assertTrue(force_window(a, 0, 273 * MS)[2])
        for speed in (0., .15):
            end = list(fixed_velocity(a, 0, 273 * MS, initial=(speed, 0, 0)))[-1]
            self.assertEqual(end[1], speed)

    def test_slope_after_level_start_defeats_fixed_gravity(self):
        angle = math.radians(.3)
        static = (G * math.sin(angle), 0, G * math.cos(angle))
        a = {t: static for t in ticks(0, 273 * MS)}
        mean, peak, quiet = force_window(a, 0, 273 * MS)
        self.assertTrue(quiet)
        self.assertLess(peak, 1e-12)
        level = list(fixed_velocity(a, 0, 200 * MS))[-1][1]
        self.assertGreater(level, LINEAR)
        self.assertAlmostEqual(level, .0102625, places=6)
        self.assertAlmostEqual(list(fixed_velocity(a, 0, 200 * MS, baseline=mean))[-1][1], 0.)

    def test_acceleration_gap_and_nonfinite_do_not_qualify(self):
        a = {t: (0, 0, G) for t in ticks(0, 273 * MS)}
        del a[2 * MS]
        with self.assertRaises(KeyError):
            force_window(a, 0, 273 * MS)
        a[2 * MS] = (math.nan, 0, G)
        with self.assertRaises(ValueError):
            force_window(a, 0, 273 * MS)

    def test_wheels_and_logged_rest_are_independent_vetoes(self):
        def wheel(t, speed):
            return dict(stamp_ns=t * MS, names=list(range(12)), velocity=[speed/.0275]*12)
        self.assertIsNone(wheel_bound([wheel(1, 0), wheel(23, 0)], MS, 23 * MS))
        self.assertAlmostEqual(wheel_bound([wheel(1, .15), wheel(11, .15)], MS, 11 * MS), .15)
        self.assertFalse(observation(None))
        self.assertFalse(observation(dict(event='reject', reason='lidar/gyro quality')))
        self.assertFalse(observation(dict(event='update', reason='qualified forward', kind='1')))
        self.assertTrue(observation(dict(event='update', reason='qualified rest', kind='2')))

    def test_heading_is_used_only_after_its_stamp(self):
        a = {MS: (1, 0, G), 2 * MS: (1, 0, G)}
        turn = dict(quaternion=(0, 0, math.sqrt(.5), math.sqrt(.5)))
        v = dict(yaw_velocity(a, {MS: turn, 2 * MS: turn}, 0, 2 * MS))
        self.assertEqual(v[MS], (.001, 0, 0))
        self.assertAlmostEqual(v[2 * MS][0], .001)
        self.assertAlmostEqual(v[2 * MS][1], .001)

    def test_small_residual_bias_accumulates_at_rest(self):
        a = {t: (0, 0, G) for t in ticks(0, 11_000 * MS)}
        odom = {11_000 * MS: dict(quaternion=(0, 0, 0, 1))}
        _, v = next(yaw_velocity(a, odom, 0, 11_000 * MS, x_bias=.001))
        self.assertAlmostEqual(v[0], .011)
        self.assertGreater(math.hypot(*v), LINEAR)


if __name__ == '__main__':
    unittest.main()
