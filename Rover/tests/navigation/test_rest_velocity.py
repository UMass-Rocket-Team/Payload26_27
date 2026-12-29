"""Offline rest velocity regression and negative controls."""
import math
import unittest

from analyze_rest_velocity import MS, ZERO, correct, integrate, rotate, short_predictions, slope
from analyze_gravity_baseline import LEVEL


class RestVelocityTest(unittest.TestCase):
    def test_equal_variances_preserve_direction_and_nonzero_speed(self):
        v = (.01, -.02, .03)
        result, p, gain = correct(v, 1e-6, 1e-6)
        self.assertAlmostEqual(gain, .02)
        self.assertAlmostEqual(p, 1e-6)
        for x, y in zip(result, v):
            self.assertAlmostEqual(x, .98*y)

    def test_invalid_input_and_atomic_vetoes(self):
        for p, r in [(0., 1.), (1., -1.), (math.nan, 1.), (1., math.inf)]:
            with self.assertRaises(ValueError):
                correct(ZERO, p, r)
        for speed, p in [(.251, 1e-6), (.20, .1)]:
            v = speed, 0., 0.
            self.assertEqual(correct(v, p, 1e-6), (v, p, 0.))

    def test_no_rest_evidence_during_coast(self):
        # Acceleration goes quiet at nonzero speed. Without a fresh decision
        # (e.g. scans veto a wheel stop), the previous rest cannot be reused.
        acc = {i*MS: (.75, 0., LEVEL[2]) if i <= 200 else LEVEL for i in range(1, 701)}
        trace, events = integrate(acc, {}, 0, 700*MS, 0, {0: LEVEL}, {0: 1e-6}, True)
        self.assertFalse(events)
        self.assertAlmostEqual(trace[700*MS][0], .15)
        del acc[300*MS]
        with self.assertRaises(KeyError):
            integrate(acc, {}, 0, 700*MS, 0, {0: LEVEL}, {0: 1e-6}, True)

    def test_omission_and_departure(self):
        acc = {i*MS: LEVEL for i in range(1, 302)}
        acc[MS] = (1., 0., LEVEL[2])
        acc[301*MS] = (.75, 0., LEVEL[2])
        refs = {0: LEVEL, 300*MS: LEVEL}
        args = acc, {}, 0, 301*MS, 0, refs, dict.fromkeys(refs, 1e-6)
        trace, events = integrate(*args, True)
        control, _ = integrate(*args, False)
        self.assertEqual(list(events), [300*MS])
        self.assertEqual(trace[299*MS], control[299*MS])
        self.assertGreater(trace[300*MS][0], 0.)
        self.assertLess(trace[300*MS][0], control[300*MS][0])
        self.assertAlmostEqual(trace[301*MS][0]-trace[300*MS][0], .00075)
        with self.assertRaises(ValueError):
            integrate(*args[:-1], {0: 1e-6}, True)

    def test_yaw_then_body_roll(self):
        q = (0., 0., 0., 1.)
        _, q = rotate(LEVEL, q, (0., 0., 500*math.pi))
        vector, q = rotate(LEVEL, q, (500*math.pi, 0., 0.))
        self.assertLess(math.dist(vector, (LEVEL[2], 0., 0.)), 1e-12)
        self.assertAlmostEqual(math.hypot(*q), 1.)
        with self.assertRaises(ValueError):
            rotate(LEVEL, q, (0., math.nan, 0.))

    def test_gyro_gap_ends_prediction(self):
        headings = {t: 0. for t in (0, MS, 2*MS, 3*MS)}
        rows, interrupted = short_predictions(dict.fromkeys(headings, LEVEL),
                                              {MS: ZERO, 3*MS: ZERO}, headings, {0: LEVEL},
                                              {0: dict(gain=.5)}, dict.fromkeys(headings, ZERO),
                                              3*MS)
        self.assertEqual(interrupted, 1)
        self.assertEqual([r['stamp_ns'] for r in rows], [MS])

    def test_slope_departure_with_and_without_tilt(self):
        ideal = slope(0., True)
        self.assertAlmostEqual(ideal['cruise'][0], .15)
        self.assertAlmostEqual(math.hypot(*ideal['stopped']), 0.)
        self.assertAlmostEqual(ideal['first_ms'][0], .00075)
        self.assertAlmostEqual(ideal['restarted'][0], .15)
        self.assertEqual(ideal['crossing_ms'], 14)
        self.assertGreater(math.hypot(*slope(None, True)['stopped']), .01)
        aided = slope(.0001, True, True)
        unaided = slope(.0001, False, True)
        self.assertLess(math.hypot(*aided['stopped']), math.hypot(*unaided['stopped']))
        self.assertEqual(len(aided['gains']), 2)


if __name__ == '__main__':
    unittest.main()
