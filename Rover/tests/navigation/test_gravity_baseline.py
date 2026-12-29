"""Deterministic offline checks for the measured gravity experiment."""
import math
import unittest

from analyze_gravity_baseline import (
    LEVEL, LINEAR, MS, boundary_rows, predict, qualified_mean, references, slope_trial,
)


class GravityBaselineTest(unittest.TestCase):
    def setUp(self):
        self.end = 274 * MS
        self.fit = dict(begin_ns=MS, end_ns=self.end, receipt_begin_ns=MS,
                        receipt_end_ns=self.end, valid='1')
        self.rest = dict(stamp_ns=self.end, event='update', reason='qualified rest', kind='2')
        self.acc = {i * MS: LEVEL for i in range(2, 275)}

    def test_requires_current_applied_rest_and_valid_geometry(self):
        self.assertEqual(qualified_mean(self.acc, self.fit, self.rest), LEVEL)
        for fit in (None, dict(self.fit, valid='0'), dict(self.fit, receipt_end_ns=200 * MS),
                    dict(self.fit, begin_ns=10 * MS)):
            self.assertIsNone(qualified_mean(self.acc, fit, self.rest))
        for update in (None, dict(self.rest, reason='filter correction rejected'),
                       dict(self.rest, reason='qualified forward', kind='1'),
                       dict(self.rest, stamp_ns=self.end - MS)):
            self.assertIsNone(qualified_mean(self.acc, self.fit, update))

    def test_no_future_reference_or_double_counted_interval(self):
        updates = {self.end: self.rest}
        with self.assertRaises(ValueError):
            references(self.acc, [self.fit], updates, self.end - MS, self.end)
        with self.assertRaises(ValueError):
            references(self.acc, [self.fit, self.fit], updates, self.end, self.end)

    def test_rejects_transients_gaps_and_nonfinite_force(self):
        self.acc[100 * MS] = (.01, 0., LEVEL[2])
        self.assertIsNone(qualified_mean(self.acc, self.fit, self.rest))
        self.acc[100 * MS] = (0., 0., math.nan)
        with self.assertRaises(ValueError):
            qualified_mean(self.acc, self.fit, self.rest)
        del self.acc[100 * MS]
        with self.assertRaises(KeyError):
            qualified_mean(self.acc, self.fit, self.rest)

    def test_recalibration_only_changes_future_increments(self):
        # Constant offset during travel, followed by an independently
        # confirmed stationary interval. Do not erase accumulated velocity.
        offset = (.001, 0., LEVEL[2])
        acc = {i * MS: offset for i in range(1, 1001)}
        odom = {t: dict(quaternion=(0, 0, 0, 1)) for t in (500 * MS, 1000 * MS)}
        refs = {0: LEVEL, 500 * MS: offset}
        result = dict(predict(acc, odom, 0, 1000 * MS, 0, refs))
        self.assertAlmostEqual(result[500 * MS], .0005)
        self.assertAlmostEqual(result[1000 * MS], .0005)
        self.assertEqual(dict(predict(acc, odom, 0, 1000 * MS, 0, {0: offset}))[1000 * MS], 0)

    def test_motion_after_rest_is_integrated(self):
        acc = {i * MS: (.75, 0., LEVEL[2]) for i in range(1, 201)}
        odom = {200 * MS: dict(quaternion=(0., 0., 0., 1.))}
        result = dict(predict(acc, odom, 0, 200 * MS, 0, {0: LEVEL}))
        self.assertAlmostEqual(result[200 * MS], .15)

    def test_residual_projection_expires_after_one_step(self):
        sample = dict(linear=(.0095, 0., 0.))
        odom = {t: sample for t in (MS, 101 * MS, 201 * MS)}
        prior = dict(self.rest, stamp_ns=MS, after_x=.0095, after_y=0., after_z=0.,
                     balance_ns=273 * MS, ax=0., ay=0., az=LEVEL[2],
                     post_ax=.01, post_ay=0., post_az=0.)
        rows = list(boundary_rows('test', self.acc, odom, {MS: LEVEL}, {MS: prior}, MS, 201 * MS))
        self.assertAlmostEqual(rows[0]['predicted_mps'], .0095)
        self.assertAlmostEqual(rows[0]['with_residual_mps'], .0105)
        self.assertIsNone(rows[1]['with_residual_mps'])

    def test_constant_pitch_and_changing_pitch(self):
        steady = slope_trial(False)
        self.assertGreater(steady['fixed']['one_second_later'], LINEAR)
        self.assertAlmostEqual(steady['refreshed']['cruise'], .15)
        self.assertAlmostEqual(steady['refreshed']['one_second_later'], 0.)
        changed = slope_trial(True)['refreshed']
        self.assertGreater(changed['at_relearn'], LINEAR)
        self.assertAlmostEqual(changed['at_relearn'], changed['one_second_later'])
        ideal = slope_trial(True, 0.)['refreshed']
        self.assertAlmostEqual(ideal['cruise'], .15)
        self.assertAlmostEqual(ideal['one_second_later'], 0.)
        self.assertGreater(slope_trial(True, .0001)['refreshed']['one_second_later'], 0.)


if __name__ == '__main__':
    unittest.main()
