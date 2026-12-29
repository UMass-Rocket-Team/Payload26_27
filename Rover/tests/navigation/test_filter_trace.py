"""File-only checks for trace alignment and physical attribution."""
import math
import tempfile
import unittest
from pathlib import Path

import analyze_filter_trace as trace
from analyze_scan_trace import gain_times_residual, pitch_delta, spreads
from prepare_filter_trace import instrument, rate_at


class FilterTraceTest(unittest.TestCase):
    def test_plane_line_and_degenerate_support(self):
        # A translated cross in the xy plane, with the long axis along (1,1,0).
        major, minor, thin = spreads([1,2,3, 3,4,3, -1,0,3, 2,1,3, 0,3,3])
        self.assertAlmostEqual(major, math.sqrt(16/5))
        self.assertAlmostEqual(minor, math.sqrt(4/5))
        self.assertLess(thin, 1e-7)
        line = spreads([v for i in range(5) for v in (i, 2*i, -3*i)])
        self.assertLess(line[1]/line[0], .0001)
        self.assertEqual(spreads([0.]*15), (0., 0., 0.))
        with self.assertRaises(ValueError):
            spreads([0.]*14)

    def test_right_pitch_increment(self):
        # Initial yaw of 90 degrees followed by a small body pitch.
        a = -.002
        c, s = math.cos(a), math.sin(a)
        before = [0., -1., 0., 1., 0., 0., 0., 0., 1.]
        after = [0., -1., 0., c, 0., s, -s, 0., c]
        self.assertAlmostEqual(pitch_delta(before, after), a)
        self.assertEqual(pitch_delta(before, before), 0.)

    def test_posterior_gain_with_two_correlated_measurements(self):
        # A unit prior with two observations of the same variable and
        # noise variance 2 gives posterior 1/2 and gain 1/4 for each.
        cov = [0.]*576
        cov[25*4] = .5
        h = [0.]*12
        h[4] = 1.
        corrections = [gain_times_residual(cov, 4, h, z, 2.) for z in (.04, -.02)]
        self.assertAlmostEqual(sum(corrections), .005)
        self.assertEqual(gain_times_residual(cov, 16, h, .04, 2.), 0.)

    def test_bias_and_gravity_sign(self):
        # 90 degree yaw rotates the estimated sensor x bias into world y.
        state = [0.]*600
        state[3:6] = [.003, 0., -.004]
        state[6:15] = [0., -1., 0., 1., 0., 0., 0., 0., 1.]
        state[18] = .01
        state[23] = -9.8
        state[24+25*12] = .0001
        row = trace.unpack(state)
        self.assertAlmostEqual(row['speed'], .005)
        self.assertEqual(row['balance_z'], 0.)
        self.assertEqual(row['balance_y'], -.01)
        self.assertEqual(row['velocity_sigma_x'], .01)

    def test_invalid_snapshots(self):
        for values in [[0.]*599, [math.nan]+[0.]*599]:
            with self.assertRaises(ValueError):
                trace.unpack(values)
        with self.assertRaises(ValueError):
            instrument('int main() {}')

    def test_gap_scenarios_leave_measured_rates_untouched(self):
        gyro = {0: (1., 2., 3.), 2000000: (3., 4., 5.)}
        for mode in trace.MODES:
            self.assertEqual(rate_at(0, gyro, mode), gyro[0])
        self.assertEqual(rate_at(1000000, gyro, 'hold'), gyro[0])
        self.assertEqual(rate_at(1000000, gyro, 'zero'), (0., 0., 0.))
        self.assertEqual(rate_at(1000000, gyro, 'interpolate'), (2., 3., 4.))
        with self.assertRaises(ValueError):
            rate_at(3000000, gyro, 'interpolate')

    def test_stage_order_and_coverage(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'trace.txt'
            for stages in (trace.STAGES, ('predict', 'final'), ('predict', 'scan', 'scan'),
                           ('predict', 'final', 'scan')):
                path.write_text(''.join(f"42 {stage} 1"+' 0'*600+'\n' for stage in stages))
                if stages == trace.STAGES:
                    self.assertEqual(len(trace.load_trace(path, [42])), 3)
                else:
                    with self.assertRaises(ValueError):
                        trace.load_trace(path, [42])

    def test_pitch_uses_last_completed_correction(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            (path/'imu.txt').write_text('1000000 0 0 9.8 0 .1 0\n2000000 0 0 9.8 0 -.1 0\n')
            states = {(0, 'final'): dict(pitch_bias=.001),
                      (2000000, 'final'): dict(pitch_bias=.9)}
            result = trace.pitch_check(path, states, [0, 2000000], 0, 2000000)
            self.assertAlmostEqual(result['bias_projection'], -9.8*.001*.002)
            self.assertEqual(result['summed_rate_rad'], 0.)
            with self.assertRaises(ValueError):
                trace.pitch_check(path, states, [0, 3000000], 0, 3000000)


if __name__ == '__main__':
    unittest.main()
