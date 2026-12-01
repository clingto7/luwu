import math
import unittest

from robotdog_heading_filter import HeadingFilter


class HeadingFilterTests(unittest.TestCase):
    def test_wrap_does_not_create_full_rotation(self):
        f = HeadingFilter(window=1, tau_s=0)
        self.assertEqual([f.update(i*.05, v) for i, v in enumerate([178, 179, -179, -178])],
                         [178, 179, 181, 182])

    def test_isolated_spike_rejected_but_real_reversal_passes(self):
        f = HeadingFilter(window=3, tau_s=0)
        values = [f.update(i*.05, v) for i, v in enumerate([0, 0, 0, 40, 0, 0, -5, -10, -15])]
        self.assertEqual(values[3:6], [0, 0, 0])
        self.assertLess(values[-1], -5)

    def test_invalid_data_does_not_change_state(self):
        f = HeadingFilter()
        f.update(1, 0)
        for t, v in [(1, 2), (.9, 2), (1.1, math.nan), (math.inf, 0)]:
            with self.assertRaises(ValueError):
                f.update(t, v)
        self.assertEqual(f.last_time, 1)

    def test_gap_marks_stale_then_reinitializes(self):
        f = HeadingFilter()
        f.update(1, 0)
        self.assertFalse(f.is_fresh(1.3))
        self.assertEqual(f.update(2, 30), 30)
        self.assertTrue(f.is_fresh(2.1))
        self.assertFalse(f.is_fresh(1.9))

    def test_step_response_has_bounded_delay(self):
        f = HeadingFilter()
        for i in range(10):
            f.update(i*.05, 0)
        outputs = [f.update(.5+i*.05, 20) for i in range(10)]
        self.assertTrue(all(a <= b <= 20 for a, b in zip(outputs, outputs[1:])))
        self.assertGreater(outputs[6], 19)

    def test_default_filter_tracks_real_direction_reversal(self):
        f = HeadingFilter()
        sequence = list(range(20)) + list(range(18, -11, -1))
        values = [f.update(i*.05, angle) for i, angle in enumerate(sequence)]
        self.assertGreater(max(values), 15)
        self.assertLess(values[-1], -8)

    def test_future_samples_cannot_change_prefix(self):
        def run(sequence):
            f = HeadingFilter()
            return [f.update(i*.05, angle) for i, angle in enumerate(sequence)]
        prefix = [0, 1, 3, 2, 4]
        self.assertEqual(run(prefix), run(prefix+[80, -60])[:len(prefix)])


if __name__ == '__main__':
    unittest.main()
