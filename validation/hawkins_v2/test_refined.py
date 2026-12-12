"""Diagnostics must keep the four starts and separate missing evidence from failed recall."""
import unittest
import run_degenerate as base

import run_refined as refined


class FocusedChecks(unittest.TestCase):
    def test_independent_normal_accounting(self):
        row = dict(plane_normal_observations=11, normal_groups=8,
                   normal_correlated_observations=5, normal_max_group_size=3,
                   normal_effective_observations=7.8)
        # read_mapping already validates hashes and timestamps. Ensure the
        # additional accounting is not silently ignored by the comparison.
        check = refined.check_normals
        check([row, dict(row)])
        for field, value in [('normal_groups', 12), ('normal_max_group_size', 6),
                             ('normal_effective_observations', 8.1),
                             ('normal_correlated_observations', 2)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                check([row, dict(row, **{field:value})])
        with self.assertRaises(ValueError):
            check([row])

    def test_frozen_trial_identity(self):
        names = list(base.TRIALS)
        check = refined.check_trials
        check(names)
        for wrong in [[], names[:-1], names[::-1], names[:-1]+names[:1]]:
            with self.assertRaises(ValueError):
                check(wrong)


if __name__ == '__main__':
    unittest.main()
