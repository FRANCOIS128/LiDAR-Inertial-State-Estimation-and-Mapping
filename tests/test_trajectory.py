"""Numerical checks for the trajectory report. Run with unittest from the repo root."""

import unittest

import numpy as np

from scripts.evaluate_trajectory import interpolate, summarize_errors


class TrajectoryReportTest(unittest.TestCase):
    def test_reference_is_interpolated_on_each_axis_at_estimate_times(self):
        reference = np.array([[0, 1, 4], [4, 5, 2]])
        positions = interpolate([0, 2], reference, [-1, 0.5, 2, 3])
        np.testing.assert_allclose(positions, [[0, 1, 4], [1, 2, 3.5], [4, 5, 2], [4, 5, 2]])

    def test_world_frame_ate_includes_the_initial_error(self):
        errors = summarize_errors(np.array([3.0, 4.0, 0.0]))
        self.assertAlmostEqual(errors["rmse_m"], np.sqrt(25 / 3))
        self.assertEqual(errors["ate_rmse_m"], errors["rmse_m"])
        self.assertAlmostEqual(errors["mae_m"], 7 / 3)
        self.assertEqual(errors["final_error_m"], 0.0)
