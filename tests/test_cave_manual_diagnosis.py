"""Synthetic unit tests for cave_manual_diagnosis geometry and section summaries."""

from __future__ import annotations

import unittest

import numpy as np

from pointcloud_registration.cave_manual_diagnosis import LEVELS, REASSIGN, pair_errors, section, signed_relief
from pointcloud_registration.transforms import apply_transform


class ManualDiagnosisTests(unittest.TestCase):
    def test_pair_errors_matches_exact_reassigned_rigid_transform(self):
        rng = np.random.default_rng(7)
        fine = rng.normal(scale=0.1, size=(6, 3))
        t = np.array(
            [
                [0.0, -1.0, 0.0, 0.25],
                [1.0, 0.0, 0.0, -0.10],
                [0.0, 0.0, 1.0, 0.05],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        coarse = apply_transform(fine[REASSIGN], t)
        err = pair_errors(fine, coarse, t, REASSIGN)
        self.assertEqual(len(err["per_coarse_P1_to_P6_mm"]), 6)
        self.assertAlmostEqual(err["rmse_mm"], 0.0, places=10)
        self.assertAlmostEqual(err["max_mm"], 0.0, places=10)

    def test_section_bins_and_minimum_count_threshold(self):
        pts = np.array(
            [
                [-95.0, 0.0, 10.0],
                [-94.0, 2.0, 20.0],
                [-93.0, -2.0, 30.0],
                [-85.0, 0.0, 5.0],
                [-84.0, 1.0, 6.0],
                [-95.0, 25.0, 99.0],  # outside |v - 0| <= 5
            ],
            dtype=float,
        )
        sec = section(pts, 0)
        self.assertEqual(sec["v_mm"], 0)
        self.assertEqual(sec["raw_count"], 5)
        self.assertEqual(sec["bins"][0]["u_mm"], -95)
        self.assertEqual(sec["bins"][0]["count"], 3)
        self.assertAlmostEqual(sec["bins"][0]["median_n_mm"], 20.0)
        self.assertEqual(sec["bins"][1]["count"], 2)
        self.assertIsNone(sec["bins"][1]["median_n_mm"])

    def test_signed_relief_computes_center_minus_flank_contrast(self):
        left = np.array([[-80, 0, 10], [-75, 2, 10], [-70, -2, 10]], float)
        center = np.array([[40, 0, 35], [45, 1, 35], [50, -1, 35]], float)
        right = np.array([[130, 0, 20], [135, 3, 20], [140, -3, 20]], float)
        res = signed_relief(np.vstack([left, center, right]), 0)
        self.assertEqual(LEVELS, (-45, 0, 45, 90))
        self.assertAlmostEqual(res["center_minus_flank_average_mm"], 20.0)
        self.assertIn("not proven identical physical surfaces", res["warning"])

        sparse = signed_relief(center, 0)
        self.assertIsNone(sparse["center_minus_flank_average_mm"])


if __name__ == "__main__":
    unittest.main()
