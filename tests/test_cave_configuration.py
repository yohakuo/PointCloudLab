"""Synthetic checks for bounded preparation and unambiguous metric reporting."""
from __future__ import annotations

import copy
import json
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_configuration import (
    bounded_preprocessing, distinct_original_rows, fixed_fit_metrics, shape_covariances, validate_recipe,
)
from pointcloud_registration.cave_preexperiment import metric_points


class ConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.recipe = json.loads((ROOT / "configs/methods/cave_preexperiment/configuration_v1.json").read_text(encoding="utf-8"))

    def test_proposal_cannot_hide_freeze_scaling_identity_or_incomplete_feature_guard(self):
        validate_recipe(self.recipe)
        variants = []
        for section, key, value in ((None, "parameters_frozen", True), ("ransac", "with_scaling", True),
            ("gicp", "default_identity_init_allowed", True), ("feature_dependency", "local_support_bound_m", .045)):
            cfg = copy.deepcopy(self.recipe)
            (cfg if section is None else cfg[section])[key] = value
            variants.append(cfg)
        for cfg in variants:
            with self.assertRaises(ValueError):
                validate_recipe(cfg)

    def test_original_row_identity_for_duplicate_and_nonfinite_removal(self):
        xyz = np.array([[1, 0, 0], [np.nan, 0, 0], [0, 0, 0], [1, 0, 0], [2, 0, 0]], float)
        positions, removed = distinct_original_rows(xyz, np.array([7, 8, 11, 15, 20]))
        np.testing.assert_array_equal(positions, [0, 2, 4])
        np.testing.assert_array_equal(removed["nonfinite_original_rows"], [8])
        np.testing.assert_array_equal(removed["duplicate_extra_original_rows"], [15])
        with self.assertRaises(ValueError):
            distinct_original_rows(xyz[:2], np.array([7, 7]))

    def test_plane_normals_are_recomputed_with_radius_cap_and_deterministic_ties(self):
        xy = np.stack(np.meshgrid(np.arange(5)*.01, np.arange(5)*.01), axis=-1).reshape(-1, 2)
        points = np.c_[xy, np.ones(len(xy))*.2]
        cfg = copy.deepcopy(self.recipe)
        cfg["preprocessing"]["voxel_m"] = .001
        cfg["preprocessing"]["normal_max_nn_including_self"] = 7
        arrays = bounded_preprocessing(points, np.arange(len(points)) * 3 + 100, [0, 0, -1], cfg)
        np.testing.assert_allclose(arrays["normal_vectors"], np.tile([0, 0, -1], (len(points), 1)), atol=1e-12)
        np.testing.assert_allclose(np.linalg.eigvalsh(arrays["shape_covariances"]), np.tile([.001, 1, 1], (len(points), 1)), atol=1e-12)
        for i, (a, b) in enumerate(zip(arrays["normal_covariance_neighbor_offsets"][:-1], arrays["normal_covariance_neighbor_offsets"][1:])):
            ids = arrays["normal_covariance_neighbor_solver_indices"][a:b]
            self.assertIn(i, ids)
            self.assertLessEqual(len(ids), 7)
            self.assertTrue(np.all(np.linalg.norm(points[ids]-points[i], axis=1) < .018))
        again = bounded_preprocessing(points, np.arange(len(points))*3+100, [0, 0, -1], cfg)
        for key in arrays:
            np.testing.assert_array_equal(arrays[key], again[key])

    def test_covariance_is_sign_invariant_and_rigid_rotation_equivariant(self):
        normals = np.array([[1, 2, 3], [0, 1, 2]], float)
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        cov = shape_covariances(normals, .001)
        np.testing.assert_allclose(cov, shape_covariances(-normals, .001))
        angle = .47
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        rotated = shape_covariances(normals @ rotation.T, .001)
        np.testing.assert_allclose(rotated, rotation[None] @ cov @ rotation.T[None], atol=1e-12)

    def test_collinear_support_fails_explicitly_instead_of_default_normal(self):
        line = np.c_[np.arange(10)*.005, np.zeros((10, 2))]
        self.recipe["preprocessing"]["voxel_m"] = .001
        with self.assertRaisesRegex(ValueError, "collinear"):
            bounded_preprocessing(line, np.arange(10), [0, 0, 1], self.recipe)

    def test_metric_direction_is_metric_inspire_to_fast_and_null_is_rejected(self):
        fine = metric_points(np.array([[0, 0, 0], [1000, 200, 0], [2000, 0, 500]], float), "mm")
        transform = np.eye(4); transform[:3, 3] = [3, -2, .5]
        coarse = fine + transform[:3, 3]
        result = fixed_fit_metrics(fine, coarse, transform, [.009])
        self.assertEqual(result["fine_to_coarse"]["gates"][0]["inlier_count"], 3)
        self.assertEqual(result["coarse_to_fine"]["untruncated_nearest_quantiles_m"]["max"], 0.)
        with self.assertRaisesRegex(ValueError, "unknown transform"):
            fixed_fit_metrics(fine, coarse, None, [.009])
        transform[0, 0] = 2
        with self.assertRaisesRegex(ValueError, "rigid"):
            fixed_fit_metrics(fine, coarse, transform, [.009])

    def test_asymmetric_denominators_untruncated_quantiles_and_empty_inlier_rmse(self):
        fine = np.array([[0, 0, 0], [2, 0, 0]], float)
        coarse = np.array([[0, 0, 0]], float)
        result = fixed_fit_metrics(fine, coarse, np.eye(4), [.5])
        self.assertEqual(result["fine_to_coarse"]["source_denominator"], 2)
        self.assertEqual(result["coarse_to_fine"]["source_denominator"], 1)
        self.assertEqual(result["fine_to_coarse"]["gates"][0]["inlier_fraction"], .5)
        self.assertEqual(result["coarse_to_fine"]["gates"][0]["inlier_fraction"], 1.)
        self.assertEqual(result["fine_to_coarse"]["untruncated_nearest_quantiles_m"]["p50"], 1.)
        result = fixed_fit_metrics(fine, coarse + [0, 5, 0], np.eye(4), [.1])
        self.assertIsNone(result["fine_to_coarse"]["gates"][0]["inlier_rmse_m"])


if __name__ == "__main__":
    unittest.main()
