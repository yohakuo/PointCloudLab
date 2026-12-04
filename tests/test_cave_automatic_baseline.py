"""Meaningful direction, failure, feature, and binding guards for stage 3."""
import copy
import os
from pathlib import Path
import sys
import tempfile
import unittest

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_automatic_baseline import (
    extract_features, feature_matches, preflight, ransac, read)
from pointcloud_registration.transforms import apply_transform
from pointcloud_registration.cave_automatic_report import verify_attempt


class AutomaticBaselineTests(unittest.TestCase):
    def setUp(self):
        self.recipe = read(ROOT / "configs/methods/cave_preexperiment/configuration_v2.json")
        rng = np.random.default_rng(731)
        q = rng.uniform(-.08, .08, (80, 3))
        normals = rng.normal(size=q.shape)
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        t = np.eye(4)
        t[:3, :3] = Rotation.from_euler("xyz", [20, -35, 72], degrees=True).as_matrix()
        t[:3, 3] = [2.5, -.8, 1.6]
        self.transform = t
        self.prepared = {"fine": {"solver_points_m": q, "normal_vectors": normals},
            "coarse": {"solver_points_m": apply_transform(q, t), "normal_vectors": normals @ t[:3, :3].T}}

    def test_known_rigid_transform_is_recovered_in_fine_to_coarse_direction(self):
        matches = np.column_stack([np.arange(80), np.arange(80)]).astype(np.int32)
        t, info, _ = ransac(self.prepared, matches, self.recipe, 42)
        self.assertEqual(info["correspondence_count"], 80)
        np.testing.assert_allclose(t, self.transform, atol=1e-10)
        self.assertGreater(np.linalg.det(t[:3, :3]), .999999)

    def test_no_matches_keeps_transform_unknown(self):
        t, info, _ = ransac(self.prepared, np.empty((0, 2), np.int32), self.recipe, 42)
        self.assertIsNone(t)
        self.assertEqual(info["status"], "insufficient_feature_matches")

    def test_fpfh_is_rigid_invariant_with_transformed_normals(self):
        features, _ = extract_features(self.prepared, self.recipe)
        np.testing.assert_allclose(features["fine"], features["coarse"], atol=1e-8)
        matches, info = feature_matches(features)
        self.assertGreater(len(matches), 60)
        self.assertGreater(info["strict_mutual_count"], 60)
        self.assertTrue(np.all(matches[:, 0] == matches[:, 1]))

    def test_unfrozen_or_wrong_workset_rejected_without_manual_inputs(self):
        with tempfile.TemporaryDirectory() as directory:
            p = Path(directory)
            # These malformed files are enough to exercise rejection before any solver IO.
            import json
            frozen = {"schema": "pointcloudlab.cave_frozen_configuration.v1", "recipe": self.recipe,
                      "parameters_frozen": False}
            for name, value in [("frozen.json", frozen), ("configuration_proposal.json", {}), ("workset_manifest.json", {})]:
                (p / name).write_text(json.dumps(value), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "frozen recipe"):
                preflight(p, p / "frozen.json", p / "does_not_exist.json")

    def test_verifier_rejects_identity_substitution_after_ransac_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            result = {"ransac_transform": None, "gicp_transform": np.eye(4).tolist()}
            with self.assertRaisesRegex(ValueError, "correspondence support"):
                verify_attempt(result, self.prepared, self.recipe, directory)
            result["gicp_transform"] = None
            checks = verify_attempt(result, self.prepared, self.recipe, directory)
            self.assertIn("not substituted", checks["ransac"])


if __name__ == "__main__":
    unittest.main()
