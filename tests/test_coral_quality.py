"""Unit and synthetic verification tests for coral_quality module."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

import numpy as np

from pointcloud_registration.coral_quality import (
    apply_target_frame_perturbation,
    compute_baseline_metrics,
    compute_cloud_differential_entropy,
    compute_coral_score,
    compute_roc_auc,
    estimate_local_surface_frame,
)
from pointcloud_registration.transforms import apply_transform, validate_rigid_transform


class TestCoralQuality(unittest.TestCase):
    def _make_relief_surface(self, step: float, half_xy: float = 0.25) -> np.ndarray:
        xs = np.arange(-half_xy, half_xy + 1e-9, step)
        ys = np.arange(-half_xy, half_xy + 1e-9, step)
        gx, gy = np.meshgrid(xs, ys)
        gx = gx.ravel()
        gy = gy.ravel()
        gz = 0.04 * np.sin(10.0 * gx) * np.cos(10.0 * gy)
        return np.column_stack([gx, gy, gz])

    def _make_flat_plane(self, step: float, half_xy: float = 0.25) -> np.ndarray:
        xs = np.arange(-half_xy, half_xy + 1e-9, step)
        ys = np.arange(-half_xy, half_xy + 1e-9, step)
        gx, gy = np.meshgrid(xs, ys)
        return np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)])

    def test_rejects_scaled_and_reflected_transforms(self) -> None:
        pts = self._make_flat_plane(0.01, half_xy=0.10)
        scaled = np.eye(4)
        scaled[:3, :3] *= 1.05
        with self.assertRaises(ValueError):
            compute_coral_score(pts, pts, scaled, radius=0.03)

        reflected = np.eye(4)
        reflected[2, 2] = -1.0
        with self.assertRaises(ValueError):
            compute_coral_score(pts, pts, reflected, radius=0.03)

    def test_rejects_margin_smaller_than_2r(self) -> None:
        pts = self._make_flat_plane(0.01, half_xy=0.10)
        with self.assertRaises(ValueError):
            compute_coral_score(pts, pts, np.eye(4), radius=0.02, margin=0.03)

    def test_degenerate_plane_numerical_stability(self) -> None:
        # Exact z=0 plane has singular 3x3 covariance; reg_eps * I must prevent NaN/Inf.
        plane = self._make_flat_plane(0.005, half_xy=0.12)
        res = compute_cloud_differential_entropy(plane, radius=0.02, min_neighbors=10, reg_eps=1e-9)
        self.assertTrue(math.isfinite(res["mean_entropy"]))
        self.assertGreater(res["valid_ratio"], 0.95)

    def test_normal_offset_increases_coral_q_within_radius_and_collapses_beyond(self) -> None:
        # Dense local (2.5 mm) vs coarse global (6 mm) over a larger global extent
        local_pts = self._make_relief_surface(step=0.0025, half_xy=0.14)
        global_pts = self._make_relief_surface(step=0.006, half_xy=0.35)

        q_within = []
        for dz in (0.0, 0.008, 0.016):
            T = np.eye(4)
            T[2, 3] = dz
            res = compute_coral_score(
                local_pts,
                global_pts,
                T,
                radius=0.025,
                voxel_size=0.006,
                equalize_density=True,
                min_neighbors=10,
            )
            self.assertEqual(res["status"], "ok")
            self.assertTrue(math.isfinite(res["Q"]))
            q_within.append(res["Q"])

        # Double-layer normal separation within `radius` must monotonically raise Q
        self.assertLess(q_within[0], q_within[1])
        self.assertLess(q_within[1], q_within[2])

        # Beyond `radius`, clouds no longer share neighborhoods -> Q collapses to ~0 and interaction drops to 0
        T_far = np.eye(4)
        T_far[2, 3] = 0.040
        res_far = compute_coral_score(
            local_pts,
            global_pts,
            T_far,
            radius=0.025,
            voxel_size=0.006,
            equalize_density=True,
            min_neighbors=10,
        )
        self.assertAlmostEqual(res_far["Q"], 0.0, places=6)
        self.assertAlmostEqual(res_far["cross_cloud_interaction_ratio"], 0.0, places=6)

    def test_density_equalization_ablation_flag(self) -> None:
        local_pts = self._make_relief_surface(step=0.0025, half_xy=0.10)
        global_pts = self._make_relief_surface(step=0.007, half_xy=0.25)

        res_eq = compute_coral_score(local_pts, global_pts, np.eye(4), radius=0.025, voxel_size=0.007, equalize_density=True)
        res_raw = compute_coral_score(local_pts, global_pts, np.eye(4), radius=0.025, equalize_density=False)
        self.assertEqual(res_eq["status"], "ok")
        self.assertEqual(res_raw["status"], "ok")
        self.assertLess(res_eq["density_ratio_local_to_global"], res_raw["density_ratio_local_to_global"])

    def test_rotation_perturbation_preserves_local_centroid(self) -> None:
        pts = self._make_relief_surface(step=0.01, half_xy=0.12)
        T_ref = np.eye(4)
        T_ref[:3, 3] = [3.0, -1.0, 2.0]
        pts_t = apply_transform(pts, T_ref)
        frame = estimate_local_surface_frame(pts_t)
        T_rot = apply_target_frame_perturbation(
            T_ref,
            frame["origin"],
            rotation_axis=frame["n"],
            rotation_deg=45.0,
        )
        self.assertTrue(validate_rigid_transform(T_rot)["valid"])
        pts_rot = apply_transform(pts, T_rot)
        np.testing.assert_allclose(pts_rot.mean(axis=0), frame["origin"], atol=1e-10)

    def test_baseline_metrics_and_roc_auc(self) -> None:
        local_pts = self._make_relief_surface(step=0.005, half_xy=0.10)
        global_pts = self._make_relief_surface(step=0.005, half_xy=0.25)
        m0 = compute_baseline_metrics(local_pts, global_pts, np.eye(4), fitness_threshold_m=0.01, window_margin_m=0.05)
        self.assertAlmostEqual(m0["raw_rmse_m"], 0.0, places=9)
        self.assertAlmostEqual(m0["o3d_fitness"], 1.0, places=6)

        # ROC-AUC exact checks
        r_perf = compute_roc_auc([0, 0, 1, 1], [0.1, 0.2, 0.8, 0.9], higher_is_positive=True)
        self.assertAlmostEqual(r_perf["auc"], 1.0, places=9)
        r_inv = compute_roc_auc([0, 0, 1, 1], [0.9, 0.8, 0.2, 0.1], higher_is_positive=False)
        self.assertAlmostEqual(r_inv["auc"], 1.0, places=9)
        r_tie = compute_roc_auc([0, 0, 1, 1], [0.5, 0.5, 0.5, 0.5], higher_is_positive=True)
        self.assertAlmostEqual(r_tie["auc"], 0.5, places=9)


if __name__ == "__main__":
    unittest.main()
