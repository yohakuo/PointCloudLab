"""Independent MVP verification script for cross-source adapted CorAl quality scoring.

Zero-intrusion evaluation on real cross-source cave data (Option A):
  1. cave_lower_right_full       -- full small-Buddha INSPIRE scan (3D relief) vs. full FAST south-wall map
  2. cave_lower_right_planar_wall -- flat peripheral rock-wall sub-patch cut from the same INSPIRE scan
                                     (near-planar weak-texture contrast, reusing the same T_ref)

Outputs are written to an isolated run directory under:
  outputs/cave_geometry/by_step/evaluate_coral_mvp/<run_id>/
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import platform
import sys
import time
import uuid
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import open3d as o3d
import scipy

from pointcloud_registration import cave_workflow_common as common
ROOT = common.ROOT
from pointcloud_registration.cave_pcd_export import read_binary_pcd, read_binary_ply
from pointcloud_registration.coral_quality import (
    apply_target_frame_perturbation,
    compute_baseline_metrics,
    compute_coral_score,
    compute_roc_auc,
    crop_global_window,
    estimate_local_surface_frame,
    estimate_spacing_stats,
    sample_random_jitter_pose,
    voxel_downsample_points,
)
from pointcloud_registration.io_utils import sha256_file
from pointcloud_registration.transforms import apply_transform, validate_rigid_transform
from pointcloud_registration.units import inspire_mm_to_m

# Configure Chinese-capable fallback font cleanly on Windows without failing if absent.
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

DEFAULT_FINE_PATH = ROOT / "data/raw/20260921_南壁右下小佛像.ply"
DEFAULT_GLOBAL_PATH = ROOT / "data/raw/20260922-路洞南壁rosbag录制后跑算法.pcd"
DEFAULT_MATRICES_PATH = (
    ROOT / "outputs/cave_geometry/by_step/step40_run_manual_pose_diagnosis/20261027_162822_58158a72/matrices_and_fit.json"
)
DEFAULT_LEGACY_MATRICES_PATH = (
    ROOT / "outputs/cave_geometry/orientation_correction/20261026_reselected_lr_hypothesis_a02/matrices_and_fit.json"
)
DEFAULT_OUTPUT_PARENT = ROOT / "outputs/cave_geometry/by_step/evaluate_coral_mvp"

# Deterministic flat peripheral wall sub-patch bounds in canonical PCA (u, v) of cave_lower_right_full (metres)
PLANAR_PATCH_UV_BOUNDS_M = {
    "u_min": 0.095,
    "u_max": 0.220,
    "v_min": -0.160,
    "v_max": 0.100,
}

# Perturbation grids (0.01 m included as an intra-radius diagnostic point; primary AUC uses >= 0.02 m)
TRANS_STEPS_M = [0.01, 0.02, 0.05, 0.10, 0.20]
TRANS_PRIMARY_STEPS_M = {0.02, 0.05, 0.10, 0.20}
ROT_STEPS_DEG = [2.0, 5.0, 15.0, 45.0, 90.0]
RADIUS_MULTIPLIERS = [2.0, 4.0, 6.0]


def load_binary_xyz(path: Path, *, scale: float = 1.0) -> np.ndarray:
    """Read binary PCD/PLY safely on Windows (including non-ASCII paths)."""
    arr = read_binary_pcd(path) if path.suffix.lower() == ".pcd" else read_binary_ply(path)
    pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if scale != 1.0:
        pts = pts * float(scale)
    return np.ascontiguousarray(pts, dtype=np.float64)


def extract_planar_wall_subpatch(
    local_full_m: np.ndarray,
    T_ref: np.ndarray,
    uv_bounds: dict[str, float],
) -> tuple[np.ndarray, dict[str, Any]]:
    """Extract the verified flat peripheral cave rock-wall patch from local_full_m."""
    local_t = apply_transform(local_full_m, T_ref)
    local_t_4mm = voxel_downsample_points(local_t, 0.004)
    full_frame = estimate_local_surface_frame(local_t_4mm)
    uvn = (local_t - full_frame["origin"]) @ full_frame["basis"]
    mask = (
        (uvn[:, 0] >= uv_bounds["u_min"])
        & (uvn[:, 0] <= uv_bounds["u_max"])
        & (uvn[:, 1] >= uv_bounds["v_min"])
        & (uvn[:, 1] <= uv_bounds["v_max"])
    )
    sub_native_m = np.ascontiguousarray(local_full_m[mask], dtype=np.float64)
    sub_t_4mm = voxel_downsample_points(apply_transform(sub_native_m, T_ref), 0.004)
    sub_frame = estimate_local_surface_frame(sub_t_4mm)
    return sub_native_m, {
        "selection_rule": "canonical PCA (u, v) peripheral rock-wall box of cave_lower_right_full",
        "uv_bounds_m": dict(uv_bounds),
        "raw_point_count": int(len(sub_native_m)),
        "voxel_4mm_count": int(len(sub_t_4mm)),
        "planarity_ratio_ev3_over_ev1": float(sub_frame["planarity_ratio_ev3_over_ev1"]),
        "normal_std_m": float(sub_frame["normal_std_m"]),
        "full_cloud_planarity_ratio_ev3_over_ev1": float(full_frame["planarity_ratio_ev3_over_ev1"]),
        "full_cloud_normal_std_m": float(full_frame["normal_std_m"]),
    }


def build_pose_suite(
    T_ref: np.ndarray,
    frame: dict[str, Any],
    *,
    n_pos_jitter: int,
    pos_max_trans_m: float,
    pos_max_rot_deg: float,
    contrast_poses: dict[str, np.ndarray] | None,
    seed: int,
) -> list[dict[str, Any]]:
    """Build deterministic aligned (label=0), perturbed misaligned (label=1), and contrast poses."""
    center = frame["origin"]
    u, v, n = frame["u"], frame["v"], frame["n"]
    poses: list[dict[str, Any]] = []

    # 1. Reference pose (aligned)
    poses.append(
        {
            "pose_id": "ref_0",
            "group": "aligned_ref",
            "category": "aligned",
            "direction": "none",
            "magnitude": 0.0,
            "magnitude_unit": "m",
            "label_misaligned": 0,
            "in_primary_auc": True,
            "T": T_ref,
        }
    )

    # 2. Small rigid jitters around T_ref (positive aligned set for smooth ROC-AUC)
    rng = np.random.default_rng(seed)
    for j in range(n_pos_jitter):
        T_jit, t_mag, r_mag = sample_random_jitter_pose(
            T_ref,
            center,
            max_translation_m=pos_max_trans_m,
            max_rotation_deg=pos_max_rot_deg,
            rng=rng,
        )
        poses.append(
            {
                "pose_id": f"aligned_jitter_{j:02d}",
                "group": "aligned_jitter",
                "category": "aligned",
                "direction": f"t={t_mag*1000:.2f}mm_r={r_mag:.2f}deg",
                "magnitude": t_mag,
                "magnitude_unit": "m",
                "label_misaligned": 0,
                "in_primary_auc": True,
                "T": T_jit,
            }
        )

    # 3. Translation gradients: normal (+n, -n) and in-plane (+u, -u, +v, -v)
    for d in TRANS_STEPS_M:
        in_primary = d in TRANS_PRIMARY_STEPS_M
        for sign_name, sign in (("pos_n", 1.0), ("neg_n", -1.0)):
            poses.append(
                {
                    "pose_id": f"trans_normal_{d:g}m_{sign_name}",
                    "group": "trans_normal",
                    "category": "trans_normal",
                    "direction": sign_name,
                    "magnitude": float(d),
                    "magnitude_unit": "m",
                    "label_misaligned": 1,
                    "in_primary_auc": in_primary,
                    "T": apply_target_frame_perturbation(T_ref, center, translation_vec_m=sign * d * n),
                }
            )
        for dir_name, vec in (("pos_u", u), ("neg_u", -u), ("pos_v", v), ("neg_v", -v)):
            poses.append(
                {
                    "pose_id": f"trans_inplane_{d:g}m_{dir_name}",
                    "group": "trans_inplane",
                    "category": "trans_inplane",
                    "direction": dir_name,
                    "magnitude": float(d),
                    "magnitude_unit": "m",
                    "label_misaligned": 1,
                    "in_primary_auc": in_primary,
                    "T": apply_target_frame_perturbation(T_ref, center, translation_vec_m=d * vec),
                }
            )

    # 4. Rotation gradients (about local centroid): out-of-plane tilt (u, v) and in-plane spin (n)
    for deg in ROT_STEPS_DEG:
        for axis_name, axis in (("tilt_pos_u", u), ("tilt_neg_u", -u), ("tilt_pos_v", v), ("tilt_neg_v", -v)):
            poses.append(
                {
                    "pose_id": f"rot_tilt_{deg:g}deg_{axis_name}",
                    "group": "rot_tilt",
                    "category": "rot_tilt",
                    "direction": axis_name,
                    "magnitude": float(deg),
                    "magnitude_unit": "deg",
                    "label_misaligned": 1,
                    "in_primary_auc": True,
                    "T": apply_target_frame_perturbation(T_ref, center, rotation_axis=axis, rotation_deg=deg),
                }
            )
        for axis_name, axis in (("spin_pos_n", n), ("spin_neg_n", -n)):
            poses.append(
                {
                    "pose_id": f"rot_spin_{deg:g}deg_{axis_name}",
                    "group": "rot_spin",
                    "category": "rot_spin",
                    "direction": axis_name,
                    "magnitude": float(deg),
                    "magnitude_unit": "deg",
                    "label_misaligned": 1,
                    "in_primary_auc": True,
                    "T": apply_target_frame_perturbation(T_ref, center, rotation_axis=axis, rotation_deg=deg),
                }
            )

    # 5. Real historical contrast poses (diagnostic only, excluded from synthetic ROC-AUC)
    if contrast_poses:
        for cname, T_c in contrast_poses.items():
            poses.append(
                {
                    "pose_id": f"real_contrast_{cname}",
                    "group": "real_contrast",
                    "category": "real_contrast",
                    "direction": cname,
                    "magnitude": float("nan"),
                    "magnitude_unit": "n/a",
                    "label_misaligned": -1,
                    "in_primary_auc": False,
                    "T": T_c,
                }
            )

    return poses


def evaluate_sample(
    sample_name: str,
    local_raw_m: np.ndarray,
    global_m: np.ndarray,
    T_ref: np.ndarray,
    *,
    raw_pre_voxel_m: float,
    raw_max_query_points: int,
    min_neighbors: int,
    reg_eps: float,
    n_pos_jitter: int,
    pos_max_trans_m: float,
    pos_max_rot_deg: float,
    contrast_poses: dict[str, np.ndarray] | None,
    seed: int,
) -> dict[str, Any]:
    """Run full perturbation evaluation on one cross-source sample."""
    t_start = time.perf_counter()

    # Estimate coarse mean spacing in the reference local window
    local_ref_t = apply_transform(local_raw_m, T_ref)
    ref_gwin = crop_global_window(local_ref_t, global_m, margin=0.06)
    gwin_spacing = estimate_spacing_stats(ref_gwin, seed=seed)
    d_coarse = float(gwin_spacing["mean_m"])
    radii_m = {f"{int(mult)}x": float(mult * d_coarse) for mult in RADIUS_MULTIPLIERS}
    fitness_thresh_m = float(3.0 * d_coarse)
    voxel_eq_m = d_coarse

    # Pre-voxel local_raw_m once at `raw_pre_voxel_m` (1.0 mm) to accelerate the 80-pose sweep,
    # and explicitly cross-check T_ref against full un-prevoxelized local_raw_m for transparency.
    local_1mm = voxel_downsample_points(local_raw_m, raw_pre_voxel_m)
    exact_check_full = compute_coral_score(
        local_raw_m,
        global_m,
        T_ref,
        radius=radii_m["4x"],
        voxel_size=voxel_eq_m,
        equalize_density=True,
        min_neighbors=min_neighbors,
        reg_eps=reg_eps,
        seed=seed,
    )
    exact_check_1mm = compute_coral_score(
        local_1mm,
        global_m,
        T_ref,
        radius=radii_m["4x"],
        voxel_size=voxel_eq_m,
        equalize_density=True,
        min_neighbors=min_neighbors,
        reg_eps=reg_eps,
        seed=seed,
    )
    prevoxel_q_diff = float(abs(exact_check_full["Q"] - exact_check_1mm["Q"]))

    # Estimate canonical local surface frame from reference-aligned cloud
    local_ref_eq = voxel_downsample_points(apply_transform(local_1mm, T_ref), voxel_eq_m)
    frame = estimate_local_surface_frame(local_ref_eq)

    pose_suite = build_pose_suite(
        T_ref,
        frame,
        n_pos_jitter=n_pos_jitter,
        pos_max_trans_m=pos_max_trans_m,
        pos_max_rot_deg=pos_max_rot_deg,
        contrast_poses=contrast_poses,
        seed=seed,
    )

    records: list[dict[str, Any]] = []
    max_r = max(radii_m.values())
    for idx, item in enumerate(pose_suite):
        if idx % 20 == 0 or idx == len(pose_suite) - 1:
            print(f"      [{sample_name}] pose {idx+1}/{len(pose_suite)}: {item['pose_id']}", flush=True)
        T = item["T"]
        base = compute_baseline_metrics(
            local_1mm,
            global_m,
            T,
            fitness_threshold_m=fitness_thresh_m,
            window_margin_m=2.0 * max_r,
            local_eval_voxel_m=voxel_eq_m,
        )

        # Raw CorAl ablation (no density equalization; keeps ~15:1 local-to-global density imbalance)
        # Evaluated at 4x and 6x coarse spacing for direct apples-to-apples ablation.
        coral_raw_4x = compute_coral_score(
            local_1mm,
            global_m,
            T,
            radius=radii_m["4x"],
            equalize_density=False,
            raw_pre_voxel_size=None,  # already at raw_pre_voxel_m (1.0 mm)
            min_neighbors=min_neighbors,
            reg_eps=reg_eps,
            max_query_points=raw_max_query_points,
            seed=seed + idx * 10,
        )
        coral_raw_6x = compute_coral_score(
            local_1mm,
            global_m,
            T,
            radius=radii_m["6x"],
            equalize_density=False,
            raw_pre_voxel_size=None,
            min_neighbors=min_neighbors,
            reg_eps=reg_eps,
            max_query_points=raw_max_query_points,
            seed=seed + idx * 10 + 1,
        )

        # Cross-source adapted CorAl across 3 physical radii (2x, 4x, 6x coarse spacing)
        adapted: dict[str, dict[str, Any]] = {}
        for r_label, r_val in radii_m.items():
            adapted[r_label] = compute_coral_score(
                local_1mm,
                global_m,
                T,
                radius=r_val,
                voxel_size=voxel_eq_m,
                equalize_density=True,
                equalize_mode="both",
                min_neighbors=min_neighbors,
                reg_eps=reg_eps,
                max_query_points=None,
                seed=seed + idx * 10 + 5,
            )

        rec: dict[str, Any] = {
            "sample": sample_name,
            "pose_id": item["pose_id"],
            "group": item["group"],
            "category": item["category"],
            "direction": item["direction"],
            "magnitude": item["magnitude"],
            "magnitude_unit": item["magnitude_unit"],
            "label_misaligned": item["label_misaligned"],
            "in_primary_auc": item["in_primary_auc"],
            "raw_rmse_m": base["raw_rmse_m"],
            "raw_median_dist_m": base["raw_median_dist_m"],
            "o3d_fitness": base["o3d_fitness"],
            "o3d_inlier_rmse_m": base["o3d_inlier_rmse_m"],
            "coral_raw_4x_Q": coral_raw_4x["Q"],
            "coral_raw_4x_Q_equal": coral_raw_4x["Q_equal_cloud"],
            "coral_raw_4x_H_joint": coral_raw_4x["H_joint"],
            "coral_raw_4x_H_sep": coral_raw_4x["H_sep"],
            "coral_raw_4x_valid_local": coral_raw_4x["valid_ratio_local"],
            "coral_raw_4x_valid_global": coral_raw_4x["valid_ratio_global"],
            "coral_raw_4x_density_ratio": coral_raw_4x["density_ratio_local_to_global"],
            "coral_raw_6x_Q": coral_raw_6x["Q"],
            "coral_raw_6x_H_joint": coral_raw_6x["H_joint"],
            "coral_raw_6x_H_sep": coral_raw_6x["H_sep"],
        }
        for r_label in radii_m:
            res = adapted[r_label]
            rec[f"coral_eq_{r_label}_Q"] = res["Q"]
            rec[f"coral_eq_{r_label}_Q_equal"] = res["Q_equal_cloud"]
            rec[f"coral_eq_{r_label}_H_joint"] = res["H_joint"]
            rec[f"coral_eq_{r_label}_H_sep"] = res["H_sep"]
            rec[f"coral_eq_{r_label}_valid_local"] = res["valid_ratio_local"]
            rec[f"coral_eq_{r_label}_valid_global"] = res["valid_ratio_global"]
            rec[f"coral_eq_{r_label}_valid_joint"] = res["valid_ratio_joint"]
            rec[f"coral_eq_{r_label}_cross_interact"] = res["cross_cloud_interaction_ratio"]
            rec[f"coral_eq_{r_label}_density_ratio"] = res["density_ratio_local_to_global"]
        records.append(rec)

    # Compute overall and stratified ROC-AUC (label=1 misaligned vs label=0 aligned)
    metric_specs = [
        ("Raw RMSE", "raw_rmse_m", True),
        ("Open3D Fitness", "o3d_fitness", False),
        ("Raw CorAl (4x)", "coral_raw_4x_Q", True),
        ("Raw CorAl (6x)", "coral_raw_6x_Q", True),
        ("Adapted CorAl (2x)", "coral_eq_2x_Q", True),
        ("Adapted CorAl (4x)", "coral_eq_4x_Q", True),
        ("Adapted CorAl (6x)", "coral_eq_6x_Q", True),
    ]

    auc_table: dict[str, dict[str, Any]] = {}
    slices = {
        "overall_primary": lambda r: r["in_primary_auc"] and r["label_misaligned"] in (0, 1),
        "overall_with_1cm": lambda r: r["label_misaligned"] in (0, 1),
        "trans_normal_primary": lambda r: r["label_misaligned"] == 0 or (r["category"] == "trans_normal" and r["in_primary_auc"]),
        "trans_normal_1_2cm": lambda r: r["label_misaligned"] == 0 or (r["category"] == "trans_normal" and r["magnitude"] <= 0.02),
        "trans_inplane_primary": lambda r: r["label_misaligned"] == 0 or (r["category"] == "trans_inplane" and r["in_primary_auc"]),
        "rot_tilt": lambda r: r["label_misaligned"] == 0 or r["category"] == "rot_tilt",
        "rot_spin": lambda r: r["label_misaligned"] == 0 or r["category"] == "rot_spin",
    }

    for slice_name, pred in slices.items():
        subset = [r for r in records if pred(r)]
        labels = [r["label_misaligned"] for r in subset]
        auc_table[slice_name] = {}
        for m_name, col, higher_pos in metric_specs:
            scores = [r[col] for r in subset]
            auc_table[slice_name][m_name] = compute_roc_auc(labels, scores, higher_is_positive=higher_pos)

    elapsed_s = time.perf_counter() - t_start
    return {
        "sample_name": sample_name,
        "elapsed_s": elapsed_s,
        "local_raw_count": int(len(local_raw_m)),
        "local_1mm_count": int(len(local_1mm)),
        "ref_global_window_spacing": gwin_spacing,
        "d_coarse_m": d_coarse,
        "voxel_eq_m": voxel_eq_m,
        "raw_pre_voxel_m": raw_pre_voxel_m,
        "fitness_threshold_m": fitness_thresh_m,
        "radii_m": radii_m,
        "prevoxel_1mm_vs_raw_Q_abs_diff_at_ref_4x": prevoxel_q_diff,
        "local_surface_frame": {
            "origin_m": frame["origin"].tolist(),
            "u": frame["u"].tolist(),
            "v": frame["v"].tolist(),
            "n": frame["n"].tolist(),
            "planarity_ratio_ev3_over_ev1": frame["planarity_ratio_ev3_over_ev1"],
            "normal_std_m": frame["normal_std_m"],
        },
        "pose_count": len(records),
        "records": records,
        "auc_summary": auc_table,
    }


def _aggregate_curve(records: list[dict[str, Any]], category: str, col: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (magnitudes, means, stds) including magnitude=0 from ref_0."""
    ref_vals = [r[col] for r in records if r["pose_id"] == "ref_0" and np.isfinite(r[col])]
    by_mag: dict[float, list[float]] = {0.0: ref_vals}
    for r in records:
        if r["category"] == category and np.isfinite(r[col]):
            by_mag.setdefault(float(r["magnitude"]), []).append(float(r[col]))
    mags = sorted(by_mag.keys())
    means = [float(np.mean(by_mag[m])) if by_mag[m] else float("nan") for m in mags]
    stds = [float(np.std(by_mag[m])) if len(by_mag[m]) > 1 else 0.0 for m in mags]
    return np.array(mags), np.array(means), np.array(stds)


def plot_sensitivity_curves(sample_res: dict[str, Any], out_path: Path) -> None:
    """Plot 2x2 grid: Translation (Normal vs In-plane) and Rotation (Tilt vs Spin) across all 4 metrics."""
    records = sample_res["records"]
    radii = sample_res["radii_m"]
    title_prefix = sample_res["sample_name"]

    fig, axes = plt.subplots(2, 2, figsize=(14, 10), layout="constrained")
    panels = [
        (axes[0, 0], "trans_normal", "Translation — Normal Offset (m)", "Displacement (m)"),
        (axes[0, 1], "trans_inplane", "Translation — In-plane Sliding (m)", "Displacement (m)"),
        (axes[1, 0], "rot_tilt", "Rotation — Out-of-plane Tilt (deg)", "Angle (deg)"),
        (axes[1, 1], "rot_spin", "Rotation — In-plane Spin (deg)", "Angle (deg)"),
    ]

    coral_series = [
        ("coral_raw_4x_Q", f"Raw CorAl (4x={radii['4x']*1000:.1f}mm, no eq)", "#7f7f7f", "--", "s"),
        ("coral_eq_2x_Q", f"Adapted CorAl (2x={radii['2x']*1000:.1f}mm)", "#1f77b4", "-", "o"),
        ("coral_eq_4x_Q", f"Adapted CorAl (4x={radii['4x']*1000:.1f}mm)", "#d62728", "-", "^"),
        ("coral_eq_6x_Q", f"Adapted CorAl (6x={radii['6x']*1000:.1f}mm)", "#2ca02c", "-", "D"),
    ]

    for ax, cat, ptitle, xlabel in panels:
        for col, label, color, ls, mk in coral_series:
            xs, ys, es = _aggregate_curve(records, cat, col)
            ax.plot(xs, ys, label=label, color=color, linestyle=ls, marker=mk, linewidth=2.0, markersize=5.5)
            if np.any(es > 0):
                ax.fill_between(xs, ys - es, ys + es, color=color, alpha=0.10)

        ax.axhline(0.0, color="black", linestyle=":", linewidth=0.9, alpha=0.6)
        ax.set_title(ptitle, fontsize=11, fontweight="bold")
        ax.set_xlabel(xlabel)
        ax.set_ylabel("CorAl Q = H_joint - H_sep (lower = tighter)")
        ax.grid(alpha=0.25)

        # Twin axis for Raw RMSE (mm) and Open3D Fitness (%)
        ax2 = ax.twinx()
        xr, yr, _ = _aggregate_curve(records, cat, "raw_rmse_m")
        xf, yf, _ = _aggregate_curve(records, cat, "o3d_fitness")
        l1 = ax2.plot(xr, yr * 1000.0, label="Raw RMSE (mm, right)", color="#9467bd", linestyle="-.", marker="x", linewidth=1.8)
        l2 = ax2.plot(xf, (1.0 - yf) * 100.0, label="1 - O3D Fitness (%, right)", color="#ff7f0e", linestyle=":", marker="v", linewidth=1.8)
        ax2.set_ylabel("Raw RMSE (mm)  /  1 - Fitness (%)", color="#555555")

        if ax is axes[0, 0]:
            h1, lb1 = ax.get_legend_handles_labels()
            h2, lb2 = ax2.get_legend_handles_labels()
            ax.legend(h1 + h2, lb1 + lb2, loc="upper right", fontsize=8, framealpha=0.9)

    fig.suptitle(
        f"CorAl vs Baselines Perturbation Sensitivity — {title_prefix}\n"
        f"(d_coarse={sample_res['d_coarse_m']*1000:.2f} mm, voxel_eq={sample_res['voxel_eq_m']*1000:.2f} mm, "
        f"normal_std={sample_res['local_surface_frame']['normal_std_m']*1000:.2f} mm)",
        fontsize=12,
        fontweight="bold",
    )
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_roc_comparison(sample_results: list[dict[str, Any]], out_path: Path) -> None:
    """Plot overall ROC curves side-by-side for both samples."""
    fig, axes = plt.subplots(1, len(sample_results), figsize=(7 * len(sample_results), 5.8), layout="constrained")
    if len(sample_results) == 1:
        axes = [axes]

    styles = [
        ("Raw RMSE", "#9467bd", "-."),
        ("Open3D Fitness", "#ff7f0e", ":"),
        ("Raw CorAl (4x)", "#7f7f7f", "--"),
        ("Adapted CorAl (2x)", "#1f77b4", "-"),
        ("Adapted CorAl (4x)", "#d62728", "-"),
        ("Adapted CorAl (6x)", "#2ca02c", "-"),
    ]

    for ax, sres in zip(axes, sample_results):
        auc_block = sres["auc_summary"]["overall_primary"]
        for m_name, color, ls in styles:
            info = auc_block[m_name]
            if info["fpr"]:
                ax.plot(
                    info["fpr"],
                    info["tpr"],
                    label=f"{m_name} (AUC={info['auc']:.3f})",
                    color=color,
                    linestyle=ls,
                    linewidth=2.1,
                )
        ax.plot([0, 1], [0, 1], color="black", linestyle=":", linewidth=0.9, alpha=0.5)
        ax.set_title(f"ROC (Aligned vs Misaligned) — {sres['sample_name']}", fontsize=11, fontweight="bold")
        ax.set_xlabel("False Positive Rate (Aligned flagged as Misaligned)")
        ax.set_ylabel("True Positive Rate (Misaligned detected)")
        ax.set_xlim(-0.02, 1.02)
        ax.set_ylim(-0.02, 1.02)
        ax.grid(alpha=0.25)
        ax.legend(loc="lower right", fontsize=8.5, framealpha=0.9)

    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        return
    fieldnames = list(rows[0].keys())
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def generate_markdown_report(
    out_dir: Path,
    sample_results: list[dict[str, Any]],
    planar_meta: dict[str, Any],
    run_meta: dict[str, Any],
) -> str:
    """Build concise Markdown experiment brief answering the key MVP questions."""
    lines: list[str] = []
    lines.append("# CorAl 跨源配准质量评估 MVP 实验简报")
    lines.append("")
    lines.append(f"- 生成时间：`{run_meta['created_at_local']}`")
    lines.append(f"- 运行目录：`{out_dir}`")
    lines.append(f"- 代码版本：`{run_meta['git_head']}`（工作区干净：`{run_meta['working_tree_clean']}`）")
    lines.append("- **证据边界声明**：`cave_lower_right` 当前缺少独立绝对位置真值，`reassigned_gicp` 仅作本轮扰动敏感度测试的参考基准位姿 `T_ref`；刚体尺度严格固定为 `1`（无包围盒归一化）。")
    lines.append("")

    lines.append("## 1. 实验设置与口径")
    lines.append("")
    lines.append("- **分离熵汇总口径**：主指标 `H_sep` 采用**按有效点数加权平均** `H_sep = (N_A_valid * H_A + N_B_valid * H_B) / (N_A_valid + N_B_valid)`，与联合云 `A ∪ B` 的点权重严格一致（同时在明细 CSV 中保留等权平均 `Q_equal` 作为对照）；质量分 `Q = H_joint - H_sep`（越小表示双云贴合越紧密）。")
    lines.append("- **局部窗口裁剪**：先以候选刚体位姿 `T` 变换局部精扫，再按变换后包围盒外扩 `margin = 2 * radius` 从完整南壁 FAST-LIVO2 地图裁剪 `global_win`。")
    lines.append("- **跨源密度均衡**：")
    lines.append("  - 跨源适配版：双侧均按 `global_win` 平均近邻点距 `d_coarse` 体素降采样（重叠面密度约 1:1）；扫描 3 档物理半径 `2× / 4× / 6× d_coarse`。")
    lines.append(f"  - 原始 CorAl 消融：不做跨源密度对齐，局部精扫仅保留 `{run_meta['parameters']['raw_pre_voxel_m']*1000:.1f} mm` 安全预体素（保持对粗扫约 10×–15× 密度失衡，防百万级原点云在 25 mm 球查询下内存溢出），每云上限 `{run_meta['parameters']['raw_max_query_points']}` 查询点。")
    lines.append(f"- **ROC-AUC 口径**：正样本（`aligned`, label=0）为 `T_ref` + `{run_meta['parameters']['n_pos_jitter']}` 组微小刚体抖动（平移 `≤ {run_meta['parameters']['pos_max_trans_m']*1000:.1f} mm`、旋转 `≤ {run_meta['parameters']['pos_max_rot_deg']:.1f}°`）；主负样本（`misaligned`, label=1）覆盖平移 `0.02 / 0.05 / 0.10 / 0.20 m`（法向 & 面内）与旋转 `2° / 5° / 15° / 45° / 90°`（面外倾角 & 面内自转，均绕局部点云质心旋转）。另加 `0.01 m` 档用于曲线观察半径内响应峰值。")
    lines.append("")

    lines.append("## 2. 样本概况（方案 A：同洞窟双样本）")
    lines.append("")
    lines.append("| 样本 | 局部原始点数 | 粗扫局部窗平均点距 `d_coarse` | 3 档半径 `2×/4×/6×` | 法向厚度 `std_n` | `PCA λ3/λ1` | `1mm` 预体素与全量原点云在 `T_ref(4×)` 的 `|ΔQ|` |")
    lines.append("| :--- | ---: | ---: | :--- | ---: | ---: | ---: |")
    for s in sample_results:
        r = s["radii_m"]
        fr = s["local_surface_frame"]
        lines.append(
            f"| `{s['sample_name']}` | {s['local_raw_count']:,} | {s['d_coarse_m']*1000:.2f} mm | "
            f"{r['2x']*1000:.1f} / {r['4x']*1000:.1f} / {r['6x']*1000:.1f} mm | "
            f"{fr['normal_std_m']*1000:.2f} mm | {fr['planarity_ratio_ev3_over_ev1']:.5f} | "
            f"{s['prevoxel_1mm_vs_raw_Q_abs_diff_at_ref_4x']:.5f} |"
        )
    lines.append("")
    lines.append(
        f"> 近平面弱纹理子块取自同一小佛像精扫外围连续岩壁（`u ∈ [{planar_meta['uv_bounds_m']['u_min']}, {planar_meta['uv_bounds_m']['u_max']}] m`, "
        f"`v ∈ [{planar_meta['uv_bounds_m']['v_min']}, {planar_meta['uv_bounds_m']['v_max']}] m`），"
        f"法向标准差仅 **{planar_meta['normal_std_m']*1000:.2f} mm**（完整佛像为 {planar_meta['full_cloud_normal_std_m']*1000:.2f} mm）。"
    )
    lines.append("")

    lines.append("## 3. ROC-AUC 综合与分错位类型对比（主梯度 `0.02–0.20 m` & `2°–90°`）")
    lines.append("")
    metric_cols = [
        "Raw RMSE",
        "Open3D Fitness",
        "Raw CorAl (4x)",
        "Raw CorAl (6x)",
        "Adapted CorAl (2x)",
        "Adapted CorAl (4x)",
        "Adapted CorAl (6x)",
    ]
    slice_labels = [
        ("overall_primary", "全部主误配 (0.02-0.20m, 2-90°)"),
        ("trans_normal_primary", "法向平移 (0.02-0.20m)"),
        ("trans_normal_1_2cm", "小法向平移 (0.01-0.02m)"),
        ("trans_inplane_primary", "面内切向滑动 (0.02-0.20m)"),
        ("rot_tilt", "面外倾角偏转 (2-90°)"),
        ("rot_spin", "面内自转 (2-90°)"),
    ]
    for s in sample_results:
        lines.append(f"### 样本：`{s['sample_name']}`")
        lines.append("")
        header = "| 错位类别 | " + " | ".join(metric_cols) + " |"
        sep = "| :--- | " + " | ".join(["---:"] * len(metric_cols)) + " |"
        lines.append(header)
        lines.append(sep)
        for skey, slabel in slice_labels:
            vals = [f"{s['auc_summary'][skey][m]['auc']:.3f}" for m in metric_cols]
            lines.append(f"| {slabel} | " + " | ".join(vals) + " |")
        lines.append("")

    lines.append("## 4. 关键参考位姿与有效点比例诊断")
    lines.append("")
    for s in sample_results:
        lines.append(f"### 样本：`{s['sample_name']}`")
        lines.append("")
        lines.append("| 位姿 | Raw RMSE (mm) | O3D Fitness | Raw CorAl 4× `Q` | Adapted 2× `Q` (valid L/G) | Adapted 4× `Q` (valid L/G) | Adapted 6× `Q` (valid L/G) |")
        lines.append("| :--- | ---: | ---: | ---: | ---: | ---: | ---: |")
        show_ids = [
            "ref_0",
            "trans_normal_0.01m_pos_n",
            "trans_normal_0.02m_pos_n",
            "trans_normal_0.05m_pos_n",
            "trans_inplane_0.02m_pos_u",
            "trans_inplane_0.1m_pos_u",
            "rot_tilt_5deg_tilt_pos_u",
            "rot_tilt_15deg_tilt_pos_u",
            "rot_spin_15deg_spin_pos_n",
            "rot_spin_45deg_spin_pos_n",
            "real_contrast_reassigned_initial",
            "real_contrast_old_manual",
        ]
        by_id = {r["pose_id"]: r for r in s["records"]}
        for pid in show_ids:
            if pid not in by_id:
                continue
            r = by_id[pid]
            lines.append(
                f"| `{pid}` | {r['raw_rmse_m']*1000:.2f} | {r['o3d_fitness']:.3f} | {r['coral_raw_4x_Q']:.3f} | "
                f"{r['coral_eq_2x_Q']:.3f} ({r['coral_eq_2x_valid_local']:.2f}/{r['coral_eq_2x_valid_global']:.2f}) | "
                f"{r['coral_eq_4x_Q']:.3f} ({r['coral_eq_4x_valid_local']:.2f}/{r['coral_eq_4x_valid_global']:.2f}) | "
                f"{r['coral_eq_6x_Q']:.3f} ({r['coral_eq_6x_valid_local']:.2f}/{r['coral_eq_6x_valid_global']:.2f}) |"
            )
        lines.append("")

    lines.append("## 5. 关键发现摘要（自动汇总自实测数值）")
    lines.append("")
    for s in sample_results:
        ov = s["auc_summary"]["overall_primary"]
        best_r = max(("Adapted CorAl (2x)", "Adapted CorAl (4x)", "Adapted CorAl (6x)"), key=lambda k: ov[k]["auc"])
        ref_r = next(r for r in s["records"] if r["pose_id"] == "ref_0")
        t05 = next(r for r in s["records"] if r["pose_id"] == "trans_normal_0.05m_pos_n")
        lines.append(
            f"- **`{s['sample_name']}`**：三档半径中整体 ROC-AUC 最高为 **`{best_r}`（AUC = {ov[best_r]['auc']:.3f}）**，"
            f"对比 `Raw CorAl (4x)` = {ov['Raw CorAl (4x)']['auc']:.3f}、`Raw RMSE` = {ov['Raw RMSE']['auc']:.3f}、`Open3D Fitness` = {ov['Open3D Fitness']['auc']:.3f}。"
            f"在 `2×` 半径下，参考位姿有效点比例为 local={ref_r['coral_eq_2x_valid_local']:.2f} / global={ref_r['coral_eq_2x_valid_global']:.2f}。"
            f"当法向错位达到 `0.05 m`（超过 `6× = {s['radii_m']['6x']*1000:.1f} mm` 球半径）时，跨云交互比例降至 `{t05['coral_eq_6x_cross_interact']:.3f}`，"
            f"`Adapted 6× Q` 回落至 `{t05['coral_eq_6x_Q']:.3f}`（大错位超半径截断效应）。"
        )
    lines.append("")
    lines.append("## 6. 图表索引")
    lines.append("")
    for s in sample_results:
        lines.append(f"- 敏感度折线图 (`{s['sample_name']}`): `sensitivity_{s['sample_name']}.png`")
    lines.append("- ROC 对比图: `roc_comparison.png`")
    lines.append("- 全量逐位姿指标表: `metrics_per_pose.csv`")
    lines.append("- 汇总 JSON 与追溯信息: `summary_auc.json`、`run_metadata.json`")
    lines.append("")
    return "\n".join(lines)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="CorAl cross-source quality evaluation MVP (Option A: cave samples).")
    parser.add_argument("--fine", type=Path, default=DEFAULT_FINE_PATH)
    parser.add_argument("--global-map", type=Path, default=DEFAULT_GLOBAL_PATH)
    parser.add_argument("--matrices", type=Path, default=DEFAULT_MATRICES_PATH)
    parser.add_argument("--output-parent", type=Path, default=DEFAULT_OUTPUT_PARENT)
    parser.add_argument("--raw-pre-voxel-m", type=float, default=0.001)
    parser.add_argument("--raw-max-query-points", type=int, default=1500)
    parser.add_argument("--min-neighbors", type=int, default=10)
    parser.add_argument("--reg-eps", type=float, default=1e-9)
    parser.add_argument("--n-pos-jitter", type=int, default=20)
    parser.add_argument("--pos-max-trans-m", type=float, default=0.003)
    parser.add_argument("--pos-max-rot-deg", type=float, default=0.5)
    parser.add_argument("--seed", type=int, default=20261202)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    t0 = time.perf_counter()

    # Load inputs and verify hashes + rigid reference matrices
    fine_path = args.fine.resolve()
    global_path = args.global_map.resolve()
    matrices_path = args.matrices.resolve()

    input_hashes = {
        "fine_ply": {"path": str(fine_path), "sha256": sha256_file(fine_path)},
        "global_pcd": {"path": str(global_path), "sha256": sha256_file(global_path)},
        "matrices_json": {"path": str(matrices_path), "sha256": sha256_file(matrices_path)},
    }

    mat_data = json.loads(matrices_path.read_text(encoding="utf-8"))
    T_ref = np.asarray(mat_data["reassigned_gicp"]["transform"], dtype=np.float64)
    contrast_poses: dict[str, np.ndarray] = {}
    if "reassigned_initial" in mat_data:
        contrast_poses["reassigned_initial"] = np.asarray(mat_data["reassigned_initial"]["transform"], dtype=np.float64)
    if "old_manual" in mat_data:
        contrast_poses["old_manual"] = np.asarray(mat_data["old_manual"]["transform"], dtype=np.float64)
    elif DEFAULT_LEGACY_MATRICES_PATH.is_file():
        legacy_data = json.loads(DEFAULT_LEGACY_MATRICES_PATH.read_text(encoding="utf-8"))
        if "old_manual" in legacy_data:
            contrast_poses["old_manual"] = np.asarray(legacy_data["old_manual"]["transform"], dtype=np.float64)
            input_hashes["legacy_old_manual_json"] = {
                "path": str(DEFAULT_LEGACY_MATRICES_PATH.resolve()),
                "sha256": sha256_file(DEFAULT_LEGACY_MATRICES_PATH),
            }

    for name, mat in [("reassigned_gicp", T_ref), *contrast_poses.items()]:
        v = validate_rigid_transform(mat)
        if not v["valid"]:
            raise ValueError(f"invalid rigid matrix {name}: {v['reasons']}")

    stamp = datetime.now(common.TZ).strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]
    out_dir = args.output_parent.resolve() / stamp
    out_dir.mkdir(parents=True, exist_ok=False)

    print(f"[1/4] Loading point clouds into memory...")
    local_full_m = inspire_mm_to_m(load_binary_xyz(fine_path, scale=1.0))
    global_m = load_binary_xyz(global_path, scale=1.0)
    local_planar_m, planar_meta = extract_planar_wall_subpatch(local_full_m, T_ref, PLANAR_PATCH_UV_BOUNDS_M)
    print(f"      full={len(local_full_m):,}, planar_wall={len(local_planar_m):,}, global={len(global_m):,}")

    print(f"[2/4] Evaluating sample 1/2: cave_lower_right_full...")
    res_full = evaluate_sample(
        "cave_lower_right_full",
        local_full_m,
        global_m,
        T_ref,
        raw_pre_voxel_m=args.raw_pre_voxel_m,
        raw_max_query_points=args.raw_max_query_points,
        min_neighbors=args.min_neighbors,
        reg_eps=args.reg_eps,
        n_pos_jitter=args.n_pos_jitter,
        pos_max_trans_m=args.pos_max_trans_m,
        pos_max_rot_deg=args.pos_max_rot_deg,
        contrast_poses=contrast_poses,
        seed=args.seed,
    )
    print(f"      done in {res_full['elapsed_s']:.1f}s ({res_full['pose_count']} poses)")

    print(f"[3/4] Evaluating sample 2/2: cave_lower_right_planar_wall...")
    res_planar = evaluate_sample(
        "cave_lower_right_planar_wall",
        local_planar_m,
        global_m,
        T_ref,
        raw_pre_voxel_m=args.raw_pre_voxel_m,
        raw_max_query_points=args.raw_max_query_points,
        min_neighbors=args.min_neighbors,
        reg_eps=args.reg_eps,
        n_pos_jitter=args.n_pos_jitter,
        pos_max_trans_m=args.pos_max_trans_m,
        pos_max_rot_deg=args.pos_max_rot_deg,
        contrast_poses=contrast_poses,
        seed=args.seed + 10000,
    )
    print(f"      done in {res_planar['elapsed_s']:.1f}s ({res_planar['pose_count']} poses)")

    sample_results = [res_full, res_planar]

    print(f"[4/4] Saving artifacts, plots, and Markdown brief to {out_dir}...")
    all_records = res_full["records"] + res_planar["records"]
    write_csv(out_dir / "metrics_per_pose.csv", all_records)

    for sres in sample_results:
        plot_sensitivity_curves(sres, out_dir / f"sensitivity_{sres['sample_name']}.png")
    plot_roc_comparison(sample_results, out_dir / "roc_comparison.png")

    git_head = common.git("rev-parse", "HEAD").decode("utf-8", errors="replace").strip()
    git_dirty = bool(common.git("status", "--porcelain").decode("utf-8", errors="replace").strip())

    run_meta = {
        "schema": "pointcloudlab.coral_mvp.v1",
        "created_at_local": datetime.now(common.TZ).isoformat(),
        "output_dir": str(out_dir),
        "entry_script": str(Path(__file__).resolve()),
        "command": [sys.executable, *sys.argv],
        "git_head": git_head,
        "working_tree_clean": not git_dirty,
        "environment": {
            "python": platform.python_version(),
            "platform": platform.platform(),
            "numpy": np.__version__,
            "scipy": scipy.__version__,
            "open3d": o3d.__version__,
            "matplotlib": matplotlib.__version__,
        },
        "inputs": input_hashes,
        "reference_pose_key": "reassigned_gicp",
        "planar_wall_extraction": planar_meta,
        "parameters": {
            "radius_multipliers": RADIUS_MULTIPLIERS,
            "trans_steps_m": TRANS_STEPS_M,
            "trans_primary_steps_m": sorted(TRANS_PRIMARY_STEPS_M),
            "rot_steps_deg": ROT_STEPS_DEG,
            "raw_pre_voxel_m": args.raw_pre_voxel_m,
            "raw_max_query_points": args.raw_max_query_points,
            "min_neighbors": args.min_neighbors,
            "reg_eps": args.reg_eps,
            "n_pos_jitter": args.n_pos_jitter,
            "pos_max_trans_m": args.pos_max_trans_m,
            "pos_max_rot_deg": args.pos_max_rot_deg,
            "seed": args.seed,
            "scale_factor": 1.0,
        },
        "total_elapsed_s": time.perf_counter() - t0,
    }

    summary_json = {
        sres["sample_name"]: {k: v for k, v in sres.items() if k != "records"}
        for sres in sample_results
    }
    common.write_json(out_dir / "run_metadata.json", run_meta)
    common.write_json(out_dir / "summary_auc.json", summary_json)

    report_md = generate_markdown_report(out_dir, sample_results, planar_meta, run_meta)
    (out_dir / "report.md").write_text(report_md, encoding="utf-8")

    print(f"Completed in {run_meta['total_elapsed_s']:.1f}s. Report: {out_dir / 'report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
