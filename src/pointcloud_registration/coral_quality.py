"""Cross-source adapted CorAl (differential entropy) registration quality evaluator.

Implements an independent, zero-intrusion Python MVP of the CorAl dual
differential-entropy alignment quality metric (Adolfsson et al., 2022) adapted
for cross-source point clouds (dense sub-millimetre local scans vs. centimetre
mobile mapping global scans), together with baseline alignment metrics
(Raw RMSE, Open3D Fitness / Inlier Ratio), local-frame rigid perturbation
generators, and exact pure-NumPy ROC-AUC computation.

All transforms are strictly rigid (scale = 1, det(R) = +1, no reflection).
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from pointcloud_registration.transforms import apply_transform, validate_rigid_transform

_THREE_LN_2PI_E = 3.0 * math.log(2.0 * math.pi * math.e)


def to_finite_points(cloud: o3d.geometry.PointCloud | np.ndarray) -> np.ndarray:
    """Convert an Open3D PointCloud or (N, 3) array into finite float64 XYZ."""
    if isinstance(cloud, o3d.geometry.PointCloud):
        pts = np.asarray(cloud.points, dtype=np.float64)
    else:
        pts = np.asarray(cloud, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"expected point cloud of shape (N, 3), got {pts.shape}")
    if len(pts) == 0:
        return np.empty((0, 3), dtype=np.float64)
    finite_mask = np.isfinite(pts).all(axis=1)
    return np.ascontiguousarray(pts[finite_mask], dtype=np.float64)


def to_open3d_cloud(points: np.ndarray) -> o3d.geometry.PointCloud:
    """Wrap an (N, 3) float64 array into an Open3D PointCloud."""
    pcd = o3d.geometry.PointCloud()
    if len(points) > 0:
        pcd.points = o3d.utility.Vector3dVector(np.ascontiguousarray(points, dtype=np.float64))
    return pcd


def voxel_downsample_points(points: np.ndarray, voxel_size: float) -> np.ndarray:
    """Downsample points with a fixed physical voxel size (scale = 1)."""
    if not np.isfinite(voxel_size) or voxel_size <= 0.0:
        raise ValueError(f"voxel_size must be positive and finite, got {voxel_size}")
    if len(points) == 0:
        return np.empty((0, 3), dtype=np.float64)
    pcd = to_open3d_cloud(points)
    down = pcd.voxel_down_sample(float(voxel_size))
    return np.ascontiguousarray(np.asarray(down.points, dtype=np.float64))


def estimate_spacing_stats(
    points: np.ndarray,
    *,
    sample_size: int = 20000,
    seed: int = 42,
) -> dict[str, float | int]:
    """Estimate mean/median positive nearest-neighbor spacing in metres."""
    pts = to_finite_points(points)
    if len(pts) < 2:
        raise ValueError("at least 2 finite points are required to estimate spacing")
    n_probe = min(int(sample_size), len(pts))
    rng = np.random.default_rng(seed)
    probe_idx = rng.choice(len(pts), size=n_probe, replace=False) if n_probe < len(pts) else np.arange(len(pts))
    tree = cKDTree(pts)
    dists, _ = tree.query(pts[probe_idx], k=2, workers=-1)
    nn = dists[:, 1]
    pos = nn[nn > 0.0]
    if len(pos) == 0:
        raise ValueError("all probed nearest-neighbor distances are zero")
    return {
        "point_count": int(len(pts)),
        "probe_count": int(n_probe),
        "positive_probe_count": int(len(pos)),
        "mean_m": float(np.mean(pos)),
        "median_m": float(np.median(pos)),
        "p10_m": float(np.percentile(pos, 10)),
        "p90_m": float(np.percentile(pos, 90)),
    }


def crop_global_window(
    local_transformed: np.ndarray,
    global_points: np.ndarray,
    margin: float,
) -> np.ndarray:
    """Crop global points within the transformed local AABB expanded by margin."""
    if not np.isfinite(margin) or margin < 0.0:
        raise ValueError(f"margin must be non-negative and finite, got {margin}")
    if len(local_transformed) == 0 or len(global_points) == 0:
        return np.empty((0, 3), dtype=np.float64)
    lo = local_transformed.min(axis=0) - margin
    hi = local_transformed.max(axis=0) + margin
    mask = np.all((global_points >= lo) & (global_points <= hi), axis=1)
    return np.ascontiguousarray(global_points[mask], dtype=np.float64)


def compute_cloud_differential_entropy(
    points: np.ndarray,
    radius: float,
    *,
    min_neighbors: int = 10,
    reg_eps: float = 1e-9,
    max_query_points: int | None = None,
    seed: int = 42,
    return_per_point: bool = False,
) -> dict[str, Any]:
    """Compute mean local Gaussian differential entropy over a point cloud.

    For each query point p_i, searches all neighbors within physical radius `radius`
    (inclusive of p_i itself). Points with fewer than `min_neighbors` neighbors are
    excluded. On the remaining valid neighborhoods, computes the unbiased (ddof=1)
    3x3 sample covariance Sigma_i, adds `reg_eps * I_3` for numerical stability on
    planar/degenerate neighborhoods, and evaluates:

        h_i = 0.5 * ln((2 * pi * e)^3 * det(Sigma_i + reg_eps * I_3))
            = 0.5 * (3 * ln(2 * pi * e) + logdet(Sigma_i + reg_eps * I_3))
    """
    if not np.isfinite(radius) or radius <= 0.0:
        raise ValueError(f"radius must be positive and finite, got {radius}")
    if min_neighbors < 4:
        raise ValueError(f"min_neighbors must be >= 4 for stable 3D covariance, got {min_neighbors}")
    if not np.isfinite(reg_eps) or reg_eps <= 0.0:
        raise ValueError(f"reg_eps must be positive and finite, got {reg_eps}")

    pts = to_finite_points(points)
    n_total = len(pts)
    if n_total < min_neighbors:
        out: dict[str, Any] = {
            "mean_entropy": float("nan"),
            "std_entropy": float("nan"),
            "point_count": int(n_total),
            "query_count": int(n_total),
            "valid_count": 0,
            "valid_ratio": 0.0,
            "neighbor_count_median": 0.0,
            "neighbor_count_mean": 0.0,
        }
        if return_per_point:
            out["entropies"] = np.empty((0,), dtype=np.float64)
        return out

    if max_query_points is not None and n_total > int(max_query_points):
        rng = np.random.default_rng(seed)
        query_indices = np.sort(rng.choice(n_total, size=int(max_query_points), replace=False))
        query_pts = pts[query_indices]
    else:
        query_pts = pts

    tree = cKDTree(pts)
    neighbors_list = tree.query_ball_point(query_pts, r=float(radius), workers=-1)
    counts = np.fromiter((len(nb) for nb in neighbors_list), dtype=np.int64, count=len(neighbors_list))
    valid_pos = np.flatnonzero(counts >= int(min_neighbors))

    if len(valid_pos) == 0:
        out = {
            "mean_entropy": float("nan"),
            "std_entropy": float("nan"),
            "point_count": int(n_total),
            "query_count": int(len(query_pts)),
            "valid_count": 0,
            "valid_ratio": 0.0,
            "neighbor_count_median": float(np.median(counts)) if len(counts) else 0.0,
            "neighbor_count_mean": float(np.mean(counts)) if len(counts) else 0.0,
        }
        if return_per_point:
            out["entropies"] = np.empty((0,), dtype=np.float64)
        return out

    covs = np.empty((len(valid_pos), 3, 3), dtype=np.float64)
    for out_i, q_idx in enumerate(valid_pos):
        nb_idx = neighbors_list[q_idx]
        nbrs = pts[nb_idx]
        centered = nbrs - nbrs.mean(axis=0)
        covs[out_i] = (centered.T @ centered) / float(len(nb_idx) - 1)

    covs[:, 0, 0] += reg_eps
    covs[:, 1, 1] += reg_eps
    covs[:, 2, 2] += reg_eps

    signs, logdets = np.linalg.slogdet(covs)
    if not np.all(signs > 0):
        raise RuntimeError("non-positive covariance determinant encountered despite regularization")

    entropies = 0.5 * (_THREE_LN_2PI_E + logdets)
    valid_counts = counts[valid_pos]
    out = {
        "mean_entropy": float(np.mean(entropies)),
        "std_entropy": float(np.std(entropies)),
        "point_count": int(n_total),
        "query_count": int(len(query_pts)),
        "valid_count": int(len(valid_pos)),
        "valid_ratio": float(len(valid_pos) / len(query_pts)),
        "neighbor_count_median": float(np.median(valid_counts)),
        "neighbor_count_mean": float(np.mean(valid_counts)),
    }
    if return_per_point:
        out["entropies"] = entropies
    return out


def compute_coral_score(
    local_pcd: o3d.geometry.PointCloud | np.ndarray,
    global_pcd: o3d.geometry.PointCloud | np.ndarray,
    T: np.ndarray,
    radius: float,
    voxel_size: float | None = None,
    *,
    equalize_density: bool = True,
    equalize_mode: str = "both",
    raw_pre_voxel_size: float | None = None,
    margin: float | None = None,
    min_neighbors: int = 10,
    reg_eps: float = 1e-9,
    max_query_points: int | None = None,
    seed: int = 42,
) -> dict[str, Any]:
    """Compute cross-source adapted (or raw ablation) CorAl quality score Q = H_joint - H_sep.

    Parameters
    ----------
    local_pcd : o3d.geometry.PointCloud | np.ndarray
        Local high-precision scan already in metres.
    global_pcd : o3d.geometry.PointCloud | np.ndarray
        Global coarse map in metres.
    T : np.ndarray
        4x4 rigid transform (local_m -> global_m), strictly scale = 1, det = +1.
    radius : float
        Physical neighborhood search radius in metres.
    voxel_size : float | None
        Voxel size in metres used for density equalization when `equalize_density=True`.
        If None, automatically estimated from the mean nearest-neighbor spacing of `global_win`.
    equalize_density : bool
        If True (default), perform cross-source density equalization.
        If False, run raw CorAl ablation without matching local density to `global_win`.
    equalize_mode : {"both", "local_only"}
        When `equalize_density=True`, "both" voxel-downsamples both transformed local and
        global window with `voxel_size` (recommended for 1:1 overlap density); "local_only"
        voxel-downsamples only the transformed local cloud.
    raw_pre_voxel_size : float | None
        Optional fine safety voxel (e.g., 0.001 m) applied only to `local_pcd` when
        `equalize_density=False` to prevent OOM on multi-million-point sub-mm scans while
        preserving strong cross-source density imbalance.
    margin : float | None
        AABB expansion margin in metres for cropping `global_win`. Defaults to `2.0 * radius`.
        Must satisfy `margin >= 2.0 * radius`.
    min_neighbors : int
        Minimum neighbors (including self) required within `radius` to include a point.
    reg_eps : float
        Diagonal covariance regularization `reg_eps * I_3` for numerical stability.
    max_query_points : int | None
        Optional deterministic query point cap per cloud (primarily for un-equalized raw ablation).
    seed : int
        Random seed for deterministic spacing probes / optional query subsampling.

    Returns
    -------
    dict[str, Any]
        Contains primary point-weighted quality score `Q = H_joint - H_sep`, equal-cloud
        diagnostic `Q_equal_cloud`, component entropies (`H_joint`, `H_sep`, `H_local`,
        `H_global`), valid ratios, point counts, effective voxel/margin, and status.
    """
    T_arr = np.asarray(T, dtype=np.float64)
    rigid = validate_rigid_transform(T_arr)
    if not rigid["valid"]:
        raise ValueError(f"T must be a valid rigid transform (scale=1, det=+1): {rigid['reasons']}")
    if not np.isfinite(radius) or radius <= 0.0:
        raise ValueError(f"radius must be positive and finite, got {radius}")
    if equalize_mode not in {"both", "local_only"}:
        raise ValueError(f"equalize_mode must be 'both' or 'local_only', got {equalize_mode!r}")

    eff_margin = float(2.0 * radius) if margin is None else float(margin)
    if eff_margin < 2.0 * radius - 1e-12:
        raise ValueError(f"margin ({eff_margin}) must be >= 2 * radius ({2.0 * radius})")

    local_pts = to_finite_points(local_pcd)
    global_pts = to_finite_points(global_pcd)
    if len(local_pts) == 0:
        raise ValueError("local_pcd contains no finite points")
    if len(global_pts) == 0:
        raise ValueError("global_pcd contains no finite points")

    local_transformed = apply_transform(local_pts, T_arr)
    global_win = crop_global_window(local_transformed, global_pts, margin=eff_margin)

    if len(global_win) < min_neighbors:
        return {
            "status": "insufficient_global_window_points",
            "Q": float("nan"),
            "Q_equal_cloud": float("nan"),
            "H_joint": float("nan"),
            "H_sep": float("nan"),
            "H_sep_equal_cloud": float("nan"),
            "H_local": float("nan"),
            "H_global": float("nan"),
            "valid_ratio_local": 0.0,
            "valid_ratio_global": 0.0,
            "valid_ratio_joint": 0.0,
            "radius_m": float(radius),
            "margin_m": eff_margin,
            "equalize_density": bool(equalize_density),
            "equalize_mode": equalize_mode if equalize_density else "none",
            "effective_voxel_size_m": float(voxel_size) if voxel_size is not None else None,
            "raw_pre_voxel_size_m": float(raw_pre_voxel_size) if raw_pre_voxel_size is not None else None,
            "local_eval_count": int(len(local_transformed)),
            "global_win_raw_count": int(len(global_win)),
            "global_eval_count": int(len(global_win)),
            "joint_eval_count": int(len(local_transformed) + len(global_win)),
            "density_ratio_local_to_global": float(len(local_transformed) / max(len(global_win), 1)),
            "cross_cloud_interaction_ratio": 0.0,
            "sep_aggregation_primary": "point_weighted_valid",
        }

    eff_voxel: float | None = None
    if equalize_density:
        if voxel_size is None:
            spacing = estimate_spacing_stats(global_win, seed=seed)
            eff_voxel = float(spacing["mean_m"])
        else:
            eff_voxel = float(voxel_size)
        local_eval = voxel_downsample_points(local_transformed, eff_voxel)
        global_eval = voxel_downsample_points(global_win, eff_voxel) if equalize_mode == "both" else global_win
    else:
        if raw_pre_voxel_size is not None:
            local_eval = voxel_downsample_points(local_transformed, float(raw_pre_voxel_size))
        else:
            local_eval = local_transformed
        global_eval = global_win

    res_local = compute_cloud_differential_entropy(
        local_eval,
        radius,
        min_neighbors=min_neighbors,
        reg_eps=reg_eps,
        max_query_points=max_query_points,
        seed=seed + 1,
    )
    res_global = compute_cloud_differential_entropy(
        global_eval,
        radius,
        min_neighbors=min_neighbors,
        reg_eps=reg_eps,
        max_query_points=max_query_points,
        seed=seed + 2,
    )
    joint_pts = np.vstack([local_eval, global_eval])
    joint_cap = (2 * int(max_query_points)) if max_query_points is not None else None
    res_joint = compute_cloud_differential_entropy(
        joint_pts,
        radius,
        min_neighbors=min_neighbors,
        reg_eps=reg_eps,
        max_query_points=joint_cap,
        seed=seed + 3,
    )

    # Diagnostic: fraction of local_eval points having >=1 global_eval neighbor within radius.
    # Explains why pure CorAl Q collapses toward 0 once displacement exceeds `radius`.
    cross_dists, _ = cKDTree(global_eval).query(local_eval, k=1, workers=-1)
    cross_interaction_ratio = float(np.mean(cross_dists <= float(radius))) if len(local_eval) else 0.0

    h_local = res_local["mean_entropy"]
    h_global = res_global["mean_entropy"]
    h_joint = res_joint["mean_entropy"]

    # Point-weighted separate entropy matching the mixture weights of A U B.
    # Uses estimated valid point count = N_cloud * valid_ratio (exact when max_query_points is None).
    w_local = res_local["point_count"] * res_local["valid_ratio"]
    w_global = res_global["point_count"] * res_global["valid_ratio"]

    if (
        np.isfinite(h_local)
        and np.isfinite(h_global)
        and np.isfinite(h_joint)
        and (w_local + w_global) > 0.0
    ):
        h_sep_weighted = float((w_local * h_local + w_global * h_global) / (w_local + w_global))
        h_sep_equal = float(0.5 * (h_local + h_global))
        q_weighted = float(h_joint - h_sep_weighted)
        q_equal = float(h_joint - h_sep_equal)
        status = "ok"
    else:
        h_sep_weighted = float("nan")
        h_sep_equal = float("nan")
        q_weighted = float("nan")
        q_equal = float("nan")
        status = "insufficient_valid_neighborhoods"

    return {
        "status": status,
        "Q": q_weighted,
        "Q_equal_cloud": q_equal,
        "H_joint": float(h_joint),
        "H_sep": h_sep_weighted,
        "H_sep_equal_cloud": h_sep_equal,
        "H_local": float(h_local),
        "H_global": float(h_global),
        "valid_ratio_local": float(res_local["valid_ratio"]),
        "valid_ratio_global": float(res_global["valid_ratio"]),
        "valid_ratio_joint": float(res_joint["valid_ratio"]),
        "valid_count_local": int(res_local["valid_count"]),
        "valid_count_global": int(res_global["valid_count"]),
        "valid_count_joint": int(res_joint["valid_count"]),
        "neighbor_median_local": float(res_local["neighbor_count_median"]),
        "neighbor_median_global": float(res_global["neighbor_count_median"]),
        "neighbor_median_joint": float(res_joint["neighbor_count_median"]),
        "radius_m": float(radius),
        "margin_m": eff_margin,
        "equalize_density": bool(equalize_density),
        "equalize_mode": equalize_mode if equalize_density else "none",
        "effective_voxel_size_m": eff_voxel,
        "raw_pre_voxel_size_m": float(raw_pre_voxel_size) if (not equalize_density and raw_pre_voxel_size is not None) else None,
        "local_eval_count": int(len(local_eval)),
        "global_win_raw_count": int(len(global_win)),
        "global_eval_count": int(len(global_eval)),
        "joint_eval_count": int(len(joint_pts)),
        "density_ratio_local_to_global": float(len(local_eval) / max(len(global_eval), 1)),
        "cross_cloud_interaction_ratio": cross_interaction_ratio,
        "sep_aggregation_primary": "point_weighted_valid",
    }


def compute_baseline_metrics(
    local_pcd: o3d.geometry.PointCloud | np.ndarray,
    global_pcd: o3d.geometry.PointCloud | np.ndarray,
    T: np.ndarray,
    *,
    fitness_threshold_m: float,
    window_margin_m: float,
    local_eval_voxel_m: float | None = None,
) -> dict[str, Any]:
    """Compute Raw NN RMSE (untruncated) and Open3D Fitness / Inlier RMSE.

    Evaluates transformed local points against the local cropped global window
    `global_win` (un-downsampled coarse map points within the expanded AABB).
    """
    T_arr = np.asarray(T, dtype=np.float64)
    rigid = validate_rigid_transform(T_arr)
    if not rigid["valid"]:
        raise ValueError(f"T must be a valid rigid transform: {rigid['reasons']}")
    if not np.isfinite(fitness_threshold_m) or fitness_threshold_m <= 0.0:
        raise ValueError(f"fitness_threshold_m must be positive, got {fitness_threshold_m}")

    local_pts = to_finite_points(local_pcd)
    global_pts = to_finite_points(global_pcd)
    local_t = apply_transform(local_pts, T_arr)
    if local_eval_voxel_m is not None:
        local_eval = voxel_downsample_points(local_t, float(local_eval_voxel_m))
    else:
        local_eval = local_t

    global_win = crop_global_window(local_eval, global_pts, margin=float(window_margin_m))
    if len(global_win) == 0 or len(local_eval) == 0:
        return {
            "status": "empty_window",
            "raw_rmse_m": float("nan"),
            "raw_median_dist_m": float("nan"),
            "raw_p90_dist_m": float("nan"),
            "o3d_fitness": 0.0,
            "o3d_inlier_rmse_m": float("nan"),
            "o3d_correspondence_count": 0,
            "fitness_threshold_m": float(fitness_threshold_m),
            "local_eval_count": int(len(local_eval)),
            "global_win_count": int(len(global_win)),
        }

    # Untruncated nearest-neighbor distances (local -> global_win)
    tree = cKDTree(global_win)
    dists, _ = tree.query(local_eval, k=1, workers=-1)
    raw_rmse = float(np.sqrt(np.mean(dists * dists)))

    # Open3D evaluate_registration on already-transformed local_eval (init = I)
    ev = o3d.pipelines.registration.evaluate_registration(
        to_open3d_cloud(local_eval),
        to_open3d_cloud(global_win),
        float(fitness_threshold_m),
        np.eye(4, dtype=np.float64),
    )
    corr_count = int(len(ev.correspondence_set))
    return {
        "status": "ok",
        "raw_rmse_m": raw_rmse,
        "raw_median_dist_m": float(np.median(dists)),
        "raw_p90_dist_m": float(np.percentile(dists, 90)),
        "o3d_fitness": float(ev.fitness),
        "o3d_inlier_rmse_m": float(ev.inlier_rmse) if corr_count > 0 else float("nan"),
        "o3d_correspondence_count": corr_count,
        "fitness_threshold_m": float(fitness_threshold_m),
        "local_eval_count": int(len(local_eval)),
        "global_win_count": int(len(global_win)),
    }


def estimate_local_surface_frame(points: np.ndarray) -> dict[str, Any]:
    """Estimate deterministic right-handed PCA frame (origin, u, v, n).

    `u` and `v` span the dominant tangent plane (largest and second-largest
    variance axes); `n` is the surface normal (smallest variance axis).
    """
    pts = to_finite_points(points)
    if len(pts) < 4:
        raise ValueError("at least 4 finite points are required to estimate a surface frame")
    origin = pts.mean(axis=0)
    centered = pts - origin
    cov = (centered.T @ centered) / float(len(pts))
    evals, evecs = np.linalg.eigh(cov)
    order = np.argsort(evals)[::-1]
    evals = evals[order]
    basis = evecs[:, order].copy()
    for col in (0, 1):
        pivot = int(np.argmax(np.abs(basis[:, col])))
        if basis[pivot, col] < 0.0:
            basis[:, col] *= -1.0
    basis[:, 2] = np.cross(basis[:, 0], basis[:, 1])
    basis[:, 2] /= np.linalg.norm(basis[:, 2])
    return {
        "origin": origin,
        "u": basis[:, 0],
        "v": basis[:, 1],
        "n": basis[:, 2],
        "basis": basis,
        "eigenvalues": evals,
        "planarity_ratio_ev3_over_ev1": float(evals[2] / max(evals[0], 1e-18)),
        "normal_std_m": float(math.sqrt(max(float(evals[2]), 0.0))),
    }


def rodrigues_rotation(axis: np.ndarray, angle_deg: float) -> np.ndarray:
    """Return a 3x3 right-handed rotation matrix about unit `axis` by `angle_deg`."""
    ax = np.asarray(axis, dtype=np.float64)
    norm = float(np.linalg.norm(ax))
    if norm <= 1e-12:
        raise ValueError("rotation axis must be non-zero")
    ax = ax / norm
    theta = math.radians(float(angle_deg))
    c = math.cos(theta)
    s = math.sin(theta)
    k = np.array(
        [
            [0.0, -ax[2], ax[1]],
            [ax[2], 0.0, -ax[0]],
            [-ax[1], ax[0], 0.0],
        ],
        dtype=np.float64,
    )
    return np.eye(3, dtype=np.float64) + s * k + (1.0 - c) * (k @ k)


def apply_target_frame_perturbation(
    T_ref: np.ndarray,
    center_target: np.ndarray,
    *,
    translation_vec_m: np.ndarray | None = None,
    rotation_axis: np.ndarray | None = None,
    rotation_deg: float = 0.0,
) -> np.ndarray:
    """Apply a rigid perturbation in the target frame around `center_target`.

    For a point p_s in the source cloud, the perturbed target position is:
        p_t' = center + R_pert @ (T_ref(p_s) - center) + t_pert
    so pure rotation about `center_target` introduces zero lever-arm translation.
    """
    T0 = np.asarray(T_ref, dtype=np.float64)
    if not validate_rigid_transform(T0)["valid"]:
        raise ValueError("T_ref must be a valid rigid transform")
    c = np.asarray(center_target, dtype=np.float64).reshape(3)
    R_p = np.eye(3, dtype=np.float64)
    if rotation_axis is not None and abs(float(rotation_deg)) > 0.0:
        R_p = rodrigues_rotation(rotation_axis, float(rotation_deg))
    t_p = np.zeros(3, dtype=np.float64) if translation_vec_m is None else np.asarray(translation_vec_m, dtype=np.float64).reshape(3)

    T_delta = np.eye(4, dtype=np.float64)
    T_delta[:3, :3] = R_p
    T_delta[:3, 3] = c - R_p @ c + t_p
    T_out = T_delta @ T0
    # Re-project R onto SO(3) via SVD to eliminate floating-point drift
    u_svd, _, vt_svd = np.linalg.svd(T_out[:3, :3])
    R_clean = u_svd @ vt_svd
    if np.linalg.det(R_clean) < 0.0:
        u_svd[:, -1] *= -1.0
        R_clean = u_svd @ vt_svd
    T_out[:3, :3] = R_clean
    T_out[3, :] = [0.0, 0.0, 0.0, 1.0]
    return T_out


def sample_random_jitter_pose(
    T_ref: np.ndarray,
    center_target: np.ndarray,
    *,
    max_translation_m: float,
    max_rotation_deg: float,
    rng: np.random.Generator,
) -> tuple[np.ndarray, float, float]:
    """Generate a random rigid jitter pose within spherical/angular bounds."""
    # Random unit direction and uniform radius in [0, max_translation_m]
    t_dir = rng.normal(size=3)
    t_dir /= max(float(np.linalg.norm(t_dir)), 1e-12)
    t_mag = float(rng.uniform(0.0, max_translation_m))
    r_axis = rng.normal(size=3)
    r_axis /= max(float(np.linalg.norm(r_axis)), 1e-12)
    r_mag = float(rng.uniform(0.0, max_rotation_deg))
    T_jitter = apply_target_frame_perturbation(
        T_ref,
        center_target,
        translation_vec_m=t_dir * t_mag,
        rotation_axis=r_axis,
        rotation_deg=r_mag,
    )
    return T_jitter, t_mag, r_mag


def compute_roc_auc(
    labels: np.ndarray | list[int],
    scores: np.ndarray | list[float],
    *,
    higher_is_positive: bool = True,
) -> dict[str, Any]:
    """Compute exact ROC-AUC and ROC curve coordinates in pure NumPy.

    Convention: `labels == 1` is the positive class (e.g. misaligned) and
    `labels == 0` is the negative class (e.g. aligned). NaN/Inf scores are
    excluded and reported in `dropped_nonfinite_count`.
    """
    y = np.asarray(labels, dtype=np.int64)
    s = np.asarray(scores, dtype=np.float64)
    if y.shape != s.shape or y.ndim != 1:
        raise ValueError("labels and scores must be 1-D arrays of equal length")
    valid = np.isfinite(s)
    dropped = int(np.count_nonzero(~valid))
    y = y[valid]
    s = s[valid]
    if not higher_is_positive:
        s = -s

    n_pos = int(np.count_nonzero(y == 1))
    n_neg = int(np.count_nonzero(y == 0))
    if n_pos == 0 or n_neg == 0:
        return {
            "auc": float("nan"),
            "n_pos": n_pos,
            "n_neg": n_neg,
            "dropped_nonfinite_count": dropped,
            "fpr": [],
            "tpr": [],
        }

    # Sort descending by score; group ties to compute exact trapezoidal ROC curve.
    order = np.argsort(-s, kind="mergesort")
    s_sorted = s[order]
    y_sorted = y[order]

    # Indices where score changes
    distinct_idx = np.flatnonzero(np.diff(s_sorted) != 0.0)
    threshold_idx = np.concatenate([distinct_idx, np.array([len(s_sorted) - 1], dtype=np.int64)])

    tps = np.cumsum(y_sorted == 1)[threshold_idx].astype(np.float64)
    fps = np.cumsum(y_sorted == 0)[threshold_idx].astype(np.float64)

    tpr = np.concatenate([[0.0], tps / float(n_pos)])
    fpr = np.concatenate([[0.0], fps / float(n_neg)])
    auc = float(np.trapezoid(tpr, fpr))
    return {
        "auc": auc,
        "n_pos": n_pos,
        "n_neg": n_neg,
        "dropped_nonfinite_count": dropped,
        "fpr": fpr.tolist(),
        "tpr": tpr.tolist(),
    }
