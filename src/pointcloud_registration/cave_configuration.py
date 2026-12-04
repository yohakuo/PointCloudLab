"""Prepare reviewable worksets, bounded normals/covariances, and metric definitions.

No registration solver or feature extractor is called by this module.
"""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from .cave_preexperiment import representative_rows
from .transforms import apply_transform, validate_rigid_transform


def validate_recipe(cfg):
    if cfg.get("schema") != "pointcloudlab.cave_preexperiment_recipe.v1":
        raise ValueError("unknown configuration recipe")
    if cfg.get("parameters_frozen") is not False or cfg.get("T_fine_to_coarse_m") is not None:
        raise ValueError("proposal must remain unfrozen with unknown real transform")
    p, g, r, e = [cfg[k] for k in ("preprocessing", "gicp", "ransac", "evaluation")]
    for value in (p["voxel_m"], p["normal_radius_m"], p["feature_radius_m"], g["max_correspondence_distance_m"], r["max_correspondence_distance_m"], *e["gates_m"]):
        if not np.isfinite(value) or value <= 0:
            raise ValueError("distances must be positive and finite")
    for key in ("normal_max_nn_including_self", "feature_max_nn_including_self", "minimum_neighbors_including_self"):
        if type(p[key]) is not int or p[key] < 3:
            raise ValueError("invalid neighbor count")
    if not 0 < g["covariance_epsilon_dimensionless"] <= 1:
        raise ValueError("invalid covariance ratio")
    if p["voxel_origin_m"] != [0, 0, 0] or p["representative"] != "first_original_row_per_native_origin_voxel":
        raise ValueError("original-origin first-point voxel contract required")
    if p["normal_orientation"] != "positive_dot_with_bound_independent_display_n; canonical_component_tie_break":
        raise ValueError("unknown normal sign convention")
    if g["covariance_model"] != "I + (epsilon - 1) * n * n_transpose" or not g["precomputed_covariances_required"]:
        raise ValueError("explicit sign-invariant covariance required")
    if g["covariance_neighborhood"] != "same_bounded_neighbors_as_normal_estimation":
        raise ValueError("covariance neighbor dependency must be explicit")
    bound = 2 * p["feature_radius_m"] + p["normal_radius_m"]
    if not np.isclose(cfg["feature_dependency"]["local_support_bound_m"], bound, atol=1e-12):
        raise ValueError("FPFH dependency requires two feature hops plus normal support")
    if not g["init_required"] or g["default_identity_init_allowed"] or r["with_scaling"] or r["manual_points_or_transform_read"]:
        raise ValueError("invalid transform/automatic-route contract")
    if e["independent_holdout"] is not None or e["absolute_accuracy_reference"] is not None:
        raise ValueError("this proposal has no independent check or accuracy reference")
    if cfg["execution"]["threads"] != 1 or cfg["execution"]["automatic_stage_chaining"]:
        raise ValueError("single-thread non-chaining contract required")
    if not 0 < cfg["execution"]["timeout_seconds_per_critical_task"] <= 1800:
        raise ValueError("invalid task time limit")
    if r["seeds"] != [42, 43, 44]:
        raise ValueError("the three pre-registered seeds must remain unchanged")


def distinct_original_rows(points_m, original_rows):
    points_m = np.asarray(points_m, float)
    original_rows = np.asarray(original_rows, np.int64)
    if points_m.shape != (len(original_rows), 3) or np.any(np.diff(original_rows) <= 0):
        raise ValueError("ascending distinct original indices and matching points required")
    finite = np.isfinite(points_m).all(axis=1)
    finite_positions = np.flatnonzero(finite)
    _, first = np.unique(points_m[finite], axis=0, return_index=True)
    keep = finite_positions[np.sort(first)]
    duplicate = np.setdiff1d(finite_positions, keep, assume_unique=True)
    return keep, {"nonfinite_original_rows": original_rows[~finite], "duplicate_extra_original_rows": original_rows[duplicate]}


def shape_covariances(normals, epsilon):
    normals = np.asarray(normals, float)
    if normals.ndim != 2 or normals.shape[1] != 3 or not np.isfinite(normals).all():
        raise ValueError("finite Nx3 normals required")
    if not np.allclose(np.linalg.norm(normals, axis=1), 1., atol=1e-10) or not 0 < epsilon <= 1:
        raise ValueError("unit normals and positive covariance ratio required")
    return np.eye(3)[None] + (epsilon - 1.) * np.einsum("ni,nj->nij", normals, normals)


def bounded_preprocessing(points_m, original_rows, anchor, cfg):
    """Recompute PCA normals from algorithm XYZ only; input PLY normals unused."""
    p = cfg["preprocessing"]
    keep, excluded = distinct_original_rows(points_m, original_rows)
    unique_points, unique_rows = points_m[keep], original_rows[keep]
    representative = representative_rows(unique_points, p["voxel_m"])
    q, rows = unique_points[representative], unique_rows[representative]
    if len(q) < 4:
        raise ValueError("too few representatives")
    anchor = np.asarray(anchor, float)
    if anchor.shape != (3,) or not np.isfinite(anchor).all() or np.linalg.norm(anchor) <= 0:
        raise ValueError("valid independent normal anchor required")
    anchor /= np.linalg.norm(anchor)
    tree = cKDTree(q)
    normals = np.empty_like(q); eigenvalues = np.empty((len(q), 3)); neighbor_counts = []
    neighbor_ids, offsets = [], [0]
    for i, point in enumerate(q):
        indices = np.asarray(tree.query_ball_point(point, p["normal_radius_m"], workers=1), dtype=np.int64)
        distances2 = np.sum((q[indices] - point) ** 2, axis=1)
        inside = distances2 < p["normal_radius_m"] ** 2
        indices, distances2 = indices[inside], distances2[inside]
        indices = indices[np.lexsort((rows[indices], distances2))][:p["normal_max_nn_including_self"]]
        neighbor_counts.append(len(indices))
        if len(indices) < p["minimum_neighbors_including_self"]:
            raise ValueError(f"normal support insufficient at original row {rows[i]}")
        centered = q[indices] - q[indices].mean(axis=0)
        values, vectors = np.linalg.eigh(centered.T @ centered / len(indices))
        if values[-1] <= 0 or values[1] / values[-1] <= p["minimum_second_to_largest_eigenvalue_ratio"]:
            raise ValueError(f"numerically collinear normal support at original row {rows[i]}")
        normal = vectors[:, 0]
        sign = normal @ anchor
        if sign < -1e-12 or (abs(sign) <= 1e-12 and normal[np.argmax(np.abs(normal))] < 0):
            normal = -normal
        normals[i] = normal; eigenvalues[i] = values
        neighbor_ids.extend(indices.tolist()); offsets.append(len(neighbor_ids))
    covariance = shape_covariances(normals, cfg["gicp"]["covariance_epsilon_dimensionless"])
    feature_counts = tree.query_ball_point(q, p["feature_radius_m"], workers=1, return_length=True)
    return {"solver_points_m": q, "solver_original_rows": rows, "normal_vectors": normals,
        "shape_covariances": covariance, "normal_covariance_neighbor_counts_including_self": np.asarray(neighbor_counts),
        "normal_covariance_neighbor_solver_indices": np.asarray(neighbor_ids, np.int64),
        "normal_covariance_neighbor_offsets": np.asarray(offsets, np.int64), "local_PCA_eigenvalues_m2": eigenvalues,
        "normal_anchor_native_m_frame": anchor, "feature_radius_counts_including_self": feature_counts,
        "feature_capped_counts_including_self": np.minimum(feature_counts, p["feature_max_nn_including_self"]),
        "secondary_evaluation_original_rows": unique_rows, **excluded}


def fixed_fit_metrics(fine_m, coarse_m, transform, gates):
    """Future metric implementation, tested synthetically; no real transform here."""
    if transform is None:
        raise ValueError("unknown transform must not default to identity")
    if not validate_rigid_transform(transform)["valid"]:
        raise ValueError("finite rigid metric INSPIRE -> FAST transform required")
    if not len(fine_m) or not len(coarse_m) or not np.isfinite(fine_m).all() or not np.isfinite(coarse_m).all():
        raise ValueError("nonempty finite evaluation pointsets required")
    if any(not np.isfinite(g) or g <= 0 for g in gates):
        raise ValueError("positive finite gates required")
    transformed = apply_transform(fine_m, transform)
    result = {}
    probabilities = [0, .01, .05, .25, .5, .75, .95, .99, 1.]
    names = ["min", "p01", "p05", "p25", "p50", "p75", "p95", "p99", "max"]
    for name, source, target in (("fine_to_coarse", transformed, coarse_m), ("coarse_to_fine", coarse_m, transformed)):
        distances = cKDTree(target).query(source, workers=1)[0]
        metrics = {"source_denominator": len(source), "target_count": len(target),
            "untruncated_nearest_quantiles_m": dict(zip(names, np.quantile(distances, probabilities).tolist())), "gates": []}
        for gate in gates:
            inside = distances <= gate
            metrics["gates"].append({"threshold_m": gate, "inlier_count": int(np.count_nonzero(inside)),
                "inlier_fraction": float(np.mean(inside)),
                "inlier_rmse_m": float(np.sqrt(np.mean(distances[inside] ** 2))) if np.any(inside) else None})
        result[name] = metrics
    return result
