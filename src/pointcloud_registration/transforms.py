"""Rigid-transform validation, application, and pose difference helpers (INSPIRE -> FAST)."""

from __future__ import annotations

from typing import Any

import numpy as np


def validate_rigid_transform(matrix: np.ndarray, atol: float = 1e-6) -> dict[str, Any]:
    t = np.asarray(matrix, dtype=float)
    reasons: list[str] = []
    if t.shape != (4, 4):
        return {"valid": False, "reasons": ["matrix_shape_not_4x4"]}
    if not np.isfinite(t).all():
        reasons.append("matrix_contains_nan_or_inf")
    if not np.allclose(t[3], [0, 0, 0, 1], atol=atol):
        reasons.append("invalid_last_row")
    r = t[:3, :3]
    det = float(np.linalg.det(r)) if np.isfinite(r).all() else None
    orth_error = float(np.linalg.norm(r.T @ r - np.eye(3))) if np.isfinite(r).all() else None
    if det is None or abs(det - 1.0) > atol:
        reasons.append("rotation_determinant_not_one")
    if orth_error is None or orth_error > atol:
        reasons.append("rotation_not_orthonormal")
    if det is not None and det < 0:
        reasons.append("reflection")
    return {
        "valid": not reasons,
        "reasons": reasons,
        "determinant": det,
        "orthonormality_error_fro": orth_error,
        "last_row_valid": "invalid_last_row" not in reasons,
        "no_reflection": det is not None and det > 0,
        "no_scale": not reasons or "rotation_not_orthonormal" not in reasons,
    }


def apply_transform(points: np.ndarray, matrix: np.ndarray) -> np.ndarray:
    """Apply p_target = T_target_from_source @ p_source."""
    p = np.asarray(points, dtype=float)
    t = np.asarray(matrix, dtype=float)
    return p @ t[:3, :3].T + t[:3, 3]


def rotation_difference_deg(a: np.ndarray, b: np.ndarray) -> float:
    relative = np.asarray(a)[:3, :3].T @ np.asarray(b)[:3, :3]
    return float(np.degrees(np.arccos(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))))


def transform_difference(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    return rotation_difference_deg(a, b), float(np.linalg.norm(np.asarray(a)[:3, 3] - np.asarray(b)[:3, 3]))
