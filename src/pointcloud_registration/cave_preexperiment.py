"""Stage-1 unit conversion, quantiles, and deterministic voxel representatives."""

from __future__ import annotations

import numpy as np


def metric_points(points, unit):
    if unit not in ("mm", "m"):
        raise ValueError("explicit mm/m unit required")
    return np.asarray(points, dtype=np.float64) * (0.001 if unit == "mm" else 1.0)


def quantiles(values):
    if not len(values):
        return None
    return dict(
        zip(
            ("min", "p01", "p05", "p25", "p50", "p75", "p95", "p99", "max"),
            np.quantile(values, [0, 0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 0.99, 1]).astype(float).tolist(),
        )
    )


def representative_rows(points_m, voxel_m):
    """First input row in each native-origin voxel; no averaged or added points."""
    if not np.isfinite(voxel_m) or voxel_m <= 0 or not np.isfinite(points_m).all():
        raise ValueError("finite points and a positive voxel required")
    _, first = np.unique(np.floor(points_m / voxel_m).astype(np.int64), axis=0, return_index=True)
    return np.sort(first)
