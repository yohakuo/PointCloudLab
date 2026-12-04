"""Position comparison for a raw metric fine cloud and its manual initial pose."""

from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


def _sample(points, limit, seed):
    if len(points) <= limit:
        return points
    return points[np.random.default_rng(seed).choice(len(points), limit, replace=False)]


def _bounds(arrays, axes, fraction):
    lo = np.min([a[:, axes].min(axis=0) for a in arrays], axis=0)
    hi = np.max([a[:, axes].max(axis=0) for a in arrays], axis=0)
    pad = np.maximum((hi - lo) * fraction, 0.015)
    return lo - pad, hi + pad


def plot_initial_pose_comparison(path, coarse_xyz_m, fine_xyz_m, initial_transform,
                                 *, fine_display_limit=50000, coarse_display_limit=50000):
    """Show raw and initial-pose positions with identical overview scales and a local detail."""
    coarse = np.asarray(coarse_xyz_m, dtype=float)
    fine = np.asarray(fine_xyz_m, dtype=float)
    transform = np.asarray(initial_transform, dtype=float)
    if coarse.ndim != 2 or fine.ndim != 2 or coarse.shape[1] != 3 or fine.shape[1] != 3:
        raise ValueError("both clouds must contain XYZ coordinates")
    if transform.shape != (4, 4):
        raise ValueError("4x4 initial transform required")
    moved = fine @ transform[:3, :3].T + transform[:3, 3]
    fine_show = _sample(fine, fine_display_limit, 40)
    moved_show = fine_show @ transform[:3, :3].T + transform[:3, 3]
    coarse_show = _sample(coarse, coarse_display_limit, 41)
    views = ((0, 1, "X", "Y"), (0, 2, "X", "Z"), (1, 2, "Y", "Z"))
    fig, axs = plt.subplots(3, 3, figsize=(19, 13), layout="constrained",
                            gridspec_kw={"width_ratios": [1, 1, 1.45]})
    detail_counts = {}
    for row, (i, j, xname, yname) in enumerate(views):
        axes = [i, j]
        overview_lo, overview_hi = _bounds((coarse, fine, moved), axes, .06)
        detail_lo, detail_hi = _bounds((moved,), axes, .15)
        in_detail = np.all((coarse[:, axes] >= detail_lo) & (coarse[:, axes] <= detail_hi), axis=1)
        coarse_detail = _sample(coarse[in_detail], coarse_display_limit, 42 + row)
        detail_counts[xname + yname] = {"full_map_points_in_view": int(in_detail.sum()),
                                        "displayed_map_points": len(coarse_detail)}
        for col, fine_points in enumerate((fine_show, moved_show, moved_show)):
            ax = axs[row, col]
            map_points = coarse_detail if col == 2 else coarse_show
            ax.scatter(map_points[:, i], map_points[:, j], s=.8, c="#d6591c",
                       alpha=.28, linewidths=0, rasterized=True, label="FAST full map")
            ax.scatter(fine_points[:, i], fine_points[:, j], s=.5, c="#087d95",
                       alpha=.43, linewidths=0, rasterized=True, label="INSPIRE full scan")
            # Overview boxes use all original points, rather than the display samples.
            if col != 2:
                for cloud, color in ((coarse, "#bd4b17"), (fine if col == 0 else moved, "#086c83")):
                    low, high = cloud[:, axes].min(axis=0), cloud[:, axes].max(axis=0)
                    ax.add_patch(Rectangle(low, *(high - low), fill=False, ec=color, lw=1.2))
            lo, hi = (detail_lo, detail_hi) if col == 2 else (overview_lo, overview_hi)
            ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1])
            ax.set_aspect("equal", adjustable="box")
            ax.set(xlabel=f"{xname} (m)", ylabel=f"{yname} (m)")
            ax.grid(alpha=.15)
            if row == 0:
                ax.set_title(("Before: native metric coordinates",
                              "After initial transform: same overview scale",
                              "After initial transform: local detail")[col])
                ax.legend(loc="upper right", fontsize=7, markerscale=3)
    fig.suptitle("FAST full map and INSPIRE full scan | manual initial pose comparison\n"
                 "Before: INSPIRE mm converted to m; its native axes are not aligned to FAST. "
                 "After: rigid INSPIRE -> FAST initial transform. Dots are display samples; boxes use all points.")
    path = Path(path)
    fig.savefig(path, dpi=165)
    plt.close(fig)
    return {"path": str(path), "coarse_points": len(coarse), "fine_points": len(fine),
            "coarse_scope": "complete original FAST map", "coarse_overview_display_points": len(coarse_show),
            "coarse_detail_counts": detail_counts, "fine_display_points": len(fine_show),
            "panels": "XY, XZ, YZ; before raw metric, after initial same scale, after initial local detail",
            "before_coordinate_relation": "independent native axes; INSPIRE mm converted to m only",
            "after_coordinate_frame": "FAST map metric axes", "pose_adopted": False}
