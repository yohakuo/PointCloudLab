"""Original-map prism selection, archiving, and verification. A display frame does not establish correspondence."""

from __future__ import annotations

from datetime import datetime
import json
from pathlib import Path
import shutil
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree

from . import cave_workflow_common as common
from .cave_pcd_export import read_binary_pcd, write_binary_pcd_subset


def local_mm(xyz, frame):
    origin = np.asarray(frame["origin_m"], float)
    basis = np.asarray(frame["basis_columns_uvn"], float)
    if (
        origin.shape != (3,)
        or basis.shape != (3, 3)
        or not np.isfinite(origin).all()
        or not np.allclose(basis.T @ basis, np.eye(3), atol=1e-10)
        or np.linalg.det(basis) < 0
    ):
        raise ValueError("finite right-handed orthonormal display frame required")
    return (np.asarray(xyz, float) - origin) @ basis * 1000


def prism_rows(xyz, frame, uv_min_mm, uv_max_mm, depth_limits_mm):
    low = np.asarray([*uv_min_mm, depth_limits_mm[0]], float)
    high = np.asarray([*uv_max_mm, depth_limits_mm[1]], float)
    if (
        low.shape != (3,)
        or high.shape != (3,)
        or not np.isfinite(low).all()
        or not np.isfinite(high).all()
        or np.any(low >= high)
    ):
        raise ValueError("finite increasing prism bounds required")
    q = local_mm(xyz, frame)
    return np.flatnonzero(np.isfinite(q).all(1) & np.all((q >= low) & (q <= high), axis=1))


def validate_selection(selection, packet, packet_sha):
    if (
        selection.get("schema") != "pointcloudlab.cave_relocation_selection.v1"
        or selection.get("packet_id") != packet["packet_id"]
        or selection.get("packet_sha256") != packet_sha
        or selection.get("source_map_sha256") != packet["source_map"]["sha256"]
    ):
        raise ValueError("selection/source/packet binding mismatch")
    band = selection.get("display_band", "wall")
    bands = packet.get("display_bands", {"wall": {"depth_limits_mm": packet["depth_limits_mm"]}})
    if (
        band not in bands
        or selection.get("frame") != packet["frame"]
        or selection.get("depth_limits_mm") != bands[band]["depth_limits_mm"]
    ):
        raise ValueError("display frame or displayed depth slab mismatch")
    if selection.get("T_fine_to_coarse_m") is not None or selection.get("confirmed_correspondence") is not False:
        raise ValueError("crop request cannot adopt a pose or confirm correspondence")
    lo = np.asarray(selection["uv_min_mm"], float)
    hi = np.asarray(selection["uv_max_mm"], float)
    domain = np.asarray(packet["image_extent_uv_mm"], float)
    if (
        lo.shape != (2,)
        or hi.shape != (2,)
        or not np.isfinite(lo).all()
        or not np.isfinite(hi).all()
        or np.any(lo >= hi)
        or lo[0] < domain[0]
        or hi[0] > domain[1]
        or lo[1] < domain[2]
        or hi[1] > domain[3]
    ):
        raise ValueError("selection outside displayed map or empty")
    return lo, hi


def profile_candidate(xyz, frame):
    valid = np.isfinite(xyz).all(axis=1)
    q = xyz[valid]
    if not len(q):
        raise ValueError("user prism contains no finite original map points")
    sample = np.sort(np.random.default_rng(20261026).choice(len(q), min(len(q), 50000), replace=False))
    distances = cKDTree(q).query(q[sample], k=2, workers=1)[0][:, 1]
    n_sample = np.sort(np.random.default_rng(20261027).choice(len(q), min(len(q), 2000), replace=False))
    tree = cKDTree(q)
    support = {}
    for radius_mm in (9, 18, 45):
        counts = tree.query_ball_point(q[n_sample], radius_mm / 1000, return_length=True, workers=1) - 1
        support[str(radius_mm)] = {
            "query_count": len(n_sample),
            "neighbors_excluding_self_p05_p50_p95": np.quantile(counts, [0.05, 0.5, 0.95]).tolist(),
            "fraction_with_at_least_3_neighbors": float(np.mean(counts >= 3)),
        }
    local = local_mm(q, frame)
    return {
        "total_points": len(xyz),
        "finite_points": int(valid.sum()),
        "nonfinite_points": int((~valid).sum()),
        "duplicate_extra_xyz_rows": int(len(q) - len(np.unique(q, axis=0))),
        "native_xyz_min_m": q.min(axis=0).tolist(),
        "native_xyz_max_m": q.max(axis=0).tolist(),
        "observed_uvn_min_mm": local.min(axis=0).tolist(),
        "observed_uvn_max_mm": local.max(axis=0).tolist(),
        "nearest_neighbor_spacing_m": {
            "query_count": len(sample),
            "reference_count": len(q),
            "query_seed": 20261026,
            "p05_p50_p95": np.quantile(distances, [0.05, 0.5, 0.95]).tolist(),
            "zero_fraction": float(np.mean(distances == 0)),
        },
        "local_support": {"query_seed": 20261027, "reference_count": len(q), "radii_mm": support},
    }


def plot_selection_review(out, packet_dir, packet, selection, selected_local, parent_xyz):
    extent = packet["image_extent_uv_mm"]
    lo, hi = np.array(selection["uv_min_mm"]), np.array(selection["uv_max_mm"])
    old_bounds = (packet.get("old_candidate_uv_min_mm"), packet.get("old_candidate_uv_max_mm"))
    side = selection.get("inspection", {}).get("side", "plus")
    mode = selection.get("inspection", {}).get("mode", "rgb")
    if side not in ("plus", "minus") or mode not in ("rgb", "depth"):
        raise ValueError("unknown displayed representative or mode")
    image_path = packet_dir / f"wall_{selection['display_band']}_{side}_{mode}.png"
    image = np.asarray(Image.open(image_path)) if image_path.exists() else None
    fig, axs = plt.subplots(1, 2, figsize=(17, 8), layout="constrained")
    for ax in axs:
        if image is not None:
            ax.imshow(image, origin="upper", extent=extent, interpolation="nearest")
        else:
            # Rebuild a neutral original-map context when historical preview PNGs are gone.
            shown = np.flatnonzero(np.isfinite(parent_xyz).all(axis=1))
            shown = shown[:: max(1, len(shown) // 200000)]
            uvn = local_mm(parent_xyz[shown], packet["frame"])
            limits = packet["display_bands"][selection["display_band"]]["depth_limits_mm"]
            band = (uvn[:, 2] >= limits[0]) & (uvn[:, 2] <= limits[1])
            ax.scatter(uvn[band, 0], uvn[band, 1], s=0.05, c="#586779", lw=0, rasterized=True)
            ax.set_xlim(extent[0], extent[1])
            ax.set_ylim(extent[2], extent[3])
        if all(bound is not None for bound in old_bounds):
            old_lo, old_hi = (np.asarray(bound) for bound in old_bounds)
            ax.add_patch(Rectangle(old_lo, *(old_hi - old_lo), fill=False, ec="#e33c52", lw=2, label="historical projected bounds"))
        ax.add_patch(Rectangle(lo, *(hi - lo), fill=False, ec="#00d5db", lw=2.5, label="user-selected 3D prism UV"))
        ax.set(xlabel="display u (mm)", ylabel="display v (mm)")
        ax.set_aspect("equal")
    axs[0].set_title("Full map projection: selected prism in cyan")
    allpts = np.vstack([lo, hi, *(old_bounds if all(bound is not None for bound in old_bounds) else ())])
    margin = max(70, float(np.max(np.ptp(allpts, axis=0))) * 0.22)
    axs[1].set_xlim(allpts[:, 0].min() - margin, allpts[:, 0].max() + margin)
    axs[1].set_ylim(allpts[:, 1].min() - margin, allpts[:, 1].max() + margin)
    axs[1].set_title("Detail: same original-map display frame")
    axs[1].legend(loc="lower right", fontsize=9)
    fig.suptitle("Rectangle is a user crop request, not a physical boundary or verified match")
    fig.savefig(out / "selection_map_review.png", dpi=145)
    plt.close(fig)
    # Three orthographic projections show all selected original points, without interpolation.
    fig, axs = plt.subplots(1, 3, figsize=(16, 6), layout="constrained")
    idx = np.sort(np.random.default_rng(20261028).choice(len(selected_local), min(len(selected_local), 90000), replace=False))
    for ax, (a, b) in zip(axs, ((0, 1), (0, 2), (1, 2))):
        ax.scatter(
            selected_local[idx, a],
            selected_local[idx, b],
            s=0.45,
            c=selected_local[idx, 2],
            cmap="coolwarm",
            vmin=-250,
            vmax=250,
            lw=0,
            rasterized=True,
        )
        ax.set(xlabel="uvn"[a] + " (mm)", ylabel="uvn"[b] + " (mm)")
        ax.set_aspect("equal")
        ax.grid(alpha=0.15)
    fig.suptitle(f"New native FAST records: {len(selected_local):,} total, {len(idx):,} displayed | display frame only")
    fig.savefig(out / "new_candidate_three_views.png", dpi=150)
    plt.close(fig)


def run_region_selection(selection_path: Path, packet_dir: Path, out: Path, entry: Path | str):
    started = time.perf_counter()
    packet_dir = Path(packet_dir).resolve()
    selection_path = Path(selection_path).resolve()
    out = Path(out).resolve()
    packet_path = packet_dir / "relocation_packet.json"
    packet = common.read_json(packet_path)
    selection = common.read_json(selection_path)
    packet_sha = common.sha256_file(packet_path)
    lo, hi = validate_selection(selection, packet, packet_sha)
    if selection.get("status") != "user_drawn_crop_request_awaiting_3d_crop_review":
        raise ValueError("selection JSON is not a pending user crop request")
    for spec in (packet["source_map"], packet["fine_input"]):
        source = Path(spec["path"])
        if source.stat().st_size != spec["size_bytes"] or common.sha256_file(source) != spec["sha256"]:
            raise ValueError("original input identity changed: " + str(source))
    shutil.copyfile(selection_path, out / "user_selection_original.json")
    raw_sha = common.sha256_file(selection_path)
    parent_path = Path(packet["source_map"]["path"])
    parent = read_binary_pcd(parent_path)
    xyz = np.column_stack([parent[k] for k in ("x", "y", "z")]).astype(float)
    depth = selection["depth_limits_mm"]
    rows = prism_rows(xyz, packet["frame"], lo, hi, depth)
    if not len(rows):
        raise ValueError("user prism contains no original map records")
    if len(rows) > 0.7 * len(parent):
        raise ValueError("selected more than 70% of complete map; inspect before exporting")
    np.save(out / "new_candidate_parent_raw_indices.npy", rows)
    write_binary_pcd_subset(parent_path, out / "new_candidate_unverified.pcd", rows)
    candidate = read_binary_pcd(out / "new_candidate_unverified.pcd")
    if candidate.tobytes() != parent[rows].tobytes():
        raise ValueError("native PCD records were changed")
    selected_local = local_mm(xyz[rows], packet["frame"])
    stats = profile_candidate(xyz[rows], packet["frame"])
    common.write_json(out / "candidate_profile.json", stats)
    plot_selection_review(out, packet_dir, packet, selection, selected_local, xyz)
    request = {
        "source": "explicit user selection JSON submitted in current chat",
        "selection_sha256": raw_sha,
        "selection_original_path": str(selection_path),
        "packet_path": str(packet_path),
        "packet_sha256": packet_sha,
        "source_map": packet["source_map"],
        "fine_input": packet["fine_input"],
        "new_candidate_file": "new_candidate_unverified.pcd",
        "new_candidate_original_rows_file": "new_candidate_parent_raw_indices.npy",
        "selection_uv_min_mm": lo.tolist(),
        "selection_uv_max_mm": hi.tolist(),
        "selection_n_limits_mm": depth,
        "coordinate_system": "original FAST xyz in metres; UVN only defines selected original-map prism",
        "correspondence_confirmed": False,
        "new_registration_performed": False,
        "T_fine_to_coarse_m": None,
        "old_configuration_reused": False,
        "user_confirmation_pending": True,
    }
    common.write_json(out / "candidate_manifest.json", request)
    status = common.git("status", "--porcelain=v1", "--untracked-files=all")
    (out / "git_status.txt").write_bytes(status)
    sources = [
        Path(entry),
        common.ROOT / "src/pointcloud_registration/cave_workflow_common.py",
        common.ROOT / "src/pointcloud_registration/cave_relocation.py",
        common.ROOT / "src/pointcloud_registration/cave_pcd_export.py",
    ]
    source_hashes = common.snapshot_sources(out, sources)
    common.write_json(
        out / "code_state.json",
        {
            "git_head": common.git("rev-parse", "HEAD").decode().strip(),
            "working_tree_clean": not bool(status.strip()),
            "source_sha256": source_hashes,
            "python": sys.version,
            "numpy": np.__version__,
        },
    )
    common.write_json(
        out / "attempt.json",
        {
            "at": datetime.now(common.TZ).isoformat(),
            "argv": [sys.executable, *sys.argv],
            "scope": "stage 1 user-directed original map ROI recrop and data diagnosis",
        },
    )
    for spec in (packet["source_map"], packet["fine_input"]):
        if common.sha256_file(Path(spec["path"])) != spec["sha256"]:
            raise ValueError("input changed during run")
    common.write_json(
        out / "completion.json",
        {
            "status": "new_candidate_exported_waiting_target_and_common_structure_review",
            "point_count": len(rows),
            "input_hashes_unchanged": True,
            "candidate_confirmed": False,
            "registration_rerun": False,
            "elapsed_seconds": time.perf_counter() - started,
        },
    )
    common.write_json(
        out / "artifact_manifest.json",
        {str(p.relative_to(out)): common.sha256_file(p) for p in out.rglob("*") if p.is_file()},
    )
    summary = {"output": str(out), "points": len(rows)}
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    return summary


def verify_region_selection(run: Path):
    run = Path(run)
    for name, digest in common.read_json(run / "artifact_manifest.json").items():
        if common.sha256_file(run / name) != digest:
            raise ValueError("run artifact changed: " + name)
    req = common.read_json(run / "candidate_manifest.json")
    selection = common.read_json(run / "user_selection_original.json")
    packet_path = common.bound_input(
        req["packet_path"],
        req["packet_sha256"],
        common.CURRENT_SELECTION_ARCHIVE / "relocation_packet.json",
    )
    packet = common.read_json(packet_path)
    if common.sha256_file(run / "user_selection_original.json") != req["selection_sha256"]:
        raise ValueError("user selection archive changed")
    if (
        selection["packet_sha256"] != req["packet_sha256"]
        or selection["source_map_sha256"] != packet["source_map"]["sha256"]
        or selection["frame"] != packet["frame"]
    ):
        raise ValueError("user selection not bound to original map/frame")
    if (
        selection["display_band"] not in packet["display_bands"]
        or selection["depth_limits_mm"] != packet["display_bands"][selection["display_band"]]["depth_limits_mm"]
    ):
        raise ValueError("display band changed")
    if selection["confirmed_correspondence"] is not False or selection["T_fine_to_coarse_m"] is not None:
        raise ValueError("selection incorrectly claims correspondence or pose")
    for key in ("source_map", "fine_input"):
        spec = packet[key]
        if common.sha256_file(Path(spec["path"])) != spec["sha256"]:
            raise ValueError("original input changed: " + key)
    parent = read_binary_pcd(Path(packet["source_map"]["path"]))
    xyz = np.stack([parent[k].astype(np.float64) for k in ("x", "y", "z")], axis=1)
    origin = np.array(packet["frame"]["origin_m"], dtype=np.float64)
    basis = np.array(packet["frame"]["basis_columns_uvn"], dtype=np.float64)
    uvn = (xyz - origin) @ basis * 1000
    lower = np.r_[selection["uv_min_mm"], selection["depth_limits_mm"][0]]
    upper = np.r_[selection["uv_max_mm"], selection["depth_limits_mm"][1]]
    expected = np.where(np.isfinite(uvn).all(1) & ((uvn >= lower) & (uvn <= upper)).all(1))[0]
    rows = np.load(run / "new_candidate_parent_raw_indices.npy")
    np.testing.assert_array_equal(rows, expected)
    candidate = read_binary_pcd(run / "new_candidate_unverified.pcd")
    if candidate.dtype != parent.dtype or candidate.tobytes() != parent[rows].tobytes():
        raise ValueError("candidate native records differ from original map")
    profile = common.read_json(run / "candidate_profile.json")
    if len(rows) != profile["total_points"] or len(rows) != profile["finite_points"]:
        raise ValueError("reported counts mismatch")
    if (
        req["T_fine_to_coarse_m"] is not None
        or req["correspondence_confirmed"] is not False
        or req["new_registration_performed"] is not False
    ):
        raise ValueError("new ROI archive cannot adopt a pose")
    return {
        "status": "passed_data_lineage_only_not_target_identity",
        "original_map_points": len(parent),
        "new_candidate_points": len(rows),
        "all_selected_records_original_and_fields_identical": True,
        "original_input_hashes_unchanged": True,
        "physical_target_confirmed": False,
        "common_structure_confirmed": False,
        "registration_rerun": False,
    }
