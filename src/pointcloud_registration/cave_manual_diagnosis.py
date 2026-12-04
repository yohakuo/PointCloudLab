"""Stage-2 proper-rigid manual initialization, GICP diagnosis, sections, and full-map overlay export."""

from __future__ import annotations

import json
from pathlib import Path
import shutil
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from . import cave_workflow_common as common
from .cave_configuration import fixed_fit_metrics
from .cave_manual_initialization import map_archived_pairs_to_catalog, rigid_initial, run_gicp
from .cave_pcd_export import convert_coarse, convert_fine, read_binary_pcd, read_binary_ply, write_pcd
from .cave_pose_comparison import plot_initial_pose_comparison
from .cave_relocation import local_mm
from .transforms import apply_transform, validate_rigid_transform


REASSIGN = [5, 2, 1, 4, 3, 0]  # C P1..P6 <- F P6,P3,P2,P5,P4,P1
LEVELS = (-45, 0, 45, 90)


def pair_errors(fine, coarse, matrix, perm):
    e = np.linalg.norm(apply_transform(fine[perm], matrix) - coarse, axis=1) * 1000
    return {"per_coarse_P1_to_P6_mm": e.tolist(), "rmse_mm": float(np.sqrt(np.mean(e * e))), "max_mm": float(e.max())}


def section(q, v):
    a = q[np.abs(q[:, 1] - v) <= 5]
    bins = []
    for u in range(-100, 151, 10):
        z = a[(a[:, 0] >= u) & (a[:, 0] < u + 10), 2]
        bins.append(
            {
                "u_mm": u + 5,
                "count": int(len(z)),
                "median_n_mm": float(np.median(z)) if len(z) >= 3 else None,
                "q25_n_mm": float(np.quantile(z, 0.25)) if len(z) >= 3 else None,
                "q75_n_mm": float(np.quantile(z, 0.75)) if len(z) >= 3 else None,
            }
        )
    return {"v_mm": v, "raw_count": int(len(a)), "bins": bins}


def signed_relief(q, v):
    a = q[np.abs(q[:, 1] - v) <= 15]
    groups = {}
    for name, lo, hi in (("left", -90, -60), ("center", 30, 60), ("right", 120, 150)):
        z = a[(a[:, 0] >= lo) & (a[:, 0] < hi), 2]
        groups[name] = {"count": int(len(z)), "median_n_mm": float(np.median(z)) if len(z) >= 3 else None}
    vals = [groups[k]["median_n_mm"] for k in ("left", "center", "right")]
    contrast = vals[1] - 0.5 * (vals[0] + vals[2]) if all(x is not None for x in vals) else None
    return {
        "v_mm": v,
        "bands_u_mm": {"left": [-90, -60], "center": [30, 60], "right": [120, 150]},
        "groups": groups,
        "center_minus_flank_average_mm": contrast,
        "warning": "Nearby 30-mm strips, not proven identical physical surfaces or independent validation",
    }


def plot_diagnosis(out, c, fine, poses, pair_c, pair_f, frame, work_dir):
    colors = {"reassigned_initial": "#087d95", "reassigned_gicp": "#5a47a1"}
    cq = local_mm(c, frame)
    fig, axs = plt.subplots(len(LEVELS), len(poses), figsize=(12, 13), layout="constrained")
    sec_data = {}
    for col, (name, t) in enumerate(poses.items()):
        fq = local_mm(apply_transform(fine, t), frame)
        sec_data[name] = {str(v): section(fq, v) for v in LEVELS}
        for row, v in enumerate(LEVELS):
            ax = axs[row, col]
            ca = cq[np.abs(cq[:, 1] - v) <= 5]
            fa = fq[np.abs(fq[:, 1] - v) <= 5]
            if len(fa) > 14000:
                fa = fa[np.random.default_rng(125 + row + col * 10).choice(len(fa), 14000, replace=False)]
            ax.scatter(ca[:, 0], ca[:, 2], s=5, c="#d6591c", alpha=0.7, linewidths=0, label="FAST raw")
            ax.scatter(fa[:, 0], fa[:, 2], s=0.5, c=colors[name], alpha=0.3, linewidths=0, rasterized=True, label="INSPIRE raw")
            ax.set(
                xlim=(-130, 210),
                ylim=(-100, 90),
                title=f"{name} | v={v:+d}±5 mm | {len(ca)} / {sec_data[name][str(v)]['raw_count']}",
                xlabel="FAST frame u (mm)",
                ylabel="FAST frame n (mm)",
            )
            ax.grid(alpha=0.15)
            if row == 0:
                ax.legend(fontsize=8)
        del fq
    fig.suptitle("Stage 2 reassigned pairs | same FAST frame; strips are nearby, not exact point correspondences")
    fig.savefig(out / "same_frame_sections.png", dpi=160)
    plt.close(fig)
    solver_c = np.load(work_dir / "coarse_prepared.npz")["solver_points_m"]
    solver_f = np.load(work_dir / "fine_prepared.npz")["solver_points_m"]
    c9 = local_mm(solver_c, frame)
    fig, axs = plt.subplots(3, len(poses), figsize=(12, 14), layout="constrained")
    for col, (name, t) in enumerate(poses.items()):
        f9 = local_mm(apply_transform(solver_f, t), frame)
        pc = local_mm(pair_c, frame)
        for row, (i, j) in enumerate(((0, 1), (0, 2), (1, 2))):
            ax = axs[row, col]
            ax.scatter(c9[:, i], c9[:, j], s=5, c="#d6591c", alpha=0.65, linewidths=0, label="FAST")
            ax.scatter(f9[:, i], f9[:, j], s=4, c=colors[name], alpha=0.6, linewidths=0, label="INSPIRE")
            for k in range(6):
                ax.annotate("P" + str(k + 1), (pc[k, i], pc[k, j]), fontsize=7)
            ax.set(xlabel=("u", "v", "n")[i] + " (mm)", ylabel=("u", "v", "n")[j] + " (mm)", title=name)
            ax.grid(alpha=0.2)
            ax.set_aspect("equal", adjustable="box")
            if row == 0:
                ax.legend(fontsize=8)
    fig.suptitle("Fixed 9-mm representatives; P labels are original FAST selections, not confirmed reassigned matches")
    fig.savefig(out / "three_views.png", dpi=160)
    plt.close(fig)
    return sec_data


def preflight(work_dir: Path, picker_dir: Path):
    """Bind imported archived pairs in step30 to a verified current workset."""
    work_dir = Path(work_dir).resolve()
    picker_dir = Path(picker_dir).resolve()
    frozen_path = picker_dir / "frozen_configuration.json"
    pair_path = picker_dir / "manual_pairs_imported.json"
    provenance_path = picker_dir / "manual_pairs_provenance.json"
    receipt_path = picker_dir / "manual_pairs_source_receipt.json"
    validation_path = picker_dir / "manual_pairs_source_validation.json"
    catalog_path = picker_dir / "point_catalog.json"
    acceptance_path = picker_dir / "configuration_acceptance.json"
    completion_path = picker_dir / "completion.json"
    frozen = common.read_json(frozen_path)
    pair = common.read_json(pair_path)
    provenance = common.read_json(provenance_path)
    catalog = common.read_json(catalog_path)
    receipt = common.read_json(receipt_path)
    validation = common.read_json(validation_path)
    picker_manifest_path = picker_dir / "artifact_manifest.json"
    for name, digest in common.read_json(picker_manifest_path).items():
        if common.sha256_file(picker_dir / name) != digest:
            raise ValueError("picker artifact changed: " + name)
    if common.read_json(completion_path)["status"] != "manual_page_ready_archived_pairs_imported":
        raise ValueError("picker run is not complete")
    if (
        provenance["schema"] != "pointcloudlab.cave_archived_pair_import.v1"
        or provenance["origin"] != "copied_from_archived_user_selection"
        or provenance["new_page_selection_claimed"] is not False
        or provenance["physical_pointwise_correspondence_confirmed"] is not False
        or provenance["source_sha256"] != common.sha256_file(pair_path)
        or provenance["source_receipt_sha256"] != common.sha256_file(receipt_path)
        or provenance["source_validation_sha256"] != common.sha256_file(validation_path)
        or receipt["sha256"] != common.sha256_file(pair_path)
        or validation["source_pairs_sha256"] != common.sha256_file(pair_path)
        or validation["status"] != "technical_checks_passed_physical_correspondence_unverified"
        or validation["packet_id"] != pair["packet_id"]
        or validation["pair_count"] != len(pair["correspondences"])
        or validation["catalog_binding_original_rows_coordinates_parent_map_rows"] != "pass"
        or validation["input_and_prepared_hashes"] != "pass"
        or provenance["source_packet_id"] != pair["packet_id"]
        or provenance["source_catalog_sha256"] != pair["point_catalog_sha256"]
        or provenance["source_frozen_sha256"] != pair["binding"]["frozen_configuration_sha256"]
        or provenance["new_packet_id"] != catalog["packet_id"]
        or provenance["new_catalog_sha256"] != common.sha256_file(catalog_path)
        or provenance["new_frozen_sha256"] != common.sha256_file(frozen_path)
        or provenance["pair_count"] != len(pair["correspondences"])
    ):
        raise ValueError("archived pair import provenance mismatch")
    if map_archived_pairs_to_catalog(pair, catalog) != provenance["new_catalog_indices_by_pair"]:
        raise ValueError("archived pair mapping to current catalog changed")
    if catalog["binding"]["frozen_configuration_sha256"] != common.sha256_file(frozen_path):
        raise ValueError("rebuilt catalog is not bound to frozen configuration")
    acceptance = common.read_json(acceptance_path)
    if acceptance["frozen_configuration_sha256"] != common.sha256_file(frozen_path) or not acceptance["stage2_authorized"] or acceptance["stage3_authorized"]:
        raise ValueError("picker acceptance or authorization mismatch")
    proposal = common.read_json(work_dir / "configuration_proposal.json")
    manifest = common.read_json(work_dir / "workset_manifest.json")
    if (
        Path(frozen["source_proposal_directory"]).resolve() != work_dir
        or frozen["source_proposal_sha256"] != common.sha256_file(work_dir / "configuration_proposal.json")
        or frozen["source_artifact_manifest_sha256"] != common.sha256_file(work_dir / "artifact_manifest.json")
    ):
        raise ValueError("step30 frozen configuration does not bind this workset directory")
    if not frozen["parameters_frozen"] or not frozen["recipe"]["parameters_frozen"]:
        raise ValueError("manual recipe is not frozen")
    recipe = dict(proposal["recipe"])
    recipe.update(status="adopted_for_this_preexperiment", parameters_frozen=True)
    if recipe != frozen["recipe"]:
        raise ValueError("rebuilt workset does not use the adopted recipe")
    for field in (
        "source_recipe_sha256",
        "target_review_sha256",
        "selection_sha256",
        "candidate_sha256",
        "fine_input_sha256",
        "prepared_artifact_sha256",
    ):
        if proposal[field] != frozen[field]:
            raise ValueError("rebuilt workset binding changed: " + field)
    if common.sha256_file(work_dir / "workset_manifest.json") != proposal["workset_manifest_sha256"]:
        raise ValueError("rebuilt workset manifest changed")
    for name, digest in common.read_json(work_dir / "artifact_manifest.json").items():
        if common.sha256_file(work_dir / name) != digest:
            raise ValueError("rebuilt workset artifact changed: " + name)
    if pair["binding"]["prepared_artifact_sha256"] != proposal["prepared_artifact_sha256"]:
        raise ValueError("submitted pairs refer to different prepared points")
    coarse_copy = Path(manifest["work_copies"]["coarse"]["path"])
    if coarse_copy.resolve() != (work_dir / "working_copies/coarse_work_native.pcd").resolve():
        raise ValueError("work copy is outside this workset")
    checks = {Path(frozen["inputs"][role]["path"]): frozen["inputs"][role]["sha256"] for role in ("coarse", "fine")}
    checks.update(
        {
            coarse_copy: frozen["inputs"]["coarse_roi"]["sha256"],
            work_dir / "coarse_prepared.npz": frozen["prepared_artifact_sha256"]["coarse"],
            work_dir / "fine_prepared.npz": frozen["prepared_artifact_sha256"]["fine"],
            work_dir / "work_original_rows.npz": common.sha256_file(work_dir / "work_original_rows.npz"),
            work_dir / "workset_manifest.json": proposal["workset_manifest_sha256"],
            work_dir / "configuration_proposal.json": common.sha256_file(work_dir / "configuration_proposal.json"),
            pair_path: provenance["source_sha256"],
            frozen_path: provenance["new_frozen_sha256"],
            provenance_path: common.sha256_file(provenance_path),
            receipt_path: provenance["source_receipt_sha256"],
            validation_path: provenance["source_validation_sha256"],
            catalog_path: provenance["new_catalog_sha256"],
            picker_manifest_path: common.sha256_file(picker_manifest_path),
            acceptance_path: common.sha256_file(acceptance_path),
            completion_path: common.sha256_file(completion_path),
            work_dir / "artifact_manifest.json": frozen["source_artifact_manifest_sha256"],
        }
    )
    for path, expected in checks.items():
        if common.sha256_file(path) != expected:
            raise ValueError("input hash mismatch: " + str(path))
    rows = np.load(work_dir / "work_original_rows.npz")["coarse_parent_map_rows"]
    coarse = read_binary_pcd(coarse_copy)
    fine = read_binary_ply(frozen["inputs"]["fine"]["path"])
    if len(rows) != len(coarse):
        raise ValueError("coarse row mapping length changed")
    for item in pair["correspondences"]:
        c, f = item["coarse"], item["fine"]
        ci, fi = c["original_row"], f["original_row"]
        if ci < 0 or ci >= len(coarse) or fi < 0 or fi >= len(fine) or rows[ci] != c["parent_map_row"]:
            raise ValueError("submitted pair row no longer belongs to the workset")
        for entry, record, scale in ((c, coarse[ci], 1.0), (f, fine[fi], 0.001)):
            xyz = np.array([record[k] for k in ("x", "y", "z")], dtype=float) * scale
            if not np.allclose(xyz, entry["xyz_m"], rtol=0, atol=1e-7):
                raise ValueError("submitted pair coordinates changed")
    return frozen, manifest, pair, checks


def run_manual_pose_diagnosis(out: Path, work_dir: Path, picker_dir: Path, frozen: dict, manifest: dict, pair: dict, checks: dict, entry: Path | str):
    out = Path(out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    records = pair["correspondences"]
    coarse_pairs = np.array([x["coarse"]["xyz_m"] for x in records])
    fine_pairs = np.array([x["fine"]["xyz_m"] for x in records])
    candidate, _ = rigid_initial(fine_pairs[REASSIGN], coarse_pairs)
    prepared = {role: dict(np.load(work_dir / f"{role}_prepared.npz")) for role in ("coarse", "fine")}
    refined, gicp, corresponding = run_gicp(prepared["fine"], prepared["coarse"], candidate, frozen["recipe"], debug=False)
    poses = {"reassigned_initial": candidate, "reassigned_gicp": refined}
    frame = manifest["independent_display_frames"]["coarse"]
    fine_frame = manifest["independent_display_frames"]["fine"]
    cn = np.asarray(frame["basis_columns_uvn"])[:, 2]
    fn = np.asarray(fine_frame["basis_columns_uvn"])[:, 2]
    results = {}
    gates = frozen["recipe"]["evaluation"]["gates_m"]
    for name, t in poses.items():
        results[name] = {
            "transform": t.tolist(),
            "rigid_validation": validate_rigid_transform(t),
            "mapped_fine_plus_n_dot_FAST_plus_n": float((t[:3, :3] @ fn) @ cn),
            "original_six_pair_errors": pair_errors(fine_pairs, coarse_pairs, t, range(6)),
            "hypothesis_reassigned_six_pair_errors": pair_errors(fine_pairs, coarse_pairs, t, REASSIGN),
            "fixed_9mm_fit": fixed_fit_metrics(prepared["fine"]["solver_points_m"], prepared["coarse"]["solver_points_m"], t, gates),
        }
    common.write_json(out / "matrices_and_fit.json", results)
    common.write_json(
        out / "gicp_diagnostic.json",
        {
            "result": gicp,
            "correspondence_count": len(corresponding),
            "initial_method": "unweighted proper-rigid fit; alternative left/right pairing only",
            "pair_reassignment": {
                "FAST_P1": "fine_P6",
                "FAST_P2": "fine_P3",
                "FAST_P3": "fine_P2",
                "FAST_P4": "fine_P5",
                "FAST_P5": "fine_P4",
                "FAST_P6": "fine_P1",
            },
        },
    )
    coarse_raw = read_binary_pcd(work_dir / "working_copies/coarse_work_native.pcd")
    fine_raw = read_binary_ply(frozen["inputs"]["fine"]["path"])
    coarse = np.column_stack([coarse_raw[k] for k in ("x", "y", "z")]).astype(float)
    fine = np.column_stack([fine_raw[k] for k in ("x", "y", "z")]).astype(float) * 0.001
    cq = local_mm(coarse, frame)
    relief = {"FAST_raw": {str(v): signed_relief(cq, v) for v in LEVELS}}
    for name, t in poses.items():
        fq = local_mm(apply_transform(fine, t), frame)
        relief[name] = {str(v): signed_relief(fq, v) for v in LEVELS}
        del fq
    common.write_json(out / "signed_relief.json", relief)
    sections = plot_diagnosis(out, coarse, fine, poses, coarse_pairs, fine_pairs, frame, work_dir)
    common.write_json(out / "section_bins.json", sections)
    # Export complete-map overlays with original RGB in the standard rgb field.
    parent = read_binary_pcd(frozen["inputs"]["coarse"]["path"])
    parent_rows = np.load(work_dir / "work_original_rows.npz")["coarse_parent_map_rows"]
    if len(parent_rows) != len(coarse_raw) or parent[parent_rows].tobytes() != coarse_raw.tobytes():
        raise ValueError("ROI records do not match original FAST map rows")
    full_fast = np.column_stack([parent[k] for k in ("x", "y", "z")]).astype(float)
    comparison = plot_initial_pose_comparison(out / "initial_position_comparison.png", full_fast, fine, candidate)
    common.write_json(out / "initial_position_comparison.json", comparison)
    del full_fast
    coarse_block = convert_coarse(parent)
    export = {}
    for name in ("reassigned_initial", "reassigned_gicp"):
        t = poses[name]
        fine_block = convert_fine(fine_raw, t)
        path = out / (name + "__full_FAST_map_overlay_native_rgb.pcd")
        info = write_pcd(path, [coarse_block, fine_block])
        export[name] = {"path": str(path), "sha256": common.sha256_file(path), "writer": info, "pose_adopted": False}
        del fine_block
    common.write_json(out / "pcd_exports.json", export)
    for path, expected in checks.items():
        if common.sha256_file(path) != expected:
            raise ValueError("input changed during run: " + str(path))
    status = common.git("status", "--porcelain=v1", "--untracked-files=all")
    (out / "git_status.txt").write_bytes(status)
    entry_path = Path(entry).resolve()
    source = out / entry_path.name
    shutil.copyfile(entry_path, source)
    shared_source = out / "cave_manual_initialization.py"
    shutil.copyfile(common.ROOT / "src/pointcloud_registration/cave_manual_initialization.py", shared_source)
    supporting_sources = {}
    for module in ("cave_manual_diagnosis.py", "cave_pcd_export.py", "cave_pose_comparison.py", "cave_workflow_common.py"):
        source_path = out / module
        shutil.copyfile(common.ROOT / "src/pointcloud_registration" / module, source_path)
        supporting_sources[module] = common.sha256_file(source_path)
    common.write_json(
        out / "run.json",
        {
            "command": [sys.executable, *sys.argv],
            "output_dir": str(out),
            "git_head": common.git("rev-parse", "HEAD").decode().strip(),
            "working_tree_clean": not bool(status.strip()),
            "source_sha256": common.sha256_file(source),
            "shared_source_sha256": common.sha256_file(shared_source),
            "supporting_source_sha256": supporting_sources,
            "input_sha256": {str(p): d for p, d in checks.items()},
            "input_hashes_unchanged_after": True,
            "python": sys.version,
            "numpy": np.__version__,
            "stage2_only": True,
            "stage3_executed": False,
            "correspondence_hypothesis_not_user_confirmed": True,
            "whole_map_overlays_only": True,
            "effective_recipe": frozen["recipe"],
            "current_workset_directory": str(work_dir),
            "current_picker_directory": str(picker_dir),
            "pair_origin": "copied_from_archived_user_selection; not newly clicked in current picker page",
            "rebinding_basis": "archived pair coordinates and original rows verified in current step30 catalog, matching prepared file hashes and adopted recipe",
        },
    )
    common.write_json(out / "artifact_manifest.json", {p.name: common.sha256_file(p) for p in out.iterdir() if p.is_file()})
    summary = {
        "output": str(out),
        "summary": {
            k: {
                "n_dot": v["mapped_fine_plus_n_dot_FAST_plus_n"],
                "original_rmse_mm": v["original_six_pair_errors"]["rmse_mm"],
                "reassigned_rmse_mm": v["hypothesis_reassigned_six_pair_errors"]["rmse_mm"],
                "fine_to_coarse_18mm_fraction": v["fixed_9mm_fit"]["fine_to_coarse"]["gates"][1]["inlier_fraction"],
            }
            for k, v in results.items()
        },
        "relief": {
            k: {v: round(x["center_minus_flank_average_mm"], 1) if x["center_minus_flank_average_mm"] is not None else None for v, x in r.items()}
            for k, r in relief.items()
        },
    }
    print(json.dumps(summary, ensure_ascii=False))
    return summary
