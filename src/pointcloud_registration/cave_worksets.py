"""Stage-1 workset preparation, support pruning, and independent verification."""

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
import numpy as np
import open3d
import scipy
from scipy.spatial import cKDTree

from . import cave_workflow_common as common
from .cave_configuration import bounded_preprocessing, distinct_original_rows, validate_recipe
from .cave_pcd_export import read_binary_pcd, read_binary_ply
from .cave_preexperiment import representative_rows
from .cave_relocation import local_mm, prism_rows, validate_selection
from .io_utils import write_scalar_ply_subset


def fine_frame(xyz):
    origin = xyz.mean(axis=0)
    centered = xyz - origin
    _, basis = np.linalg.eigh(centered.T @ centered / len(xyz))
    basis = basis[:, ::-1]
    for i in (0, 1):
        if basis[np.argmax(abs(basis[:, i])), i] < 0:
            basis[:, i] *= -1
    basis[:, 2] = np.cross(basis[:, 0], basis[:, 1])
    return {
        "origin_m": origin.tolist(),
        "basis_columns_uvn": basis.tolist(),
        "formula": "(native_xyz_in_m - origin_m) @ basis_columns_uvn * 1000",
        "not_reference_alignment": True,
        "source": "full raw metric fine cloud PCA, computed without coarse points",
    }


def support_prune(xyz, rows, radius, minimum=3):
    """Prune only representative points with inadequate graph support; raw rows remain."""
    if len(xyz) != len(rows) or len(xyz) < minimum:
        raise ValueError("invalid representative set")
    active = np.ones(len(xyz), bool)
    iterations = []
    while True:
        ids = np.flatnonzero(active)
        counts = cKDTree(xyz[ids]).query_ball_point(xyz[ids], radius * (1 - 1e-12), return_length=True, workers=1)
        weak = counts < minimum
        iterations.append({"active_before": len(ids), "unsupported": int(weak.sum())})
        if not weak.any():
            break
        active[ids[weak]] = False
        if active.sum() < 4:
            raise ValueError("too few supported representatives")
    return np.flatnonzero(active), np.flatnonzero(~active), iterations


def plot_worksets(out, work, frames, prepared):
    fig, axs = plt.subplots(2, 2, figsize=(13, 11), layout="constrained")
    for i, role in enumerate(("coarse", "fine")):
        q, _ = work[role]
        ids = np.sort(np.random.default_rng(20261026 + i).choice(len(q), min(len(q), 100000), replace=False))
        full = local_mm(q[ids], frames[role])
        solver = local_mm(prepared[role]["solver_points_m"], frames[role])
        for j, cloud in enumerate((full, solver)):
            ax = axs[i, j]
            ax.scatter(
                cloud[:, 0],
                cloud[:, 1],
                c=cloud[:, 2],
                cmap="coolwarm",
                vmin=-100,
                vmax=100,
                s=0.6 if j == 0 and role == "fine" else 2.0,
                lw=0,
                rasterized=True,
            )
            ax.set(xlabel="independent u (mm)", ylabel="independent v (mm)")
            ax.set_aspect("equal")
            ax.grid(alpha=0.15)
            ax.set_title(f"{role}: " + (f"original work rows {len(q):,}" if j == 0 else f"solver representatives {len(solver):,}"))
    fig.suptitle("Separate observation frames; plots do not align the sensors or prove common coverage")
    fig.savefig(out / "new_worksets.png", dpi=145)
    plt.close(fig)


def run_prepare_worksets(candidate_dir: Path, target_review_path: Path, recipe_path: Path, out: Path, entry: Path | str):
    start = time.perf_counter()
    candidate_dir = Path(candidate_dir).resolve()
    target_review_path = Path(target_review_path)
    recipe_path = Path(recipe_path)
    out = Path(out).resolve()
    manifest = common.read_json(candidate_dir / "candidate_manifest.json")
    target_review = common.read_json(target_review_path)
    config = common.read_json(recipe_path)
    config["version"] = "v3_new_user_region_proposal"
    config["status"] = "proposal_pending_user_review"
    config["parameters_frozen"] = False
    config["T_fine_to_coarse_m"] = None
    config["preprocessing"]["low_support_policy"] = (
        "retain_original_records; exclude_only_fixed_9mm_representatives_with_under_3_neighbors_from_solver; iterate_until_supported"
    )
    config["evaluation"]["secondary"] = "all_unique_finite_original_work_points; does_not_establish_independent_truth"
    config["feature_dependency"]["holdout_rule"] = (
        "no new strict holdout identified; user-selected area and full fine scan used for configuration, so internal metrics only"
    )
    config["feature_dependency"]["other_dependencies"] = (
        "native-origin voxel selection and independent display-frame anchors separately bound"
    )
    validate_recipe(config)
    selection_sha = common.sha256_file(candidate_dir / "user_selection_original.json")
    candidate_path = candidate_dir / "new_candidate_unverified.pcd"
    if (
        target_review["selection_sha256"] != selection_sha
        or target_review["candidate_sha256"] != common.sha256_file(candidate_path)
        or target_review["status"] != "user_confirmed_selected_part_as_intended_registration_target"
    ):
        raise ValueError("target user confirmation not bound to this candidate")
    if target_review["pointwise_correspondence_confirmed"] or target_review["T_fine_to_coarse_m"] is not None:
        raise ValueError("object review cannot assert precise correspondence or pose")
    for name, digest in common.read_json(candidate_dir / "artifact_manifest.json").items():
        if common.sha256_file(candidate_dir / name) != digest:
            raise ValueError("candidate artifact changed: " + name)
    packet_path = common.bound_input(
        manifest["packet_path"],
        manifest["packet_sha256"],
        common.CURRENT_SELECTION_ARCHIVE / "relocation_packet.json",
    )
    packet = common.read_json(packet_path)
    for spec in (packet["source_map"], packet["fine_input"]):
        if common.sha256_file(Path(spec["path"])) != spec["sha256"]:
            raise ValueError("raw input changed")
    raw_coarse = read_binary_pcd(candidate_path)
    coarse_xyz = np.column_stack([raw_coarse[k] for k in ("x", "y", "z")]).astype(np.float64)
    coarse_rows = np.load(candidate_dir / "new_candidate_parent_raw_indices.npy")
    if len(coarse_xyz) != len(coarse_rows):
        raise ValueError("coarse rows mismatch")
    raw_fine = read_binary_ply(Path(packet["fine_input"]["path"]))
    fine_xyz = np.column_stack([raw_fine[k] for k in ("x", "y", "z")]).astype(np.float64) * 0.001
    fine_rows = np.arange(len(fine_xyz), dtype=np.int64)
    if not np.isfinite(coarse_xyz).all() or not np.isfinite(fine_xyz).all():
        raise ValueError("nonfinite work points")
    frames = {"coarse": packet["frame"], "fine": fine_frame(fine_xyz)}
    work = {"coarse": (coarse_xyz, coarse_rows), "fine": (fine_xyz, fine_rows)}
    p = config["preprocessing"]
    prepared = {}
    summaries = {}
    prep_checks = {}
    for role, (xyz, rows) in work.items():
        print("Preparing " + role + " workset", flush=True)
        keep, excluded = distinct_original_rows(xyz, rows)
        unique_xyz, unique_rows = xyz[keep], rows[keep]
        first = representative_rows(unique_xyz, p["voxel_m"])
        voxel_xyz, voxel_rows = unique_xyz[first], unique_rows[first]
        active, weak, iterations = support_prune(voxel_xyz, voxel_rows, p["normal_radius_m"], p["minimum_neighbors_including_self"])
        anchor = np.array(frames[role]["basis_columns_uvn"])[:, 2]
        result = bounded_preprocessing(voxel_xyz[active], voxel_rows[active], anchor, config)
        np.testing.assert_array_equal(result["solver_original_rows"], voxel_rows[active])
        result["secondary_evaluation_original_rows"] = unique_rows
        result["nonfinite_original_rows"] = excluded["nonfinite_original_rows"]
        result["duplicate_extra_original_rows"] = excluded["duplicate_extra_original_rows"]
        result["voxel_representative_original_rows_before_support"] = voxel_rows
        result["support_excluded_representative_original_rows"] = voxel_rows[weak]
        if role == "coarse":
            result["solver_parent_map_rows"] = result["solver_original_rows"]
            result["secondary_evaluation_parent_map_rows"] = unique_rows
        np.savez_compressed(out / f"{role}_prepared.npz", **result)
        prepared[role] = result
        normal_counts = result["normal_covariance_neighbor_counts_including_self"]
        feature_counts = result["feature_capped_counts_including_self"]
        summaries[role] = {
            "raw_work_count": len(xyz),
            "unique_finite_work_count": len(unique_rows),
            "nonfinite_count": len(excluded["nonfinite_original_rows"]),
            "duplicate_extra_rows": len(excluded["duplicate_extra_original_rows"]),
            "voxel9_representatives_before_support": len(voxel_rows),
            "support_excluded_representatives": len(weak),
            "support_excluded_original_rows": voxel_rows[weak].tolist(),
            "support_pruning_iterations": iterations,
            "solver_count": len(result["solver_points_m"]),
            "normal_neighbors_including_self_p05_p50_p95": np.quantile(normal_counts, [0.05, 0.5, 0.95]).tolist(),
            "normal_below_10_other_count": int(np.count_nonzero(normal_counts - 1 < 10)),
            "feature_neighbors_including_self_p05_p50_p95": np.quantile(feature_counts, [0.05, 0.5, 0.95]).tolist(),
            "work_native_bounds_m": [xyz.min(0).tolist(), xyz.max(0).tolist()],
        }
        prep_checks[role] = {
            "solver_rows_ascending": bool(np.all(np.diff(result["solver_original_rows"]) > 0)),
            "all_normals_unit": bool(np.allclose(np.linalg.norm(result["normal_vectors"], axis=1), 1, atol=1e-10)),
            "all_covariance_eigenvalues_expected": bool(np.allclose(np.linalg.eigvalsh(result["shape_covariances"]), [0.001, 1.0, 1.0], atol=1e-10)),
            "all_normal_neighbors_at_least_3": bool(np.all(normal_counts >= 3)),
        }
        if not all(prep_checks[role].values()):
            raise ValueError("prepared point set failed invariant: " + role)
    # Work copies expose the exact coarse records and the complete fine scan converted about its origin.
    copies = out / "working_copies"
    copies.mkdir()
    shutil.copyfile(candidate_path, copies / "coarse_work_native.pcd")
    write_scalar_ply_subset(Path(packet["fine_input"]["path"]), copies / "fine_work_metric.ply", fine_rows, 0.001)
    if common.sha256_file(copies / "coarse_work_native.pcd") != common.sha256_file(candidate_path):
        raise ValueError("coarse work copy changed")
    np.savez_compressed(out / "work_original_rows.npz", coarse_parent_map_rows=coarse_rows, fine_raw_rows=fine_rows)
    common.write_json(out / "support_summary.json", summaries)
    common.write_json(
        out / "workset_manifest.json",
        {
            "schema": "pointcloudlab.cave_reselected_worksets.v1",
            "target_review_path": str(target_review_path.resolve()),
            "selection_path": str((candidate_dir / "user_selection_original.json").resolve()),
            "coarse_scope": "exact user-drawn prism; no additional AI geometric crop",
            "fine_scope": "complete user-provided small-Buddha PLY; no AI geometric crop",
            "work_copies": {
                "coarse": {
                    "path": str(copies / "coarse_work_native.pcd"),
                    "sha256": common.sha256_file(copies / "coarse_work_native.pcd"),
                    "source_unit": "m",
                    "original_rows": "work_original_rows.npz/coarse_parent_map_rows",
                },
                "fine": {
                    "path": str(copies / "fine_work_metric.ply"),
                    "sha256": common.sha256_file(copies / "fine_work_metric.ply"),
                    "source_unit": "mm",
                    "work_unit": "m",
                    "original_rows": "work_original_rows.npz/fine_raw_rows",
                },
            },
            "independent_display_frames": frames,
            "counts": summaries,
            "primary_solver_artifacts": {k: f"{k}_prepared.npz" for k in prepared},
            "strict_independent_holdout": None,
            "pointwise_correspondence_confirmed": False,
            "T_fine_to_coarse_m": None,
        },
    )
    common.write_json(
        out / "configuration_proposal.json",
        {
            "schema": "pointcloudlab.cave_bound_configuration_proposal.v1",
            "recipe": config,
            "source_recipe_sha256": common.sha256_file(recipe_path),
            "target_review_sha256": common.sha256_file(target_review_path),
            "selection_sha256": selection_sha,
            "candidate_sha256": common.sha256_file(candidate_path),
            "fine_input_sha256": packet["fine_input"]["sha256"],
            "workset_manifest_sha256": common.sha256_file(out / "workset_manifest.json"),
            "prepared_artifact_sha256": {k: common.sha256_file(out / f"{k}_prepared.npz") for k in prepared},
            "parameters_frozen": False,
            "registration_executed": False,
            "features_extracted": False,
            "T_fine_to_coarse_m": None,
        },
    )
    plot_worksets(out, work, frames, prepared)
    lines = [
        "# 新选区：第一阶段点集与配置草案",
        "",
        "用户已确认青框是本轮欲配准的小坐佛区域；这是对象层级判断，未确认逐点对应。",
        "",
        "粗侧使用用户框出的全部 4,490 个 FAST 原始点；精侧使用用户提供的小佛像 PLY 全部原始点，按原点由毫米转米。两侧观察轴独立。",
        "",
        "| 侧别 | 原始工作点 | 唯一有限点 | 9 mm 代表 | 支持不足暂不求解 | 求解点 |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for role, s in summaries.items():
        lines.append(
            f'| {role} | {s["raw_work_count"]:,} | {s["unique_finite_work_count"]:,} | '
            f'{s["voxel9_representatives_before_support"]:,} | {s["support_excluded_representatives"]} | {s["solver_count"]:,} |'
        )
    lines += [
        "",
        "9 mm 体素、18 mm 法向和协方差邻域、45 mm FPFH 邻域是从旧方案出发的**新草案**；粗侧实测最近邻中位约 4.056 mm，精侧全云约 0.104 mm（旧审计同一原始精扫）。已重算新点集支持，粗侧有少量代表点在 18 mm 半径内不足 3 点；原始点保留在工作副本和稠密评价中，仅将这些固定规则下无法估计法向的代表排除求解。它们不是被判为噪声。",
        "",
        "GICP 拟用 18 mm 最大对应距离、切平面相对协方差比 0.001、最多 100 次；人工与自动路线共用。自动路线拟用 FPFH+RANSAC 三种子 42/43/44，13.5 mm 粗匹配门限。评价拟用 9/18/36 mm，双向分别报告。参数仍未冻结，也没有运行求解。",
        "",
        "尚无独立真值或已确认的严格留出检查结构；粗细点集可能有不同覆盖。旧 5 对粗侧点均不在新候选中，后续须重新人工选点。先确认当前工作点集与参数是否可用于本轮，再准备新选点页。",
        "",
        "证据：support_summary.json、workset_manifest.json、configuration_proposal.json、*_prepared.npz、new_worksets.png。原始输入、旧配准和旧导出均未更改。",
    ]
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    status = common.git("status", "--porcelain=v1", "--untracked-files=all")
    (out / "git_status.txt").write_bytes(status)
    sources = [
        Path(entry),
        common.ROOT / "src/pointcloud_registration/cave_workflow_common.py",
        common.ROOT / "src/pointcloud_registration/cave_worksets.py",
        common.ROOT / "src/pointcloud_registration/cave_configuration.py",
        common.ROOT / "src/pointcloud_registration/cave_preexperiment.py",
        common.ROOT / "src/pointcloud_registration/io_utils.py",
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
            "scipy": scipy.__version__,
            "open3d": open3d.__version__,
        },
    )
    common.write_json(
        out / "attempt.json",
        {
            "at": datetime.now(common.TZ).isoformat(),
            "argv": [sys.executable, *sys.argv],
            "scope": "stage1 new user-confirmed object workset and configuration proposal only",
        },
    )
    common.write_json(
        out / "review.json",
        {
            "status": "awaiting_user_workset_and_configuration_review",
            "target_object_user_confirmed": True,
            "worksets_accepted": False,
            "parameters_frozen": False,
            "stage2_started": False,
            "T_fine_to_coarse_m": None,
        },
    )
    common.write_json(
        out / "completion.json",
        {
            "status": "stage1_new_workset_proposal_ready",
            "elapsed_seconds": time.perf_counter() - start,
            "registration_executed": False,
            "feature_extracted": False,
            "raw_inputs_unchanged": all(
                common.sha256_file(Path(spec["path"])) == spec["sha256"]
                for spec in (packet["source_map"], packet["fine_input"])
            ),
        },
    )
    common.write_json(
        out / "artifact_manifest.json",
        {str(path.relative_to(out)): common.sha256_file(path) for path in out.rglob("*") if path.is_file()},
    )
    summary = {"output": str(out), "summaries": summaries}
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    return summary


def verify_worksets(run: Path):
    run = Path(run)
    artifacts = common.read_json(run / "artifact_manifest.json")
    for rel, sha in artifacts.items():
        if common.sha256_file(run / rel) != sha:
            raise ValueError("workset artifact changed: " + rel)
    bound = common.read_json(run / "configuration_proposal.json")
    work = common.read_json(run / "workset_manifest.json")
    if bound["parameters_frozen"] or bound["registration_executed"] or bound["T_fine_to_coarse_m"] is not None:
        raise ValueError("proposal prematurely adopted a transform or algorithm")
    if common.sha256_file(run / "workset_manifest.json") != bound["workset_manifest_sha256"]:
        raise ValueError("workset binding changed")
    if common.sha256_file(Path(work["target_review_path"])) != bound["target_review_sha256"]:
        raise ValueError("user review changed")
    selection_path = common.bound_input(
        work["selection_path"],
        bound["selection_sha256"],
        common.CURRENT_SELECTION_ARCHIVE / "user_selection_original.json",
    )
    selection = common.read_json(selection_path)
    packet_path = common.bound_input(
        common.CURRENT_SELECTION_ARCHIVE / "relocation_packet.json",
        selection["packet_sha256"],
        common.CURRENT_SELECTION_ARCHIVE / "relocation_packet.json",
    )
    packet = common.read_json(packet_path)
    low, high = validate_selection(selection, packet, selection["packet_sha256"])
    candidate = run / "working_copies/coarse_work_native.pcd"
    if common.sha256_file(candidate) != bound["candidate_sha256"]:
        raise ValueError("selected candidate work copy changed")
    for spec in (packet["source_map"], packet["fine_input"]):
        if common.sha256_file(Path(spec["path"])) != spec["sha256"]:
            raise ValueError("original input changed")
    raw_map = read_binary_pcd(packet["source_map"]["path"])
    raw_candidate = read_binary_pcd(candidate)
    indices = np.load(run / "work_original_rows.npz")
    parent_rows = indices["coarse_parent_map_rows"]
    raw_xyz = np.stack([raw_map[k].astype(np.float64) for k in ("x", "y", "z")], axis=1)
    expected_rows = prism_rows(raw_xyz, packet["frame"], low, high, selection["depth_limits_mm"])
    if not np.array_equal(parent_rows, expected_rows):
        raise ValueError("coarse parent rows differ from user selection")
    if raw_candidate.tobytes() != raw_map[parent_rows].tobytes():
        raise ValueError("coarse native fields changed")
    raw_fine = read_binary_ply(packet["fine_input"]["path"])
    metric_fine = read_binary_ply(run / "working_copies/fine_work_metric.ply")
    if not np.array_equal(indices["fine_raw_rows"], np.arange(len(raw_fine))):
        raise ValueError("fine raw rows changed")
    if len(metric_fine) != len(raw_fine) or raw_fine.dtype.names != metric_fine.dtype.names:
        raise ValueError("fine work copy properties/count changed")
    for start in range(0, len(raw_fine), 250000):
        stop = min(start + 250000, len(raw_fine))
        a = raw_fine[start:stop]
        b = metric_fine[start:stop]
        for name in raw_fine.dtype.names:
            if name in ("x", "y", "z"):
                if not np.array_equal(b[name], a[name].astype(np.float64) * 0.001):
                    raise ValueError("mm-to-m coordinate conversion changed: " + name)
            elif not np.array_equal(b[name], a[name]):
                raise ValueError("fine native attribute changed: " + name)
    for role, source, _, scale in (
        ("coarse", raw_map, parent_rows, 1.0),
        ("fine", raw_fine, indices["fine_raw_rows"], 0.001),
    ):
        prepared = np.load(run / f"{role}_prepared.npz")
        if common.sha256_file(run / f"{role}_prepared.npz") != bound["prepared_artifact_sha256"][role]:
            raise ValueError("prepared file changed: " + role)
        ids = prepared["solver_original_rows"]
        if np.any(np.diff(ids) <= 0) or len(ids) != work["counts"][role]["solver_count"]:
            raise ValueError("solver row order/count mismatch")
        expected = np.stack([source[k][ids].astype(np.float64) * scale for k in ("x", "y", "z")], axis=1)
        np.testing.assert_array_equal(prepared["solver_points_m"], expected)
        normal = prepared["normal_vectors"]
        if not np.isfinite(normal).all() or not np.allclose(np.linalg.norm(normal, axis=1), 1, atol=1e-10):
            raise ValueError("invalid solver normals")
        cov = prepared["shape_covariances"]
        np.testing.assert_allclose(np.linalg.eigvalsh(cov), np.broadcast_to([0.001, 1.0, 1.0], (len(ids), 3)), atol=1e-10, rtol=0)
        offsets = prepared["normal_covariance_neighbor_offsets"]
        neighbors = prepared["normal_covariance_neighbor_solver_indices"]
        if offsets[0] != 0 or offsets[-1] != len(neighbors) or len(offsets) != len(ids) + 1:
            raise ValueError("neighborhood CSR shape mismatch")
        q = prepared["solver_points_m"]
        for i in range(len(q)):
            near = neighbors[offsets[i] : offsets[i + 1]]
            if len(near) < 3 or len(near) > 30 or i not in near or np.any(np.linalg.norm(q[near] - q[i], axis=1) >= 0.018):
                raise ValueError("normal neighborhood violates fixed 18mm rule")
        excluded = prepared["support_excluded_representative_original_rows"]
        if len(excluded) != work["counts"][role]["support_excluded_representatives"] or np.intersect1d(excluded, ids).size:
            raise ValueError("unsupported representative accounting mismatch")
        if not np.all(np.isin(ids, prepared["voxel_representative_original_rows_before_support"])):
            raise ValueError("solver row not in fixed voxel representatives")
        dense = prepared["secondary_evaluation_original_rows"]
        if len(dense) != work["counts"][role]["unique_finite_work_count"] or np.any(np.diff(dense) <= 0):
            raise ValueError("dense evaluation rows mismatch")
    return {
        "status": "passed_lineage_and_preprocessing_not_physical_match",
        "coarse_native_records_all_checked": len(raw_candidate),
        "fine_metric_all_properties_checked": len(raw_fine),
        "coarse_solver_points_checked": work["counts"]["coarse"]["solver_count"],
        "fine_solver_points_checked": work["counts"]["fine"]["solver_count"],
        "all_fixed_normal_covariance_neighbors_checked": True,
        "strict_holdout_available": False,
        "parameters_frozen": False,
        "registration_executed": False,
    }
