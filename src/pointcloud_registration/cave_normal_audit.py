"""Read-only normal provenance and consistency audit; no real registration/FPFH."""
from __future__ import annotations

from datetime import datetime
import csv
from pathlib import Path
import sys
import time
import traceback

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from . import cave_workflow_common as common
from .cave_automatic_baseline import read, verify_hashes, snapshot, seal, extract_features
from .cave_configuration import shape_covariances
from .cave_pcd_export import read_binary_pcd, read_binary_ply
from .transforms import apply_transform, validate_rigid_transform


def distribution(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return None
    return dict(zip(("min", "p05", "p25", "p50", "p75", "p95", "max"),
                    np.quantile(values, (0, .05, .25, .5, .75, .95, 1)).tolist()))


def normalized(values):
    values = np.asarray(values, dtype=float)
    length = np.linalg.norm(values, axis=1)
    valid = np.isfinite(values).all(1) & np.isfinite(length) & (length > 0)
    result = np.full_like(values, np.nan)
    result[valid] = values[valid] / length[valid, None]
    return result, valid, length


def signed_summary(dots):
    dots = np.clip(np.asarray(dots), -1, 1)
    result = {"count": len(dots), "signed_dot": distribution(dots),
              "unoriented_angle_deg": distribution(np.degrees(np.arccos(np.abs(dots)))),
              "negative_count": int(np.count_nonzero(dots < 0)), "angle_bands": {}}
    for angle in (15, 30, 45):
        threshold = np.cos(np.deg2rad(angle))
        result["angle_bands"][str(angle)] = {
            "same_count": int(np.count_nonzero(dots >= threshold)),
            "opposite_count": int(np.count_nonzero(dots <= -threshold)),
            "other_count": int(np.count_nonzero(np.abs(dots) < threshold))}
    return result


def local_audit(arrays, epsilon=.001):
    q, n = arrays["solver_points_m"], arrays["normal_vectors"]
    indices = arrays["normal_covariance_neighbor_solver_indices"].astype(int)
    offsets = arrays["normal_covariance_neighbor_offsets"].astype(int)
    if (len(offsets) != len(q)+1 or offsets[0] != 0 or offsets[-1] != len(indices)
            or np.any(np.diff(offsets) < 1) or np.any(indices < 0) or np.any(indices >= len(q))):
        raise ValueError("invalid stored normal neighborhood")
    source = np.repeat(np.arange(len(q)), np.diff(offsets))
    edges = np.column_stack([source, indices])
    edges = np.unique(np.sort(edges[source != indices], axis=1), axis=0)
    dots = np.einsum("ij,ij->i", n[edges[:, 0]], n[edges[:, 1]])
    distance = np.linalg.norm(q[edges[:, 0]]-q[edges[:, 1]], axis=1)
    graph = coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(q), len(q)))
    count, labels = connected_components(graph, directed=False)
    sizes = np.bincount(labels, minlength=count)
    counts = np.diff(offsets)
    suspicious = dots <= -np.cos(np.deg2rad(30))
    incidents = np.bincount(edges[suspicious].ravel(), minlength=len(q))
    # Independently reconstruct each PCA normal from saved neighbors using SVD.
    anchor = arrays["normal_anchor_native_m_frame"]
    svd_dots, cov_errors = [], []
    for i in range(len(q)):
        neighborhood = q[indices[offsets[i]:offsets[i+1]]]
        _, _, vt = np.linalg.svd(neighborhood-neighborhood.mean(0), full_matrices=False)
        candidate = vt[-1]
        dot = candidate @ anchor
        if dot < -1e-12 or (abs(dot) <= 1e-12 and candidate[np.argmax(np.abs(candidate))] < 0):
            candidate = -candidate
        svd_dots.append(candidate @ n[i])
        cov_errors.append(np.max(np.abs(np.eye(3) + (epsilon-1)*np.outer(n[i], n[i])-arrays["shape_covariances"][i])))
    values = arrays["local_PCA_eigenvalues_m2"]
    curvature_proxy = values[:, 0] / np.maximum(values.sum(1), np.finfo(float).tiny)
    summary = {"points": len(q), "edge_definition": "undirected union of stored capped normal neighborhoods; self excluded",
        "edges": len(edges), "edge_orientation": signed_summary(dots),
        "neighbor_counts_including_self": distribution(counts), "graph_component_count": int(count),
        "component_sizes_descending": sorted(sizes.tolist(), reverse=True),
        "opposite_30deg_incident_points": int(np.count_nonzero(incidents)),
        "opposite_30deg_edge_distance_m": distribution(distance[suspicious]),
        "pca_lambda0_over_sum_diagnostic_not_pure_curvature": distribution(curvature_proxy),
        "normal_dot_anchor": distribution(n @ anchor),
        "svd_reconstruction_signed_dot": distribution(svd_dots),
        "max_covariance_reconstruction_error": float(max(cov_errors)),
        "warnings": ["nearby points may span curvature, mixed surfaces or separate sheets",
                     "opposite edges are diagnostic flags, not proven errors",
                     "components are graph components, not identified physical surfaces"]}
    if min(svd_dots) < 1-1e-8 or max(cov_errors) > 1e-10:
        raise ValueError("prepared normals/covariances not reproducible from stored geometry")
    return summary, {"edges": edges, "dots": dots, "distances_m": distance,
                     "component_labels": labels, "opposite_30deg_incidents": incidents,
                     "neighbor_counts": counts, "pca_lambda0_over_sum": curvature_proxy}


def cross_audit(fine, coarse, matrix):
    if not validate_rigid_transform(matrix)["valid"]:
        raise ValueError("valid diagnostic matrix required")
    fq = apply_transform(fine["solver_points_m"], matrix)
    fn = fine["normal_vectors"] @ matrix[:3, :3].T
    cq, cn = coarse["solver_points_m"], coarse["normal_vectors"]
    fd, fi = cKDTree(cq).query(fq, workers=1)
    cd, ci = cKDTree(fq).query(cq, workers=1)
    data, summary = {}, {}
    for name, distances, target, source_normals, target_normals, back in (
        ("fine_to_coarse", fd, fi, fn, cn, ci), ("coarse_to_fine", cd, ci, cn, fn, fi)):
        dots = np.einsum("ij,ij->i", source_normals, target_normals[target])
        mutual = back[target] == np.arange(len(target))
        data[name+"_target_index"] = target
        data[name+"_distance_m"] = distances
        data[name+"_signed_dot"] = dots
        data[name+"_mutual_nearest"] = mutual
        gates = {}
        for gate in (.009, .018, .036):
            mask = distances <= gate
            gates[str(gate)] = {"all_nearest": signed_summary(dots[mask]),
                               "mutual_nearest": signed_summary(dots[mask & mutual])}
        summary[name] = {"source_denominator": len(target), "distance_m": distribution(distances), "gates_m": gates}
    summary["interpretation"] = "manual-pose nearest-neighbor diagnostic only; not confirmed physical correspondences"
    return summary, data


def point_context(path, arrays, edge_data, frame, raw_bounds, radius):
    """Keep point-level support/extrema/PCA evidence without assigning physical causes."""
    q, n = arrays["solver_points_m"], arrays["normal_vectors"]
    basis = np.asarray(frame["basis_columns_uvn"])
    local = (q-np.asarray(frame["origin_m"])) @ basis
    bounds_distance = np.minimum(local[:, :2]-raw_bounds[0], raw_bounds[1]-local[:, :2]).min(1)
    flagged = edge_data["opposite_30deg_incidents"] > 0
    near_extrema = bounds_distance <= radius
    proxy = edge_data["pca_lambda0_over_sum"]
    upper = proxy >= np.quantile(proxy, .75)
    counts = edge_data["neighbor_counts"]
    low_support = counts-1 < 10
    anchor_dot = n @ arrays["normal_anchor_native_m_frame"]
    with Path(path).open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(["solver_index", "original_row", "component", "u_m", "v_m", "n_m", "normal_dot_anchor",
            "neighbors_including_self", "PCA_lambda0_over_sum", "distance_to_work_uv_extrema_m",
            "near_uv_extrema_within_normal_radius", "opposite_30deg_incident_edges"])
        for i in range(len(q)):
            writer.writerow([i, int(arrays["solver_original_rows"][i]), int(edge_data["component_labels"][i]),
                *local[i], anchor_dot[i], int(counts[i]), proxy[i], bounds_distance[i], bool(near_extrema[i]),
                int(edge_data["opposite_30deg_incidents"][i])])
    return {"all_points": len(q), "flagged_points": int(flagged.sum()),
        "flagged_near_work_uv_extrema": int(np.count_nonzero(flagged & near_extrema)),
        "all_near_work_uv_extrema": int(near_extrema.sum()),
        "flagged_in_PCA_proxy_upper_quartile": int(np.count_nonzero(flagged & upper)),
        "all_in_PCA_proxy_upper_quartile": int(upper.sum()),
        "flagged_below_10_other_neighbors": int(np.count_nonzero(flagged & low_support)),
        "flagged_normal_dot_anchor": distribution(anchor_dot[flagged]),
        "warning": "UV extrema are work-window bounds, not physical boundaries; PCA ratio mixes curvature/noise/mixed faces; quartile is descriptive, not an error threshold"}


def synthetic_sign_check(recipe):
    """FPFH is computed here on clearly labeled synthetic geometry only."""
    rng = np.random.default_rng(52107)
    xy = rng.uniform(-.10, .10, (240, 2))
    x, y = xy.T
    z = .02*np.sin(18*x) + .015*np.cos(23*y) + .4*x*y
    q = np.column_stack([x, y, z])
    n = np.column_stack([-(.36*np.cos(18*x)+.4*y), .345*np.sin(23*y)-.4*x, np.ones(len(q))])
    n /= np.linalg.norm(n, axis=1)[:, None]
    sign = np.ones(len(q)); sign[rng.choice(len(q), len(q)//3, replace=False)] = -1
    variants = {"original": n, "global_flip": -n, "local_random_flip": n*sign[:, None]}
    features, _ = extract_features({key: {"solver_points_m": q.copy(), "normal_vectors": normals}
                                   for key, normals in variants.items()}, recipe)
    cov = shape_covariances(n, recipe["gicp"]["covariance_epsilon_dimensionless"])
    report = {"synthetic_only": True, "seed": 52107, "points": len(q),
        "xyz_changed": False, "registration_executed": False, "variants": {}}
    for key, normals in variants.items():
        delta = np.linalg.norm(features[key]-features["original"], axis=0)
        error = float(np.max(np.abs(cov-shape_covariances(normals, recipe["gicp"]["covariance_epsilon_dimensionless"]))))
        report["variants"][key] = {"fpfh_l2_difference": distribution(delta),
            "changed_feature_columns_above_1e_8": int(np.count_nonzero(delta > 1e-8)),
            "max_covariance_difference": error}
        if error > 1e-12:
            raise ValueError("sign-invariant covariance contract failed")
    if any(report["variants"][key]["changed_feature_columns_above_1e_8"] == 0 for key in ("global_flip", "local_random_flip")):
        raise ValueError("synthetic normal-flip probe has no feature contrast")
    return report


def local_plot(path, prepared, data, frames):
    fig, axes = plt.subplots(3, 2, figsize=(13, 12), layout="constrained")
    for col, role in enumerate(("coarse", "fine")):
        p = prepared[role]
        frame = frames[role]
        basis = np.asarray(frame["basis_columns_uvn"])
        q = (p["solver_points_m"]-np.asarray(frame["origin_m"])) @ basis * 1000
        n = p["normal_vectors"] @ basis
        picked = np.linspace(0, len(q)-1, min(160, len(q)), dtype=int)
        for row, (a, b) in enumerate(((0, 1), (0, 2), (1, 2))):
            ax = axes[row, col]
            values = data[role]["opposite_30deg_incidents"]
            ax.scatter(q[:, a], q[:, b], s=5, color="#b9c4cb", linewidths=0)
            if np.any(values):
                mask = values > 0
                ax.scatter(q[mask, a], q[mask, b], s=16, c=values[mask], cmap="Reds", linewidths=0)
            ax.quiver(q[picked, a], q[picked, b], 12*n[picked, a], 12*n[picked, b],
                      angles="xy", scale_units="xy", scale=1, width=.0025, color="#167da0")
            ax.set(xlabel="uvn"[a]+" (mm)", ylabel="uvn"[b]+" (mm)", title=role+" | independent native frame")
            ax.set_aspect("equal", adjustable="box"); ax.grid(alpha=.15)
    fig.suptitle("Stored solver normals | arrows: fixed subset, 12-mm drawing length\n"
                 "Red: nodes on edges with dot <= -cos(30 deg); flags are not proven errors", fontsize=12)
    fig.savefig(path, dpi=160); plt.close(fig)


def cross_plot(path, prepared, matrices, data, frame):
    fig, axes = plt.subplots(2, 2, figsize=(13, 9), layout="constrained")
    origin = np.asarray(frame["origin_m"]); basis = np.asarray(frame["basis_columns_uvn"])
    for row, (name, pose) in enumerate(matrices.items()):
        matrix = np.asarray(pose["transform"])
        q = (apply_transform(prepared["fine"]["solver_points_m"], matrix)-origin) @ basis * 1000
        dots = data[name]["fine_to_coarse_signed_dot"]
        distance = data[name]["fine_to_coarse_distance_m"]
        mask = distance <= .018
        axes[row, 0].scatter(q[~mask, 0], q[~mask, 1], s=4, color="#ced3d7", linewidths=0)
        color = axes[row, 0].scatter(q[mask, 0], q[mask, 1], c=dots[mask], cmap="coolwarm", vmin=-1, vmax=1, s=9, linewidths=0)
        fig.colorbar(color, ax=axes[row, 0], label="signed normal dot with nearest FAST point")
        axes[row, 0].set(xlabel="FAST frame u (mm)", ylabel="FAST frame v (mm)", title=name+" | d <= 18 mm")
        axes[row, 0].set_aspect("equal", adjustable="box")
        for direction, label in (("fine_to_coarse", "fine -> coarse"), ("coarse_to_fine", "coarse -> fine")):
            a = data[name][direction+"_signed_dot"]
            d = data[name][direction+"_distance_m"]
            values = a[d <= .018]
            axes[row, 1].hist(values, bins=np.linspace(-1, 1, 31), histtype="step", linewidth=1.8, label=f"{label} (n={len(values)})")
        axes[row, 1].set(xlim=(-1, 1), xlabel="signed normal dot", ylabel="nearest-neighbor count", title="Diagnostic distribution | 18-mm gate")
        axes[row, 1].legend(fontsize=9)
    fig.suptitle("Existing manual candidates only | nearest neighbors are not confirmed matches\n"
                 "No automatic pose, normal correction, feature extraction or registration on real data", fontsize=12)
    fig.savefig(path, dpi=160); plt.close(fig)


def audit(out, baseline, manual, authorization, entry):
    out, baseline, manual = [Path(p).resolve() for p in (out, baseline, manual)]
    out.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    try:
        snapshot(out, entry)
        common.write_json(out / "attempt.json", {"at": datetime.now(common.TZ).isoformat(),
            "command": [sys.executable, *sys.argv], "user_instruction": authorization,
            "scope": "normal lineage and consistency audit only", "real_fpfh_or_registration_executed": False})
        checks = {str(baseline/name): value for name, value in read(baseline/"artifact_manifest.json").items()}
        checks.update({str(manual/name): value for name, value in read(manual/"artifact_manifest.json").items()})
        bindings = read(baseline/"input_bindings.json")
        checks.update(bindings["sha256"])
        verify_hashes(checks)
        work = Path(bindings["workset"])
        evidence_paths = [work/"source_snapshot/cave_configuration.py", work/"source_snapshot/step20_prepare_worksets.py",
            manual/"step40_run_manual_pose_diagnosis.py", manual/"cave_manual_initialization.py", manual/"cave_pcd_export.py",
            baseline/"source_snapshot/cave_automatic_baseline.py",
            common.ROOT/"docs/studies/cave_geometry/reselected_orientation_correction_20261026.md",
            common.ROOT/"outputs/cave_geometry/orientation_correction/20261026_reselected_full_map_a01/export_manifest.json"]
        evidence_dir = out/"lineage_evidence"; evidence_dir.mkdir()
        evidence = []
        for number, path in enumerate(evidence_paths):
            digest = common.sha256_file(path)
            checks[str(path)] = digest
            text = path.read_text(encoding="utf-8-sig")
            (evidence_dir/f"{number:02d}_{path.name}").write_bytes(path.read_bytes())
            snippets = [{"line": i+1, "text": line} for i, line in enumerate(text.splitlines())
                if any(key in line for key in ("normal_vectors", "法向", "normal_handling", "rigid_initial(",
                                               "rotated=", "rotated =", "compute_fpfh_feature(", "np.load(work"))]
            evidence.append({"path": str(path), "sha256": digest, "selected_lines": snippets})
        common.write_json(out/"lineage_evidence.json", {"scope": "current run-chain sources and retained orientation correction; deleted or external artifacts cannot be reconstructed",
            "files": evidence})
        frozen = read(baseline/"frozen_configuration.json")
        manual_record = read(manual/"run.json")
        prepared = {}
        lineage = {"user_statement": "both sides have inconsistent normal orientation; normals were adjusted during manual initialization",
            "statement_status": "explicit user report; exact adjustment artifact unresolved",
            "roles": {}, "known_adjustment_record": "docs/studies/cave_geometry/reselected_orientation_correction_20261026.md",
            "physical_normal_sign_relation": "not established by file identity alone"}
        raw_fine = read_binary_ply(frozen["inputs"]["fine"]["path"])
        raw_coarse = read_binary_pcd(frozen["inputs"]["coarse"]["path"])
        native_n = np.column_stack([raw_fine[k] for k in ("nx", "ny", "nz")]).astype(float)
        native_normal, native_valid, native_lengths = normalized(native_n)
        lineage["native_fine"] = {"count": len(raw_fine), "valid_normal_count": int(native_valid.sum()),
            "normal_lengths": distribution(native_lengths[native_valid]), "used_by_solver": False}
        lineage["native_coarse"] = {"count": len(raw_coarse), "fields": list(raw_coarse.dtype.names), "has_native_normals": False}
        for role in ("coarse", "fine"):
            path = work/f"{role}_prepared.npz"
            sha = common.sha256_file(path)
            if manual_record["input_sha256"][str(path)] != sha or frozen["prepared_artifact_sha256"][role] != sha:
                raise ValueError("manual and automatic solver normal artifacts differ")
            prepared[role] = dict(np.load(path))
            lineage["roles"][role] = {"prepared_path": str(path), "prepared_sha256": sha,
                "manual_and_automatic_same_file_identity": True,
                "normal_estimation": "PCA on stored metric representative neighbors; not native PLY normals",
                "normal_orientation": frozen["recipe"]["preprocessing"]["normal_orientation"],
                "anchor_native_frame": prepared[role]["normal_anchor_native_m_frame"].tolist()}
        fn = prepared["fine"]["normal_vectors"]
        rows = prepared["fine"]["solver_original_rows"]
        valid = native_valid[rows]
        raw_dots = np.einsum("ij,ij->i", fn[valid], native_normal[rows][valid])
        lineage["native_vs_prepared_fine"] = {"solver_rows": len(rows), "valid_native_normals_on_solver_rows": int(valid.sum()),
            "orientation": signed_summary(raw_dots), "warning": "different estimation supports; not just a sign comparison"}
        np.savez_compressed(out/"native_vs_prepared_fine.npz", original_rows=rows, valid_native=valid,
                            signed_dot_on_valid_rows=raw_dots)
        # Verify actual exported normals at all fine solver rows for both poses.
        matrices = read(manual/"matrices_and_fit.json")
        exports = read(manual/"pcd_exports.json")
        for name, item in matrices.items():
            pcd = read_binary_pcd(exports[name]["path"])
            selected = pcd[len(raw_coarse)+rows]
            expected = native_n[rows] @ np.asarray(item["transform"])[:3, :3].T
            observed = np.column_stack([selected[k] for k in ("normal_x", "normal_y", "normal_z")])
            if not np.array_equal(selected["original_row"], rows) or not np.all(selected["source_id"] == 1):
                raise ValueError("export normal lineage row/source mismatch")
            if not np.allclose(expected, observed, atol=1e-7, rtol=1e-6):
                raise ValueError("exported fine normals are not simply rotated source normals")
            lineage.setdefault("manual_exports", {})[name] = {
                "checked_fine_solver_rows": len(rows), "matches_rotated_native_PLY_normals": True,
                "max_absolute_component_error": float(np.max(np.abs(expected-observed))),
                "does_not_represent_recomputed_solver_normals": True}
        common.write_json(out/"normal_lineage.json", lineage)
        local_summary, local_data = {}, {}
        frames = read(work/"workset_manifest.json")["independent_display_frames"]
        for role, arrays in prepared.items():
            local_summary[role], local_data[role] = local_audit(arrays, frozen["recipe"]["gicp"]["covariance_epsilon_dimensionless"])
            if role == "fine":
                xyz = np.column_stack([raw_fine[k] for k in ("x", "y", "z")]).astype(float)*.001
            else:
                raw_roi = read_binary_pcd(work/"working_copies/coarse_work_native.pcd")
                xyz = np.column_stack([raw_roi[k] for k in ("x", "y", "z")]).astype(float)
            local = (xyz-np.asarray(frames[role]["origin_m"])) @ np.asarray(frames[role]["basis_columns_uvn"])
            bounds = np.array([local[:, :2].min(0), local[:, :2].max(0)])
            del xyz, local
            local_summary[role]["point_context"] = point_context(out/f"{role}_point_context.csv", arrays,
                local_data[role], frames[role], bounds, frozen["recipe"]["preprocessing"]["normal_radius_m"])
            np.savez_compressed(out/f"{role}_local_edges.npz", **local_data[role])
        common.write_json(out/"local_consistency.json", local_summary)
        cross_summary, cross_data = {}, {}
        for name, item in matrices.items():
            cross_summary[name], cross_data[name] = cross_audit(prepared["fine"], prepared["coarse"], np.asarray(item["transform"]))
            np.savez_compressed(out/f"{name}_normal_nearest_diagnostic.npz", **cross_data[name])
        common.write_json(out/"manual_pose_normal_diagnostic.json", cross_summary)
        common.write_json(out/"synthetic_sign_validation.json", synthetic_sign_check(frozen["recipe"]))
        local_plot(out/"local_normal_arrows.png", prepared, local_data, frames)
        cross_plot(out/"cross_normal_diagnostic.png", prepared, matrices, cross_data, frames["coarse"])
        common.write_json(out/"input_bindings.json", {"sha256": checks, "workset": str(work),
            "baseline_run": str(baseline), "manual_diagnostic_run": str(manual)})
        common.write_json(out/"verification.json", {"status": "passed_technical_normal_audit_not_physical_correspondence",
            "bound_files_checked": len(checks), "manual_automatic_prepared_identity_verified": True,
            "SVD_reconstruction_all_solver_normals": True, "export_native_normal_rotation_checked": True,
            "real_features_extracted": False, "real_registration_executed": False,
            "input_hashes_unchanged": True})
        report_lines = ["# 法向来源与一致性核查", "", "本步只做输入追溯与诊断，没有修正法向或运行真实 FPFH/配准。", "",
            "## 来源", "", "人工 GICP 与自动 FPFH 绑定同一份 coarse/fine_prepared.npz，哈希一致。求解法向由代表点邻域重算，不读取原始 PLY 自带法向。",
            "人工整体 PCD 中的精侧法向来自原始 PLY，并随刚体矩阵旋转；已检查全部 2,419 个精侧求解行。导出法向与求解法向来源不同。",
            "用户关于人工阶段调整法向的说明保留；现存历史朝向修正记录明确描述左右重配引起刚体转向，没有独立法向翻转。尚未定位到另一份单独调整过且传给求解器的法向产物。", "",
            "## 单云局部诊断", "", "| 侧别 | 点数 | 邻域边数 | 图连通分量 | 点积为负的边 | 近反向边（夹角≥150°） |", "|---|---:|---:|---:|---:|---:|"]
        for role, s in local_summary.items():
            a = s["edge_orientation"]
            report_lines.append(f"| {role} | {s['points']} | {s['edges']} | {s['graph_component_count']} | {a['negative_count']} | {a['angle_bands']['30']['opposite_count']} |")
        for role, s in local_summary.items():
            c = s["point_context"]
            report_lines += ["", f"{role}：近反向边涉及 {c['flagged_points']} 点，其中 {c['flagged_near_work_uv_extrema']} 点靠近工作范围 u/v 极值（≤18 mm），{c['flagged_in_PCA_proxy_upper_quartile']} 点位于本云 PCA 比值上四分位，{c['flagged_below_10_other_neighbors']} 点少于 10 个其他邻居。图分量大小为 {s['component_sizes_descending']}。这些均为描述性分组，不是物理边界、纯曲率或错误标签。逐点原始行与支持情况见 *_point_context.csv。"]
        report_lines += ["", "边来自已保存的18 mm法向邻域并集；近反向边只是检查标记。曲率、混合面、边界和不同薄层均可能影响相邻法向，不能自动判作错误。", "",
            "## 人工候选下的跨云诊断（18 mm门限）", "", "| 候选 | 方向 | 门限内近邻数 | 点积中位数 | 近反向数（夹角≥150°） |", "|---|---|---:|---:|---:|"]
        for name, s in cross_summary.items():
            for direction in ("fine_to_coarse", "coarse_to_fine"):
                a = s[direction]["gates_m"]["0.018"]["all_nearest"]
                median = a["signed_dot"]["p50"] if a["count"] else None
                value = f"{median:.6f}" if median is not None else "未知"
                report_lines.append(f"| {name} | {direction} | {a['count']} | {value} | {a['angle_bands']['30']['opposite_count']} |")
        report_lines += ["", "9/18/36 mm门限、双向及互为最近邻子集全部见 manual_pose_normal_diagnostic.json。近邻不是实物逐点对应，人工候选不是真值。", "",
            "## 产物和限制", "", "normal_lineage.json 保存来源和身份；local_consistency.json 与 *_local_edges.npz 保存全部局部统计与索引；两张图分别展示独立单云观察轴中的法向和人工候选下的跨云点积。",
            "synthetic_sign_validation.json 只用明确合成曲面验证符号变化对 FPFH 的影响及现用 GICP 协方差的符号不变性，没有在真实数据上新增特征分支。",
            "没有改写任何原始/准备法向，没有自动估计新位姿。具体失败原因仍未通过符号对照验证。本步交付后停下等待用户核实。"]
        (out/"report.md").write_text("\n".join(report_lines)+"\n", encoding="utf-8")
        verify_hashes(checks)
        common.write_json(out/"completion.json", {"status": "normal_audit_ready_awaiting_user_review",
            "elapsed_seconds": time.perf_counter()-start, "input_hashes_unchanged": True,
            "normal_corrections_applied": False, "real_fpfh_or_registration_executed": False})
    except Exception:
        (out/"failure.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        seal(out)
    return out
