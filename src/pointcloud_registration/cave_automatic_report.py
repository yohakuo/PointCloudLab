"""Post-solve technical verification and review material; never initializes a solver."""
from __future__ import annotations

import csv
import itertools
from pathlib import Path
import time
import traceback

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree

from . import cave_workflow_common as common
from .cave_automatic_baseline import load_prepared, read, seal, snapshot, verify_hashes
from .transforms import apply_transform, transform_difference, validate_rigid_transform


def pose_difference(a, b, reference):
    angle, shift = transform_difference(a, b)
    displacement = np.linalg.norm(apply_transform(np.asarray([reference]), a) -
                                  apply_transform(np.asarray([reference]), b))
    return {"rotation_deg": angle, "translation_vector_difference_m": shift,
            "fixed_fine_reference_displacement_m": float(displacement)}


def verify_attempt(result, prepared, recipe, directory):
    """Reject manufactured poses and independently recalculate stored fit gates."""
    checks = {}
    for stage in ("ransac", "gicp"):
        matrix = result[stage + "_transform"]
        corr_path = Path(directory) / (stage + "_correspondences.npy")
        corr = np.load(corr_path) if corr_path.exists() else np.empty((0, 2), int)
        if matrix is None:
            checks[stage] = "no_estimate; not substituted with identity"
            if stage == "ransac" and len(corr):
                raise ValueError("RANSAC estimate absent despite saved correspondences")
            continue
        matrix = np.asarray(matrix)
        if not validate_rigid_transform(matrix)["valid"] or not len(corr):
            raise ValueError("pose without rigid matrix or correspondence support")
        if corr.ndim != 2 or corr.shape[1] != 2 or np.any(corr < 0):
            raise ValueError("invalid solver correspondence indices")
        if np.any(corr[:, 0] >= len(prepared["fine"]["solver_points_m"])) or np.any(corr[:, 1] >= len(prepared["coarse"]["solver_points_m"])):
            raise ValueError("correspondence index outside solver geometry")
        transformed = apply_transform(prepared["fine"]["solver_points_m"], matrix)
        for direction, source, target in (
                ("fine_to_coarse", transformed, prepared["coarse"]["solver_points_m"]),
                ("coarse_to_fine", prepared["coarse"]["solver_points_m"], transformed)):
            distances = cKDTree(target).query(source, workers=1)[0]
            saved = result[stage + "_fixed_fit"][direction]
            if saved["source_denominator"] != len(source):
                raise ValueError("metric denominator mismatch")
            for gate in saved["gates"]:
                mask = distances <= gate["threshold_m"]
                if np.count_nonzero(mask) != gate["inlier_count"]:
                    raise ValueError("fit gate count mismatch")
                if np.any(mask) and not np.isclose(np.sqrt(np.mean(distances[mask]**2)), gate["inlier_rmse_m"], atol=1e-12):
                    raise ValueError("fit gate RMSE mismatch")
        checks[stage] = "rigidity, correspondences, bidirectional gate counts and RMSE verified"
    if result["ransac_transform"] is None and result["gicp_transform"] is not None:
        raise ValueError("GICP cannot have a result without an automatic initial pose")
    return checks


def review_plot(path, prepared, poses, results, frame):
    """Use one fixed frame/range; missing automatic poses remain visibly blank."""
    origin, basis = np.asarray(frame["origin_m"]), np.asarray(frame["basis_columns_uvn"])
    local = lambda p: (p-origin) @ basis * 1000
    c = local(prepared["coarse"]["solver_points_m"])
    columns = [("Manual initial (context)", poses["reassigned_initial"]["transform"]),
               ("Manual GICP (context)", poses["reassigned_gicp"]["transform"])]
    columns += [(f"Auto seed {r['seed']}", r["gicp_transform"]) for r in results]
    transformed = [local(apply_transform(prepared["fine"]["solver_points_m"], np.asarray(t)))
                   for _, t in columns if t is not None]
    all_points = np.concatenate([c, *transformed])
    lo, hi = all_points.min(0), all_points.max(0)
    pad = np.maximum((hi-lo)*.07, 5)
    fig, axes = plt.subplots(3, len(columns), figsize=(19, 10), layout="constrained")
    for col, (title, t) in enumerate(columns):
        for row, (a, b) in enumerate(((0, 1), (0, 2), (1, 2))):
            ax = axes[row, col]
            ax.set_title(title, fontsize=10)
            if t is None:
                ax.text(.5, .5, "No RANSAC estimate\nGICP skipped\nPose remains unknown", ha="center", va="center", transform=ax.transAxes, color="#a23528")
                ax.set_axis_off()
                continue
            f = local(apply_transform(prepared["fine"]["solver_points_m"], np.asarray(t)))
            ax.scatter(c[:, a], c[:, b], s=3, c="#d8792c", alpha=.65, linewidths=0, label="FAST")
            ax.scatter(f[:, a], f[:, b], s=2, c="#168aab", alpha=.6, linewidths=0, label="INSPIRE")
            ax.set(xlim=(lo[a]-pad[a], hi[a]+pad[a]), ylim=(lo[b]-pad[b], hi[b]+pad[b]),
                   xlabel="uvn"[a]+" (mm)", ylabel="uvn"[b]+" (mm)")
            ax.set_aspect("equal", adjustable="box")
            ax.grid(alpha=.15)
            if row == 0:
                ax.legend(fontsize=8)
    fig.suptitle("Stage 3 | frozen 9-mm representatives | manual context is not ground truth\n"
                 "Automatic failures have no overlay; no identity or manual pose substitution", fontsize=12)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def report(out, run, manual_run, entry):
    out, run, manual_run = map(lambda p: Path(p).resolve(), (out, run, manual_run))
    out.mkdir(parents=True, exist_ok=False)
    try:
        snapshot(out, entry)
        common.write_json(out / "attempt.json", {"scope": "stage3 post-solve technical verification and review only",
            "baseline_run": str(run), "manual_diagnostic_run": str(manual_run), "manual_used_in_solver": False})
        baseline_checks = {str(run / name): value for name, value in read(run / "artifact_manifest.json").items()}
        verify_hashes(baseline_checks)
        bindings = read(run / "input_bindings.json")
        verify_hashes(bindings["sha256"])
        completion = read(run / "completion.json")
        recipe = read(run / "effective_recipe.json")
        prepared = load_prepared(bindings["workset"])
        results = [read(run / f"seed_{seed}/result.json") for seed in recipe["ransac"]["seeds"]]
        if [r["seed"] for r in results] != [42, 43, 44] or completion["seeds"] != [42, 43, 44]:
            raise ValueError("registered seeds changed")
        checks = {str(r["seed"]): verify_attempt(r, prepared, recipe, run / f"seed_{r['seed']}") for r in results}
        features = dict(np.load(run / "shared_features.npz"))
        matches = features["correspondences"]
        f, c = features["fine"].T, features["coarse"].T
        if not np.isfinite(f).all() or not np.isfinite(c).all():
            raise ValueError("nonfinite shared features")
        actual_distances = np.linalg.norm(f[matches[:, 0]]-c[matches[:, 1]], axis=1)
        nn = cKDTree(c).query(f, workers=1)[0]
        if not np.allclose(actual_distances, nn[matches[:, 0]], atol=1e-10):
            raise ValueError("saved feature pairs are not nearest-neighbor matches")
        # Only now read manual matrices for diagnostics; solving has already ended.
        manual_checks = {str(manual_run / name): value for name, value in read(manual_run / "artifact_manifest.json").items()}
        verify_hashes(manual_checks)
        manual = read(manual_run / "matrices_and_fit.json")
        manual_record = read(manual_run / "run.json")
        frozen = read(run / "frozen_configuration.json")
        for role in ("coarse", "fine"):
            path = str(Path(bindings["workset"]) / f"{role}_prepared.npz")
            if manual_record["input_sha256"][path] != frozen["prepared_artifact_sha256"][role]:
                raise ValueError("manual diagnostic used a different pointset")
        reference = np.mean(prepared["fine"]["solver_points_m"], axis=0)
        comparison = {"fixed_fine_reference_m": reference.tolist(), "reference_definition": "mean of fixed fine solver points",
            "automatic_pairwise": [], "automatic_to_manual_diagnostic_only": [],
            "feature_matches_under_manual_diagnostic_poses": {}}
        valid = [r for r in results if r["gicp_transform"] is not None]
        for a, b in itertools.combinations(valid, 2):
            comparison["automatic_pairwise"].append({"seeds": [a["seed"], b["seed"]],
                **pose_difference(np.asarray(a["gicp_transform"]), np.asarray(b["gicp_transform"]), reference)})
        for name, item in manual.items():
            matrix = np.asarray(item["transform"])
            if not validate_rigid_transform(matrix)["valid"]:
                raise ValueError("invalid manual diagnostic matrix")
            q = apply_transform(prepared["fine"]["solver_points_m"], matrix)
            distances = np.linalg.norm(q[matches[:, 0]] - prepared["coarse"]["solver_points_m"][matches[:, 1]], axis=1)
            gate = recipe["ransac"]["max_correspondence_distance_m"]
            comparison["feature_matches_under_manual_diagnostic_poses"][name] = {
                "denominator": len(matches), "gate_m": gate, "within_gate_count": int(np.count_nonzero(distances <= gate)),
                "interpretation": "manual-pose consistency diagnostic; not true/false match labels"}
            for result in valid:
                comparison["automatic_to_manual_diagnostic_only"].append({"seed": result["seed"], "manual_candidate": name,
                    **pose_difference(np.asarray(result["gicp_transform"]), matrix, reference)})
        comparison["unavailable_reason"] = "no automatic final poses" if not valid else None
        common.write_json(out / "pose_comparison.json", comparison)
        rows = []
        for result in results:
            process = read(run / f"seed_{result['seed']}/process.json")
            ransac = result.get("ransac", {})
            rows.append({"seed": result["seed"], "status": result["status"],
                "ransac_correspondences": ransac.get("correspondence_count"),
                "ransac_seconds": result.get("timings", {}).get("ransac_seconds"),
                "gicp_status": result.get("gicp", {}).get("status", "not_run_no_automatic_initial_pose"),
                "gicp_rmse_m": result.get("gicp", {}).get("inlier_rmse_m"),
                "process_wall_seconds": process["process_wall_seconds"]})
        with (out / "results.csv").open("x", newline="", encoding="utf-8-sig") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        frame = read(Path(bindings["workset"]) / "workset_manifest.json")["independent_display_frames"]["coarse"]
        review_plot(out / "three_view_review.png", prepared, manual, results, frame)
        common.write_json(out / "verification.json", {"status": "passed_technical_checks_not_localization",
            "baseline_artifacts_checked": len(baseline_checks), "input_bindings_checked": len(bindings["sha256"]),
            "manual_diagnostic_artifacts_checked": len(manual_checks), "attempts": checks,
            "shared_feature_nearest_matches_independently_checked": len(matches),
            "manual_read_only_after_all_three_solvers_finished": True, "stage4_executed": False})
        matching = read(run / "shared_features.json")["matching"]
        lines = ["# 第三阶段自动配准基线", "",
            f"在人工限定候选内，三次尝试中 {len(valid)}/3 次获得可交付的自动细化位姿；均保留原始日志与状态。",
            "没有独立真值；成功返回不等于位置正确。失败不证明本区域无法配准。", "",
            "| 种子 | RANSAC 空间对应数 | RANSAC 耗时/s | GICP |", "|---|---:|---:|---|"]
        for row in rows:
            seconds = row["ransac_seconds"]
            lines.append(f"| {row['seed']} | {row['ransac_correspondences']} | {seconds:.3f} | {row['gicp_status']} |" if seconds is not None else
                         f"| {row['seed']} | 未返回 | 未知 | {row['status']} |")
        lines += ["", "## 配置与实际行为", "",
            "复用 step20 的固定 9 mm 代表点与 18 mm 邻域法向、显式协方差；FPFH 半径 45 mm、最多 100 邻居。",
            "RANSAC 为无尺度四点刚体、13.5 mm 对应门限、边长比 0.9、最多 100000 次、置信度 0.999；单线程，种子 42/43/44，共享同一份特征与匹配。",
            f"严格互为最近邻 {matching['strict_mutual_count']} 对，原单向匹配 {matching['one_way_count']} 对，实际输入 {matching['actual_match_count']} 对；发生单向回退：{matching['one_way_fallback_observed']}。",
            "为明确记录回退，先用 Open3D correspondences_from_features 生成匹配，再调用 registration_ransac_based_on_correspondence；未改变已冻结匹配及 RANSAC 设置。",
            "自动求解未读取人工点对或人工位姿；人工选择候选区域是已知实验条件。人工矩阵只在求解完成后的本报告中作诊断。",
            "", "## 时间与证据", "",
            f"三次串行实验端到端 {completion['end_to_end_wall_seconds']:.3f} s，包括输入核验、子进程启动、特征、求解、评价及运行记录；不包含本报告生成。",
            "此前 step20 预处理/法向计算已复用，本次没有重算；其历史计算时间不虚记为零，也未计入本次端到端时间。共享特征耗时见源运行 shared_features.json，各次含启动的时间见 results.csv。",
            f"源运行：{run}", "",
            "verification.json 核查输入/产物哈希、失败状态和特征匹配最近邻；pose_comparison.json 保存可用的差异与人工位姿下的匹配一致性诊断。",
            "three_view_review.png 用统一 FAST 观察框显示两套人工上下文；缺失的自动位姿以空白状态栏表示，未用单位矩阵或人工位姿补齐。",
            "", "## 判断边界", "",
            "当前没有自动位姿时，旋转差、平移差和固定参考点位移均不可计算；空列表表示缺失，不表示三次一致或零误差。",
            "FPFH 匹配不足/回退与 RANSAC 失败是观察事实，具体原因尚未验证；不能归因到某个未经核验的数据处理环节。",
            "没有改参数追加试跑、FGR、完整南壁搜索、粗点替换或第四阶段整理。交付本阶段后等待用户核实。"]
        (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
        verify_hashes(baseline_checks)
        verify_hashes(bindings["sha256"])
    except Exception:
        (out / "failure.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        seal(out)
    return out
