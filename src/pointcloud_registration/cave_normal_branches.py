"""Controlled normal-sign ablation; solver inputs contain no manual pose or pairs."""
import copy
import csv
import itertools
from pathlib import Path
import sys
import time
import traceback

import numpy as np
from scipy.spatial import cKDTree
from . import cave_workflow_common as common
from .cave_automatic_baseline import (read, preflight, load_prepared, run_worker, snapshot, seal, verify_hashes)
from .cave_automatic_report import verify_attempt, pose_difference
from .transforms import apply_transform

BRANCHES = {"pp": (1, 1), "pm": (1, -1), "mp": (-1, 1), "mm": (-1, -1)}


def signed_prepared(original, signs):
    if tuple(signs) not in BRANCHES.values():
        raise ValueError("two signs, each +1 or -1, required")
    result = {}
    for role, sign in zip(("coarse", "fine"), signs):
        result[role] = {key: value.copy() for key, value in original[role].items()}
        result[role]["normal_vectors"] *= sign
    return result


def verify_derived(original, derived, signs):
    for role, sign in zip(("coarse", "fine"), signs):
        if set(original[role]) != set(derived[role]):
            raise ValueError("prepared keys changed")
        for key, value in original[role].items():
            expected = value * sign if key == "normal_vectors" else value
            if not np.array_equal(derived[role][key], expected, equal_nan=True):
                raise ValueError("unregistered prepared change: " + role + "/" + key)


def run_branches(out, work, frozen_path, verification, audit_run, authorization, entry):
    out = Path(out).resolve(); out.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    try:
        snapshot(out, entry)
        common.write_json(out/"attempt.json", {"command": [sys.executable, *sys.argv], "user_instruction": authorization,
            "manual_pose_or_pairs_read_by_solver": False, "scope": "four global sign branches; other settings unchanged"})
        frozen, _, checks = preflight(work, frozen_path, verification)
        audit_run = Path(audit_run).resolve()
        audit_checks = {str(audit_run/k): v for k,v in read(audit_run/"artifact_manifest.json").items()}
        verify_hashes(audit_checks)
        if read(audit_run/"completion.json")["status"] != "normal_audit_ready_awaiting_user_review":
            raise ValueError("completed normal audit required")
        audit_bindings = read(audit_run/"input_bindings.json")
        if Path(audit_bindings["workset"]).resolve() != Path(work).resolve():
            raise ValueError("audit workset mismatch")
        checks.update(audit_checks)
        common.write_json(out/"input_bindings.json", {"sha256": checks, "workset": str(Path(work).resolve()),
            "audit_run": str(audit_run), "strict_independent_holdout": None})
        common.write_json(out/"parent_frozen_configuration.json", frozen)
        original = load_prepared(work)
        for name, signs in BRANCHES.items():
            directory = out/name; directory.mkdir()
            inputs = directory/"prepared_inputs"; inputs.mkdir()
            prepared = signed_prepared(original, signs)
            verify_derived(original, prepared, signs)
            for role in ("coarse", "fine"):
                np.savez_compressed(inputs/f"{role}_prepared.npz", **prepared[role])
            recipe = copy.deepcopy(frozen["recipe"])
            recipe["ransac"]["normal_sign_branch_search"] = True
            common.write_json(directory/"effective_recipe.json", recipe)
            common.write_json(directory/"derived_configuration.json", {"schema": "pointcloudlab.cave_normal_sign_branch.v1",
                "parent_frozen_sha256": common.sha256_file(frozen_path), "branch": name,
                "signs_FAST_INSPIRE": list(signs), "normal_vectors_only_changed": True,
                "prepared_sha256": {role: common.sha256_file(inputs/f"{role}_prepared.npz") for role in ("coarse", "fine")},
                "recipe": recipe, "manual_pose_or_pairs_used": False})
            limit = recipe["execution"]["timeout_seconds_per_critical_task"]
            print("Features branch " + name, flush=True)
            run_worker(directory, inputs, "features", limit)
            hashes = {str(p):common.sha256_file(p) for p in [directory/"shared_features.npz", *inputs.glob("*.npz")]}
            for seed in recipe["ransac"]["seeds"]:
                (directory/f"seed_{seed}").mkdir()
                print(f"Solving branch {name}, seed {seed}", flush=True)
                run_worker(directory, inputs, "seed", limit, seed)
                verify_hashes(hashes)
                print(read(directory/f"seed_{seed}/result.json")["status"], flush=True)
        verify_hashes(checks)
        common.write_json(out/"completion.json", {"status": "twelve_attempts_recorded", "branches": list(BRANCHES),
            "seeds_per_branch": [42,43,44], "attempt_count": 12, "wall_seconds": time.perf_counter()-start,
            "input_hashes_unchanged": True, "local_normals_repaired": False, "pose_accuracy_confirmed": False})
    except Exception:
        (out/"failure.txt").write_text(traceback.format_exc(), encoding="utf-8"); raise
    finally:
        seal(out)
    return out


def branch_report(out, run, manual, entry):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out, run, manual = [Path(p).resolve() for p in (out, run, manual)]
    out.mkdir(parents=True, exist_ok=False)
    try:
        snapshot(out, entry)
        checks = {str(run/k):v for k,v in read(run/"artifact_manifest.json").items()}
        verify_hashes(checks)
        bindings = read(run/"input_bindings.json"); verify_hashes(bindings["sha256"])
        original = load_prepared(bindings["workset"])
        parent = read(run/"parent_frozen_configuration.json")
        rows, results, technical = [], [], {}
        for name, signs in BRANCHES.items():
            directory = run/name
            prepared = load_prepared(directory/"prepared_inputs")
            verify_derived(original, prepared, signs)
            recipe = read(directory/"effective_recipe.json")
            expected = copy.deepcopy(parent["recipe"]); expected["ransac"]["normal_sign_branch_search"] = True
            if recipe != expected:
                raise ValueError("non-sign recipe changed")
            features = dict(np.load(directory/"shared_features.npz"))
            pairs = features["correspondences"]
            actual = np.linalg.norm(features["fine"].T[pairs[:,0]] - features["coarse"].T[pairs[:,1]], axis=1)
            nearest = cKDTree(features["coarse"].T).query(features["fine"].T,workers=1)[0]
            if not np.allclose(actual, nearest[pairs[:,0]],atol=1e-10):
                raise ValueError("non-nearest feature match")
            matching = read(directory/"shared_features.json")["matching"]
            for seed in (42,43,44):
                result = read(directory/f"seed_{seed}/result.json")
                technical[f"{name}_{seed}"] = verify_attempt(result, prepared, recipe, directory/f"seed_{seed}")
                if result["seed"] != seed or result["manual_pairs_or_poses_read"]:
                    raise ValueError("seed or manual-leak contract failed")
                result = dict(result, branch=name, identifier=f"{name}_{seed}")
                results.append(result)
                row = {"branch":name,"FAST_sign":signs[0],"INSPIRE_sign":signs[1],"seed":seed,
                    "strict_mutual_matches":matching["strict_mutual_count"],"actual_matches":matching["actual_match_count"],
                    "fallback":matching["one_way_fallback_observed"],"status":result["status"],
                    "ransac_correspondences":result.get("ransac",{}).get("correspondence_count"),
                    "ransac_seconds":result.get("timings",{}).get("ransac_seconds"),
                    "gicp_seconds":result.get("timings",{}).get("gicp_seconds"),
                    "gicp_rmse_mm":None,"fine_to_coarse_18mm_fraction":None,"coarse_to_fine_18mm_fraction":None}
                if result["gicp_transform"] is not None:
                    row["gicp_rmse_mm"] = result["gicp"]["inlier_rmse_m"]*1000
                    for direction in ("fine_to_coarse","coarse_to_fine"):
                        row[direction+"_18mm_fraction"] = result["gicp_fixed_fit"][direction]["gates"][1]["inlier_fraction"]
                rows.append(row)
        if len(rows)!=12: raise ValueError("missing attempt")
        with (out/"results.csv").open("x",newline="",encoding="utf-8-sig") as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        common.write_json(out/"all_results.json",results)
        # Solving is complete before reading manual poses for comparison.
        manual_checks={str(manual/k):v for k,v in read(manual/"artifact_manifest.json").items()};verify_hashes(manual_checks)
        poses=read(manual/"matrices_and_fit.json")
        record=read(manual/"run.json")
        for role in ("coarse","fine"):
            if record["input_sha256"][str(Path(bindings["workset"])/f"{role}_prepared.npz")] != parent["prepared_artifact_sha256"][role]:
                raise ValueError("manual reference pointset mismatch")
        valid=[r for r in results if r["gicp_transform"] is not None]
        reference=original["fine"]["solver_points_m"].mean(0)
        feature_diagnostic={}
        for branch in BRANCHES:
            features=dict(np.load(run/branch/"shared_features.npz"));pairs=features["correspondences"]
            feature_diagnostic[branch]={}
            for name,item in poses.items():
                transformed=apply_transform(original["fine"]["solver_points_m"],np.array(item["transform"]))
                distances=np.linalg.norm(transformed[pairs[:,0]]-original["coarse"]["solver_points_m"][pairs[:,1]],axis=1)
                feature_diagnostic[branch][name]={"denominator":len(pairs),
                    "within_gate_counts":{str(g):int(np.count_nonzero(distances<=g)) for g in (.0135,.018,.036)},
                    "warning":"manual-candidate consistency only; not true/false match labels"}
        common.write_json(out/"feature_manual_diagnostic.json",feature_diagnostic)
        comparisons=[]
        for a,b in itertools.combinations(valid,2):
            comparisons.append({"a":a["identifier"],"b":b["identifier"],**pose_difference(np.array(a["gicp_transform"]),np.array(b["gicp_transform"]),reference)})
        manual_comparison=[{"automatic":r["identifier"],"manual":name,
            **pose_difference(np.array(r["gicp_transform"]),np.array(item["transform"]),reference)} for r in valid for name,item in poses.items()]
        common.write_json(out/"pose_differences.json",{"fixed_fine_reference_m":reference.tolist(),"automatic_pairwise":comparisons,
            "manual_diagnostic_only":manual_comparison,"manual_is_ground_truth":False})
        frame=read(Path(bindings["workset"])/"workset_manifest.json")["independent_display_frames"]["coarse"]
        origin=np.array(frame["origin_m"]);basis=np.array(frame["basis_columns_uvn"])
        local=lambda q:(q-origin)@basis*1000
        cq=local(original["coarse"]["solver_points_m"])
        limits=np.concatenate([cq,*[local(apply_transform(original["fine"]["solver_points_m"],np.array(r["gicp_transform"]))) for r in valid]])
        lo,hi=limits.min(0),limits.max(0);pad=np.maximum((hi-lo)*.05,5)
        for branch in BRANCHES:
            subset=[r for r in results if r["branch"]==branch]
            fig,axes=plt.subplots(3,3,figsize=(12,10),layout="constrained")
            for col,r in enumerate(subset):
                for row,(i,j) in enumerate(((0,1),(0,2),(1,2))):
                    ax=axes[row,col];ax.set_title(r["identifier"])
                    if r["gicp_transform"] is None:
                        ax.text(.5,.5,"No automatic pose\nGICP skipped",ha="center",va="center",transform=ax.transAxes);ax.set_axis_off();continue
                    fq=local(apply_transform(original["fine"]["solver_points_m"],np.array(r["gicp_transform"])))
                    ax.scatter(cq[:,i],cq[:,j],s=3,c="#d8792c",alpha=.6,linewidths=0)
                    ax.scatter(fq[:,i],fq[:,j],s=2,c="#168aab",alpha=.6,linewidths=0)
                    ax.set(xlim=(lo[i]-pad[i],hi[i]+pad[i]),ylim=(lo[j]-pad[j],hi[j]+pad[j]),xlabel="uvn"[i]+" (mm)",ylabel="uvn"[j]+" (mm)")
                    ax.set_aspect("equal",adjustable="box")
            fig.suptitle(f"Global normal signs FAST/INSPIRE: {BRANCHES[branch]} | fixed 9-mm representatives\nFit only; no independent localization truth")
            fig.savefig(out/f"{branch}_three_views.png",dpi=150);plt.close(fig)
        common.write_json(out/"verification.json",{"status":"passed_controlled_sign_ablation_not_absolute_accuracy",
            "run_artifacts_checked":len(checks),"input_bindings_checked":len(bindings["sha256"]),"attempts":technical,
            "all_other_prepared_arrays_identical":True,"non_sign_parameters_identical":True,"manual_only_read_post_solve":True})
        lines=["# 四种法向符号分支自动初值对照","",f"12 次尝试中 {len(valid)} 次得到 GICP 返回候选；不等于真实定位成功。","",
            "| FAST/INSPIRE | 种子 | 严格互配 | RANSAC 对应数 | GICP RMSE/mm | 状态 |","|---|---:|---:|---:|---:|---|"]
        for r in rows:
            rmse=f"{r['gicp_rmse_mm']:.3f}" if r['gicp_rmse_mm'] is not None else "—"
            lines.append(f"| {r['branch']} | {r['seed']} | {r['strict_mutual_matches']} | {r['ransac_correspondences']} | {rmse} | {r['status']} |")
        lines += ["","pp=(+,+)，pm=(+,-)，mp=(-,+)，mm=(-,-)，顺序为 FAST/INSPIRE。",
            "仅翻转法向向量；XYZ、原始行、邻域及 GICP 协方差逐元素保持一致。每分支独立重算 FPFH，共享给三个种子。匹配回退策略、13.5 mm 粗配准门限、18 mm GICP 门限及迭代预算保持原值。",
            "分支/种子均完整保留，没有人工位姿输入求解。人工候选仅在全部求解完成后比较，不是真值。12次不是独立复测。",
            "feature_manual_diagnostic.json 保存各分支匹配在两个人工候选下的 13.5/18/36 mm 一致性计数；只属事后诊断，不反馈至求解。",
            "所有矩阵与双向距离分位数、9/18/36 mm 门限指标在 all_results.json，耗时与分母在 results.csv 和逐次日志中。",
            "候选间旋转差、平移向量差及固定精侧参考点位移见 pose_differences.json；多解不能据低残差宣称唯一位置。",
            f"原始运行：{run}","","四张三视图使用统一坐标框；缺失位姿留空，没有单位矩阵补位。全局符号对照不修复之前标记的少量局部问题，也未扩展到完整南壁搜索或最终粗点替换。"]
        (out/"report.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
        verify_hashes(checks);verify_hashes(bindings["sha256"])
        common.write_json(out/"completion.json",{"status":"sign_ablation_report_ready","attempts":12,"returned_gicp_candidates":len(valid)})
    except Exception:
        (out/"failure.txt").write_text(traceback.format_exc(),encoding="utf-8");raise
    finally:seal(out)
    return out
