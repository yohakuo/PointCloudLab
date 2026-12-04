"""Stage-3 FPFH/RANSAC/GICP with a pose-free solver and separate reporting.

Workers consume only prepared geometry, recipe, and feature correspondences.
Manual poses are read exclusively by the post-solve report function.
"""
from __future__ import annotations

import copy
import csv
from datetime import datetime
import itertools
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import traceback

import numpy as np
import open3d as o3d

from . import cave_workflow_common as common
from .cave_configuration import fixed_fit_metrics, validate_recipe
from .cave_manual_initialization import run_gicp
from .transforms import apply_transform, transform_difference, validate_rigid_transform


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def verify_hashes(checks):
    for path, expected in checks.items():
        if common.sha256_file(Path(path)) != expected:
            raise ValueError("input hash mismatch: " + str(path))


def preflight(workset, frozen_path, verification):
    """Validate the adopted data/configuration without opening any manual pairs."""
    workset, frozen_path, verification = map(lambda p: Path(p).resolve(), (workset, frozen_path, verification))
    frozen = read(frozen_path)
    recipe = frozen["recipe"]
    proposal_path = workset / "configuration_proposal.json"
    proposal = read(proposal_path)
    manifest_path = workset / "workset_manifest.json"
    manifest = read(manifest_path)
    if frozen.get("schema") != "pointcloudlab.cave_frozen_configuration.v1":
        raise ValueError("unknown frozen configuration")
    if not frozen["parameters_frozen"] or not recipe["parameters_frozen"]:
        raise ValueError("adopted frozen recipe required")
    draft = copy.deepcopy(recipe)
    draft["parameters_frozen"] = False
    validate_recipe(draft)
    expected_recipe = copy.deepcopy(proposal["recipe"])
    expected_recipe.update(status="adopted_for_this_preexperiment", parameters_frozen=True)
    if expected_recipe != recipe or Path(frozen["source_proposal_directory"]).resolve() != workset:
        raise ValueError("frozen recipe/workset mismatch")
    for key in ("source_recipe_sha256", "target_review_sha256", "selection_sha256", "candidate_sha256",
                "fine_input_sha256", "workset_manifest_sha256", "prepared_artifact_sha256"):
        if frozen[key] != proposal[key]:
            raise ValueError("frozen workset binding mismatch: " + key)
    verification_data = read(verification)
    if verification_data["status"] != "passed" or Path(verification_data["run"]).resolve() != workset:
        raise ValueError("passed step21 verification for this workset required")
    checks = {str(frozen_path): common.sha256_file(frozen_path),
              str(verification): common.sha256_file(verification),
              str(proposal_path): frozen["source_proposal_sha256"],
              str(workset / "artifact_manifest.json"): frozen["source_artifact_manifest_sha256"],
              str(manifest_path): frozen["workset_manifest_sha256"]}
    checks.update({str(workset / name): digest for name, digest in read(workset / "artifact_manifest.json").items()})
    checks.update({spec["path"]: spec["sha256"] for spec in frozen["inputs"].values()})
    verify_hashes(checks)
    for role in ("coarse", "fine"):
        path = workset / f"{role}_prepared.npz"
        if common.sha256_file(path) != frozen["prepared_artifact_sha256"][role]:
            raise ValueError("prepared geometry changed")
        with np.load(path) as a:
            q, normals = a["solver_points_m"], a["normal_vectors"]
            if len(q) < recipe["ransac"]["ransac_n"] or not np.isfinite(q).all():
                raise ValueError("insufficient/nonfinite solver geometry")
            if not np.all(np.diff(a["solver_original_rows"]) > 0):
                raise ValueError("solver point order changed")
            if normals.shape != q.shape or not np.allclose(np.linalg.norm(normals, axis=1), 1):
                raise ValueError("invalid frozen normals")
    return frozen, manifest, checks


def cloud(arrays):
    result = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(arrays["solver_points_m"]))
    result.normals = o3d.utility.Vector3dVector(arrays["normal_vectors"])
    return result


def load_prepared(workset):
    return {role: dict(np.load(Path(workset) / f"{role}_prepared.npz", allow_pickle=False))
            for role in ("fine", "coarse")}


def extract_features(prepared, recipe):
    features, timings = {}, {}
    p = recipe["preprocessing"]
    for role, arrays in prepared.items():
        start = time.perf_counter()
        feature = o3d.pipelines.registration.compute_fpfh_feature(
            cloud(arrays), o3d.geometry.KDTreeSearchParamHybrid(
                radius=p["feature_radius_m"], max_nn=p["feature_max_nn_including_self"]))
        features[role] = np.asarray(feature.data).copy()
        timings[role + "_fpfh_seconds"] = time.perf_counter() - start
        if features[role].shape != (33, len(arrays["solver_points_m"])) or not np.isfinite(features[role]).all():
            raise ValueError("invalid FPFH output")
    return features, timings


def feature_object(values):
    feature = o3d.pipelines.registration.Feature()
    feature.data = np.asarray(values, dtype=float)
    return feature


def feature_matches(features):
    """Expose Open3D's actual matching/fallback instead of hiding it in RANSAC."""
    reg = o3d.pipelines.registration
    f, c = [feature_object(features[role]) for role in ("fine", "coarse")]
    one_way = np.asarray(reg.correspondences_from_features(f, c, False)).copy()
    reverse = np.asarray(reg.correspondences_from_features(c, f, False)).copy()
    reverse_map = {int(a): int(b) for a, b in reverse}
    strict = np.asarray([pair for pair in one_way if reverse_map.get(int(pair[1])) == pair[0]], dtype=np.int32).reshape(-1, 2)
    actual = np.asarray(reg.correspondences_from_features(f, c, True)).copy()
    fallback = len(actual) != len(strict) or not np.array_equal(actual, strict)
    return actual, {"one_way_count": len(one_way), "strict_mutual_count": len(strict),
                    "actual_match_count": len(actual), "mutual_filter_requested": True,
                    "native_default_mutual_consistency_ratio": 0.1, "one_way_fallback_observed": fallback,
                    "api": "correspondences_from_features, then registration_ransac_based_on_correspondence"}


def ransac(prepared, matches, recipe, seed):
    r = recipe["ransac"]
    if len(matches) < r["ransac_n"]:
        return None, {"status": "insufficient_feature_matches", "correspondence_count": 0}, np.empty((0, 2), int)
    reg = o3d.pipelines.registration
    o3d.utility.random.seed(int(seed))
    result = reg.registration_ransac_based_on_correspondence(
        cloud(prepared["fine"]), cloud(prepared["coarse"]), o3d.utility.Vector2iVector(matches),
        r["max_correspondence_distance_m"], reg.TransformationEstimationPointToPoint(with_scaling=False),
        r["ransac_n"], [reg.CorrespondenceCheckerBasedOnEdgeLength(r["edge_length_checker"]),
                        reg.CorrespondenceCheckerBasedOnDistance(r["max_correspondence_distance_m"])],
        reg.RANSACConvergenceCriteria(max_iteration=r["max_iteration"], confidence=r["confidence"]))
    raw_matrix = np.asarray(result.transformation).copy()
    count = len(result.correspondence_set)
    valid = validate_rigid_transform(raw_matrix)
    accepted = count >= r["ransac_n"] and valid["valid"]
    info = {"status": "returned_candidate_not_localization_proof" if accepted else "no_usable_ransac_candidate",
            "correspondence_count": count, "fitness": float(result.fitness),
            "inlier_rmse_m": float(result.inlier_rmse) if count else None,
            "rigid_validation": valid,
            "raw_library_transform_diagnostic_only": raw_matrix.tolist(),
            "stop_reason": "native API returned; iteration count and stopping branch not exposed",
            "criteria": {"max_iteration": r["max_iteration"], "confidence": r["confidence"]}}
    # The native zero-correspondence identity is never promoted to an estimate.
    return raw_matrix if accepted else None, info, np.asarray(result.correspondence_set).copy()


def worker(run, workset, task, seed=None):
    run = Path(run)
    recipe = read(run / "effective_recipe.json")
    prepared = load_prepared(workset)
    if task == "features":
        start = time.perf_counter()
        features, timings = extract_features(prepared, recipe)
        matches, matching = feature_matches(features)
        np.savez_compressed(run / "shared_features.npz", **features, correspondences=matches)
        common.write_json(run / "shared_features.json", {"timings": timings, "matching": matching,
            "feature_and_matching_seconds": time.perf_counter() - start,
            "normal_estimation": "reused prepared normals from explicit workset; not recomputed",
            "preprocessing": "reused frozen step20 solver points; not rerun",
            "manual_pairs_or_poses_read": False})
        return
    out = run / f"seed_{seed}"
    start = time.perf_counter()
    result = {"seed": seed, "status": "started", "ransac_transform": None, "gicp_transform": None,
              "manual_pairs_or_poses_read": False, "timings": {}}
    try:
        matches = np.load(run / "shared_features.npz")["correspondences"]
        t = time.perf_counter()
        coarse, info, corr = ransac(prepared, matches, recipe, seed)
        result["timings"]["ransac_seconds"] = time.perf_counter() - t
        result["ransac"] = info
        np.save(out / "ransac_correspondences.npy", corr)
        if coarse is None:
            result["status"] = "ransac_failed_gicp_skipped"
        else:
            result["ransac_transform"] = coarse.tolist()
            t = time.perf_counter()
            refined, gicp, corr = run_gicp(prepared["fine"], prepared["coarse"], coarse, recipe, debug=True)
            result["timings"]["gicp_seconds"] = time.perf_counter() - t
            result["gicp"] = gicp
            np.save(out / "gicp_correspondences.npy", corr)
            if len(corr):
                result["gicp_transform"] = refined.tolist()
                result["status"] = "completed_fit_only_pose_unverified"
            else:
                result["status"] = "gicp_no_correspondences"
            t = time.perf_counter()
            for name in ("ransac", "gicp"):
                matrix = result[name + "_transform"]
                if matrix is not None:
                    result[name + "_fixed_fit"] = fixed_fit_metrics(prepared["fine"]["solver_points_m"],
                        prepared["coarse"]["solver_points_m"], np.asarray(matrix), recipe["evaluation"]["gates_m"])
            result["timings"]["fixed_evaluation_seconds"] = time.perf_counter() - t
    except Exception:
        result["status"] = "exception"
        (out / "failure.txt").write_text(traceback.format_exc(), encoding="utf-8")
    result["timings"]["worker_solve_and_evaluation_seconds"] = time.perf_counter() - start
    common.write_json(out / "result.json", result)


def run_worker(run, workset, task, timeout, seed=None):
    out = Path(run) if task == "features" else Path(run) / f"seed_{seed}"
    command = [sys.executable, "-B", "-m", "pointcloud_registration.cave_automatic_baseline",
               "--worker", task, "--run", str(run), "--workset", str(workset)]
    if seed is not None:
        command += ["--seed", str(seed)]
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    start = time.perf_counter()
    try:
        with (out / "worker.log").open("xb") as stream:
            completed = subprocess.run(command, env=env, cwd=common.ROOT, stdout=stream,
                                       stderr=subprocess.STDOUT, timeout=timeout)
        status = "returned" if completed.returncode == 0 else "process_failed"
        exit_code = completed.returncode
    except subprocess.TimeoutExpired:
        status, exit_code = "timeout", None
    common.write_json(out / "process.json", {"command": command, "status": status, "exit_code": exit_code,
        "timeout_seconds": timeout, "process_wall_seconds": time.perf_counter() - start})
    if task == "features" and status != "returned":
        raise RuntimeError("feature worker failed: " + status)
    if seed is not None and not (out / "result.json").exists():
        common.write_json(out / "result.json", {"seed": seed, "status": status,
            "ransac_transform": None, "gicp_transform": None, "manual_pairs_or_poses_read": False})


def snapshot(out, entry):
    sources = sorted((common.ROOT / "src/pointcloud_registration").rglob("*.py")) + [Path(entry)]
    hashes = common.snapshot_sources(out, sources)
    status = common.git("status", "--porcelain=v1", "--untracked-files=all")
    (out / "git_status.txt").write_bytes(status)
    common.write_json(out / "code_state.json", {"git_head": common.git("rev-parse", "HEAD").decode().strip(),
        "working_tree_clean": not bool(status.strip()), "source_sha256": hashes,
        "python": sys.version, "numpy": np.__version__, "open3d": o3d.__version__,
        "threads": {key: os.environ.get(key) for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS")}})


def seal(out):
    common.write_json(out / "artifact_manifest.json", {str(p.relative_to(out)): common.sha256_file(p)
        for p in sorted(out.rglob("*")) if p.is_file() and p.name != "artifact_manifest.json"})


def run_baseline(out, workset, frozen_path, verification, authorization, entry):
    start = time.perf_counter()
    out = Path(out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    try:
        snapshot(out, entry)
        common.write_json(out / "attempt.json", {"at": datetime.now(common.TZ).isoformat(),
            "command": [sys.executable, *sys.argv], "user_instruction": authorization,
            "stage": 3, "stage4_authorized": False, "manual_inputs_read_by_solver": False})
        t = time.perf_counter()
        frozen, manifest, checks = preflight(workset, frozen_path, verification)
        input_check_seconds = time.perf_counter() - t
        common.write_json(out / "input_bindings.json", {"workset": str(Path(workset).resolve()),
            "sha256": checks, "manual_candidate_region": True, "strict_independent_holdout": None})
        common.write_json(out / "effective_recipe.json", frozen["recipe"])
        common.write_json(out / "frozen_configuration.json", frozen)
        limit = frozen["recipe"]["execution"]["timeout_seconds_per_critical_task"]
        run_worker(out, workset, "features", limit)
        feature_sha = common.sha256_file(out / "shared_features.npz")
        for seed in frozen["recipe"]["ransac"]["seeds"]:
            print(f"Starting automatic seed {seed}", flush=True)
            (out / f"seed_{seed}").mkdir()
            run_worker(out, workset, "seed", limit, seed)
            print(read(out / f"seed_{seed}/result.json")["status"], flush=True)
            if common.sha256_file(out / "shared_features.npz") != feature_sha:
                raise ValueError("shared features changed between seeds")
        verify_hashes(checks)
        common.write_json(out / "completion.json", {"status": "three_attempts_recorded_pending_review",
            "seeds": [42, 43, 44], "input_hashes_unchanged": True, "shared_features_sha256": feature_sha,
            "input_check_seconds": input_check_seconds, "end_to_end_wall_seconds": time.perf_counter() - start,
            "reused_preprocessing_cost_included": False, "stage4_executed": False,
            "pose_accuracy_confirmed": False})
    except Exception:
        (out / "failure.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
    finally:
        seal(out)
    return out


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Private isolated automatic-baseline workers")
    parser.add_argument("--worker", choices=("features", "seed"), required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--workset", type=Path, required=True)
    parser.add_argument("--seed", type=int, choices=(42, 43, 44))
    args = parser.parse_args()
    worker(args.run, args.workset, args.worker, args.seed)
