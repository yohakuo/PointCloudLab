"""Stage-2 configuration freezing, 2D manual-picking catalog creation, archived pair import, and verification."""

from __future__ import annotations

import copy
from datetime import datetime
import json
from pathlib import Path
import re
import shutil
import sys
import time

import numpy as np

from . import cave_workflow_common as common
from .cave_configuration import validate_recipe
from .cave_manual_initialization import map_archived_pairs_to_catalog
from .cave_manual_picker_page import ASSETS, write_page
from .cave_pcd_export import read_binary_pcd, read_binary_ply


def validate_source(source: Path):
    source = Path(source).resolve()
    manifest = common.read_json(source / "artifact_manifest.json")
    for name, digest in manifest.items():
        if common.sha256_file(source / name) != digest:
            raise ValueError("source artifact changed: " + name)
    cfg = common.read_json(source / "configuration_proposal.json")
    work = common.read_json(source / "workset_manifest.json")
    validate_recipe(cfg["recipe"])
    if cfg["parameters_frozen"] or cfg["recipe"]["parameters_frozen"]:
        raise ValueError("expected unadopted source proposal")
    if cfg["workset_manifest_sha256"] != common.sha256_file(source / "workset_manifest.json"):
        raise ValueError("workset manifest mismatch")
    if cfg["candidate_sha256"] != common.sha256_file(Path(work["work_copies"]["coarse"]["path"])):
        raise ValueError("coarse workcopy mismatch")
    if cfg["fine_input_sha256"] != common.sha256_file(common.ROOT / "data/raw/20260921_南壁右下小佛像.ply"):
        raise ValueError("fine raw input mismatch")
    selection_path = common.bound_input(
        work["selection_path"],
        cfg["selection_sha256"],
        common.CURRENT_SELECTION_ARCHIVE / "user_selection_original.json",
    )
    if cfg["selection_sha256"] != common.sha256_file(selection_path):
        raise ValueError("selection mismatch")
    if cfg["target_review_sha256"] != common.sha256_file(Path(work["target_review_path"])):
        raise ValueError("target review mismatch")
    for role, name in (("coarse", "coarse_prepared.npz"), ("fine", "fine_prepared.npz")):
        if cfg["prepared_artifact_sha256"][role] != common.sha256_file(source / name):
            raise ValueError(role + " prepared mismatch")
    return cfg, work


def rgb_hex_coarse(raw):
    packed = np.asarray(raw["rgb"], dtype=np.uint32)
    return [f"#{v & 0xffffff:06x}" for v in packed]


def display_cloud(raw, rows, frame, *, coarse=False, parent=None):
    q = raw[rows]
    xyz = np.column_stack([q[k] for k in ("x", "y", "z")]).astype(np.float64)
    if not coarse:
        xyz *= 0.001
    origin = np.asarray(frame["origin_m"], dtype=np.float64)
    basis = np.asarray(frame["basis_columns_uvn"], dtype=np.float64)
    local = np.round((xyz - origin) @ basis * 1000, 3)
    if coarse:
        colors = rgb_hex_coarse(q)
    else:
        colors = [f"#{r:02x}{g:02x}{b:02x}" for r, g, b in zip(q["red"], q["green"], q["blue"])]
    data = {
        "original_rows": rows.tolist(),
        "xyz_m": xyz.tolist(),
        "uvn_mm": local.tolist(),
        "rgb_hex": colors,
    }
    if coarse:
        data["parent_rows"] = parent[rows].tolist()
    return data


def import_archived_pairs(out: Path, source_path: Path, packet: dict, frozen: dict, statement: str):
    source_path = Path(source_path).resolve()
    pair = common.read_json(source_path)
    receipt_path = source_path.parent / "receipt.json"
    validation_path = source_path.parent / "technical_validation.json"
    receipt = common.read_json(receipt_path)
    validation = common.read_json(validation_path)
    if receipt["sha256"] != common.sha256_file(source_path):
        raise ValueError("archived pair receipt hash mismatch")
    if (
        validation["source_pairs_sha256"] != common.sha256_file(source_path)
        or validation["status"] != "technical_checks_passed_physical_correspondence_unverified"
        or validation["packet_id"] != pair["packet_id"]
        or validation["pair_count"] != len(pair["correspondences"])
        or validation["catalog_binding_original_rows_coordinates_parent_map_rows"] != "pass"
        or validation["input_and_prepared_hashes"] != "pass"
    ):
        raise ValueError("archived pair technical validation does not match submission")
    old_frozen_path = source_path.parent / "frozen_configuration.json"
    old_frozen = common.read_json(old_frozen_path)
    if common.sha256_file(old_frozen_path) != pair["binding"]["frozen_configuration_sha256"]:
        raise ValueError("archived frozen configuration hash mismatch")
    if old_frozen["recipe"] != frozen["recipe"]:
        raise ValueError("archived and rebuilt frozen recipes differ")
    for key in (
        "source_recipe_sha256",
        "selection_sha256",
        "target_review_sha256",
        "candidate_sha256",
        "fine_input_sha256",
        "prepared_artifact_sha256",
    ):
        if old_frozen[key] != frozen[key]:
            raise ValueError("archived and rebuilt configuration differ: " + key)
    mapping = map_archived_pairs_to_catalog(pair, packet)
    imported = out / "manual_pairs_imported.json"
    shutil.copyfile(source_path, imported)
    shutil.copyfile(receipt_path, out / "manual_pairs_source_receipt.json")
    shutil.copyfile(validation_path, out / "manual_pairs_source_validation.json")
    common.write_json(
        out / "manual_pairs_provenance.json",
        {
            "schema": "pointcloudlab.cave_archived_pair_import.v1",
            "origin": "copied_from_archived_user_selection",
            "new_page_selection_claimed": False,
            "user_instruction": statement,
            "source_path": str(source_path),
            "source_sha256": common.sha256_file(source_path),
            "source_receipt_sha256": common.sha256_file(receipt_path),
            "source_validation_sha256": common.sha256_file(validation_path),
            "source_packet_id": pair["packet_id"],
            "source_catalog_sha256": pair["point_catalog_sha256"],
            "source_frozen_sha256": common.sha256_file(old_frozen_path),
            "new_packet_id": packet["packet_id"],
            "new_catalog_sha256": common.sha256_file(out / "point_catalog.json"),
            "new_frozen_sha256": common.sha256_file(out / "frozen_configuration.json"),
            "new_catalog_indices_by_pair": mapping,
            "pair_count": len(pair["correspondences"]),
            "physical_pointwise_correspondence_confirmed": False,
        },
    )


def run_prepare_manual_points_2d(source: Path, out: Path, statement: str, cfg: dict, work: dict, entry: Path | str, import_pairs: Path | None = None):
    started = time.perf_counter()
    source = Path(source).resolve()
    out = Path(out).resolve()
    common.write_json(
        out / "attempt.json",
        {
            "at": datetime.now(common.TZ).isoformat(),
            "argv": [sys.executable, *sys.argv],
            "cwd": str(Path.cwd()),
            "user_statement": statement,
            "scope": "adopt new worksets and prepare new 2D manual point selection only; no registration",
        },
    )
    frozen = copy.deepcopy(cfg)
    frozen["schema"] = "pointcloudlab.cave_frozen_configuration.v1"
    frozen["parameters_frozen"] = True
    frozen["recipe"]["parameters_frozen"] = True
    frozen["recipe"]["status"] = "adopted_for_this_preexperiment"
    frozen["source_proposal_directory"] = str(source)
    frozen["source_proposal_sha256"] = common.sha256_file(source / "configuration_proposal.json")
    frozen["source_artifact_manifest_sha256"] = common.sha256_file(source / "artifact_manifest.json")
    frozen["inputs"] = {
        "coarse": {
            "path": str(common.ROOT / "data/raw/20260922-路洞南壁rosbag录制后跑算法.pcd"),
            "sha256": "e4d661ee4e37c9a0c760b40d7fcbd7399e19563eeab7dd855fb3600ac739c56c",
            "unit": "m",
        },
        "coarse_roi": {"path": work["work_copies"]["coarse"]["path"], "sha256": cfg["candidate_sha256"], "unit": "m"},
        "fine": {"path": str(common.ROOT / "data/raw/20260921_南壁右下小佛像.ply"), "sha256": cfg["fine_input_sha256"], "unit": "mm"},
    }
    for name, spec in frozen["inputs"].items():
        if common.sha256_file(Path(spec["path"])) != spec["sha256"]:
            raise ValueError(name + " raw input mismatch")
    common.write_json(out / "frozen_configuration.json", frozen)
    acceptance = {
        "schema": "pointcloudlab.cave_configuration_acceptance.v1",
        "date": datetime.now(common.TZ).date().isoformat(),
        "user_statement": statement,
        "source": "explicit user instruction passed via --authorization-text",
        "parameters_frozen": True,
        "stage1_complete": True,
        "stage2_authorized": True,
        "stage3_authorized": False,
        "adoption_scope": "new user-drawn 4490 FAST points and complete small-Buddha INSPIRE scan, fixed 9mm/18mm/45mm recipe; correspondence and accuracy unverified",
        "frozen_configuration_sha256": common.sha256_file(out / "frozen_configuration.json"),
        "source_proposal_sha256": frozen["source_proposal_sha256"],
        "independent_holdout": None,
        "T_fine_to_coarse_m": None,
    }
    common.write_json(out / "configuration_acceptance.json", acceptance)
    packet = {
        "schema": "pointcloudlab.cave_manual_point_catalog.v1",
        "packet_id": out.name,
        "test_fixture": False,
        "binding": {
            "frozen_configuration_sha256": acceptance["frozen_configuration_sha256"],
            "source_proposal_sha256": frozen["source_proposal_sha256"],
            "inputs": frozen["inputs"],
            "prepared_artifact_sha256": cfg["prepared_artifact_sha256"],
            "selection_sha256": cfg["selection_sha256"],
            "target_review_sha256": cfg["target_review_sha256"],
        },
        "clouds": {},
    }
    coarse = read_binary_pcd(work["work_copies"]["coarse"]["path"])
    fine = read_binary_ply(frozen["inputs"]["fine"]["path"])
    parents = np.load(source / "work_original_rows.npz")["coarse_parent_map_rows"]
    coarse_rows = np.arange(len(coarse), dtype=np.int64)
    fine_prepared = np.load(source / "fine_prepared.npz")
    fine_solver_rows = fine_prepared["solver_original_rows"]
    fine_eligible_rows = fine_prepared["secondary_evaluation_original_rows"]
    imported_fine_rows = (
        np.array([p["fine"]["original_row"] for p in common.read_json(import_pairs)["correspondences"]], dtype=np.int64)
        if import_pairs is not None
        else np.array([], dtype=np.int64)
    )
    fine_required_rows = np.union1d(fine_solver_rows, imported_fine_rows)
    if not np.isin(fine_required_rows, fine_eligible_rows).all():
        raise ValueError("archived point lies outside the verified fine workset")
    rng = np.random.default_rng(20261026)
    fine_display_rows = np.sort(
        np.concatenate(
            (
                fine_required_rows,
                rng.choice(
                    np.setdiff1d(fine_eligible_rows, fine_required_rows, assume_unique=True),
                    size=90000 - len(fine_required_rows),
                    replace=False,
                ),
            )
        )
    )
    if len(coarse) != 4490 or len(fine_display_rows) != 90000 or len(np.unique(fine_display_rows)) != 90000:
        raise ValueError("unexpected display domain")
    packet["clouds"]["coarse"] = display_cloud(coarse, coarse_rows, work["independent_display_frames"]["coarse"], coarse=True, parent=parents)
    packet["clouds"]["fine"] = display_cloud(fine, fine_display_rows, work["independent_display_frames"]["fine"])
    np.savez_compressed(
        out / "display_original_rows.npz",
        coarse_display_original_rows=coarse_rows,
        fine_display_original_rows=fine_display_rows,
    )
    common.write_json(out / "point_catalog.json", packet)
    packet["point_catalog_sha256"] = common.sha256_file(out / "point_catalog.json")
    write_page(out / "manual_picking.html", packet)
    if import_pairs is not None:
        import_archived_pairs(out, import_pairs, packet, frozen, statement)
    refs = out / "references"
    refs.mkdir()
    shutil.copyfile(source / "new_worksets.png", refs / "new_worksets.png")
    guide = """# 新选区二维人工选点

本页绑定新粗侧 4,490 点和完整精扫及本次冻结配置，尚未运行人工初值/GICP。两侧是独立观察坐标，屏幕相同位置不代表实物对应。粗侧全部 4,490 点可点；精侧固定显示 90,000 个原始点，包含全部 2,419 个求解代表；显示采样不缩小完整精扫工作集。显示坐标为毫米，导出坐标为米，粗侧还保留完整 FAST 母地图原始行。

先用正面、侧面、放大与深度切片辨认同一实物位置；点击“开始选点”，依次为 P1–P6 在两侧各选一个实际原始点。可先选 1–2 对保存草稿。正式求解宜有 4–6 对分散、避免共线的可靠点；无法辨认则记录困难，不猜测或强凑。填把握程度和实物位置说明，再导出 JSON，交回当前聊天。下载失败可复制页面备份文本。

不要选裁剪边或未在两侧观测的结构。点对是人工初值的输入，不是独立真值。旧 5 对点全部位于新粗侧范围外，旧 JSON 与旧页面本地草稿均不能用于本轮。页面切片只改变显示，不改变求解、评价或原始数据。人工选点后才会检查绑定、点数、非共线性与对应可信度并执行第二阶段下一子步。

本页在离线脚本测试中核对；未完成真实浏览器交互验收。未知变换保持空值。
"""
    if import_pairs is not None:
        guide += "\n本运行另存 `manual_pairs_imported.json`，它是先前页面提交的六对点的逐字节副本，不是从本页重新点击所得；来源、哈希和当前点目录原始行映射见 `manual_pairs_provenance.json`。\n"
    (out / "manual_selection_guide.md").write_text(guide, encoding="utf-8")
    fixture = copy.deepcopy(packet)
    fixture["packet_id"] += "_SYNTHETIC_UI_TEST"
    fixture["test_fixture"] = True
    fixture["point_catalog_sha256"] = "synthetic_ui_fixture_not_a_real_point_catalog"
    fixture["clouds"] = {}
    for role in ("coarse", "fine"):
        pts = np.array([[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0.1, 0.1, 0.03], [0.05, 0.02, 0.04], [0.02, 0.08, 0.01]])
        fixture["clouds"][role] = {
            "original_rows": list(range(100 if role == "coarse" else 200, 106 if role == "coarse" else 206)),
            "xyz_m": pts.tolist(),
            "uvn_mm": (pts * 1000).tolist(),
            "rgb_hex": ["#5290b5"] * 6,
            **({"parent_rows": list(range(1000, 1006))} if role == "coarse" else {}),
        }
    synth = out / "synthetic_ui_test"
    synth.mkdir()
    write_page(synth / "manual_picking.html", fixture)
    sources = [
        Path(entry),
        common.ROOT / "src/pointcloud_registration/cave_manual_picker_page.py",
        common.ROOT / "src/pointcloud_registration/cave_manual_catalog.py",
        common.ROOT / "src/pointcloud_registration/cave_workflow_common.py",
        ASSETS / "manual_picker_model.js",
        ASSETS / "manual_picker_2d.js",
        ASSETS / "manual_picker_2d_ui.js",
        common.ROOT / "src/pointcloud_registration/cave_configuration.py",
        common.ROOT / "src/pointcloud_registration/cave_pcd_export.py",
        common.ROOT / "src/pointcloud_registration/cave_manual_initialization.py",
    ]
    source_hashes = common.snapshot_sources(out, sources)
    shutil.copyfile(common.ROOT / "AGENTS.md", out / "AGENTS_snapshot.md")
    status = common.git("status", "--porcelain=v1", "--untracked-files=all")
    (out / "git_status.txt").write_bytes(status)
    common.write_json(
        out / "code_state.json",
        {
            "git_head": common.git("rev-parse", "HEAD").decode().strip(),
            "working_tree_clean": not bool(status.strip()),
            "python": sys.version,
            "numpy": np.__version__,
            "source_sha256": source_hashes,
        },
    )
    common.write_json(
        out / "verification.json",
        {
            "status": "catalog_created_pending_independent_verification",
            "display_counts": {"coarse": 4490, "fine": 90000},
            "fine_solver_rows_in_display": bool(np.isin(fine_solver_rows, fine_display_rows).all()),
            "old_pairs_reused": import_pairs is not None,
            "manual_pairs_supplied": import_pairs is not None,
            "pair_origin": "copied_from_archived_user_selection" if import_pairs is not None else None,
            "registration_executed": False,
            "T_fine_to_coarse_m": None,
        },
    )
    common.write_json(
        out / "completion.json",
        {
            "status": "manual_page_ready_archived_pairs_imported" if import_pairs is not None else "manual_point_selection_ready_waiting_user_pairs",
            "at": datetime.now(common.TZ).isoformat(),
            "elapsed_seconds": time.perf_counter() - started,
            "stage": 2,
            "stage1_complete": True,
            "parameters_frozen": True,
            "manual_initial_transform": None,
            "registration_executed": False,
            "pair_origin": "copied_from_archived_user_selection" if import_pairs is not None else None,
        },
    )
    common.write_json(
        out / "artifact_manifest.json",
        {str(p.relative_to(out)): common.sha256_file(p) for p in out.rglob("*") if p.is_file()},
    )
    summary = {
        "output": str(out),
        "selection_page": str(out / "manual_picking.html"),
        "catalog_sha256": packet["point_catalog_sha256"],
    }
    print(json.dumps(summary, ensure_ascii=False))
    return summary


def verify_point_catalog(run: Path):
    run = Path(run).resolve()
    for name, digest in common.read_json(run / "artifact_manifest.json").items():
        if common.sha256_file(run / name) != digest:
            raise ValueError("artifact hash mismatch: " + name)
    frozen = common.read_json(run / "frozen_configuration.json")
    acceptance = common.read_json(run / "configuration_acceptance.json")
    proposal_dir = Path(frozen["source_proposal_directory"])
    proposal = common.read_json(proposal_dir / "configuration_proposal.json")
    work = common.read_json(proposal_dir / "workset_manifest.json")
    if common.sha256_file(proposal_dir / "configuration_proposal.json") != frozen["source_proposal_sha256"]:
        raise ValueError("proposal changed")
    if common.sha256_file(proposal_dir / "artifact_manifest.json") != frozen["source_artifact_manifest_sha256"]:
        raise ValueError("proposal manifest changed")
    for name, digest in common.read_json(proposal_dir / "artifact_manifest.json").items():
        if common.sha256_file(proposal_dir / name) != digest:
            raise ValueError("proposal artifact changed: " + name)
    expected_recipe = dict(proposal["recipe"], parameters_frozen=True, status="adopted_for_this_preexperiment")
    if frozen["recipe"] != expected_recipe or frozen["parameters_frozen"] is not True:
        raise ValueError("frozen recipe differs from accepted proposal")
    if not acceptance["stage1_complete"] or not acceptance["stage2_authorized"] or acceptance["stage3_authorized"]:
        raise ValueError("authorization scope mismatch")
    if acceptance["frozen_configuration_sha256"] != common.sha256_file(run / "frozen_configuration.json"):
        raise ValueError("acceptance binding")
    for spec in frozen["inputs"].values():
        if common.sha256_file(Path(spec["path"])) != spec["sha256"]:
            raise ValueError("input changed")
    catalog = common.read_json(run / "point_catalog.json")
    page = (run / "manual_picking.html").read_text(encoding="utf-8")
    embedded = json.loads(re.search(r'<script id="point-packet" type="application/json">(.*?)</script>', page, re.S).group(1))
    if embedded != dict(catalog, point_catalog_sha256=common.sha256_file(run / "point_catalog.json")) or catalog["test_fixture"]:
        raise ValueError("embedded point catalog mismatch")
    original_rows = np.load(proposal_dir / "work_original_rows.npz")
    checks = {}
    for role, cloud in catalog["clouds"].items():
        rows = np.asarray(cloud["original_rows"], dtype=np.int64)
        source = Path(work["work_copies"][role]["path"])
        if common.sha256_file(source) != work["work_copies"][role]["sha256"]:
            raise ValueError("work copy changed: " + role)
        native = read_binary_pcd(source) if role == "coarse" else read_binary_ply(frozen["inputs"]["fine"]["path"])
        if len(np.unique(rows)) != len(rows) or np.any(rows < 0) or np.any(rows >= len(native)):
            raise ValueError("display row domain")
        xyz = np.stack([native[k][rows].astype(np.float64) * (1 if role == "coarse" else 0.001) for k in ("x", "y", "z")], axis=1)
        if not np.array_equal(xyz, np.asarray(cloud["xyz_m"])):
            raise ValueError("catalog metric coordinates")
        frame = work["independent_display_frames"][role]
        local = np.round((xyz - np.asarray(frame["origin_m"])) @ np.asarray(frame["basis_columns_uvn"]) * 1000, 3)
        if not np.array_equal(local, np.asarray(cloud["uvn_mm"])):
            raise ValueError("display frame")
        prepared = np.load(proposal_dir / f"{role}_prepared.npz")
        if role == "coarse":
            parents = original_rows["coarse_parent_map_rows"]
            if not np.isin(parents[rows], prepared["secondary_evaluation_original_rows"]).all():
                raise ValueError("coarse point outside workset")
            if not np.array_equal(parents[rows], np.asarray(cloud["parent_rows"])):
                raise ValueError("parent map rows")
        else:
            if not np.isin(rows, prepared["secondary_evaluation_original_rows"]).all():
                raise ValueError("fine point outside workset")
            if not np.isin(prepared["solver_original_rows"], rows).all():
                raise ValueError("fine solver representatives missing from display")
        checks[role] = {
            "display_points_verified": len(rows),
            "metric_coordinates_and_frame_verified": True,
            "parent_rows_verified": role == "coarse",
        }
    synthetic = (run / "synthetic_ui_test/manual_picking.html").read_text(encoding="utf-8")
    synthetic_packet = json.loads(re.search(r'<script id="point-packet" type="application/json">(.*?)</script>', synthetic, re.S).group(1))
    if not synthetic_packet["test_fixture"] or synthetic_packet["packet_id"] == catalog["packet_id"]:
        raise ValueError("synthetic and real catalogs mixed")
    ids = re.findall(r'\bid="([^"]+)"', page.split('<script id="point-packet"')[0])
    if len(ids) != len(set(ids)):
        raise ValueError("duplicate UI IDs")
    if frozen["T_fine_to_coarse_m"] is not None or common.read_json(run / "completion.json")["registration_executed"]:
        raise ValueError("unexpected transform")
    return {
        "roles": checks,
        "frozen_recipe_verified": True,
        "catalog_verified": True,
        "registration_executed": False,
        "physical_correspondence_verified": False,
    }
