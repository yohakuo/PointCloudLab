"""Shared provenance, JSON I/O, run-directory, and snapshot helpers for cave workflow steps."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import shutil
import subprocess
import uuid

from pointcloud_registration.io_utils import sha256_file


ROOT = Path(__file__).resolve().parents[2]
TZ = timezone(timedelta(hours=8), "Asia/Shanghai")
CURRENT_SELECTION_ARCHIVE = ROOT / "data/annotations/cave_lower_right/reselected_input_20261026"


def read_json(path: Path | str):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def bound_input(original, expected_sha256, archived):
    """Use an immutable annotation copy only when a former output path is gone."""
    original = Path(original)
    candidate = original if original.exists() else Path(archived)
    if sha256_file(candidate) != expected_sha256:
        raise ValueError("bound input hash changed: " + str(candidate))
    return candidate


def write_json(path, value):
    with Path(path).open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def git(*args):
    result = subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True)
    if result.returncode:
        raise RuntimeError(result.stderr.decode("utf-8", errors="replace"))
    return result.stdout


def resolve_step_output_dir(script_file: Path | str, output_dir: Path | None, new_run: bool) -> Path:
    """Resolve an isolated output directory under outputs/cave_geometry/by_step/<script_stem>/<run_id>."""
    if output_dir is not None and not new_run:
        return Path(output_dir).resolve()
    if new_run and output_dir is None:
        run_id = datetime.now(TZ).strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]
        return ROOT / "outputs/cave_geometry/by_step" / Path(script_file).stem / run_id
    raise ValueError("choose exactly one of --output-dir or --new-run")


def snapshot_sources(out: Path, sources: list[Path | str], *, subdir: str = "source_snapshot") -> dict[str, str]:
    """Copy source files into an output snapshot directory and return relative-path SHA256 hashes."""
    directory = Path(out) / subdir
    directory.mkdir()
    hashes: dict[str, str] = {}
    used_names: set[str] = set()
    for raw in sources:
        path = Path(raw).resolve()
        rel = str(path.relative_to(ROOT))
        target_name = path.name
        if target_name in used_names:
            target_name = rel.replace("/", "__").replace("\\", "__")
        used_names.add(target_name)
        shutil.copyfile(path, directory / target_name)
        hashes[rel] = sha256_file(path)
    return hashes
