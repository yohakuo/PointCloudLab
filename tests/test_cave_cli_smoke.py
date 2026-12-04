"""Workflow-common invariants and parallel --help CLI smoke tests for all retained scripts."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from pointcloud_registration import cave_workflow_common as common


RETAINED_SCRIPTS = sorted((common.ROOT / "scripts/studies/cave_geometry").glob("step*.py")) + [
    common.ROOT / "scripts/studies/cave_geometry/evaluate_coral_mvp.py",
]


class CaveWorkflowCommonAndCliTests(unittest.TestCase):
    def test_resolve_step_output_dir_enforces_by_step_layout_and_mutual_exclusion(self):
        fake_script = common.ROOT / "scripts/studies/cave_geometry/step20_prepare_worksets.py"
        auto_dir = common.resolve_step_output_dir(fake_script, None, True)
        self.assertEqual(auto_dir.parent, common.ROOT / "outputs/cave_geometry/by_step/step20_prepare_worksets")
        explicit = common.resolve_step_output_dir(fake_script, Path("tmp_custom_dir"), False)
        self.assertEqual(explicit, Path("tmp_custom_dir").resolve())
        with self.assertRaises(ValueError):
            common.resolve_step_output_dir(fake_script, None, False)
        with self.assertRaises(ValueError):
            common.resolve_step_output_dir(fake_script, Path("tmp_custom_dir"), True)

    def test_write_json_refuses_overwrite_and_bound_input_checks_hash(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            target = root / "record.json"
            common.write_json(target, {"ok": True})
            self.assertEqual(common.read_json(target), {"ok": True})
            with self.assertRaises(FileExistsError):
                common.write_json(target, {"ok": False})
            expected_sha = common.sha256_file(target)
            missing = root / "gone.json"
            self.assertEqual(common.bound_input(missing, expected_sha, target), target)
            with self.assertRaises(ValueError):
                common.bound_input(missing, "0" * 64, target)

    def test_snapshot_sources_copies_files_and_records_relative_hashes(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            sources = [
                common.ROOT / "src/pointcloud_registration/units.py",
                common.ROOT / "src/pointcloud_registration/cave_workflow_common.py",
            ]
            hashes = common.snapshot_sources(out, sources)
            self.assertEqual(len(hashes), 2)
            for s in sources:
                copied = out / "source_snapshot" / s.name
                self.assertTrue(copied.is_file())
                self.assertEqual(common.sha256_file(copied), common.sha256_file(s))

    def test_all_retained_cli_entrypoints_support_help_without_pythonpath(self):
        self.assertEqual(len(RETAINED_SCRIPTS), 17)
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        env.update({"OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"})

        def check_script(script: Path) -> tuple[str, int, str]:
            proc = subprocess.run(
                [sys.executable, "-B", str(script), "--help"],
                cwd=common.ROOT,
                env=env,
                capture_output=True,
                text=True,
                timeout=60,
            )
            return script.name, proc.returncode, proc.stderr

        with ThreadPoolExecutor(max_workers=6) as pool:
            results = list(pool.map(check_script, RETAINED_SCRIPTS))
        failures = [(name, code, err) for name, code, err in results if code != 0]
        self.assertEqual(failures, [], f"--help failures: {failures}")


if __name__ == "__main__":
    unittest.main()
