"""Stage-2 proper-rigid manual initialization and GICP from a left/right pair hypothesis.

The reassignment is a diagnostic hypothesis. It does not edit the submitted pairs
or assert that their selected points are physical pointwise correspondences.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import traceback

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"

from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_manual_diagnosis import preflight, run_manual_pose_diagnosis


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workset-dir", type=Path, required=True, help="verified current step20 workset directory")
    parser.add_argument("--picker-run", type=Path, required=True, help="step30 output containing verified imported archived pairs")
    parser.add_argument("--output-dir", type=Path, help="new, nonexistent experiment directory")
    parser.add_argument("--new-run", action="store_true", help="create a new output below by_step/<script name>")
    parser.add_argument("--check", action="store_true", help="verify inputs and bindings without registration or output")
    args = parser.parse_args()
    if args.check:
        if args.output_dir is not None or args.new_run:
            parser.error("--check does not accept an output directory")
        frozen, manifest, pair, checks = preflight(args.workset_dir, args.picker_run)
        print(
            json.dumps(
                {
                    "status": "current_workset_bound_not_registered",
                    "workset_dir": str(args.workset_dir.resolve()),
                    "picker_run": str(args.picker_run.resolve()),
                    "pair_origin": "copied_from_archived_user_selection",
                    "checks": len(checks),
                    "submitted_pairs": len(pair["correspondences"]),
                    "prepared_artifact_sha256": frozen["prepared_artifact_sha256"],
                },
                ensure_ascii=False,
            )
        )
        sys.exit(0)
    if (args.output_dir is None) == (not args.new_run):
        parser.error("choose exactly one of --output-dir or --new-run")
    frozen, manifest, pair, checks = preflight(args.workset_dir, args.picker_run)
    work_dir = args.workset_dir.resolve()
    picker_dir = args.picker_run.resolve()
    out = common.resolve_step_output_dir(__file__, args.output_dir, args.new_run)
    if out.exists():
        parser.error("output directory already exists; choose a new experiment directory")
    try:
        run_manual_pose_diagnosis(out, work_dir, picker_dir, frozen, manifest, pair, checks, __file__)
    except Exception:
        if out.exists():
            (out / "failure.txt").write_text(traceback.format_exc(), encoding="utf-8")
        raise
