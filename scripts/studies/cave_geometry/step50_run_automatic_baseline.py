"""Run the three adopted FPFH -> RANSAC -> GICP attempts without manual poses."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import sys
import uuid

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"
from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_automatic_baseline import preflight, run_baseline

ROOT = common.ROOT


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workset-dir", type=Path, required=True)
    parser.add_argument("--frozen-config", type=Path, required=True)
    parser.add_argument("--workset-verification", type=Path, required=True)
    parser.add_argument("--authorization-text", required=True)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--check", action="store_true")
    group.add_argument("--new-run", action="store_true")
    group.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    if not args.authorization_text.strip():
        parser.error("nonempty stage-3 user instruction required")
    if args.check:
        _, _, checks = preflight(args.workset_dir, args.frozen_config, args.workset_verification)
        print(f"passed: {len(checks)} input bindings; no registration or output")
    else:
        out = args.output_dir or (ROOT / "outputs/cave_geometry/by_step" / Path(__file__).stem /
            (datetime.now(common.TZ).strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]))
        print(run_baseline(out, args.workset_dir.resolve(), args.frozen_config.resolve(),
                           args.workset_verification.resolve(), args.authorization_text, __file__))
