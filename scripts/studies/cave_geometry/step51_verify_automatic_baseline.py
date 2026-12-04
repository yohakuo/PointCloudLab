"""Verify stage-3 records and generate review material after all solvers finish."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import sys
import uuid

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"
from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_automatic_report import report

ROOT = common.ROOT


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--manual-diagnostic-run", type=Path, required=True)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--new-run", action="store_true")
    group.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    out = args.output_dir or (ROOT / "outputs/cave_geometry/by_step" / Path(__file__).stem /
        (datetime.now(common.TZ).strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]))
    print(report(out, args.run, args.manual_diagnostic_run, __file__))
