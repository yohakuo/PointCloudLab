"""Audit prepared/native/exported normal lineage and consistency without registration."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import sys
import uuid

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"
from pointcloud_registration import cave_workflow_common as common
from pointcloud_registration.cave_normal_audit import audit

ROOT = common.ROOT


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--baseline-run", type=Path, required=True)
    p.add_argument("--manual-run", type=Path, required=True)
    p.add_argument("--authorization-text", required=True)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--new-run", action="store_true")
    group.add_argument("--output-dir", type=Path)
    a = p.parse_args()
    if not a.authorization_text.strip():
        p.error("nonempty user instruction required")
    out = a.output_dir or (ROOT/"outputs/cave_geometry/by_step"/Path(__file__).stem/
        (datetime.now(common.TZ).strftime("%Y%m%d_%H%M%S")+"_"+uuid.uuid4().hex[:8]))
    print(audit(out, a.baseline_run, a.manual_run, a.authorization_text, __file__))
