"""Run four global normal-sign branches at three registered seeds."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import sys
import uuid
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):os.environ[key]="1"
from pointcloud_registration.cave_normal_branches import run_branches
from pointcloud_registration.cave_workflow_common import ROOT, TZ
if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("workset-dir","frozen-config","workset-verification","audit-run"):p.add_argument("--"+key,type=Path,required=True)
    p.add_argument("--authorization-text",required=True)
    g=p.add_mutually_exclusive_group(required=True);g.add_argument("--new-run",action="store_true");g.add_argument("--output-dir",type=Path)
    a=p.parse_args()
    out=a.output_dir or ROOT/"outputs/cave_geometry/by_step"/Path(__file__).stem/(datetime.now(TZ).strftime("%Y%m%d_%H%M%S")+"_"+uuid.uuid4().hex[:8])
    print(run_branches(out,a.workset_dir,a.frozen_config,a.workset_verification,a.audit_run,a.authorization_text,__file__))
