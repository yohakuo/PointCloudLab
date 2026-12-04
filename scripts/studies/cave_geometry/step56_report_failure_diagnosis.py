"""Verify single-factor experiments and summarize diagnostic evidence."""
import argparse,os,sys,uuid
from datetime import datetime
from pathlib import Path
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):os.environ[key]="1"
from pointcloud_registration.cave_failure_diagnosis import report
from pointcloud_registration.cave_workflow_common import ROOT, TZ
if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--run",type=Path,required=True);p.add_argument("--manual-run",type=Path,required=True)
    g=p.add_mutually_exclusive_group(required=True);g.add_argument("--new-run",action="store_true");g.add_argument("--output-dir",type=Path);a=p.parse_args()
    out=a.output_dir or ROOT/"outputs/cave_geometry/by_step"/Path(__file__).stem/(datetime.now(TZ).strftime("%Y%m%d_%H%M%S")+"_"+uuid.uuid4().hex[:8])
    print(report(out,a.run,a.manual_run,__file__))
