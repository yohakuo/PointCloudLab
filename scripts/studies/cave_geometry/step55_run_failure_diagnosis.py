"""Single-factor automatic initialization diagnosis."""
import argparse,os,sys,uuid
from datetime import datetime
from pathlib import Path
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):os.environ[key]="1"
from pointcloud_registration.cave_failure_diagnosis import run,CASES
from pointcloud_registration.cave_workflow_common import ROOT, TZ
if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--parent-run",type=Path,required=True);p.add_argument("--authorization-text",required=True)
    p.add_argument("--cases",nargs="+",choices=list(CASES),default=list(CASES));g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--new-run",action="store_true");g.add_argument("--output-dir",type=Path);a=p.parse_args()
    out=a.output_dir or ROOT/"outputs/cave_geometry/by_step"/Path(__file__).stem/(datetime.now(TZ).strftime("%Y%m%d_%H%M%S")+"_"+uuid.uuid4().hex[:8])
    print(run(out,a.parent_run,a.authorization_text,__file__,a.cases))
