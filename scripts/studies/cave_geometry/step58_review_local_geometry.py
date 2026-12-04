"""Review saved local normals, crop support and pose ambiguity without solving."""
import argparse
import os
import sys
import uuid
from datetime import datetime
from pathlib import Path

for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
from pointcloud_registration.cave_local_geometry_review import review
from pointcloud_registration.cave_workflow_common import ROOT, TZ

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--audit', type=Path, required=True)
    parser.add_argument('--support', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--new-run', action='store_true', required=True)
    args = parser.parse_args()
    out = ROOT / 'outputs/cave_geometry/by_step' / Path(__file__).stem / (datetime.now(TZ).strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:8])
    print(review(out, args.audit, args.support, args.run, __file__))
