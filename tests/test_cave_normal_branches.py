import os
from pathlib import Path
import sys
import unittest
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):os.environ[key]="1"
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_normal_branches import BRANCHES,signed_prepared,verify_derived
from pointcloud_registration.cave_configuration import shape_covariances

class NormalBranchTests(unittest.TestCase):
    def setUp(self):
        rng=np.random.default_rng(41);n=rng.normal(size=(20,3));n/=np.linalg.norm(n,axis=1)[:,None]
        self.parent={role:{"solver_points_m":rng.normal(size=(20,3)),"normal_vectors":n.copy(),
            "shape_covariances":shape_covariances(n,.001),"solver_original_rows":np.arange(20)} for role in ("coarse","fine")}
    def test_all_branches_preserve_geometry_and_covariance_without_mutating_parent(self):
        saved={r:{k:v.copy() for k,v in a.items()} for r,a in self.parent.items()}
        for signs in BRANCHES.values():
            child=signed_prepared(self.parent,signs);verify_derived(self.parent,child,signs)
            for role in child:
                np.testing.assert_array_equal(shape_covariances(child[role]["normal_vectors"],.001),child[role]["shape_covariances"])
                for key in self.parent[role]:np.testing.assert_array_equal(self.parent[role][key],saved[role][key])
    def test_geometry_contamination_is_rejected(self):
        child=signed_prepared(self.parent,(1,-1));child["fine"]["solver_points_m"][0,0]+=.001
        with self.assertRaisesRegex(ValueError,"unregistered prepared change"):verify_derived(self.parent,child,(1,-1))
    def test_invalid_sign_is_rejected(self):
        with self.assertRaises(ValueError):signed_prepared(self.parent,(1,0))
if __name__=="__main__":unittest.main()
