import os,sys,unittest,copy
from pathlib import Path
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS"):os.environ[key]="1"
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_failure_diagnosis import strict_pairs,case_recipe,sample_edge_consistency,native_edge_probe
from pointcloud_registration.cave_automatic_baseline import read
class FailureDiagnosisTests(unittest.TestCase):
    def test_strict_filter_keeps_reciprocal_only_without_fallback(self):
        features={"fine":np.array([[0.,.1,10.]]),"coarse":np.array([[0.,10.]])}
        np.testing.assert_array_equal(strict_pairs(features),[[0,0],[2,1]])
    def test_one_factor_does_not_change_gicp_or_parent(self):
        parent=read(ROOT/'configs/methods/cave_preexperiment/configuration_v2.json');saved=copy.deepcopy(parent)
        for name in ['strict_mutual','radius27','radius72','budget1m','distance27','edge80']:
            child=case_recipe(parent,name);self.assertEqual(child['gicp'],parent['gicp'])
        self.assertEqual(parent,saved)
        child=case_recipe(parent,'budget1m');self.assertEqual(child['ransac']['max_iteration'],1000000)
        child['ransac']['max_iteration']=parent['ransac']['max_iteration'];self.assertEqual(child,parent)
    def test_edge_check_is_rigid_invariant_and_rejects_scale_distortion(self):
        q=np.random.default_rng(9).normal(size=(30,3));pairs=np.column_stack([np.arange(30)]*2)
        prepared={'fine':{'solver_points_m':q},'coarse':{'solver_points_m':q+[2,3,4]}}
        good=sample_edge_consistency(prepared,pairs,samples=1000)
        self.assertGreater(good['four_point_sets_passing_edges'],700)
        prepared['coarse']['solver_points_m']=2*q
        self.assertEqual(sample_edge_consistency(prepared,pairs,samples=1000)['four_point_sets_passing_edges'],0)
    def test_native_probe_distinguishes_repeated_samples(self):
        q=np.array([[0.,0.,0.],[1.,0.,0.]])
        prepared={'fine':{'solver_points_m':q},'coarse':{'solver_points_m':2*q}}
        result=native_edge_probe(prepared,np.array([[0,0],[1,1]]),samples=1000)
        self.assertEqual(result['pass_with_four_distinct_source_and_target'],0)
        self.assertGreater(result['pass_with_repeated_indices'],0)
if __name__=='__main__':unittest.main()
