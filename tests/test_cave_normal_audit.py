"""Check diagnostic counting, independent reconstruction, and normal rotation."""
import os
from pathlib import Path
import sys
import unittest

for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_normal_audit import cross_audit, local_audit, signed_summary, synthetic_sign_check
from pointcloud_registration.cave_configuration import shape_covariances
from pointcloud_registration.cave_automatic_baseline import read
from pointcloud_registration.transforms import apply_transform


class NormalAuditTests(unittest.TestCase):
    def test_local_graph_and_SVD_reconstruction_on_disconnected_planes(self):
        q = np.array([[0,0,0],[.005,0,0],[0,.005,0],[1,0,0],[1.005,0,0],[1,.005,0]], float)
        n = np.tile([0.,0.,1.], (6,1))
        a = {"solver_points_m": q, "normal_vectors": n, "normal_covariance_neighbor_offsets": np.arange(0,19,3),
             "normal_covariance_neighbor_solver_indices": np.repeat([[0,1,2],[3,4,5]],3,axis=0).ravel(),
             "normal_anchor_native_m_frame": np.array([0,0,1.]), "shape_covariances": shape_covariances(n,.02),
             "local_PCA_eigenvalues_m2": np.tile([0.,.000001,.00001],(6,1))}
        report, _ = local_audit(a,.02)
        self.assertEqual(report["edges"],6)
        self.assertEqual(report["graph_component_count"],2)
        self.assertEqual(report["edge_orientation"]["negative_count"],0)
        a["normal_vectors"][0] *= -1
        with self.assertRaisesRegex(ValueError,"not reproducible"):
            local_audit(a,.02)

    def test_normal_rotation_and_global_opposition(self):
        q=np.array([[0,0,0],[.1,0,0],[0,.1,0],[0,0,.1]],float)
        n=np.tile([0.,0.,1.],(4,1))
        t=np.eye(4);t[:3,:3]=Rotation.from_euler('xyz',[30,65,-50],degrees=True).as_matrix();t[:3,3]=[3,-1,2]
        fine={"solver_points_m":q,"normal_vectors":n}
        coarse={"solver_points_m":apply_transform(q,t),"normal_vectors":-n@t[:3,:3].T}
        report, arrays=cross_audit(fine,coarse,t)
        self.assertTrue(np.all(arrays["fine_to_coarse_distance_m"]==0))
        self.assertEqual(report["fine_to_coarse"]["gates_m"]["0.018"]["mutual_nearest"]["angle_bands"]["30"]["opposite_count"],4)

    def test_signed_counts_preserve_empty_and_orthogonal_cases(self):
        s=signed_summary([-1,1,0])
        self.assertEqual(s["angle_bands"]["30"],{"same_count":1,"opposite_count":1,"other_count":1})
        self.assertIsNone(signed_summary([])["signed_dot"])

    def test_synthetic_feature_probe_and_covariance_sign_invariance(self):
        recipe=read(ROOT/'configs/methods/cave_preexperiment/configuration_v2.json')
        report=synthetic_sign_check(recipe)
        self.assertTrue(report["synthetic_only"])
        self.assertFalse(report["xyz_changed"])
        for variant in ("global_flip","local_random_flip"):
            self.assertGreater(report["variants"][variant]["changed_feature_columns_above_1e_8"],0)
            self.assertEqual(report["variants"][variant]["max_covariance_difference"],0)


if __name__ == '__main__':
    unittest.main()
