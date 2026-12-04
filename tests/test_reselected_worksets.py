"""Small synthetic checks for numerical support decisions in the revised ROI."""
import unittest

import numpy as np

from pointcloud_registration.cave_worksets import fine_frame, support_prune


class ReselectedWorksetTests(unittest.TestCase):
    def test_isolated_representative_is_excluded_without_changing_other_rows(self):
        q=np.array([[0.,0,0],[.004,0,0],[0,.004,0],[.004,.004,0],[.2,0,0]])
        rows=np.array([5,9,15,21,30])
        keep, drop, iterations=support_prune(q,rows,.018)
        np.testing.assert_array_equal(rows[keep],[5,9,15,21])
        np.testing.assert_array_equal(rows[drop],[30])
        self.assertEqual([x["unsupported"] for x in iterations],[1,0])

    def test_display_frame_is_orthogonal_and_does_not_translate_cloud(self):
        q=np.array([[0.,0,0],[1.,0,0],[0,2.,0],[0,0,3],[1,2,3]],float)
        frame=fine_frame(q)
        basis=np.asarray(frame["basis_columns_uvn"])
        np.testing.assert_allclose(basis.T@basis,np.eye(3),atol=1e-12)
        self.assertGreater(np.linalg.det(basis),0)
        np.testing.assert_allclose(frame["origin_m"],q.mean(0))
        self.assertTrue(frame["not_reference_alignment"])

    def test_support_prune_rejects_mismatched_or_under_supported_sets(self):
        q=np.array([[0.,0,0],[1.,0,0],[2.,0,0],[3.,0,0]])
        with self.assertRaises(ValueError):
            support_prune(q,np.array([1,2]),.018)
        with self.assertRaises(ValueError):
            support_prune(q,np.array([1,2,3,4]),.018)


if __name__=="__main__": unittest.main()
