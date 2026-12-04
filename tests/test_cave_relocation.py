import copy
from pathlib import Path
import sys
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_relocation import local_mm,prism_rows,profile_candidate,validate_selection

class RelocationTests(unittest.TestCase):
    def setUp(self):
        self.frame={'origin_m':[3,-1,2],'basis_columns_uvn':[[0,-1,0],[1,0,0],[0,0,1]]}
        self.packet={'packet_id':'synthetic','source_map':{'sha256':'source'},'frame':self.frame,'depth_limits_mm':[-250,250],'image_extent_uv_mm':[-1000,1000,-700,1000]}
        self.selection={'schema':'pointcloudlab.cave_relocation_selection.v1','packet_id':'synthetic','packet_sha256':'packet','source_map_sha256':'source','frame':copy.deepcopy(self.frame),'depth_limits_mm':[-250,250],'uv_min_mm':[-100,-100],'uv_max_mm':[100,100],'T_fine_to_coarse_m':None,'confirmed_correspondence':False}
    def test_frame_and_inclusive_prism_preserve_original_map_rows_without_transform(self):
        xyz=np.array([[3,-1,2],[3,-.9,2],[3,-1,2.26],[3,-1.11,2],[np.nan,0,0]])
        np.testing.assert_allclose(local_mm(xyz[:2],self.frame),[[0,0,0],[100,0,0]],atol=1e-10)
        before=xyz.copy();np.testing.assert_array_equal(prism_rows(xyz,self.frame,[-101,-100],[101,100],[-250,250]),[0,1]);np.testing.assert_array_equal(xyz,before)
    def test_bad_frame_or_bounds_refused(self):
        bad=copy.deepcopy(self.frame);bad['basis_columns_uvn'][0][0]=2
        with self.assertRaises(ValueError):local_mm(np.zeros((1,3)),bad)
        for lo,hi,d in [([0,0],[0,100],[-1,1]),([0,0],[1,100],[1,-1]),([0,0],[np.nan,1],[-1,1])]:
            with self.assertRaises(ValueError):prism_rows(np.zeros((1,3)),self.frame,lo,hi,d)
    def test_selection_requires_exact_map_packet_frame_and_displayed_slab_binding(self):
        lo,hi=validate_selection(self.selection,self.packet,'packet');np.testing.assert_array_equal(lo,[-100,-100]);np.testing.assert_array_equal(hi,[100,100])
        for key,value in [('source_map_sha256','different'),('packet_id','different'),('packet_sha256','different'),('frame',{}),('depth_limits_mm',[-300,300]),('confirmed_correspondence',True),('T_fine_to_coarse_m',np.eye(4).tolist()),('uv_min_mm',[-2000,-10]),('uv_max_mm',[-200,-200])]:
            q=copy.deepcopy(self.selection);q[key]=value
            with self.subTest(key=key):
                with self.assertRaises(ValueError):validate_selection(q,self.packet,'packet')
    def test_full_map_mode_accepts_only_its_bound_depth_range(self):
        packet=copy.deepcopy(self.packet);packet['display_bands']={'wall':{'depth_limits_mm':[-250,250]},'full':{'depth_limits_mm':[-3000,250]}}
        s=copy.deepcopy(self.selection);s['display_band']='full';s['depth_limits_mm']=[-3000,250];validate_selection(s,packet,'packet')
        s['display_band']='wall'
        with self.assertRaises(ValueError):validate_selection(s,packet,'packet')
    def test_profile_candidate_counts_nonfinite_duplicates_and_support(self):
        grid=np.array([[3.0+i*0.004,-1.0+j*0.004,2.0] for i in range(4) for j in range(4)],float)
        xyz=np.vstack([grid,grid[0],[np.nan,0.0,0.0]])
        stats=profile_candidate(xyz,self.frame)
        self.assertEqual(stats['total_points'],18)
        self.assertEqual(stats['finite_points'],17)
        self.assertEqual(stats['nonfinite_points'],1)
        self.assertEqual(stats['duplicate_extra_xyz_rows'],1)
        self.assertEqual(set(stats['local_support']['radii_mm'].keys()),{'9','18','45'})
        with self.assertRaises(ValueError):profile_candidate(np.array([[np.nan,0,0]]),self.frame)
if __name__=='__main__':unittest.main()
