"""Synthetic export/reader behavior, not real registration correctness."""
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_pcd_export import read_binary_pcd,read_binary_ply,convert_coarse,convert_fine,write_pcd,write_binary_pcd_subset

class ExportTests(unittest.TestCase):
    def setUp(self):
        self.fine=np.zeros(3,dtype=[(k,'<f4') for k in ('x','y','z','nx','ny','nz')]+[(k,'u1') for k in ('red','green','blue','alpha')])
        self.fine['x']=[1000,2000,3000];self.fine['y']=[2000,0,-1000];self.fine['nx']=[1,0,0];self.fine['ny']=[0,1,0];self.fine['red']=[1,255,100];self.fine['green']=[2,20,200];self.fine['blue']=[3,30,150];self.fine['alpha']=[255,128,0]
        self.t=np.array([[0,-1,0,3],[1,0,0,-2],[0,0,1,1],[0,0,0,1]],float)
        self.raw=np.zeros(3,dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('rgb','<u4')]);self.raw['x']=[3,4,5];self.raw['rgb']=[0x123456,0xaabbcc,0x010203]

    def test_full_fine_mm_transform_and_normal_rotation_preserve_colour_alpha_order(self):
        out=convert_fine(self.fine,self.t,chunk=2);np.testing.assert_allclose(out['x'],[1,3,4]);np.testing.assert_allclose(out['y'],[-1,0,1]);np.testing.assert_allclose(out['z'],[1,1,1]);np.testing.assert_allclose(out['normal_x'],[0,-1,0]);np.testing.assert_allclose(out['normal_y'],[1,0,0]);np.testing.assert_array_equal(out['alpha'],self.fine['alpha']);np.testing.assert_array_equal(out['original_row'],[0,1,2]);np.testing.assert_array_equal(out['has_normal'],[1,1,0]);np.testing.assert_array_equal(out['source_id'],1);self.assertEqual(out['rgb'][0],0x010203)
        with self.assertRaises(ValueError):convert_fine(self.fine,None)

    def test_coarse_coordinates_rgb_parent_rows_and_missing_attributes_are_explicit(self):
        q=convert_coarse(self.raw,[2,0]);np.testing.assert_array_equal(q['x'],[5,3]);np.testing.assert_array_equal(q['rgb'],[0x010203,0x123456]);np.testing.assert_array_equal(q['original_row'],[2,0]);self.assertTrue(np.isnan(q['normal_x']).all());self.assertFalse(q['has_normal'].any());self.assertFalse(q['has_alpha'].any())

    def test_binary_overlay_and_display_colour_override_preserve_originals_and_no_overwrite(self):
        a=convert_coarse(self.raw);b=convert_fine(self.fine,self.t)
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'merge.pcd';write_pcd(path,[a,b],colours=[0xdb873d,0x168ba0]);q=read_binary_pcd(path)
            self.assertEqual(len(q),6);np.testing.assert_array_equal(q['source_id'],[0,0,0,1,1,1]);np.testing.assert_array_equal(q['original_row'],[0,1,2,0,1,2]);np.testing.assert_array_equal(q['original_rgb'],np.r_[a['rgb'],b['rgb']]);np.testing.assert_array_equal(q['rgb'],[0xdb873d]*3+[0x168ba0]*3);np.testing.assert_array_equal(q['alpha'][3:],self.fine['alpha']);del q
            with self.assertRaises(FileExistsError):write_pcd(path,[b])

    def test_native_overlay_rgb_matches_input(self):
        block=convert_coarse(self.raw)
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'native.pcd';info=write_pcd(path,[block]);saved=read_binary_pcd(path)
            self.assertFalse(info['display_rgb_override'])
            np.testing.assert_array_equal(saved['rgb'],saved['original_rgb'])
            np.testing.assert_array_equal(saved['rgb'],self.raw['rgb'])
            del saved

    def test_native_subset_preserves_selected_records_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            parent=Path(d)/'parent.pcd';subset=Path(d)/'subset.pcd'
            write_pcd(parent,[convert_coarse(self.raw)])
            write_binary_pcd_subset(parent,subset,[2,0])
            self.assertEqual(read_binary_pcd(subset).tobytes(),read_binary_pcd(parent)[[2,0]].tobytes())
            with self.assertRaises(FileExistsError):write_binary_pcd_subset(parent,subset,[1])
            with self.assertRaises(ValueError):write_binary_pcd_subset(parent,Path(d)/'invalid.pcd',[3])

    def test_Open3D_reads_binary_xyz_colours_and_normals_with_missing_coarse_normals(self):
        import open3d as o3d
        a=convert_coarse(self.raw);b=convert_fine(self.fine,self.t)
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'native.pcd';write_pcd(path,[a,b]);cloud=o3d.io.read_point_cloud(str(path),remove_nan_points=False,remove_infinite_points=False)
            self.assertEqual(len(cloud.points),6);np.testing.assert_array_equal(np.asarray(cloud.points)[:3,0],self.raw['x']);np.testing.assert_allclose(np.asarray(cloud.colors)[3],[1,2,3]/np.array([255,255,255]));np.testing.assert_allclose(np.asarray(cloud.normals)[3],[0,1,0]);self.assertTrue(np.isnan(np.asarray(cloud.normals)[:3]).all())

    def test_binary_ply_attributes_read_exact_and_unhandled_attributes_refused(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'input.ply';header='ply\nformat binary_little_endian 1.0\nelement vertex 3\n'+''.join('property '+('float' if n in ('x','y','z','nx','ny','nz') else 'uchar')+' '+n+'\n' for n in self.fine.dtype.names)+'end_header\n'
            with path.open('wb') as s:s.write(header.encode('ascii'));self.fine.tofile(s)
            q=read_binary_ply(path);self.assertEqual(q.tobytes(),self.fine.tobytes());del q
        unexpected=np.zeros(1,dtype=list(self.raw.dtype.descr)+[('intensity','<f4')])
        with self.assertRaises(ValueError):convert_coarse(unexpected)

if __name__=='__main__':unittest.main()
