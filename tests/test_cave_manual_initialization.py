"""Synthetic behavior checks, never real-scene correspondence/accuracy validation."""
import copy
import json
from pathlib import Path
import sys
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
from pointcloud_registration.cave_manual_initialization import validate_manual_pairs,map_archived_pairs_to_catalog,rigid_initial,pair_diagnostics,run_gicp
from pointcloud_registration.cave_preexperiment import metric_points
from pointcloud_registration.cave_configuration import shape_covariances
from pointcloud_registration.transforms import apply_transform,validate_rigid_transform


class ManualTests(unittest.TestCase):
    def setUp(self):
        self.a=np.array([[0,0,0],[.1,0,0],[0,.12,0],[.1,.12,.01],[.05,.06,.03]])
        angle=.31;self.t=np.eye(4);self.t[:3,:3]=[[np.cos(angle),-np.sin(angle),0],[np.sin(angle),np.cos(angle),0],[0,0,1]];self.t[:3,3]=[3,-1,1.5];self.b=apply_transform(self.a,self.t)
        self.cat={'packet_id':'synthetic-unit-test-catalog','test_fixture':False,'binding':{'hash':'unit-test'},'clouds':{}}
        for role,q in [('fine',self.a),('coarse',self.b)]:self.cat['clouds'][role]={'xyz_m':q.tolist(),'original_rows':list(range(10,15)),'parent_rows':list(range(100,105))}
        self.data={'schema':'pointcloudlab.cave_manual_pairs.v1','status':'draft','packet_id':self.cat['packet_id'],'test_fixture':False,'binding':self.cat['binding'],'point_catalog_sha256':'test-sha','coordinate_unit':'m','transform_direction':'metric_INSPIRE_to_FAST_native_map','T_fine_to_coarse_m':None,'correspondences':[]}
        for i in range(5):self.data['correspondences'].append({'pair_id':'P'+str(i+1),'confidence':'medium','structure_note':'synthetic feature '+str(i),**{role:{'original_row':10+i,'catalog_index':i,'xyz_m':q[i].tolist(),**({'parent_map_row':100+i} if role=='coarse' else {})} for role,q in [('fine',self.a),('coarse',self.b)]}})
        self.cfg=json.loads((ROOT/'configs/methods/cave_preexperiment/configuration_v2.json').read_text(encoding='utf-8'))

    def test_native_mm_conversion_and_correct_transform_direction(self):
        a=metric_points(self.a*1000,'mm');t,info=rigid_initial(a,self.b);np.testing.assert_allclose(t,self.t,atol=1e-12);np.testing.assert_allclose(apply_transform(a,t),self.b,atol=1e-12);self.assertTrue(info['rigid_validation']['valid']);self.assertGreater(np.linalg.norm(apply_transform(self.b,t)-a),1)

    def test_planar_noncollinear_accepted_but_line_and_insufficient_pairs_refused(self):
        q=self.a[:4].copy();q[:,2]=0;t,_=rigid_initial(q,apply_transform(q,self.t));np.testing.assert_allclose(t,self.t,atol=1e-12)
        for a in [q[:3],np.c_[np.arange(5),np.zeros((5,2))],np.zeros((5,3))]:
            with self.subTest(n=len(a)):
                with self.assertRaises(ValueError):rigid_initial(a,a)

    def test_no_scale_or_reflection_can_be_hidden_in_a_rigid_solution(self):
        for b in [self.a*2,self.a*np.array([-1,1,1])]:
            t,_=rigid_initial(self.a,b);self.assertTrue(validate_rigid_transform(t)['valid']);self.assertGreater(pair_diagnostics(self.a,b,t,list('ABCDE'))['all_manual_pairs_rmse_m'],.001)

    def test_draft_preserved_and_requires_separate_explicit_authorization(self):
        with self.assertRaisesRegex(ValueError,'draft'):validate_manual_pairs(self.data,self.cat,'test-sha')
        before=copy.deepcopy(self.data);q=validate_manual_pairs(self.data,self.cat,'test-sha',allow_draft=True);np.testing.assert_array_equal(q['fine'],self.a);self.assertEqual(self.data,before)

    def test_binding_direction_native_rows_coordinates_and_synthetic_boundary_refused(self):
        changes=[('binding',{'hash':'different'}),('packet_id','different'),('point_catalog_sha256','bad'),('test_fixture',True),('coordinate_unit','mm'),('transform_direction','FAST_to_INSPIRE'),('T_fine_to_coarse_m',np.eye(4).tolist())]
        for k,v in changes:
            d=copy.deepcopy(self.data);d[k]=v
            with self.subTest(k=k):
                with self.assertRaises(ValueError):validate_manual_pairs(d,self.cat,'test-sha',allow_draft=True)
        for key,value in [('original_row',99),('parent_map_row',999),('xyz_m',[0,0,0]),('catalog_index',-1)]:
            d=copy.deepcopy(self.data);d['correspondences'][0]['coarse'][key]=value
            with self.subTest(key=key):
                with self.assertRaises(ValueError):validate_manual_pairs(d,self.cat,'test-sha',allow_draft=True)

    def test_duplicate_partial_and_missing_confidence_refused(self):
        variants=[];d=copy.deepcopy(self.data);d['correspondences'][1]['fine']=d['correspondences'][0]['fine'];variants.append(d)
        d=copy.deepcopy(self.data);d['correspondences'][0]['fine']=None;variants.append(d)
        d=copy.deepcopy(self.data);d['correspondences'][0]['confidence']='unrated';variants.append(d)
        for d in variants:
            with self.assertRaises(ValueError):validate_manual_pairs(d,self.cat,'test-sha',allow_draft=True)

    def test_gicp_uses_precomputed_covariances_and_recovers_small_known_rigid_motion(self):
        rng=np.random.default_rng(7);q=rng.uniform(-.2,.2,(100,3));n=rng.normal(size=q.shape);n/=np.linalg.norm(n,axis=1)[:,None]
        t=np.eye(4);a=.02;t[:3,:3]=[[np.cos(a),-np.sin(a),0],[np.sin(a),np.cos(a),0],[0,0,1]];t[:3,3]=[.02,-.015,.03]
        target=apply_transform(q,t);tn=n@t[:3,:3].T
        fine={'solver_points_m':q,'normal_vectors':n,'shape_covariances':shape_covariances(n,.001)};coarse={'solver_points_m':target,'normal_vectors':tn,'shape_covariances':shape_covariances(tn,.001)}
        init=t.copy();init[:3,3]+=[.001,-.001,.001]
        result,info,pairs=run_gicp(fine,coarse,init,self.cfg,debug=False);np.testing.assert_allclose(result,t,atol=1e-6);self.assertEqual(info['correspondence_count'],100);self.assertTrue(info['precomputed_covariances_used']);self.assertEqual(len(pairs),100)
        with self.assertRaises(ValueError):run_gicp(fine,coarse,None,self.cfg,debug=False)

    def test_zero_correspondences_is_not_zero_error_success(self):
        n=np.tile([0.,0.,1.],(len(self.a),1));q={'solver_points_m':self.a,'normal_vectors':n,'shape_covariances':shape_covariances(n,.001)};bad=np.eye(4);bad[0,3]=10
        t,info,pairs=run_gicp(q,q,bad,self.cfg,debug=False);self.assertIsNone(info['inlier_rmse_m']);self.assertEqual(info['status'],'no_correspondences_not_success');self.assertEqual(len(pairs),0);np.testing.assert_array_equal(t,bad)

    def test_archived_pairs_keep_origin_while_mapping_to_new_catalog(self):
        path=ROOT/'data/annotations/cave_lower_right/manual_pairs/20261026_reselected_v1/cave_manual_pairs_1793018490630.json'
        archived=json.loads(path.read_text(encoding='utf-8'))
        new={'packet_id':'fresh-page','test_fixture':False,'binding':copy.deepcopy(archived['binding']),'clouds':{}}
        new['binding']['inputs']['coarse_roi']['path']='new-workset/coarse_work_native.pcd'
        for role in ('coarse','fine'):
            selected=[p[role] for p in reversed(archived['correspondences'])]
            new['clouds'][role]={'original_rows':[p['original_row'] for p in selected],
                                 'xyz_m':[p['xyz_m'] for p in selected],
                                 **({'parent_rows':[p['parent_map_row'] for p in selected]} if role=='coarse' else {})}
        original=copy.deepcopy(archived)
        mapping=map_archived_pairs_to_catalog(archived,new)
        self.assertEqual(mapping['fine']['P1'],5)
        self.assertEqual(archived,original)
        changed=copy.deepcopy(new);changed['clouds']['fine']['xyz_m'][5][0]+=.001
        with self.assertRaisesRegex(ValueError,'coordinates changed'):
            map_archived_pairs_to_catalog(archived,changed)
        changed=copy.deepcopy(new);changed['binding']['inputs']['fine']['sha256']='different'
        with self.assertRaisesRegex(ValueError,'input changed'):
            map_archived_pairs_to_catalog(archived,changed)


if __name__=='__main__':unittest.main()
