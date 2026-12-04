"""Bound manual-point diagnostics and scale-free metric INSPIRE -> FAST fitting."""
from __future__ import annotations
import numpy as np
from .transforms import apply_transform, validate_rigid_transform


def validate_manual_pairs(data, catalog, catalog_sha256, *, allow_draft=False):
    if data.get('schema')!='pointcloudlab.cave_manual_pairs.v1' or data.get('test_fixture') is not False:
        raise ValueError('real manual-pair schema required; synthetic inputs refused')
    if data.get('status')=='draft' and not allow_draft:
        raise ValueError('draft requires explicit current diagnostic authorization')
    if data.get('status') not in ('draft','submitted_awaiting_correspondence_review'):
        raise ValueError('unsupported submission status')
    if data.get('packet_id')!=catalog['packet_id'] or data.get('point_catalog_sha256')!=catalog_sha256 or data.get('binding')!=catalog['binding']:
        raise ValueError('input/configuration/catalog binding mismatch')
    if catalog.get('test_fixture') or data.get('coordinate_unit')!='m' or data.get('transform_direction')!='metric_INSPIRE_to_FAST_native_map':
        raise ValueError('metric INSPIRE -> FAST direction required')
    if data.get('T_fine_to_coarse_m') is not None:
        raise ValueError('point submission must not replace unknown transform with a supplied matrix')
    pairs=data.get('correspondences',[])
    if not 4<=len(pairs)<=6:
        raise ValueError('4–6 complete pairs required for the planned initialization')
    if len({p['pair_id'] for p in pairs})!=len(pairs):raise ValueError('duplicate pair ID')
    if any(p.get('confidence') not in ('high','medium','low','uncertain') or not p.get('structure_note','').strip() for p in pairs):
        raise ValueError('explicit confidence and physical-position note required')
    points={}
    for role in ('fine','coarse'):
        c=catalog['clouds'][role];seen=set();q=[]
        for p in pairs:
            x=p.get(role)
            if not x:raise ValueError('incomplete pair')
            i=x.get('catalog_index')
            if type(i) is not int or not 0<=i<len(c['original_rows']):raise ValueError('invalid catalog index')
            if type(x.get('original_row')) is not int or x['original_row']!=c['original_rows'][i]:raise ValueError('original point row mismatch')
            xyz=np.asarray(x.get('xyz_m'),float)
            if xyz.shape!=(3,) or not np.isfinite(xyz).all() or not np.array_equal(xyz,c['xyz_m'][i]):raise ValueError('point coordinate mismatch')
            if role=='coarse' and x.get('parent_map_row')!=c['parent_rows'][i]:raise ValueError('parent map row mismatch')
            if x['original_row'] in seen:raise ValueError('duplicate point on one side')
            seen.add(x['original_row']);q.append(c['xyz_m'][i])
        points[role]=np.array(q,float)
    if 'draft_session' in data:
        session={p['id']:p for p in data['draft_session']['pairs']}
        for p in pairs:
            s=session.get(p['pair_id'],{})
            if any(s.get(role)!=p[role]['catalog_index'] for role in ('coarse','fine')) or s.get('confidence')!=p['confidence'] or s.get('note')!=p['structure_note']:
                raise ValueError('export and draft session disagree')
        if sum(p.get('coarse') is not None or p.get('fine') is not None for p in session.values())!=len(pairs):raise ValueError('unexported partial pair in draft')
    return points


def map_archived_pairs_to_catalog(data, catalog):
    """Locate archived user-selected rows in a rebuilt catalog without changing their provenance."""
    if (data.get('schema') != 'pointcloudlab.cave_manual_pairs.v1'
            or data.get('status') != 'submitted_awaiting_correspondence_review'
            or data.get('test_fixture') is not False
            or data.get('T_fine_to_coarse_m') is not None
            or data.get('coordinate_unit') != 'm'
            or data.get('transform_direction') != 'metric_INSPIRE_to_FAST_native_map'
            or catalog.get('test_fixture') is not False):
        raise ValueError('real submitted metric pairs required')
    pairs = data.get('correspondences', [])
    if len(pairs) != 6 or len({p['pair_id'] for p in pairs}) != 6:
        raise ValueError('six distinct archived pairs required')
    old_binding = data['binding']; new_binding = catalog['binding']
    for key in ('prepared_artifact_sha256', 'selection_sha256', 'target_review_sha256'):
        if old_binding[key] != new_binding[key]:
            raise ValueError('archived pair and rebuilt catalog binding differ: ' + key)
    for role in ('coarse', 'coarse_roi', 'fine'):
        if (old_binding['inputs'][role]['sha256'] != new_binding['inputs'][role]['sha256']
                or old_binding['inputs'][role]['unit'] != new_binding['inputs'][role]['unit']):
            raise ValueError('archived pair input changed: ' + role)
    mapping = {}
    for role in ('coarse', 'fine'):
        cloud = catalog['clouds'][role]
        indices = {row: i for i, row in enumerate(cloud['original_rows'])}
        if len(indices) != len(cloud['original_rows']):
            raise ValueError('duplicate original row in rebuilt catalog')
        mapped = {}
        for pair in pairs:
            item = pair[role]
            row = item['original_row']
            if row not in indices:
                raise ValueError('archived pair absent from rebuilt catalog: ' + role)
            i = indices[row]
            if not np.array_equal(np.asarray(item['xyz_m']), np.asarray(cloud['xyz_m'][i])):
                raise ValueError('archived pair coordinates changed: ' + role)
            if role == 'coarse' and item['parent_map_row'] != cloud['parent_rows'][i]:
                raise ValueError('archived pair parent map row changed')
            mapped[pair['pair_id']] = i
        mapping[role] = mapped
    return mapping


def rigid_initial(source_m,target_m):
    """Unweighted Kabsch with a proper rotation; numerical collinearity gate only."""
    a,b=np.asarray(source_m,float),np.asarray(target_m,float)
    if a.ndim!=2 or a.shape!=b.shape or a.shape[1]!=3 or len(a)<4 or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError('at least four finite paired Nx3 metric points required')
    ca,cb=a.mean(0),b.mean(0);x,y=a-ca,b-cb;spreads={}
    for role,q in [('fine',x),('coarse',y)]:
        sv=np.linalg.svd(q,compute_uv=False);tol=64*np.finfo(float).eps*max(q.shape)*sv[0]
        if sv[0]<=0 or sv[1]<=tol:raise ValueError('coincident or numerically collinear manual points: '+role)
        spreads[role]={'centered_singular_values_m':sv.tolist(),'numerical_rank':int(np.count_nonzero(sv>tol)),
            'second_to_first_ratio':float(sv[1]/sv[0]),'third_to_first_ratio':float(sv[2]/sv[0]),'numerical_rank_tolerance_m':float(tol)}
    u,sv,vt=np.linalg.svd(x.T@y);sign=1 if np.linalg.det(vt.T@u.T)>0 else -1
    r=vt.T@np.diag([1,1,sign])@u.T
    t=np.eye(4);t[:3,:3]=r;t[:3,3]=cb-r@ca
    validity=validate_rigid_transform(t)
    if not validity['valid']:raise ValueError('initial estimate is not rigid')
    return t,{'method':'unweighted no-scale proper-rotation least squares; all submitted pairs retained',
        'weights':'equal; confidence labels retained, not converted to invented numerical weights','spreads':spreads,
        'rigid_validation':validity,'cross_covariance_singular_values_m2':sv.tolist(),
        'scope':'numerical noncollinearity only; not proof of physical correspondence or pose uniqueness'}


def pair_diagnostics(fine,coarse,transform,ids):
    if not validate_rigid_transform(transform)['valid']:raise ValueError('finite rigid transform required')
    residual=apply_transform(fine,transform)-coarse;norms=np.linalg.norm(residual,axis=1)
    edges=[]
    for i in range(len(fine)):
        for j in range(i+1,len(fine)):
            a,b=np.linalg.norm(fine[i]-fine[j]),np.linalg.norm(coarse[i]-coarse[j])
            edges.append({'pair_ids':[ids[i],ids[j]],'fine_distance_m':float(a),'coarse_distance_m':float(b),'coarse_minus_fine_m':float(b-a)})
    return {'pair_count':len(fine),'pairs':[{'pair_id':name,'residual_xyz_m':r.tolist(),'residual_norm_m':float(d)} for name,r,d in zip(ids,residual,norms)],
        'all_manual_pairs_rmse_m':float(np.sqrt(np.mean(norms**2))),'max_manual_pair_residual_m':float(norms.max()),
        'pairwise_rigid_invariant_distances':edges,'max_absolute_pairwise_distance_mismatch_m':max(abs(e['coarse_minus_fine_m']) for e in edges),
        'interpretation':'in-sample human-point fit, not independent validation; GICP does not optimize these paired residuals'}


def run_gicp(fine,coarse,initial,cfg,*,debug=True):
    """Single native GICP call; the same function can be reused by automatic baselines."""
    import open3d as o3d
    if initial is None or not validate_rigid_transform(initial)['valid']:raise ValueError('explicit rigid initialization required')
    pcd=[]
    for arrays in (fine,coarse):
        q=np.asarray(arrays['solver_points_m']);cov=np.asarray(arrays['shape_covariances']);n=np.asarray(arrays['normal_vectors'])
        if q.shape!=(len(q),3) or cov.shape!=(len(q),3,3) or not np.isfinite(q).all() or not np.isfinite(cov).all():raise ValueError('invalid prepared points/covariances')
        if not np.all(np.linalg.eigvalsh(cov)>0):raise ValueError('nonpositive shape covariance')
        cloud=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(q));cloud.normals=o3d.utility.Vector3dVector(n);cloud.covariances=o3d.utility.Matrix3dVector(cov)
        if not np.array_equal(np.asarray(cloud.covariances),cov):raise ValueError('prepared covariance not preserved')
        pcd.append(cloud)
    g=cfg['gicp'];o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Debug if debug else o3d.utility.VerbosityLevel.Error)
    try:
        result=o3d.pipelines.registration.registration_generalized_icp(pcd[0],pcd[1],g['max_correspondence_distance_m'],initial,
            o3d.pipelines.registration.TransformationEstimationForGeneralizedICP(epsilon=g['covariance_epsilon_dimensionless']),
            o3d.pipelines.registration.ICPConvergenceCriteria(relative_fitness=g['relative_fitness'],relative_rmse=g['relative_rmse'],max_iteration=g['max_iteration']))
    finally:o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Info)
    if not validate_rigid_transform(result.transformation)['valid']:raise ValueError('GICP returned a non-rigid result')
    count=len(result.correspondence_set)
    return np.asarray(result.transformation).copy(),{'library':'Open3D','version':o3d.__version__,'source':'metric_INSPIRE','target':'FAST native m',
        'fitness_fine_source_denominator':len(fine['solver_points_m']),'fitness':float(result.fitness),'correspondence_count':count,
        'inlier_rmse_m':float(result.inlier_rmse) if count else None,'library_raw_inlier_rmse':float(result.inlier_rmse),
        'status':'returned_with_correspondences' if count else 'no_correspondences_not_success','precomputed_covariances_used':True,
        'stop_reason':'native API returned; infer stopping branch from separately captured iteration log; no optimality or localization claim',
        'configuration':g,'robust_kernel':'Open3D default L2','manual_point_pairs_used_by_GICP':False},np.asarray(result.correspondence_set).copy()
