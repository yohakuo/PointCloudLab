"""Bounded single-factor follow-up experiments, isolated from manual diagnostics."""
import copy
import csv
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import traceback
import numpy as np
from scipy.spatial import cKDTree
from . import cave_workflow_common as common
from . import cave_automatic_baseline as base
from .cave_automatic_report import verify_attempt,pose_difference
from .cave_pcd_export import read_binary_pcd
from .transforms import apply_transform

CASES={
    "strict_mutual":{"factor":"matching","change":"strict mutual only; no fallback"},
    "radius27":{"factor":"feature radius","radius_m":.027},
    "radius72":{"factor":"feature radius","radius_m":.072},
    "budget1m":{"factor":"RANSAC budget","max_iteration":1000000},
    "distance27":{"factor":"RANSAC distance gate","distance_m":.027},
    "edge80":{"factor":"edge length checker","edge_ratio":.8},
}


def strict_pairs(features):
    f,c=features["fine"].T,features["coarse"].T
    to_c=cKDTree(c).query(f,workers=1)[1]
    to_f=cKDTree(f).query(c,workers=1)[1]
    source=np.arange(len(f));mask=to_f[to_c]==source
    return np.column_stack([source[mask],to_c[mask]]).astype(np.int32)


def case_recipe(parent,name):
    recipe=copy.deepcopy(parent);case=CASES[name]
    if "radius_m" in case:
        recipe["preprocessing"]["feature_radius_m"]=case["radius_m"]
        recipe["feature_dependency"]["local_support_bound_m"]=2*case["radius_m"]+recipe["preprocessing"]["normal_radius_m"]
    if "max_iteration" in case:recipe["ransac"]["max_iteration"]=case["max_iteration"]
    if "distance_m" in case:recipe["ransac"]["max_correspondence_distance_m"]=case["distance_m"]
    if "edge_ratio" in case:recipe["ransac"]["edge_length_checker"]=case["edge_ratio"]
    return recipe


def sample_edge_consistency(prepared,pairs,ratio=.9,samples=100000):
    """Geometry-only necessary conditions, not proof of a four-point pose."""
    rng=np.random.default_rng(55001);chosen=rng.integers(0,len(pairs),(samples,4))
    selected=pairs[chosen];fine=prepared["fine"]["solver_points_m"][selected[:,:,0]]
    coarse=prepared["coarse"]["solver_points_m"][selected[:,:,1]]
    ok=np.ones(samples,bool)
    for i in range(4):
        for j in range(i):
            a=np.linalg.norm(fine[:,i]-fine[:,j],axis=1);b=np.linalg.norm(coarse[:,i]-coarse[:,j],axis=1)
            ok &= (a>0)&(b>0)&(a>ratio*b)&(b>ratio*a)
    return {"samples":samples,"seed":55001,"edge_ratio":ratio,"four_point_sets_passing_edges":int(ok.sum()),
        "interpretation":"four distinct source and target points with strictly positive edges; stricter than native checker; not a pose certificate"}


def native_edge_probe(prepared,pairs,samples=100000):
    """Separate native zero-edge acceptance from four-distinct-point checks."""
    chosen=np.random.default_rng(55001).integers(0,len(pairs),(samples,4));selected=pairs[chosen]
    f=prepared['fine']['solver_points_m'][selected[:,:,0]];c=prepared['coarse']['solver_points_m'][selected[:,:,1]]
    accepted=np.ones(samples,bool);distinct=np.ones(samples,bool)
    for i in range(4):
        for j in range(i):
            a=np.linalg.norm(f[:,i]-f[:,j],axis=1);b=np.linalg.norm(c[:,i]-c[:,j],axis=1)
            accepted &= (a>=.9*b)&(b>=.9*a)
            distinct &= (selected[:,i,0]!=selected[:,j,0])&(selected[:,i,1]!=selected[:,j,1])
    return {'samples':samples,'native_style_edge_pass':int(accepted.sum()),
        'pass_with_four_distinct_source_and_target':int(np.count_nonzero(accepted&distinct)),
        'pass_with_repeated_indices':int(np.count_nonzero(accepted&~distinct)),
        'warning':'simulated necessary edge checks only; native winning sample IDs are not captured'}


def run_process(directory,workset,task,seed,limit):
    logdir=directory if task=="features" else directory/f"seed_{seed}"
    command=[sys.executable,"-B","-m","pointcloud_registration.cave_failure_diagnosis","--worker",task,
        "--run",str(directory),"--workset",str(workset)]
    if seed is not None:command += ["--seed",str(seed)]
    env={**os.environ,"PYTHONIOENCODING":"utf-8"}
    start=time.perf_counter()
    try:
        with (logdir/"worker.log").open("xb") as stream:
            proc=subprocess.run(command,cwd=common.ROOT,env=env,stdout=stream,stderr=subprocess.STDOUT,timeout=limit)
        status="returned" if proc.returncode==0 else "process_failed";code=proc.returncode
    except subprocess.TimeoutExpired:status,code="timeout",None
    common.write_json(logdir/"process.json",{"command":command,"status":status,"exit_code":code,
        "timeout_seconds":limit,"wall_seconds":time.perf_counter()-start})
    if status!="returned":
        if task=="features":raise RuntimeError("feature dependency failed: "+status)
        if not (logdir/"result.json").exists():
            common.write_json(logdir/"result.json",{"seed":seed,"status":status,"ransac_transform":None,
                "gicp_transform":None,"manual_pairs_or_poses_read":False})


def run(out,parent_run,authorization,entry,cases):
    out,parent_run=map(lambda p:Path(p).resolve(),(out,parent_run));out.mkdir(parents=True,exist_ok=False)
    start=time.perf_counter()
    try:
        base.snapshot(out,entry)
        parent_checks={str(parent_run/k):v for k,v in base.read(parent_run/"artifact_manifest.json").items()}
        base.verify_hashes(parent_checks)
        bindings=base.read(parent_run/"input_bindings.json");base.verify_hashes(bindings["sha256"])
        common.write_json(out/"input_bindings.json",{"parent_run":str(parent_run),"sha256":{**parent_checks,**bindings["sha256"]},"workset":bindings["workset"]})
        common.write_json(out/"attempt.json",{"command":[sys.executable,*sys.argv],"user_instruction":authorization,
            "cases":{name:CASES[name] for name in cases},"seeds":[42,43,44],"branches":["pp","pm","mp","mm"],
            "manual_inputs_used_for_solver":False,"case_selection":"pre-registered; one factor from original branch recipe"})
        edge_checks={}
        for branch in ("pp","pm","mp","mm"):
            directory=parent_run/branch
            prepared=base.load_prepared(directory/"prepared_inputs")
            features=dict(np.load(directory/"shared_features.npz"))
            edge_checks[branch]={"original":sample_edge_consistency(prepared,features["correspondences"]),
                "strict_mutual":sample_edge_consistency(prepared,strict_pairs(features))}
        common.write_json(out/"matching_geometry.json",edge_checks)
        # Execute case groups in the requested factor order, not best-result order.
        for name in cases:
            for branch in ("pp","pm","mp","mm"):
                directory=out/name/branch;directory.mkdir(parents=True)
                original=parent_run/branch
                workset=original/"prepared_inputs"
                recipe=case_recipe(base.read(original/"effective_recipe.json"),name)
                common.write_json(directory/"effective_recipe.json",recipe)
                common.write_json(directory/"case.json",{"case":name,"branch":branch,"factor":CASES[name],
                    "parent_recipe_sha256":common.sha256_file(original/"effective_recipe.json"),
                    "prepared_directory":str(workset),"manual_inputs_used":False})
                if "radius_m" in CASES[name]:run_process(directory,workset,"features",None,1800)
                else:
                    features=dict(np.load(original/"shared_features.npz"))
                    if name=="strict_mutual":features["correspondences"]=strict_pairs(features)
                    np.savez_compressed(directory/"shared_features.npz",**features)
                    matching=base.read(original/"shared_features.json")
                    if name=="strict_mutual":
                        matching=copy.deepcopy(matching);matching["matching"].update(actual_match_count=len(features["correspondences"]),one_way_fallback_observed=False)
                    common.write_json(directory/"shared_features.json",{"source":str(original/"shared_features.npz"),
                        "matching":matching["matching"],"features_recomputed":False,"strict_only":name=="strict_mutual"})
                shared_sha=common.sha256_file(directory/"shared_features.npz")
                for seed in (42,43,44):
                    (directory/f"seed_{seed}").mkdir()
                    print(f"{name}/{branch}/{seed}",flush=True)
                    run_process(directory,workset,"seed",seed,1800)
                    if common.sha256_file(directory/"shared_features.npz")!=shared_sha:raise ValueError("features changed")
                    print(base.read(directory/f"seed_{seed}/result.json")["status"],flush=True)
        base.verify_hashes(parent_checks);base.verify_hashes(bindings["sha256"])
        common.write_json(out/"completion.json",{"status":"diagnostic_cases_finished","cases":cases,"attempts":len(cases)*12,
            "wall_seconds":time.perf_counter()-start,"raw_inputs_unchanged":True})
    except Exception:
        (out/"failure.txt").write_text(traceback.format_exc(),encoding="utf-8");raise
    finally:base.seal(out)
    return out


def report(out,run,manual,entry):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out,run,manual=map(lambda p:Path(p).resolve(),(out,run,manual));out.mkdir(parents=True,exist_ok=False)
    started=time.perf_counter()
    try:
        base.snapshot(out,entry)
        common.write_json(out/'attempt.json',{'command':[sys.executable,*sys.argv],
            'run':str(run),'manual_diagnostic_run':str(manual),'scope':'existing results only; no solver rerun'})
        checks={str(run/k):v for k,v in base.read(run/"artifact_manifest.json").items()};base.verify_hashes(checks)
        bindings=base.read(run/"input_bindings.json");base.verify_hashes(bindings["sha256"])
        cases=base.read(run/"completion.json")["cases"];parent=Path(bindings["parent_run"])
        rows=[];results=[];verification={}
        for name in cases:
            for branch in ("pp","pm","mp","mm"):
                directory=run/name/branch;prepared=base.load_prepared(parent/branch/"prepared_inputs")
                recipe=base.read(directory/"effective_recipe.json")
                if recipe!=case_recipe(base.read(parent/branch/"effective_recipe.json"),name):raise ValueError("case configuration changed")
                for seed in (42,43,44):
                    result=base.read(directory/f"seed_{seed}/result.json");identifier=f"{name}/{branch}/{seed}"
                    verification[identifier]=verify_attempt(result,prepared,recipe,directory/f"seed_{seed}")
                    match=base.read(directory/"shared_features.json")["matching"]
                    row={"case":name,"branch":branch,"seed":seed,"matches":match["actual_match_count"],
                        "status":result["status"],"ransac_correspondences":result.get("ransac",{}).get("correspondence_count"),
                        "fine_18mm_fraction":None,"coarse_18mm_fraction":None,"gicp_rmse_mm":None}
                    if result["gicp_transform"] is not None:
                        row.update(fine_18mm_fraction=result["gicp_fixed_fit"]["fine_to_coarse"]["gates"][1]["inlier_fraction"],
                            coarse_18mm_fraction=result["gicp_fixed_fit"]["coarse_to_fine"]["gates"][1]["inlier_fraction"],
                            gicp_rmse_mm=result["gicp"]["inlier_rmse_m"]*1000)
                    rows.append(row);results.append(dict(result,identifier=identifier,case=name,branch=branch))
        with (out/"results.csv").open("x",newline="",encoding="utf-8-sig") as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        common.write_json(out/"all_results.json",results)
        if 'strict_mutual' in cases:
            matching_review(out,run,parent)
        if 'budget1m' in cases:
            budget_review(out,run,parent)
        if 'distance27' in cases and 'edge80' in cases:
            threshold_review(out,run,parent)
        native_probes={}
        for branch in ('pp','pm','mp','mm'):
            prepared_branch=base.load_prepared(parent/branch/'prepared_inputs');features=dict(np.load(parent/branch/'shared_features.npz'))
            native_probes[branch]={'original':native_edge_probe(prepared_branch,features['correspondences']),
                'strict_mutual':native_edge_probe(prepared_branch,strict_pairs(features))}
        common.write_json(out/'native_sampling_diagnostic.json',native_probes)
        # No manual transform was loaded by any solver or used to select cases.
        manual_checks={str(manual/k):v for k,v in base.read(manual/"artifact_manifest.json").items()};base.verify_hashes(manual_checks)
        poses=base.read(manual/"matrices_and_fit.json");prepared=base.load_prepared(bindings["workset"])
        comparisons=[];reference=prepared["fine"]["solver_points_m"].mean(0)
        for r in results:
            if r["gicp_transform"] is not None:
                for name,p in poses.items():comparisons.append({"automatic":r["identifier"],"manual":name,
                    **pose_difference(np.array(r["gicp_transform"]),np.array(p["transform"]),reference)})
        common.write_json(out/"manual_comparison.json",{"diagnostic_only":True,"fixed_fine_reference_m":reference.tolist(),"comparisons":comparisons})
        feature_support=[]
        for r in results:
            if r['ransac_transform'] is None:continue
            features=dict(np.load(run/r['case']/r['branch']/'shared_features.npz'));pairs=features['correspondences']
            matrix=np.array(r['ransac_transform']);fq=apply_transform(prepared['fine']['solver_points_m'],matrix)
            distance=np.linalg.norm(fq[pairs[:,0]]-prepared['coarse']['solver_points_m'][pairs[:,1]],axis=1)
            gate=case_recipe(base.read(parent/r['branch']/'effective_recipe.json'),r['case'])['ransac']['max_correspondence_distance_m']
            feature_support.append({'candidate':r['identifier'],'input_matches':len(pairs),'RANSAC_gate_m':gate,
                'input_feature_pairs_consistent_with_coarse_pose':int(np.count_nonzero(distance<=gate+1e-12)),
                'nearest_cloud_pairs_returned_by_RANSAC':r['ransac']['correspondence_count']})
        common.write_json(out/'coarse_feature_support.json',feature_support)
        stability=[]
        for case in cases:
            for branch in ('pp','pm','mp','mm'):
                subset=[r for r in results if r['case']==case and r['branch']==branch and r['gicp_transform'] is not None]
                import itertools
                differences=[pose_difference(np.array(a['gicp_transform']),np.array(b['gicp_transform']),reference)
                    for a,b in itertools.combinations(subset,2)]
                stability.append({'case':case,'branch':branch,'candidates':len(subset),
                    'max_rotation_deg':max((d['rotation_deg'] for d in differences),default=None),
                    'max_reference_displacement_m':max((d['fixed_fine_reference_displacement_m'] for d in differences),default=None)})
        common.write_json(out/'within_branch_stability.json',stability)
        # Crop-support diagnostic: full FAST map vs existing cropped solver support.
        frozen=base.read(parent/"parent_frozen_configuration.json")
        raw=read_binary_pcd(frozen["inputs"]["coarse"]["path"])
        xyz=np.column_stack([raw[k] for k in ("x","y","z")]).astype(float)
        tree=cKDTree(xyz);small=cKDTree(prepared["coarse"]["solver_points_m"])
        roi=read_binary_pcd(Path(bindings['workset'])/'working_copies/coarse_work_native.pcd')
        roi_xyz=np.column_stack([roi[k] for k in ('x','y','z')]).astype(float);roi_tree=cKDTree(roi_xyz)
        support={}
        for radius in (.027,.045,.072):
            full=tree.query_ball_point(prepared["coarse"]["solver_points_m"],radius,return_length=True,workers=1)
            inside=small.query_ball_point(prepared["coarse"]["solver_points_m"],radius,return_length=True,workers=1)
            cropped=roi_tree.query_ball_point(prepared['coarse']['solver_points_m'],radius,return_length=True,workers=1)
            if np.any(cropped>full):raise ValueError('raw cropped neighborhood exceeds parent map')
            support[str(radius)]={"full_raw_map_neighbor_count_quantiles":np.quantile(full,[0,.25,.5,.75,1]).tolist(),
                'cropped_raw_neighbor_count_quantiles':np.quantile(cropped,[0,.25,.5,.75,1]).tolist(),
                'points_with_raw_neighbors_outside_crop':int(np.count_nonzero(full>cropped)),
                'raw_crop_loss_fraction_quantiles':np.quantile((full-cropped)/full,[0,.25,.5,.75,1]).tolist(),
                "solver_neighbor_count_quantiles":np.quantile(inside,[0,.25,.5,.75,1]).tolist(),
                "warning":"full-vs-cropped raw points share parent sampling; representative counts have different density; no expanded-context FPFH experiment performed"}
        common.write_json(out/"support_diagnostic.json",support)
        groups={name:{"attempts":sum(r["case"]==name for r in results),
            "returned_ransac":sum(r["case"]==name and r["ransac_transform"] is not None for r in results),
            "returned_gicp":sum(r["case"]==name and r["gicp_transform"] is not None for r in results)} for name in cases}
        common.write_json(out/"summary.json",groups)
        fig,ax=plt.subplots(figsize=(10,4),layout="constrained")
        ax.bar(list(groups),[groups[k]["returned_gicp"] for k in groups],color="#237c9c")
        ax.set(ylabel="GICP returned candidates / 12 attempts",ylim=(0,12),title="Single-factor screen; returned pose is not localization proof")
        ax.tick_params(axis="x",rotation=20);fig.savefig(out/"case_summary.png",dpi=160);plt.close(fig)
        frame=base.read(Path(bindings['workset'])/'workset_manifest.json')['independent_display_frames']['coarse']
        origin=np.array(frame['origin_m']);basis=np.array(frame['basis_columns_uvn']);local=lambda q:(q-origin)@basis*1000
        cq=local(prepared['coarse']['solver_points_m'])
        for case in cases:
            # Seed42 is preselected for display; all seeds remain in result/metric files.
            chosen=[r for r in results if r['case']==case and r['seed']==42]
            clouds=[local(apply_transform(prepared['fine']['solver_points_m'],np.array(r['gicp_transform'])))
                if r['gicp_transform'] is not None else None for r in chosen]
            allq=np.concatenate([cq,*[q for q in clouds if q is not None]]);lo=allq.min(0);hi=allq.max(0);pad=np.maximum((hi-lo)*.05,5)
            fig,axes=plt.subplots(3,4,figsize=(15,10),layout='constrained')
            for col,(r,q) in enumerate(zip(chosen,clouds)):
                for row,(i,j) in enumerate(((0,1),(0,2),(1,2))):
                    ax=axes[row,col];ax.set_title(r['branch']+' / seed42')
                    if q is None:ax.text(.5,.5,'No automatic pose',ha='center',va='center',transform=ax.transAxes);ax.set_axis_off();continue
                    ax.scatter(cq[:,i],cq[:,j],s=3,c='#d8792c',alpha=.6,linewidths=0);ax.scatter(q[:,i],q[:,j],s=2,c='#168aab',alpha=.6,linewidths=0)
                    ax.set(xlim=(lo[i]-pad[i],hi[i]+pad[i]),ylim=(lo[j]-pad[j],hi[j]+pad[j]),xlabel='uvn'[i]+' (mm)',ylabel='uvn'[j]+' (mm)');ax.set_aspect('equal',adjustable='box')
            fig.suptitle(case+' | fixed seed42, all sign branches | returned poses are not ground truth')
            fig.savefig(out/(case+'_three_views.png'),dpi=140);plt.close(fig)
        common.write_json(out/"verification.json",{"status":"technical_checks_passed_not_physical_truth","run_artifacts":len(checks),
            "bound_inputs":len(bindings["sha256"]),"attempts":verification,"manual_only_after_solve":True})
        lines=["# 自动初值失败逐项排查","","所有实验相对原符号分支只改变一个因素；四分支、三个种子完整保留。","",
            "| 案例 | 变量 | 返回粗位姿 | 返回 GICP 候选 |","|---|---|---:|---:|"]
        for name,g in groups.items():lines.append(f"| {name} | {CASES[name]} | {g['returned_ransac']}/12 | {g['returned_gicp']}/12 |")
        lines += ["","匹配几何必要条件见源运行 matching_geometry.json。特征半径为27/72 mm时法向仍是原18 mm估计；不等于已解决裁剪上下文差异。",
            "预算只比较10万到100万次；零返回不能排除更大预算有效。门限27 mm与边长比0.8分别单独改变，GICP门限始终18 mm。",
            "局部法向和覆盖依据原 step52 核查与 support_diagnostic.json；完整地图邻域与代表点邻域密度不同，不能直接用点数差证明裁剪是根因。",
            "native_sampling_diagnostic.json 区分原生带重复采样的零长度边放行与四对不同点的边长相容。它不记录实际最佳采样组，不能据此认定全部候选来自退化抽样。coarse_feature_support.json 单独统计粗位姿对实际特征匹配的支持，不能与RANSAC全云最近邻对应数混为一谈。",
            "within_branch_stability.json 保存同分支种子间的旋转/参考点位移差；各案例三视图预先固定展示seed42，所有种子保留在all_results.json，未挑选最好看的结果。",
            "无独立真值。人工位姿只用于求解后的差异诊断，接近人工不等于正确。未做最终替换，未修复未知表面或更改原数据。"]
        (out/"report.md").write_text("\n".join(lines)+"\n",encoding="utf-8")
        base.verify_hashes(checks);base.verify_hashes(bindings["sha256"])
        common.write_json(out/'completion.json',{'status':'report_verified_no_solver_rerun',
            'wall_seconds':time.perf_counter()-started,'attempts_verified':len(results)})
    except Exception:
        (out/"failure.txt").write_text(traceback.format_exc(),encoding="utf-8");raise
    finally:base.seal(out)
    return out


def threshold_review(out,run,parent):
    """Recompute fixed-gate metrics for saved single-factor gate experiments."""
    import itertools
    from .cave_configuration import fixed_fit_metrics

    def equal(a,b):
        if isinstance(a,dict):return a.keys()==b.keys() and all(equal(a[k],b[k]) for k in a)
        if isinstance(a,list):return len(a)==len(b) and all(equal(x,y) for x,y in zip(a,b))
        if isinstance(a,(int,float)):return bool(np.isclose(a,b,rtol=1e-10,atol=1e-12))
        return a==b

    parent_checks={str(parent/k):v for k,v in base.read(parent/'artifact_manifest.json').items()}
    base.verify_hashes(parent_checks)
    rows=[];metrics=[];results=[];controls=[];stability=[]
    for branch in ('pp','pm','mp','mm'):
        original=parent/branch;prepared=base.load_prepared(original/'prepared_inputs')
        recipe=base.read(original/'effective_recipe.json')
        features=dict(np.load(original/'shared_features.npz'))
        reference=prepared['fine']['solver_points_m'].mean(0)
        for mode,directory in [('baseline',original),('distance27',run/'distance27'/branch),('edge80',run/'edge80'/branch)]:
            config=base.read(directory/'effective_recipe.json')
            expected=recipe if mode=='baseline' else case_recipe(recipe,mode)
            if config!=expected:raise ValueError('threshold comparison changed another factor')
            if config['gicp']['max_correspondence_distance_m']!=.018 or config['evaluation']['gates_m']!=[.009,.018,.036]:
                raise ValueError('fixed GICP/evaluation gates changed')
            if config['ransac']['max_iteration']!=100000:raise ValueError('threshold budget changed')
            copied=dict(np.load(directory/'shared_features.npz'))
            if copied.keys()!=features.keys() or any(not np.array_equal(features[k],copied[k]) for k in features):
                raise ValueError('threshold comparison changed features or matches')
            if mode!='baseline':
                case=base.read(directory/'case.json')
                if Path(case['prepared_directory']).resolve()!=(original/'prepared_inputs').resolve() or case['manual_inputs_used']:
                    raise ValueError('threshold input identity/manual mismatch')
            controls.append({'mode':mode,'branch':branch,'prepared_directory':str(original/'prepared_inputs'),
                'prepared_sha256':{p.name:common.sha256_file(p) for p in (original/'prepared_inputs').glob('*.npz')},
                'features_sha256':common.sha256_file(directory/'shared_features.npz'),
                'features_and_actual_matches_equal':True,'actual_matches':len(features['correspondences']),
                'effective_recipe':config,'matching':base.read(directory/'shared_features.json')['matching']})
            subset=[]
            for seed in (42,43,44):
                d=directory/f'seed_{seed}';r=base.read(d/'result.json');verify_attempt(r,prepared,config,d)
                if r['manual_pairs_or_poses_read']:raise ValueError('manual solver input')
                if r['gicp_transform'] is not None and r['gicp']['configuration']!=config['gicp']:
                    raise ValueError('actual GICP config differs')
                process=base.read(d/'process.json')
                row={'mode':mode,'branch':branch,'seed':seed,'status':r['status'],
                    'ransac_gate_mm':1000*config['ransac']['max_correspondence_distance_m'],
                    'edge_ratio':config['ransac']['edge_length_checker'],
                    'ransac_seconds':r['timings']['ransac_seconds'],'gicp_seconds':r['timings'].get('gicp_seconds'),
                    'process_seconds':process.get('wall_seconds',process.get('process_wall_seconds')),
                    'fine_18mm_percent':None,'coarse_18mm_percent':None,'fit_rmse_mm':None}
                for stage in ('ransac','gicp'):
                    if r[stage+'_transform'] is None:continue
                    matrix=np.array(r[stage+'_transform'])
                    measured=fixed_fit_metrics(prepared['fine']['solver_points_m'],prepared['coarse']['solver_points_m'],matrix,[.009,.018,.036])
                    if not equal(measured,r[stage+'_fixed_fit']):raise ValueError('threshold fixed metrics mismatch')
                    for direction,fit in measured.items():
                        for gate in fit['gates']:
                            metrics.append({'mode':mode,'branch':branch,'seed':seed,'stage':stage,'direction':direction,
                                'denominator':fit['source_denominator'],**gate,
                                **{'untruncated_'+k+'_mm':1000*v for k,v in fit['untruncated_nearest_quantiles_m'].items()}})
                    if stage=='gicp':
                        row.update(fine_18mm_percent=100*measured['fine_to_coarse']['gates'][1]['inlier_fraction'],
                            coarse_18mm_percent=100*measured['coarse_to_fine']['gates'][1]['inlier_fraction'],
                            fit_rmse_mm=1000*r['gicp']['inlier_rmse_m'])
                rows.append(row);subset.append(r)
                results.append(dict(r,mode=mode,branch=branch,result_path=str(d/'result.json'),process=process,
                    log_summary=[s for s in (d/'worker.log').read_text(encoding='utf-8').splitlines()
                        if 'RANSAC' in s or 'registration fitness=' in s]))
            for stage in ('ransac','gicp'):
                pairs=[{'seeds':[a['seed'],b['seed']],**pose_difference(np.array(a[stage+'_transform']),np.array(b[stage+'_transform']),reference)}
                    for a,b in itertools.combinations(subset,2) if a[stage+'_transform'] is not None and b[stage+'_transform'] is not None]
                stability.append({'mode':mode,'branch':branch,'stage':stage,'pairwise':pairs})
    for filename,data in [('threshold_results.csv',rows),('threshold_fixed_metrics.csv',metrics)]:
        with (out/filename).open('x',newline='',encoding='utf-8-sig') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(data[0]));writer.writeheader();writer.writerows(data)
    common.write_json(out/'threshold_all_results.json',results)
    common.write_json(out/'threshold_review.json',{'controls':controls,'attempts':rows,'stability':stability,
        'fixed_fine_reference_m':reference.tolist(),'manual_inputs_read_by_this_review':False,
        'actual_native_sample_groups':None,'actual_iterations_and_stop_branch':None,
        'parent_artifacts_verified':len(parent_checks),'scope':'saved 36 attempts; metric INSPIRE -> FAST native map'})
    def fmt(v):return '—' if v is None else f'{v:.3f}'
    lines=['# 距离与边长门限：既有结果复核','','只复核step53基线及step55/distance27、edge80，共36次；未重跑求解。',
        '每分支固定点集/法向/特征/匹配/10万预算；distance27只改13.5→27 mm，edge80只改0.9→0.8；GICP始终18 mm。',
        '四分支pp/pm/mp/mm=(FAST,INSPIRE)符号，种子42/43/44；FAST2170、INSPIRE2419个9 mm代表点。',
        '变换：已转米INSPIRE→FAST原地图，无缩放、无镜像；未知位姿为null。','',
        '|案例|分支|种子|RANSAC秒|GICP秒|精→粗18mm %|粗→精18mm %|拟合RMSE mm|状态|',
        '|---|---|---:|---:|---:|---:|---:|---:|---|']
    for r in rows:
        lines.append('|'+ '|'.join([r['mode'],r['branch'],str(r['seed']),
            *[fmt(r[k]) for k in ('ransac_seconds','gicp_seconds','fine_18mm_percent','coarse_18mm_percent','fit_rmse_mm')],r['status']])+'|')
    lines += ['','全部粗/细化、双向9/18/36 mm比例、门限内RMSE和未截断分位数见threshold_fixed_metrics.csv；无位姿者不编造指标，状态见36行主表。',
        '全部矩阵、失败、耗时、实际子进程命令、日志摘要及原结果路径见threshold_all_results.json；控制变量、输入哈希、全部种子对稳定性见threshold_review.json。',
        '','## 观察事实','','基线0/12返回；距离27 mm返回2/12；边长比0.8返回12/12。返回率只描述筛选/求解行为。',
        '粗细化使用同一9/18/36 mm评价门限，拟合变化须按固定门限比较，RANSAC内部27 mm fitness不能与13.5 mm直接比较。',
        '','## 解释假设','','放宽检查可能使更多假设进入验证，但实际抽样组未保存；不能证明所有新候选由非退化四点约束产生。',
        '边长放宽后的异号候选较集中，同号仍多解；集中或内部拟合改善都不确认真实位置。',
        '','## 缺失信息','','独立位置/精度真值、严格留出、独立复测、原生实际抽样组与迭代停止分支仍缺失。人工候选仅属公共报告的求解后诊断；本专项函数不读取人工资料。']
    (out/'threshold_review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    base.verify_hashes(parent_checks)


def budget_review(out,run,parent):
    """Audit saved 100k/1m results; never invoke the solver or load manual poses."""
    import itertools
    import re
    from .cave_configuration import fixed_fit_metrics
    rows=[];results=[];branches={};stability=[]
    for branch in ('pp','pm','mp','mm'):
        original=parent/branch;higher=run/'budget1m'/branch
        prepared=base.load_prepared(original/'prepared_inputs')
        recipe=base.read(original/'effective_recipe.json')
        changed=base.read(higher/'effective_recipe.json')
        if recipe['ransac']['max_iteration']!=100000 or changed!=case_recipe(recipe,'budget1m'):
            raise ValueError('budget comparison changed another factor')
        case=base.read(higher/'case.json')
        if Path(case['prepared_directory']).resolve()!=(original/'prepared_inputs').resolve():
            raise ValueError('budget comparison changed prepared inputs')
        features=dict(np.load(original/'shared_features.npz'))
        copied=dict(np.load(higher/'shared_features.npz'))
        if features.keys()!=copied.keys() or any(not np.array_equal(features[k],copied[k]) for k in features):
            raise ValueError('budget comparison changed features or actual matches')
        branches[branch]={'fine_points':len(prepared['fine']['solver_points_m']),
            'coarse_points':len(prepared['coarse']['solver_points_m']),
            'prepared_directory':str(original/'prepared_inputs'),
            'prepared_sha256':{p.name:common.sha256_file(p) for p in (original/'prepared_inputs').glob('*.npz')},
            'baseline_features_sha256':common.sha256_file(original/'shared_features.npz'),
            'higher_features_sha256':common.sha256_file(higher/'shared_features.npz'),
            'features_and_actual_matches_array_equal':True,'only_recipe_change':'ransac.max_iteration: 100000 -> 1000000',
            'actual_matches':len(features['correspondences']),
            'baseline_feature_metadata':base.read(original/'shared_features.json')}
        reference=prepared['fine']['solver_points_m'].mean(0)
        for mode,directory,config in (('budget100k',original,recipe),('budget1m',higher,changed)):
            subset=[]
            for seed in (42,43,44):
                d=directory/f'seed_{seed}';r=base.read(d/'result.json')
                verify_attempt(r,prepared,config,d)
                if r['manual_pairs_or_poses_read'] or r['ransac']['criteria']!={
                    'max_iteration':config['ransac']['max_iteration'],'confidence':config['ransac']['confidence']}:
                    raise ValueError('budget solver criteria/manual input mismatch')
                logs=[line for line in (d/'worker.log').read_text(encoding='utf-8').splitlines()
                    if 'RANSAC' in line or 'registration fitness=' in line]
                validations=[int(v) for line in logs for v in re.findall(r'RANSAC exits after (\d+) validations',line)]
                if len(validations)>1:raise ValueError('ambiguous RANSAC validation log')
                for stage in ('ransac','gicp'):
                    if r[stage+'_transform'] is None:continue
                    measured=fixed_fit_metrics(prepared['fine']['solver_points_m'],prepared['coarse']['solver_points_m'],
                        np.array(r[stage+'_transform']),config['evaluation']['gates_m'])
                    def compare(a,b):
                        if isinstance(a,dict):return a.keys()==b.keys() and all(compare(a[k],b[k]) for k in a)
                        if isinstance(a,list):return len(a)==len(b) and all(compare(x,y) for x,y in zip(a,b))
                        if isinstance(a,(int,float)):return bool(np.isclose(a,b,rtol=1e-10,atol=1e-12))
                        return a==b
                    if not compare(measured,r[stage+'_fixed_fit']):raise ValueError('budget metrics mismatch')
                process=base.read(d/'process.json')
                row={'mode':mode,'branch':branch,'seed':seed,'max_iteration':config['ransac']['max_iteration'],
                    'status':r['status'],'validation_count':validations[0] if validations else None,
                    'actual_iterations':None,'stop_reason':r['ransac']['stop_reason'],
                    'ransac_seconds':r['timings']['ransac_seconds'],'gicp_seconds':r['timings'].get('gicp_seconds'),
                    'process_seconds':process.get('wall_seconds',process.get('process_wall_seconds')),
                    'fine_18mm_percent':None,'coarse_18mm_percent':None,'fit_rmse_mm':None}
                if r['gicp_transform'] is not None:
                    row.update(fine_18mm_percent=100*r['gicp_fixed_fit']['fine_to_coarse']['gates'][1]['inlier_fraction'],
                        coarse_18mm_percent=100*r['gicp_fixed_fit']['coarse_to_fine']['gates'][1]['inlier_fraction'],
                        fit_rmse_mm=1000*r['gicp']['inlier_rmse_m'])
                rows.append(row);results.append(dict(r,mode=mode,branch=branch,process=process,
                    ransac_validation_log=logs,result_path=str(d/'result.json')));subset.append(r)
            for stage in ('ransac','gicp'):
                differences=[{'seeds':[a['seed'],b['seed']],**pose_difference(np.array(a[stage+'_transform']),np.array(b[stage+'_transform']),reference)}
                    for a,b in itertools.combinations(subset,2) if a[stage+'_transform'] is not None and b[stage+'_transform'] is not None]
                stability.append({'mode':mode,'branch':branch,'stage':stage,'pairwise':differences})
    cross=[]
    available=[r for r in results if r['gicp_transform'] is not None]
    for a,b in itertools.combinations(available,2):
        if a['branch']==b['branch']:continue
        cross.append({'a':[a['branch'],a['seed']],'b':[b['branch'],b['seed']],
            **pose_difference(np.array(a['gicp_transform']),np.array(b['gicp_transform']),reference)})
    common.write_json(out/'budget_all_results.json',results)
    common.write_json(out/'budget_review.json',{'branches':branches,'attempts':rows,'within_branch_stability':stability,
        'cross_branch_gicp_differences':cross,'fixed_fine_reference_m':reference.tolist(),
        'actual_iterations_and_stop_branch':None,'native_winning_sample_indices':None,
        'scope':'saved results only; metric INSPIRE -> FAST map; no independent truth'})
    with (out/'budget_results.csv').open('x',newline='',encoding='utf-8-sig') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    lines=['# RANSAC采样预算专项复核','','只复核既有step53与step55/budget1m，未重跑求解。',
        '每分支唯一改变为最大迭代上限100000→1000000；点集、法向、FPFH、实际匹配数组、四次抽样、门限及GICP保持相同。',
        'FAST 2170点、INSPIRE 2419点；各分支实际2419对匹配，严格互配不足时的单向回退保持不变。',
        'pp/pm/mp/mm表示(FAST, INSPIRE)的全局符号；变换为已转米INSPIRE→FAST原地图，无缩放、无镜像。','',
        '|预算|分支|种子|验证次数|RANSAC秒|GICP秒|精→粗18mm %|粗→精18mm %|拟合RMSE mm|状态|',
        '|---|---|---:|---:|---:|---:|---:|---:|---:|---|']
    def fmt(value):return '—' if value is None else f'{value:.3f}'
    for r in rows:
        lines.append('|'+ '|'.join([r['mode'],r['branch'],str(r['seed']),str(r['validation_count']),
            *[fmt(r[k]) for k in ('ransac_seconds','gicp_seconds','fine_18mm_percent','coarse_18mm_percent','fit_rmse_mm')],r['status']])+'|')
    lines += ['', '## 观察事实','',
        '10万次12/12无可用位姿，GICP跳过，估计矩阵为null；100万次12/12返回并细化。原生无对应时的单位矩阵只保留在raw_library_transform_diagnostic_only，不是估计。',
        '同号pp/mm细化仍多解；异号pm/mp三种子较集中。两阶段全部种子对差异及跨分支细化差异见budget_review.json；全部矩阵、日志、命令、耗时与失败见budget_all_results.json。',
        '验证次数来自原日志，不是实际迭代次数。原生API未暴露实际迭代次数和停止分支；不能把100万上限写成实际执行100万次。','',
        '## 解释假设','',
        '在独立同分布地从固定匹配集合有放回抽样、真实内点比例为w、四次全内点即有效假设等理想条件下，N次至少抽中一次的概率为1−(1−w⁴)^N；目标概率p所需N=ceil(log(1−p)/log(1−w⁴))。',
        '实际重复点、共线退化、检查器拒绝与几何多解会破坏“四次全内点即有效”的简化；匹配在空间上也未必独立。该公式不是本场景成功率估计，不将人工候选相容率代入w当真实内点率。',
        '增加预算改变本配置的返回行为，支持预算是影响因素；不能证明唯一位置或绝对精度。即使100万次失败也不能证明更大预算无效，本次100万次均返回同样不证明更大预算无价值。','',
        '## 缺失信息','',
        '真实内点率、原生实际抽样组和迭代/停止分支、严格留出、独立复测及独立位姿真值均缺失。',
        '人工候选只在既有求解后的独立报告诊断支路读取；本专项核验不读取人工点对或矩阵。参考点位移只是固定求解云均值点的差异，不是整个模型绝对精度。',
        '技术核验包括绑定输入/产物哈希、完整配方唯一差异、FPFH及实际匹配逐元素相同、24次矩阵/对应核验与可用位姿全部双向距离指标重算。']
    (out/'budget_review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')


def matching_review(out,run,parent):
    """Audit the existing matching-only comparison, without sampling native RANSAC."""
    import itertools
    from .cave_configuration import fixed_fit_metrics
    rows=[];all_results=[];branches={};stability=[]
    for branch in ('pp','pm','mp','mm'):
        original=parent/branch;strict=run/'strict_mutual'/branch
        prepared=base.load_prepared(original/'prepared_inputs')
        features=dict(np.load(original/'shared_features.npz'))
        filtered=dict(np.load(strict/'shared_features.npz'))
        for role in ('fine','coarse'):
            if not np.array_equal(features[role],filtered[role]):raise ValueError('strict experiment changed FPFH')
        pairs=strict_pairs(features)
        if not np.array_equal(pairs,filtered['correspondences']):raise ValueError('strict matches differ from reciprocal NN')
        recipe=base.read(original/'effective_recipe.json')
        if recipe!=base.read(strict/'effective_recipe.json'):raise ValueError('matching experiment changed solver recipe')
        metadata=base.read(strict/'shared_features.json')
        if not metadata['strict_only'] or metadata['matching']['one_way_fallback_observed']:raise ValueError('strict fallback')
        saved_geometry=base.read(run/'matching_geometry.json')[branch]
        for mode,p in (('original',features['correspondences']),('strict_mutual',pairs)):
            probe=sample_edge_consistency(prepared,p)
            if probe['four_point_sets_passing_edges']!=saved_geometry[mode]['four_point_sets_passing_edges']:
                raise ValueError('edge simulation mismatch')
        branches[branch]={'fine_count':len(prepared['fine']['solver_points_m']),
            'coarse_count':len(prepared['coarse']['solver_points_m']),
            'original_matches':len(features['correspondences']),'strict_matches':len(pairs),
            'features_identical':True,'solver_recipe_identical':True,
            'original_matching':base.read(original/'shared_features.json')['matching']}
        reference=prepared['fine']['solver_points_m'].mean(0)
        for mode,directory,p in (('original',original,features['correspondences']),('strict_mutual',strict,pairs)):
            subset=[]
            for seed in (42,43,44):
                d=directory/f'seed_{seed}';r=base.read(d/'result.json')
                verify_attempt(r,prepared,recipe,d)
                if r['manual_pairs_or_poses_read']:raise ValueError('manual solver input')
                process=base.read(d/'process.json')
                log=[line for line in (d/'worker.log').read_text(encoding='utf-8').splitlines()
                    if 'RANSAC' in line or 'registration fitness=' in line]
                row={'mode':mode,'branch':branch,'seed':seed,'input_matches':len(p),
                    'coarse_feature_support':None,'cloud_nearest_pairs':r['ransac']['correspondence_count'],
                    'fine_18mm_percent':None,'coarse_18mm_percent':None,'fine_p50_mm':None,
                    'fine_p95_mm':None,'coarse_p50_mm':None,'coarse_p95_mm':None,
                    'ransac_seconds':r['timings']['ransac_seconds'],'gicp_seconds':r['timings'].get('gicp_seconds'),
                    'process':process,'ransac_validation_log':log}
                for stage in ('ransac','gicp'):
                    if r[stage+'_transform'] is None:continue
                    q=apply_transform(prepared['fine']['solver_points_m'],np.array(r[stage+'_transform']))
                    measured=fixed_fit_metrics(prepared['fine']['solver_points_m'],prepared['coarse']['solver_points_m'],
                        np.array(r[stage+'_transform']),recipe['evaluation']['gates_m'])
                    # Includes all untruncated quantiles, fractions and gate RMSEs.
                    def equal_metrics(a,b):
                        if isinstance(a,dict):return a.keys()==b.keys() and all(equal_metrics(a[k],b[k]) for k in a)
                        if isinstance(a,list):return len(a)==len(b) and all(equal_metrics(x,y) for x,y in zip(a,b))
                        if isinstance(a,(int,float)) and isinstance(b,(int,float)):return bool(np.isclose(a,b,rtol=1e-10,atol=1e-12))
                        return a==b
                    if not equal_metrics(measured,r[stage+'_fixed_fit']):raise ValueError('fixed metrics mismatch')
                    if stage=='ransac':
                        distance=np.linalg.norm(q[p[:,0]]-prepared['coarse']['solver_points_m'][p[:,1]],axis=1)
                        row['coarse_feature_support']=int(np.count_nonzero(distance<=recipe['ransac']['max_correspondence_distance_m']))
                    else:
                        for direction,prefix in (('fine_to_coarse','fine'),('coarse_to_fine','coarse')):
                            fit=measured[direction]
                            row[prefix+'_18mm_percent']=100*fit['gates'][1]['inlier_fraction']
                            for quantile in ('p50','p95'):row[prefix+'_'+quantile+'_mm']=1000*fit['untruncated_nearest_quantiles_m'][quantile]
                rows.append(row);all_results.append(dict(r,mode=mode,branch=branch));subset.append(r)
            for stage in ('ransac','gicp'):
                differences=[{'seeds':[a['seed'],b['seed']],**pose_difference(np.array(a[stage+'_transform']),np.array(b[stage+'_transform']),reference)}
                    for a,b in itertools.combinations(subset,2) if a[stage+'_transform'] is not None and b[stage+'_transform'] is not None]
                stability.append({'mode':mode,'branch':branch,'stage':stage,'pairwise':differences})
    common.write_json(out/'matching_review.json',{'branches':branches,'attempts':rows,'stability':stability,
        'actual_native_sample_groups':None,'actual_native_sample_groups_reason':'not saved by original native solver',
        'comparison_scope':'metric INSPIRE -> FAST native map; fixed representative pointsets; no independent truth'})
    common.write_json(out/'matching_all_results.json',all_results)
    lines=['# 特征匹配与几何自洽性复核','','只复核已完成的 step53 与 step55/strict_mutual；未重跑求解。',
        '唯一改变因素为匹配筛选及禁止回退。四符号分支、三种子、点集、FPFH、RANSAC 与 GICP 数值设置一致。',
        '原配方保留库回退描述；严格禁止回退由 case.json、strict_only 与实际匹配数组共同证明，不改写历史配方。','',
        '| 分支 | 种子 | 输入匹配 | 粗位姿支持的特征对 | 全云近邻 | 精→粗18mm % | 粗→精18mm % | 精p50/p95 mm | 粗p50/p95 mm |',
        '|---|---:|---:|---:|---:|---:|---:|---|---|']
    for row in rows:
        if row['mode']!='strict_mutual':continue
        lines.append(f"| {row['branch']} | {row['seed']} | {row['input_matches']} | {row['coarse_feature_support']} | {row['cloud_nearest_pairs']} | {row['fine_18mm_percent']:.2f} | {row['coarse_18mm_percent']:.2f} | {row['fine_p50_mm']:.3f}/{row['fine_p95_mm']:.3f} | {row['coarse_p50_mm']:.3f}/{row['coarse_p95_mm']:.3f} |")
    lines += ['', '观察事实：原回退基线12/12无位姿；严格互配12/12返回，但特征支持及种子稳定性不足以确认定位。',
        '解释假设：重复采样与退化约束可能影响返回；没有原生采样组，不能确证每个候选的来源。',
        '缺失信息：原生实际最佳四次抽样索引、独立位置真值、严格留出及独立重复采集。',
        '四对不同源/目标点的六条正边相容仅是必要条件；也未证明非共线、非退化或位姿正确。',
        'matching_geometry.json 是固定seed55001的10万组模拟；native_sampling_diagnostic.json另列原生零边规则模拟，均不是真实采样日志。',
        'matching_review.json包含24次日志摘要、实际命令、粗/细化稳定性；matching_all_results.json包含全部矩阵、双向距离分位数及耗时。',
        '未加入不同点或非退化检查器；若以后采用，必须登记为新单因素实验。']
    (out/'matching_review.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')


if __name__=="__main__":
    import argparse
    import open3d as o3d
    p=argparse.ArgumentParser();p.add_argument("--worker",required=True);p.add_argument("--run",type=Path,required=True)
    p.add_argument("--workset",type=Path,required=True);p.add_argument("--seed",type=int)
    a=p.parse_args();o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Debug)
    base.worker(a.run,a.workset,a.worker,a.seed)
