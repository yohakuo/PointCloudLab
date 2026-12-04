"""Read-only audit of saved radius experiments and observed crop support."""
import csv
import sys
import time
import traceback
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from . import cave_automatic_baseline as base
from . import cave_workflow_common as common
from .cave_automatic_report import verify_attempt
from .cave_configuration import fixed_fit_metrics
from .cave_failure_diagnosis import case_recipe
from .cave_pcd_export import read_binary_pcd


def quantiles(values):
    return np.quantile(values, [0, .25, .5, .75, 1]).tolist() if len(values) else None


def equal_metrics(a, b):
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(equal_metrics(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return len(a) == len(b) and all(equal_metrics(x, y) for x, y in zip(a, b))
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return bool(np.isclose(a, b, rtol=1e-10, atol=1e-12))
    return a == b


def observed_support(out, parent, workset, prepared):
    frozen = base.read(parent / 'parent_frozen_configuration.json')
    raw = read_binary_pcd(frozen['inputs']['coarse']['path'])
    xyz = np.column_stack([raw[k] for k in ('x', 'y', 'z')]).astype(float)
    roi = read_binary_pcd(workset / 'working_copies/coarse_work_native.pcd')
    crop = np.column_stack([roi[k] for k in ('x', 'y', 'z')]).astype(float)
    indices = prepared['coarse']['secondary_evaluation_parent_map_rows']
    # Verify membership before attributing raw-map vs raw-crop differences to removal.
    if not np.array_equal(xyz[indices], crop):
        raise ValueError('raw crop identity/order mismatch')
    excluded = np.ones(len(xyz), bool)
    excluded[indices] = False
    excluded &= np.isfinite(xyz).all(axis=1)
    coarse = prepared['coarse']['solver_points_m']
    distance = cKDTree(xyz[excluded]).query(coarse, workers=1)[0]
    trees = {'full_raw': cKDTree(xyz[np.isfinite(xyz).all(axis=1)]),
             'crop_raw': cKDTree(crop), 'coarse_solver': cKDTree(coarse),
             'fine_solver': cKDTree(prepared['fine']['solver_points_m'])}
    saved = {'coarse_solver_original_rows': prepared['coarse']['solver_original_rows'],
             'coarse_solver_parent_map_rows': prepared['coarse']['solver_parent_map_rows'],
             'fine_solver_original_rows': prepared['fine']['solver_original_rows'],
             'nearest_excluded_raw_distance_m': distance}
    summary = {'group_definition': 'near: observed excluded raw FAST point at distance <= r; interior: none within r; not distance to exact geometric crop boundary',
               'counts_include_self': True, 'quantile_order': [0, .25, .5, .75, 1],
               'raw_map_points': len(xyz), 'raw_crop_points': len(crop), 'radii': {}}
    for radius in (.018, .027, .045, .072, .108, .162):
        label = str(round(radius * 1000))
        counts = {}
        for key, tree in trees.items():
            query = prepared['fine']['solver_points_m'] if key == 'fine_solver' else coarse
            counts[key] = tree.query_ball_point(query, radius, return_length=True, workers=1)
            saved[label + 'mm_' + key + '_uncapped_counts'] = counts[key]
        near = distance <= radius
        if not np.array_equal(near, counts['full_raw'] > counts['crop_raw']):
            raise ValueError('observed crop-support grouping mismatch')
        saved[label + 'mm_near_observed_crop_loss'] = near
        groups = {}
        for name, mask in (('near', near), ('interior', ~near)):
            groups[name] = {'points': int(mask.sum()),
                'counts': {k: quantiles(v[mask]) for k, v in counts.items() if k != 'fine_solver'},
                'raw_crop_loss_fraction': quantiles(((counts['full_raw'] - counts['crop_raw']) / counts['full_raw'])[mask]),
                'coarse_feature_capped100_counts': quantiles(np.minimum(counts['coarse_solver'][mask], 100))}
        # Use Open3D itself to count the actual strict-radius capped feature graph.
        actual = {}
        for role in ('fine', 'coarse'):
            cloud = base.cloud(prepared[role]); tree = o3d.geometry.KDTreeFlann(cloud)
            cap = 30 if radius == .018 else 100
            count = np.array([tree.search_hybrid_vector_3d(p, radius, cap)[0] for p in prepared[role]['solver_points_m']])
            saved[label + 'mm_' + role + '_hybrid_counts'] = count
            actual[role] = {'cap': cap, 'counts': quantiles(count), 'at_cap': int((count == cap).sum())}
            if radius == .018 and not np.array_equal(count, prepared[role]['normal_covariance_neighbor_counts_including_self']):
                raise ValueError('18mm normal support differs from saved support')
        summary['radii'][label] = {'groups': groups, 'fine_solver_uncapped_counts': quantiles(counts['fine_solver']),
                                  'actual_hybrid_support': actual}
    np.savez_compressed(out / 'point_support_and_groups.npz', **saved)
    common.write_json(out / 'support_groups.json', summary)
    return summary


def review(out, run, entry):
    out, run = Path(out).resolve(), Path(run).resolve()
    out.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    try:
        base.snapshot(out, entry)
        common.write_json(out / 'attempt.json', {'command': [sys.executable, *sys.argv],
            'scope': 'existing radius27/radius72 and radius45 parent; no pose solver or manual pose read'})
        bindings = base.read(run / 'input_bindings.json'); parent = Path(bindings['parent_run'])
        checks = {str(run / k): v for k, v in base.read(run / 'artifact_manifest.json').items()}
        checks.update(bindings['sha256'])
        base.verify_hashes(checks)
        common.write_json(out / 'input_bindings.json', {'sha256': checks, 'parent_run': str(parent), 'run': str(run)})
        rows, results, verification, configurations = [], [], {}, {}
        reference_prepared = base.load_prepared(parent / 'pp/prepared_inputs')
        for branch in ('pp', 'pm', 'mp', 'mm'):
            prepared = base.load_prepared(parent / branch / 'prepared_inputs')
            for key in ('solver_points_m', 'solver_original_rows', 'shape_covariances'):
                for role in ('fine', 'coarse'):
                    if not np.array_equal(prepared[role][key], reference_prepared[role][key]):
                        raise ValueError('pointset/covariance changed across sign branches')
            original = base.read(parent / branch / 'effective_recipe.json')
            for name in ('radius45', 'radius27', 'radius72'):
                directory = parent / branch if name == 'radius45' else run / name / branch
                recipe = base.read(directory / 'effective_recipe.json')
                expected = original if name == 'radius45' else case_recipe(original, name)
                if recipe != expected:
                    raise ValueError('unexpected single-factor recipe')
                configurations[name + '/' + branch] = recipe
                features = dict(np.load(directory / 'shared_features.npz'))
                recomputed, _ = base.extract_features(prepared, recipe)
                feature_checks = {}
                for role in ('fine', 'coarse'):
                    if not np.array_equal(features[role], recomputed[role]):
                        raise ValueError('saved FPFH differs from reproduction')
                    feature_checks[role] = {'shape': list(features[role].shape), 'exactly_reproduced': True}
                matches, matching = base.feature_matches(recomputed)
                if not np.array_equal(matches, features['correspondences']):
                    raise ValueError('matching reproduction mismatch')
                if matching != base.read(directory / 'shared_features.json')['matching']:
                    raise ValueError('matching metadata mismatch')
                verification[name + '/' + branch] = {'features': feature_checks, 'matching': matching,
                    'dependency_bound_m': recipe['feature_dependency']['local_support_bound_m'],
                    'prepared_inputs': str(parent / branch / 'prepared_inputs')}
                for seed in (42, 43, 44):
                    seed_dir = directory / f'seed_{seed}'; result = base.read(seed_dir / 'result.json')
                    if result['manual_pairs_or_poses_read']:
                        raise ValueError('manual inputs used by solver')
                    verify_attempt(result, prepared, recipe, seed_dir)
                    for stage in ('ransac', 'gicp'):
                        if result[stage + '_transform'] is not None:
                            measured = fixed_fit_metrics(prepared['fine']['solver_points_m'], prepared['coarse']['solver_points_m'],
                                np.array(result[stage + '_transform']), recipe['evaluation']['gates_m'])
                            if not equal_metrics(measured, result[stage + '_fixed_fit']):
                                raise ValueError('complete metric reproduction mismatch')
                    process = base.read(seed_dir / 'process.json')
                    results.append(dict(result, case=name, branch=branch, process=process))
                    row = {'case': name, 'branch': branch, 'seed': seed, 'strict_matches': matching['strict_mutual_count'],
                           'actual_matches': len(matches), 'status': result['status'], 'fine_18mm_percent': None,
                           'coarse_18mm_percent': None, 'gicp_rmse_mm': None,
                           'wall_seconds': process.get('wall_seconds', process.get('process_wall_seconds'))}
                    if result['gicp_transform'] is not None:
                        row.update(fine_18mm_percent=100 * result['gicp_fixed_fit']['fine_to_coarse']['gates'][1]['inlier_fraction'],
                                   coarse_18mm_percent=100 * result['gicp_fixed_fit']['coarse_to_fine']['gates'][1]['inlier_fraction'],
                                   gicp_rmse_mm=1000 * result['gicp']['inlier_rmse_m'])
                    rows.append(row)
        common.write_json(out / 'effective_configurations.json', configurations)
        common.write_json(out / 'all_results.json', results)
        with (out / 'results.csv').open('x', encoding='utf-8-sig', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        support = observed_support(out, parent, Path(bindings['workset']), reference_prepared)
        common.write_json(out / 'verification.json', {'status': 'technical_checks_passed_not_truth', 'bound_files': len(checks),
            'attempts_verified': len(results), 'features_and_matching': verification, 'manual_inputs_read': False})
        lines = ['# 特征尺度与邻域上下文复核', '', '仅复核已有结果；没有重跑 RANSAC/GICP，没有扩大上下文。', '',
                 '| 半径 | 分支 | 种子 | 严格/实际匹配 | 状态 | 精→粗18mm % | 粗→精18mm % | GICP RMSE mm |',
                 '|---|---|---:|---:|---|---:|---:|---:|']
        for r in rows:
            fmt = lambda x: '—' if x is None else f'{x:.3f}'
            lines.append(f"| {r['case']} | {r['branch']} | {r['seed']} | {r['strict_matches']}/{r['actual_matches']} | {r['status']} | {fmt(r['fine_18mm_percent'])} | {fmt(r['coarse_18mm_percent'])} | {fmt(r['gicp_rmse_mm'])} |")
        lines += ['', '## 观测到的裁剪支持分组', '', '附近=半径内存在被裁剪排除的原图实测点；内部=未观测到这种点。它不是精确裁剪边界的距离，也不证明未知区域没有表面。', '',
                  '| 半径 mm | 附近点 | 内部点 | 附近粗代表点邻居 min/Q25/Q50/Q75/max | 内部粗代表点邻居 | 精代表点邻居 |',
                  '|---:|---:|---:|---|---|---|']
        for radius, s in support['radii'].items():
            a, b = s['groups']['near'], s['groups']['interior']
            lines.append(f"| {radius} | {a['points']} | {b['points']} | {a['counts']['coarse_solver']} | {b['counts']['coarse_solver']} | {s['fine_solver_uncapped_counts']} |")
        lines += ['', '观察事实：45 mm与72 mm各0/12返回，27 mm为6/12；全部36行及空矩阵保留。',
                  '唯一自变量是FPFH半径27/72相对45 mm；特征匹配内容随描述子改变是下游结果，匹配策略和求解设置没有改变。法向18 mm估计复用。',
                  'FPFH局部依赖上界2r+18mm分别72/108/162mm，仅限固定代表点图，非原始输入端到端留出证明；实际max_nn=100可能使半径上界不被填满。',
                  '解释假设：描述子尺度及上下文不一致均可能影响匹配；半径对照不能排除后者，也不能从返回率确认位置。',
                  '缺失信息：扩大上下文的独立因果对照、真实逐点共同覆盖、独立真值、严格留出与独立复测。',
                  '原图/原始裁剪来自同一采样，移除的邻居可归于裁剪；原图/代表点密度不同，其点数差不能直接归于裁剪。',
                  'point_support_and_groups.npz保留逐点支持计数及分组；support_groups.json区分未截断计数与Open3D实际hybrid支持，计数均含自身。',
                  '所有矩阵方向为已转米INSPIRE→FAST原地图；刚体、无缩放、无镜像。未知变换保持null。人工候选未被本复核读取。']
        (out / 'report.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
        base.verify_hashes(checks)
        common.write_json(out / 'completion.json', {'status': 'review_complete_no_solver_rerun',
            'wall_seconds': time.perf_counter() - start, 'attempts_verified': len(results)})
    except Exception:
        (out / 'failure.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        base.seal(out)
    return out
