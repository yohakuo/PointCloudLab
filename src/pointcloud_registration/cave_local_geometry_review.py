"""Post-solve descriptive review. No normal correction or registration calls."""
import sys
import time
import traceback
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.spatial.distance import cdist

from . import cave_automatic_baseline as base
from . import cave_workflow_common as common
from .cave_normal_audit import local_audit, cross_audit, signed_summary, distribution
from .cave_feature_scale_review import equal_metrics
from .cave_configuration import fixed_fit_metrics
from .cave_automatic_report import pose_difference, verify_attempt
from .transforms import apply_transform, validate_rigid_transform


def review(out, audit, support, run, entry):
    out, audit, support, run = [Path(p).resolve() for p in (out, audit, support, run)]
    out.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    try:
        base.snapshot(out, entry)
        common.write_json(out / 'attempt.json', {'command': [sys.executable, *sys.argv],
            'scope': 'saved local geometry and both manual candidates; all budget1m candidates; no solver',
            'new_experimental_factor': None, 'sensitivity_experiment': False})
        checks = {}
        for directory in (audit, support, run):
            checks.update({str(directory / k): v for k, v in base.read(directory / 'artifact_manifest.json').items()})
            checks.update(base.read(directory / 'input_bindings.json')['sha256'])
        bindings = base.read(audit / 'input_bindings.json')
        manual, work = Path(bindings['manual_diagnostic_run']), Path(bindings['workset'])
        checks.update({str(manual / k): v for k, v in base.read(manual / 'artifact_manifest.json').items()})
        base.verify_hashes(checks)
        common.write_json(out / 'input_bindings.json', {'sha256': checks, 'audit': str(audit),
            'support': str(support), 'run': str(run), 'workset': str(work), 'manual_diagnostic_run': str(manual)})
        prepared = base.load_prepared(work)
        saved_support = dict(np.load(support / 'point_support_and_groups.npz'))
        locals_, masks, grouped = {}, {}, {}
        for role in ('coarse', 'fine'):
            a = prepared[role]
            if not np.array_equal(a['solver_original_rows'], saved_support[role + '_solver_original_rows']):
                raise ValueError('support point identity mismatch')
            summary, edges = local_audit(a)
            old = base.read(audit / 'local_consistency.json')[role]
            if not equal_metrics(summary, {k: v for k, v in old.items() if k != 'point_context'}):
                raise ValueError('local reconstruction mismatch')
            locals_[role] = summary
            n = len(a['solver_points_m'])
            masks[role] = {'all': np.ones(n, bool), 'near_opposite_edge': edges['opposite_30deg_incidents'] > 0,
                'below_10_other_neighbors': edges['neighbor_counts'] < 11,
                'PCA_upper_quartile': edges['pca_lambda0_over_sum'] >= np.quantile(edges['pca_lambda0_over_sum'], .75)}
            for label in np.unique(edges['component_labels']):
                masks[role]['component_' + str(label)] = edges['component_labels'] == label
            if role == 'coarse':
                for radius in ('18', '45'):
                    near = saved_support[radius + 'mm_near_observed_crop_loss']
                    masks[role][radius + 'mm_observed_crop_loss'] = near
                    masks[role][radius + 'mm_no_observed_crop_loss'] = ~near
            grouped[role] = {}
            flagged = masks[role]['near_opposite_edge']
            for name, mask in masks[role].items():
                grouped[role][name] = {'points': int(mask.sum()), 'flagged_points': int((flagged & mask).sum()),
                    'neighbor_counts_including_self': distribution(edges['neighbor_counts'][mask]),
                    'PCA_ratio': distribution(edges['pca_lambda0_over_sum'][mask])}
            np.savez_compressed(out / (role + '_groups.npz'), original_rows=a['solver_original_rows'], **masks[role])
        common.write_json(out / 'local_groups.json', {'local': locals_, 'groups': grouped,
            'warning': 'overlapping descriptive groups; neither physical boundaries nor error labels'})
        poses = base.read(manual / 'matrices_and_fit.json')
        reference = prepared['fine']['solver_points_m'].mean(0)
        diagnostic, fit, comparisons = {}, {}, []
        for name, item in poses.items():
            matrix = np.array(item['transform'])
            if not validate_rigid_transform(matrix)['valid']:
                raise ValueError('non-rigid manual candidate')
            measured = fixed_fit_metrics(prepared['fine']['solver_points_m'], prepared['coarse']['solver_points_m'], matrix, [.009, .018, .036])
            if not equal_metrics(measured, item['fixed_9mm_fit']):
                raise ValueError('manual fit reproduction mismatch')
            fit[name] = {'transform': item['transform'], 'fit': measured}
            summary, data = cross_audit(prepared['fine'], prepared['coarse'], matrix)
            if not equal_metrics(summary, base.read(audit / 'manual_pose_normal_diagnostic.json')[name]):
                raise ValueError('cross-normal reproduction mismatch')
            # Independent dense distance computation, rather than another tree query.
            distances = cdist(apply_transform(prepared['fine']['solver_points_m'], matrix), prepared['coarse']['solver_points_m'])
            for direction, role, d in (('fine_to_coarse', 'fine', distances.min(1)), ('coarse_to_fine', 'coarse', distances.min(0))):
                if not np.allclose(d, data[direction + '_distance_m'], rtol=1e-10, atol=1e-12):
                    raise ValueError('dense/tree nearest distance mismatch')
                groups = {}
                for group, mask in masks[role].items():
                    inside = mask & (d <= .018)
                    groups[group] = {'source_points': int(mask.sum()), 'within18mm': int(inside.sum()),
                        'distance_m': distribution(d[mask]),
                        'normals_within18mm': signed_summary(data[direction + '_signed_dot'][inside])}
                summary[direction]['descriptive_groups'] = groups
            diagnostic[name] = summary
            np.savez_compressed(out / (name + '_nearest.npz'), **data)
        for a, b in combinations(poses, 2):
            comparisons.append({'a': a, 'b': b, **pose_difference(np.array(poses[a]['transform']), np.array(poses[b]['transform']), reference)})
        common.write_json(out / 'manual_fit.json', fit)
        common.write_json(out / 'cross_normal_groups.json', diagnostic)
        parent = Path(base.read(run / 'input_bindings.json')['parent_run'])
        results = []
        for branch in ('pp', 'pm', 'mp', 'mm'):
            p = base.load_prepared(parent / branch / 'prepared_inputs')
            recipe = base.read(run / 'budget1m' / branch / 'effective_recipe.json')
            for role in ('fine', 'coarse'):
                if not np.array_equal(p[role]['solver_points_m'], prepared[role]['solver_points_m']):
                    raise ValueError('budget point identity mismatch')
            for seed in (42, 43, 44):
                directory = run / 'budget1m' / branch / f'seed_{seed}'
                r = base.read(directory / 'result.json')
                if r['manual_pairs_or_poses_read']:
                    raise ValueError('manual solver dependency')
                verify_attempt(r, p, recipe, directory)
                for stage in ('ransac', 'gicp'):
                    if r[stage + '_transform'] is None:
                        continue
                    matrix = np.array(r[stage + '_transform'])
                    measured = fixed_fit_metrics(p['fine']['solver_points_m'], p['coarse']['solver_points_m'], matrix, recipe['evaluation']['gates_m'])
                    if not equal_metrics(measured, r[stage + '_fixed_fit']):
                        raise ValueError('budget fit mismatch')
                    for name, item in poses.items():
                        comparisons.append({'a': f'budget1m/{branch}/{seed}/{stage}', 'b': name,
                            **pose_difference(matrix, np.array(item['transform']), reference)})
                results.append(r)
        common.write_json(out / 'budget_all_results.json', results)
        common.write_json(out / 'pose_differences.json', {'fixed_fine_reference_m': reference.tolist(), 'diagnostic_only': True, 'comparisons': comparisons})
        common.write_json(out / 'verification.json', {'status': 'passed_technical_not_physical_truth',
            'bound_files': len(checks), 'local_SVD_and_covariance_reproduced': True,
            'both_manual_fit_and_normal_statistics_reproduced': True, 'dense_distance_crosscheck': True,
            'budget_attempts_verified': len(results), 'solver_executed': False})
        base.verify_hashes(checks)
        common.write_json(out / 'completion.json', {'status': 'review_complete_no_solver', 'wall_seconds': time.perf_counter() - start})
    except Exception:
        (out / 'failure.txt').write_text(traceback.format_exc(), encoding='utf-8')
        raise
    finally:
        base.seal(out)
    return out
