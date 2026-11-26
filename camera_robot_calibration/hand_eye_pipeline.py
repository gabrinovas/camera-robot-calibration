# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
A camera-robot calibration from its views, in one call.

Checks of the data, closed forms, refinement on the reprojection error, reliability and quality
gates. The app and the command-line tools both use it, so they give the same numbers.
"""

from camera_robot_calibration import transforms
from camera_robot_calibration.config_loader import setting
from camera_robot_calibration.hand_eye_checks import (CalibrationError, fixed_transforms,
                                                      outliers, spread)
from camera_robot_calibration.hand_eye_motion import (diversity, per_view_invariant,
                                                      relative_motions, rotation_invariant,
                                                      scale_ratio)
from camera_robot_calibration.hand_eye_quality import apply_gates
from camera_robot_calibration.hand_eye_refine import refine
from camera_robot_calibration.hand_eye_solvers import other_fixed, solutions
from camera_robot_calibration.hand_eye_uncertainty import (camera_sigma, covariance,
                                                           leave_one_out, plane_error)
import numpy as np


def _poses(views):
    return [view.robot_pose for view in views], [view.board.camera_T_board for view in views]


def _without_outliers(views, eye_in_hand, checks, say):
    robots, boards = _poses(views)
    invariants = rotation_invariant(relative_motions(robots, boards, eye_in_hand),
                                    checks['min_pair_rotation_deg'])
    per_view = per_view_invariant(invariants, len(views))
    if not checks['exclude_outlier_views']:
        return views, {}
    drop = outliers(per_view, checks['outlier_invariant_deg'], checks['max_excluded_fraction'],
                    len(views))
    excluded = {views[index].name: f'median rotation invariant {per_view[index]:.2f} deg'
                for index in drop}
    for name, why in excluded.items():
        say(f'{name}: excluded, {why}')
    return [view for index, view in enumerate(views) if index not in drop], excluded


def _inverse_or_none(ratio):
    return None if ratio is None else 1.0 / ratio


def run(views, camera_matrix, distortion, image_size, eye_in_hand, work_plane_z_m, say):
    """Return the report of a calibration of the views (camera pose, quality and reliability)."""
    settings = setting('hand_eye')
    checks = settings['checks']
    views, excluded = _without_outliers(views, eye_in_hand, checks, say)
    if len(views) < checks['min_pairs']:
        raise CalibrationError(f"[Fail-Fast] {len(views)} views can be used, at least "
                               f"{checks['min_pairs']} are needed")
    robots, boards = _poses(views)
    motions = relative_motions(robots, boards, eye_in_hand)
    invariants = [value for _, _, value in rotation_invariant(motions,
                                                              checks['min_pair_rotation_deg'])]
    by_translations, by_screws = scale_ratio(motions, checks['pure_translation_max_deg'],
                                             checks['min_pair_rotation_deg'])
    closed, failed = solutions(robots, boards, eye_in_hand)
    initial = closed[settings['solvers']['initial']]
    say(f"Refining from {settings['solvers']['initial']} on {len(views)} views")
    refined = refine(initial, other_fixed(initial, robots, boards, eye_in_hand), views,
                     camera_matrix, distortion, eye_in_hand, False)
    scaled = refine(refined.camera_pose, refined.other, views, camera_matrix, distortion,
                    eye_in_hand, True)
    spread_mm, spread_deg = spread(fixed_transforms(refined.camera_pose, robots, boards,
                                                    eye_in_hand))
    parameters = covariance(refined.result)
    sigma_mm, sigma_deg = camera_sigma(parameters)
    plane = None if eye_in_hand else plane_error(refined.camera_pose, parameters, camera_matrix,
                                                 distortion, image_size, work_plane_z_m)
    predicted = None
    if settings['uncertainty']['leave_one_out']:
        say('Predicting every view from a calibration without it')
        predicted = leave_one_out(views, refined, camera_matrix, distortion, eye_in_hand)
    report = {
        'camera_pose': refined.camera_pose, 'other': refined.other, 'views': views,
        'excluded': excluded, 'closed_forms': closed, 'failed': failed,
        'differences': {method: transforms.difference(pose, refined.camera_pose)
                        for method, pose in closed.items()},
        'rms_px': refined.rms_px,
        'per_view_rms_px': dict(zip([view.name for view in views], refined.per_view_rms)),
        'scale': {'translations': _inverse_or_none(by_translations),
                  'screw pitches': _inverse_or_none(by_screws), 'refinement': scaled.scale},
        'invariant': {'mean_deg': float(np.mean(invariants)) if invariants else 0.0,
                      'max_deg': float(np.max(invariants)) if invariants else 0.0},
        'diversity': diversity(motions, checks['min_pair_rotation_deg']),
        'spread_mm': spread_mm, 'spread_deg': spread_deg,
        'sigma_position_mm': sigma_mm, 'sigma_rotation_deg': sigma_deg,
        'plane_error_mm': None if plane is None else {'mean': plane[0], 'max': plane[1]},
        'leave_one_out_px': None if predicted is None else {
            'mean': float(np.mean(predicted)), 'max': float(np.max(predicted)),
            'views': {view.name: value for view, value in zip(views, predicted)}},
        'eye_in_hand': bool(eye_in_hand), 'work_plane_z_m': float(work_plane_z_m),
    }
    return apply_gates(report)
