# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Quality gates of a camera-robot calibration: every check against its limit in config/hand_eye.yaml.

Each check says its name, the value found, its limit and whether it passed; the warnings are the
texts of the checks that did not pass, then the notes of single views. A check that fails is a
warning, or stops the calibration when on_check_failure is 'fail'. An invalid transform always
stops it (hand_eye_checks).
"""

from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.hand_eye_checks import CalibrationError
from camera_robot_calibration.quality_checks import check, failed, stored

WARN, FAIL = 'warn', 'fail'
MM_PER_M = 1000.0


def _scale_checks(scale, limit):
    found = []
    for source, value in scale.items():
        if value is not None:
            found.append(check(f'Board scale ({source})', f'{value:.4f}', f'within {limit} of 1',
                               abs(value - 1.0) <= limit,
                               f'board scale {value:.4f} from the {source}: the printed board is '
                               'not the size the dataset says'))
    return found


def _reprojection_check(views):
    limit = setting('detection', 'hand_eye', 'warn_reprojection_rms_px')
    high = [view for view in views if view.board.rms_px > limit]
    errors = [view.board.rms_px for view in high]
    warning = '' if not high else (
        f'{len(high)} views reproject above {limit} px ({min(errors):.2f} to '
        f'{max(errors):.2f} px): ' + ', '.join(view.name for view in high))
    return check(f'Views reprojecting above {limit} px', f'{len(high)} of {len(views)}', 'none',
                 not high, warning)


def checked(report):
    """Return [(check, warning)] of a calibration report (the dict of hand_eye_pipeline.run)."""
    checks, solvers = setting('hand_eye', 'checks'), setting('hand_eye', 'solvers')
    invariant, limit = report['invariant']['max_deg'], checks['max_rotation_invariant_deg']
    found = [check('Rotation invariant', f'max {invariant:.2f} deg', f'at most {limit} deg',
                   invariant <= limit,
                   f'rotation invariant up to {invariant:.2f} deg (above {limit}): a view or the '
                   'board is not consistent')]
    found += _scale_checks(report['scale'], checks['max_scale_error'])
    axes, least = report['diversity']['axis_spread'], checks['min_axis_spread']
    found.append(check('Robot turned about several axes', f'spread {axes:.3f}',
                       f'at least {least}', axes >= least,
                       f'the robot turned about too few axes (spread {axes:.3f}, at least '
                       f'{least})'))
    millimetres, degrees = report['spread_mm'], report['spread_deg']
    limit = f"at most {checks['max_spread_mm']} mm / {checks['max_spread_deg']} deg"
    found.append(check('Board pose spread', f'{millimetres:.1f} mm / {degrees:.2f} deg', limit,
                       millimetres <= checks['max_spread_mm'] and
                       degrees <= checks['max_spread_deg'],
                       f'the board pose varies {millimetres:.1f} mm / {degrees:.2f} deg between '
                       f'views ({limit})'))
    initial = solvers['initial']
    distance, angle = report['differences'][initial]
    millimetres = distance * MM_PER_M
    limit = f"at most {solvers['max_disagreement_mm']} mm / {solvers['max_disagreement_deg']} deg"
    found.append(check(f'Refinement against {initial}', f'{millimetres:.1f} mm / {angle:.2f} deg',
                       limit, millimetres <= solvers['max_disagreement_mm'] and
                       angle <= solvers['max_disagreement_deg'],
                       f'the refinement is {millimetres:.1f} mm / {angle:.2f} deg from {initial} '
                       f'({limit})'))
    return found + [_reprojection_check(report['views'])]


def view_notes(views):
    """Return the warnings of single views other than their reprojection (a check of its own)."""
    return [f'{view.name}: {item}' for view in views for item in view.board.warnings
            if not item.startswith('reprojection RMS')]


def apply_gates(report):
    """Add checks, warnings and status to a report; fail if a check fails and the policy says."""
    policy = setting('hand_eye', 'checks', 'on_check_failure')
    if policy not in (WARN, FAIL):
        raise ConfigError(f"[Fail-Fast] hand_eye.checks.on_check_failure is '{policy}', not "
                          f'{WARN} or {FAIL}')
    found = checked(report)
    warnings = failed(found) + view_notes(report['views'])
    if warnings and policy == FAIL:
        raise CalibrationError('[Fail-Fast] The calibration does not pass its checks:\n' +
                               '\n'.join(warnings))
    report['checks'] = stored(found)
    report['warnings'] = warnings
    report['status'] = 'warning' if warnings else 'ok'
    return report
