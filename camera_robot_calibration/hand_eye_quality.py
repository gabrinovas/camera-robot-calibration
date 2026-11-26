# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Quality gates of a camera-robot calibration: every check against its limit in config/hand_eye.yaml.

A check that fails is a warning, or stops the calibration when on_check_failure is 'fail'. An
invalid transform always stops it (hand_eye_checks).
"""

from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.hand_eye_checks import CalibrationError

WARN, FAIL = 'warn', 'fail'


def _scale_warnings(scale, limit):
    warnings = []
    for source, value in scale.items():
        if value is not None and abs(value - 1.0) > limit:
            warnings.append(f'board scale {value:.4f} from the {source}: the printed board is not '
                            'the size the dataset says')
    return warnings


def warnings_of(report):
    """Return the warnings of a calibration report (the dict of hand_eye_pipeline.run)."""
    checks, solvers = setting('hand_eye', 'checks'), setting('hand_eye', 'solvers')
    warnings = []
    if report['invariant']['max_deg'] > checks['max_rotation_invariant_deg']:
        warnings.append(f"rotation invariant up to {report['invariant']['max_deg']:.2f} deg "
                        f"(above {checks['max_rotation_invariant_deg']}): a view or the board "
                        'is not consistent')
    warnings += _scale_warnings(report['scale'], checks['max_scale_error'])
    if report['diversity']['axis_spread'] < checks['min_axis_spread']:
        warnings.append(f"the robot turned about too few axes (spread "
                        f"{report['diversity']['axis_spread']:.3f}, at least "
                        f"{checks['min_axis_spread']})")
    if report['spread_mm'] > checks['max_spread_mm'] or \
            report['spread_deg'] > checks['max_spread_deg']:
        warnings.append(f"the board pose varies {report['spread_mm']:.1f} mm / "
                        f"{report['spread_deg']:.2f} deg between views (at most "
                        f"{checks['max_spread_mm']} mm / {checks['max_spread_deg']} deg)")
    distance, angle = report['differences'][solvers['initial']]
    if distance * 1000.0 > solvers['max_disagreement_mm'] or \
            angle > solvers['max_disagreement_deg']:
        warnings.append(f"the refinement is {distance * 1000.0:.1f} mm / {angle:.2f} deg from "
                        f"{solvers['initial']} (at most {solvers['max_disagreement_mm']} mm / "
                        f"{solvers['max_disagreement_deg']} deg)")
    return warnings + view_warnings(report['views'])


def view_warnings(views):
    """Return the warnings of the views: one line for the reprojection ones, one per other."""
    limit = setting('detection', 'hand_eye', 'warn_reprojection_rms_px')
    high = [view for view in views if view.board.rms_px > limit]
    lines = []
    if high:
        errors = [view.board.rms_px for view in high]
        lines.append(f'{len(high)} views reproject above {limit} px ({min(errors):.2f} to '
                     f'{max(errors):.2f} px): ' + ', '.join(view.name for view in high))
    for view in views:
        lines += [f'{view.name}: {item}' for item in view.board.warnings
                  if not item.startswith('reprojection RMS')]
    return lines


def apply_gates(report):
    """Add warnings and status to a report; fail if a check fails and the policy says so."""
    policy = setting('hand_eye', 'checks', 'on_check_failure')
    if policy not in (WARN, FAIL):
        raise ConfigError(f"[Fail-Fast] hand_eye.checks.on_check_failure is '{policy}', not "
                          f'{WARN} or {FAIL}')
    warnings = warnings_of(report)
    if warnings and policy == FAIL:
        raise CalibrationError('[Fail-Fast] The calibration does not pass its checks:\n' +
                               '\n'.join(warnings))
    report['warnings'] = warnings
    report['status'] = 'warning' if warnings else 'ok'
    return report
