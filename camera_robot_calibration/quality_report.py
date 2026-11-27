# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The sections of a camera-robot result that come from the report: solutions, quality, views."""


def _floats(mapping):
    return None if mapping is None else {key: float(value) for key, value in mapping.items()}


def solutions_of(report):
    """Return the closed forms, their distance to the result and the ones that failed."""
    found = {}
    for method, pose in report['closed_forms'].items():
        distance, angle = report['differences'][method]
        found[method] = {'transform_matrix': [[float(v) for v in row] for row in pose],
                         'difference_mm': distance * 1000.0, 'difference_deg': angle}
    return {'closed_forms': found, 'failed': dict(report['failed'])}


def quality_of(report):
    """Return the quality section: status, warnings, checks, consistency, scale, reliability."""
    loo = report['leave_one_out_px']
    return {
        'status': report['status'], 'warnings': list(report['warnings']),
        'checks': list(report['checks']),
        'reprojection_rms_px': float(report['rms_px']),
        'board_spread_mm': report['spread_mm'], 'board_spread_deg': report['spread_deg'],
        'rotation_invariant_deg': _floats(report['invariant']),
        'board_scale': {source: None if value is None else float(value)
                        for source, value in report['scale'].items()},
        'motion': {key: float(value) for key, value in report['diversity'].items()},
        'sigma_position_mm': report['sigma_position_mm'],
        'sigma_rotation_deg': report['sigma_rotation_deg'],
        'work_plane_z_m': report['work_plane_z_m'],
        'work_plane_error_mm': _floats(report['plane_error_mm']),
        'leave_one_out_rms_px': None if loo is None else {'mean': loo['mean'],
                                                          'max': loo['max']},
    }


def views_of(report, refused):
    """Return every view: the ones used with their numbers, and the excluded and refused ones."""
    loo = report['leave_one_out_px']
    used = []
    for view in report['views']:
        board = view.board
        entry = {'index': view.index, 'picture': view.name, 'points': board.num_points,
                 'pnp_rms_px': float(board.rms_px), 'tilt_deg': float(board.tilt_deg),
                 'distance_m': float(board.distance_m),
                 'refined_rms_px': float(report['per_view_rms_px'][view.name]),
                 'warnings': list(board.warnings)}
        if loo is not None:
            entry['leave_one_out_rms_px'] = float(loo['views'][view.name])
        used.append(entry)
    return {'used': used, 'excluded': dict(report['excluded']), 'refused': dict(refused)}
