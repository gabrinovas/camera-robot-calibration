# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Quality of an intrinsic calibration: precision of the parameters and coverage of the picture."""

from camera_robot_calibration.config_loader import ConfigError, setting
import numpy as np

STD_NAMES = ('fx', 'fy', 'cx', 'cy')  # the first standard deviations OpenCV gives, in this order
WARN, FAIL = 'warn', 'fail'


def covered_cells(point_sets, image_size):
    """Return the cells (rows x columns of config/intrinsic.yaml) reached by sets of points."""
    grid = setting('intrinsic', 'coverage', 'grid')
    columns, rows = grid['columns'], grid['rows']
    covered = np.zeros((rows, columns), dtype=bool)
    width, height = image_size
    for points in point_sets:
        cells_x = np.clip((points[:, 0] / width * columns).astype(int), 0, columns - 1)
        cells_y = np.clip((points[:, 1] / height * rows).astype(int), 0, rows - 1)
        covered[cells_y, cells_x] = True
    return covered


def coverage(views, image_size):
    """Return the fraction of the cells of the grid with board points."""
    return float(covered_cells([view.image_points for view in views], image_size).mean())


def quality(solution):
    """Return the quality section of an intrinsic result; fail if the coverage policy says so."""
    settings = setting('intrinsic')
    warnings = []
    std = {name: float(value) for name, value in zip(STD_NAMES, solution.std_intrinsics)}
    for name, value in std.items():
        if value > settings['std_warn_px'][name]:
            limit = settings['std_warn_px'][name]
            warnings.append(f'std of {name} {value:.2f} px (above {limit})')
    covered = coverage(solution.views, solution.image_size)
    policy = settings['coverage']
    if policy['on_failure'] not in (WARN, FAIL):
        raise ConfigError(f"[Fail-Fast] intrinsic.coverage.on_failure is '{policy['on_failure']}',"
                          f' not {WARN} or {FAIL}')
    if covered < policy['min_fraction']:
        message = (f'the board points cover {covered:.0%} of the picture (at least '
                   f"{policy['min_fraction']:.0%} is needed)")
        if policy['on_failure'] == FAIL:
            raise ConfigError(f'[Fail-Fast] {message}')
        warnings.append(message)
    return {'status': 'warning' if warnings else 'ok', 'warnings': warnings,
            'rms_px': solution.rms_px, 'std_px': std, 'coverage': covered,
            'pictures_used': len(solution.views), 'per_view_rms_px': solution.per_view_rms,
            'refused': solution.refused}
