# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
An intrinsic calibration computed from a dataset of pictures.

It is the one path of the tools and of the apps. Nothing is written here: intrinsics_io.write
writes a calibration.
"""

from camera_robot_calibration import (dataset, intrinsic_quality, intrinsic_solver,
                                      intrinsics_io, targets)
from camera_robot_calibration.config_loader import ConfigError


def compute(root, say):
    """Return the intrinsic result of a dataset, as it would be written."""
    manifest = dataset.read_manifest(root)
    if manifest['kind'] != dataset.INTRINSIC:
        raise ConfigError(f"[Fail-Fast] '{root}' is not an intrinsic dataset")
    target = targets.make_target(manifest['board'])
    if not target.unique_orientation:
        say(f'Warning: the {target.kind} board does not tell its orientation apart')
    solution = intrinsic_solver.solve([path for _, path in dataset.pictures(root)], target, say)
    if tuple(solution.image_size) != dataset.image_size(manifest):
        raise ConfigError(f'[Fail-Fast] The pictures are {solution.image_size}, the manifest '
                          f'says {dataset.image_size(manifest)}')
    return intrinsics_io.result_of(manifest['camera']['serial'], solution.camera_matrix,
                                   solution.distortion, solution.image_size, solution.rms_px,
                                   targets.describe(target), intrinsic_quality.quality(solution),
                                   'calibration')
