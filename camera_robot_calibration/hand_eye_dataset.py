# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
A camera-robot calibration computed from a dataset: the one path of the tools and of the apps.

The dataset says its board, its camera unit and its resolution; the intrinsics must be of that
unit and resolution. Nothing is written here: views_io.save writes a calibration.
"""

import os

from camera_robot_calibration import (dataset, hand_eye_pipeline, intrinsics_io, targets,
                                      transforms)
from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.hand_eye_views import detect_views
import numpy as np
import yaml


def check_intrinsics(intrinsics, manifest):
    """Fail unless the intrinsics belong to the camera unit and resolution of the dataset."""
    camera = manifest['camera']
    if intrinsics.serial != str(camera['serial']):
        raise ConfigError(f"[Fail-Fast] The intrinsics are of the camera {intrinsics.serial}, "
                          f"the dataset of {camera['serial']}")
    if tuple(intrinsics.image_size) != dataset.image_size(manifest):
        raise ConfigError(f'[Fail-Fast] The intrinsics are of {intrinsics.image_size}, the '
                          f'pictures of {dataset.image_size(manifest)}')


def checked_target(manifest):
    """Return the Target of a camera-robot dataset; fail if its board has no unique orientation."""
    target = targets.make_target(manifest['board'])
    if not target.unique_orientation:
        raise ConfigError(f'[Fail-Fast] The {target.kind} board of the dataset does not tell its '
                          'orientation apart: a camera-robot calibration needs one that does')
    return target


def compute(root, intrinsics_path, filters, say):
    """Return (manifest, target, intrinsics, all views, refused, report) of a dataset."""
    manifest = dataset.read_manifest(root)
    if manifest['kind'] != dataset.HAND_EYE:
        raise ConfigError(f"[Fail-Fast] '{root}' is not a camera-robot dataset")
    target = checked_target(manifest)
    intrinsics = intrinsics_io.read(intrinsics_path)
    check_intrinsics(intrinsics, manifest)
    size = dataset.image_size(manifest)
    views, refused = detect_views(root, target, intrinsics.camera_matrix, intrinsics.distortion,
                                  size, filters, say)
    report = hand_eye_pipeline.run(views, intrinsics.camera_matrix, intrinsics.distortion, size,
                                   manifest['eye_in_hand'], manifest['work_plane_z_m'], say)
    return manifest, target, intrinsics, views, refused, report


def previous_difference(root, camera_pose):
    """Return (m, deg) between a camera pose and the saved result, or None without one."""
    path = os.path.join(dataset.folder_of(root, 'results'),
                        setting('layout', 'extrinsic', 'result'))
    if not os.path.isfile(path):
        return None
    with open(path, 'r', encoding='utf-8') as stream:
        saved = np.array(yaml.safe_load(stream)['transform_matrix'], dtype=float)
    return transforms.difference(camera_pose, saved)
