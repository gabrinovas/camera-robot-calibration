# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
The result of a camera-robot calibration: one file with everything known about it.

It is written as the result in use and as a dated copy. Before the one in use is replaced, it
gets its own dated copy if it has none yet, so that no result is ever lost.

transform_matrix takes a point from the camera frame to the parent frame: the robot base when the
camera is fixed, the tool when it is on the tool. The metadata of the dataset (for example
robot_model and cell) is copied at the top level, for the programs that check it.
"""

import time

from camera_robot_calibration import history, targets, transforms
from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.quality_report import quality_of, solutions_of, views_of
from camera_robot_calibration.structure import XYZ
import numpy as np


def rows(matrix):
    """Return a matrix as a list of rows of plain numbers."""
    return [[float(value) for value in row] for row in np.asarray(matrix)]


def pose_fields(camera_pose):
    """Return the pose as matrices, translation, quaternion and Euler angles."""
    euler = transforms.euler_of(camera_pose)
    quaternion = transforms.quaternion_of(camera_pose)
    return {
        'transform_matrix': rows(camera_pose),
        'inverse_transform_matrix': rows(transforms.inverse(camera_pose)),
        'translation': dict(zip('xyz', (float(value) for value in camera_pose[:XYZ, XYZ]))),
        'rotation_quaternion': dict(zip('xyzw', (float(value) for value in quaternion))),
        'rotation_euler_rad': dict(zip(('roll', 'pitch', 'yaw'), (float(v) for v in euler))),
        'rotation_euler_deg': dict(zip(('roll', 'pitch', 'yaw'),
                                       (float(v) for v in np.degrees(euler)))),
    }


def result_of(report, manifest, intrinsics, target, refused):
    """Return the result of a calibration report as it is written."""
    now, frames = time.time(), manifest['frames']
    content = {'calibration_date': time.strftime(setting('layout', 'date_format'),
                                                 time.localtime(now)),
               'timestamp': now}
    own = {'base_frame': frames['base'], 'tool_frame': frames['tool'],
           'camera_frame': frames['camera'],
           'parent_frame': frames['tool'] if report['eye_in_hand'] else frames['base'],
           'eye_in_hand': report['eye_in_hand'],
           'camera_serial': str(manifest['camera']['serial']),
           'num_poses_used': len(report['views'])}
    clash = sorted(set(manifest['metadata']) & (set(own) | set(content)))
    if clash:
        raise ConfigError(f'[Fail-Fast] The metadata of the dataset uses keys of the result: '
                          f'{clash}')
    content.update(manifest['metadata'])
    content.update(own)
    content.update(pose_fields(report['camera_pose']))
    content['board'] = targets.describe(target)
    content['intrinsics'] = {'file': intrinsics.path, 'source': intrinsics.source,
                             'camera_matrix': rows(intrinsics.camera_matrix),
                             'distortion_coefficients': [float(v) for v in intrinsics.distortion],
                             'image_width': intrinsics.image_size[0],
                             'image_height': intrinsics.image_size[1]}
    initial = setting('hand_eye', 'solvers', 'initial')
    content['solver'] = f'reprojection refinement from {initial}'
    content['solutions'] = solutions_of(report)
    content['quality'] = quality_of(report)
    content['views'] = views_of(report, refused)
    return content


def write_result(folder, content):
    """Write a result in use and dated, keeping a dated copy of the one replaced; return paths."""
    return history.write(folder, setting('layout', 'extrinsic'), content, True)
