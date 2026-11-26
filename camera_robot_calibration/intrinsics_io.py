# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Intrinsic calibration files, in one format: the one in use and its dated copies.

A result is written twice in the folder of the camera unit: as the calibration in use (what every
program reads) and as a dated copy that stays as history. The reader requires this format and
fails naming what a file lacks. source says where the values come from: a calibration with a
board, or the factory values of the camera (then board and reprojection_error are null).
"""

from collections import namedtuple
import time

from camera_robot_calibration import history
from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.structure import XYZ
import numpy as np
import yaml

FIELDS = ('camera_serial', 'camera_matrix', 'distortion_coefficients', 'image_width',
          'image_height', 'reprojection_error', 'calibration_date', 'timestamp', 'source', 'board',
          'quality')
SOURCES = ('calibration', 'factory')

# file, camera matrix (3 x 3), distortion coefficients, image size (width, height), serial number,
# source and the whole content of the file
Intrinsics = namedtuple('Intrinsics', 'path camera_matrix distortion image_size serial source '
                                      'content')


def read(path):
    """Return the Intrinsics of a file; fail if it is not in the format of the core."""
    with open(path, 'r', encoding='utf-8') as stream:
        content = yaml.safe_load(stream)
    if not isinstance(content, dict):
        raise ConfigError(f"[Fail-Fast] '{path}' is not an intrinsic calibration")
    missing = [field for field in FIELDS if field not in content]
    if missing:
        raise ConfigError(f"[Fail-Fast] The intrinsic calibration '{path}' does not say its "
                          f'{missing}: it is not in the current format')
    if content['source'] not in SOURCES:
        raise ConfigError(f"[Fail-Fast] '{path}' has source '{content['source']}', not one of "
                          f'{list(SOURCES)}')
    matrix = np.array(content['camera_matrix'], dtype=float)
    if matrix.shape != (XYZ, XYZ):
        raise ConfigError(f"[Fail-Fast] The camera_matrix of '{path}' is not 3 x 3")
    return Intrinsics(path, matrix, np.array(content['distortion_coefficients'], dtype=float),
                      (int(content['image_width']), int(content['image_height'])),
                      str(content['camera_serial']), content['source'], content)


def result_of(serial, camera_matrix, distortion, image_size, rms_px, board, quality, source):
    """Return an intrinsic result as it is written (rms_px and board are None for factory ones)."""
    if source not in SOURCES:
        raise ConfigError(f"[Fail-Fast] Unknown source '{source}' of intrinsics")
    now = time.time()
    return {
        'camera_serial': str(serial),
        'camera_matrix': np.asarray(camera_matrix, dtype=float).tolist(),
        'distortion_coefficients': np.asarray(distortion, dtype=float).reshape(-1).tolist(),
        'image_width': int(image_size[0]),
        'image_height': int(image_size[1]),
        'reprojection_error': None if rms_px is None else float(rms_px),
        'calibration_date': time.strftime(setting('layout', 'date_format'), time.localtime(now)),
        'timestamp': now,
        'source': source,
        'board': board,
        'quality': quality,
    }


def write(folder, result, in_use):
    """
    Write the dated copy of a result and, when in_use, the calibration in use.

    Return (written, kept): kept is the dated copy of the calibration in use replaced, or None.
    """
    return history.write(folder, setting('layout', 'intrinsic'), result, in_use)
