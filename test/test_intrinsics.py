# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The intrinsic calibration finds a known camera; its file has one format, kept with history."""

from camera_robot_calibration import intrinsic_quality, intrinsic_solver, intrinsics_io, targets
from camera_robot_calibration.config_loader import ConfigError
import cv2
import pytest
from synthetic import CAMERA, CHARUCO, picture, pose
import yaml

TARGET = targets.make_target(CHARUCO)
VIEWS = [(0.45, 25.0, 0.0, 0.0, (0.0, 0.0)), (0.5, -25.0, 15.0, 10.0, (0.08, 0.05)),
         (0.5, 20.0, -25.0, -10.0, (-0.08, -0.05)), (0.55, 0.0, 30.0, 30.0, (0.1, -0.06)),
         (0.55, -30.0, -10.0, -30.0, (-0.1, 0.06)), (0.6, 35.0, 20.0, 45.0, (0.0, 0.08)),
         (0.45, -15.0, -30.0, 90.0, (0.05, -0.08)), (0.5, 30.0, 30.0, 0.0, (-0.12, 0.0))]


def pictures(folder):
    paths = []
    for number, (distance, tilt_x, tilt_y, roll, shift) in enumerate(VIEWS, start=1):
        truth = pose(TARGET, distance, tilt_x, tilt_y, roll, shift)
        path = folder / f'image_{number:03d}.png'
        cv2.imwrite(str(path), picture(TARGET, truth))
        paths.append(str(path))
    return paths


def test_the_camera_is_found_and_the_result_says_its_quality(tmp_path):
    solution = intrinsic_solver.solve(pictures(tmp_path), TARGET, lambda text: None)
    assert solution.rms_px < 0.5 and len(solution.views) == len(VIEWS)
    for found, true in ((solution.camera_matrix[0, 0], CAMERA[0, 0]),
                        (solution.camera_matrix[1, 1], CAMERA[1, 1]),
                        (solution.camera_matrix[0, 2], CAMERA[0, 2]),
                        (solution.camera_matrix[1, 2], CAMERA[1, 2])):
        assert abs(found - true) < 3.0
    report = intrinsic_quality.quality(solution)
    assert 0.0 < report['coverage'] <= 1.0 and set(report['std_px']) == {'fx', 'fy', 'cx', 'cy'}
    names = [item['name'] for item in report['checks']]
    assert names[-1] == 'Coverage of the picture' and len(names) == len(report['std_px']) + 1
    assert len(report['warnings']) == len([item for item in report['checks']
                                           if not item['passed']])


def test_the_result_is_written_in_use_and_dated_and_read_back(tmp_path):
    solution = intrinsic_solver.solve(pictures(tmp_path), TARGET, lambda text: None)
    result = intrinsics_io.result_of('123', solution.camera_matrix, solution.distortion,
                                     solution.image_size, solution.rms_px,
                                     targets.describe(TARGET),
                                     intrinsic_quality.quality(solution), 'calibration')
    (in_use, dated), _ = intrinsics_io.write(str(tmp_path / 'unit'), result, True)
    assert yaml.safe_load(open(in_use)) == yaml.safe_load(open(dated))
    read = intrinsics_io.read(in_use)
    assert read.serial == '123' and read.image_size == (1920, 1080)
    assert read.source == 'calibration'


def test_a_file_in_the_old_format_fails_naming_what_it_lacks(tmp_path):
    old = tmp_path / 'camera_intrinsics.yaml'
    old.write_text(yaml.safe_dump({'camera_matrix': CAMERA.tolist(),
                                   'distortion_coefficients': [0.0] * 5,
                                   'image_width': 1920, 'image_height': 1080,
                                   'charuco_config': {'cols': 10}}))
    with pytest.raises(ConfigError, match='camera_serial'):
        intrinsics_io.read(str(old))
