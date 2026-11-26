# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The pose of the board in a view: true pose, quality of the view, limits and resolution."""

from camera_robot_calibration import detection, targets, transforms
from camera_robot_calibration.config_loader import ConfigError
import numpy as np
import pytest
from synthetic import CAMERA, CHARUCO, NO_DISTORTION, picture, pose

TARGET = targets.make_target(CHARUCO)


def test_a_tilted_view_gives_the_true_pose_and_its_quality():
    truth = pose(TARGET, 0.6, tilt_x_deg=30.0, tilt_y_deg=10.0)
    found, why = detection.board_pose(picture(TARGET, truth), TARGET, CAMERA, NO_DISTORTION, True)
    assert why == ''
    distance, angle = transforms.difference(found.camera_T_board, truth)
    assert distance < 0.0005 and angle < 0.1
    assert found.rms_px < 0.5 and found.num_points >= 100
    assert abs(found.distance_m - 0.6) < 0.001 and 25.0 < found.tilt_deg < 40.0


def test_a_frontal_view_is_refused_with_the_filters_and_kept_with_a_warning_without():
    truth = pose(TARGET, 0.6, tilt_x_deg=5.0)
    image = picture(TARGET, truth)
    found, why = detection.board_pose(image, TARGET, CAMERA, NO_DISTORTION, True)
    assert found is None and 'too frontal' in why
    found, why = detection.board_pose(image, TARGET, CAMERA, NO_DISTORTION, False)
    assert why == '' and any('too frontal' in item for item in found.warnings)


def test_a_view_with_few_points_says_how_many_it_has():
    truth = pose(TARGET, 0.6, tilt_x_deg=25.0, shift=(0.48, 0.0))
    found, why = detection.board_pose(picture(TARGET, truth), TARGET, CAMERA, NO_DISTORTION, True)
    assert found is None and ('few board points' in why or 'no markers' in why)


def test_a_picture_of_another_resolution_fails_fast():
    with pytest.raises(ConfigError, match='different resolutions'):
        detection.check_size(np.zeros((480, 640, 3), dtype=np.uint8), (1920, 1080))
