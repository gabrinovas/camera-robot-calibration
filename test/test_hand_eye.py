# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The camera-robot calibration finds a known camera pose, sees a wrong board size and outliers."""

import json

from camera_robot_calibration import hand_eye_pipeline, transforms
from camera_robot_calibration.hand_eye_checks import CalibrationError
import hand_eye_synthetic as synthetic
import pytest
from scipy.spatial.transform import Rotation
from synthetic import CAMERA, NO_DISTORTION, SIZE
import yaml

PLANE_Z = 0.02


def run(views, eye_in_hand):
    return hand_eye_pipeline.run(views, CAMERA, NO_DISTORTION, SIZE, eye_in_hand, PLANE_Z,
                                 lambda text: None)


def test_eye_to_hand_finds_the_camera_and_says_how_reliable_it_is():
    report = run(synthetic.eye_to_hand(), False)
    distance, angle = transforms.difference(report['camera_pose'], synthetic.CAMERA_IN_BASE)
    assert distance < 0.001 and angle < 0.05
    assert report['status'] == 'ok', report['warnings']
    assert all(abs(value - 1.0) < 0.005 for value in report['scale'].values())
    assert report['rms_px'] < 0.4 and report['spread_mm'] < 1.0
    assert 0.0 < report['sigma_position_mm'] < 1.0 and report['plane_error_mm']['max'] < 2.0
    assert report['leave_one_out_px']['max'] < 1.0
    assert set(report['closed_forms']) == {'PARK', 'HORAUD'}


def test_eye_in_hand_finds_the_camera_on_the_tool():
    report = run(synthetic.eye_in_hand(), True)
    distance, angle = transforms.difference(report['camera_pose'], synthetic.CAMERA_IN_TOOL)
    assert distance < 0.001 and angle < 0.05 and report['plane_error_mm'] is None


def test_a_board_printed_smaller_is_seen_and_warned_about():
    report = run(synthetic.eye_to_hand(scale=0.936), False)
    assert abs(report['scale']['refinement'] - 0.936) < 0.003
    assert abs(report['scale']['translations'] - 0.936) < 0.01
    assert any('board scale' in item for item in report['warnings'])


def test_the_checks_say_what_passed_and_the_warnings_are_the_ones_that_did_not():
    report = run(synthetic.eye_to_hand(scale=0.936), False)
    state = {item['name']: item['passed'] for item in report['checks']}
    assert state['Board scale (refinement)'] is False and state['Rotation invariant'] is True
    assert all(item['value'] and item['limit'] for item in report['checks'])
    not_passed = [name for name, passed in state.items() if not passed]
    assert len(not_passed) <= len(report['warnings']) and report['status'] == 'warning'
    assert yaml.safe_load(yaml.safe_dump(report['checks'])) == report['checks']
    assert json.loads(json.dumps(report['checks'])) == report['checks']


def test_a_view_whose_robot_pose_is_wrong_is_excluded_with_the_reason():
    views = synthetic.eye_to_hand()
    turn = transforms.matrix(Rotation.from_euler('x', 8.0, degrees=True).as_matrix(), [0, 0, 0])
    views[6] = views[6]._replace(robot_pose=views[6].robot_pose @ turn)
    report = run(views, False)
    assert list(report['excluded']) == [views[6].name]
    distance, _ = transforms.difference(report['camera_pose'], synthetic.CAMERA_IN_BASE)
    assert distance < 0.001


def test_too_few_views_fail_fast():
    with pytest.raises(CalibrationError, match='at least'):
        run(synthetic.eye_to_hand(count=5), False)
