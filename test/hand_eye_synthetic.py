# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Synthetic camera-robot calibrations with a known camera pose: views as points, with noise."""

from camera_robot_calibration import detection, targets, transforms
from camera_robot_calibration.hand_eye_views import HandEyeView
from camera_robot_calibration.targets.base import found
import numpy as np
from scipy.spatial.transform import Rotation
from synthetic import CAMERA, CHARUCO, NO_DISTORTION, pose, project

TARGET = targets.make_target(CHARUCO)
# eye to hand: camera fixed above the table, looking down; board held by the tool
CAMERA_IN_BASE = transforms.matrix(Rotation.from_euler('xyz', [180.0, 0.0, 90.0], degrees=True)
                                   .as_matrix(), [0.45, 0.8, 0.95])
BOARD_IN_TOOL = transforms.matrix(Rotation.from_euler('xyz', [0.0, 0.0, 30.0], degrees=True)
                                  .as_matrix(), [0.02, -0.03, 0.12])
# eye in hand: camera on the tool, board fixed on the table
CAMERA_IN_TOOL = transforms.matrix(Rotation.from_euler('xyz', [0.0, 0.0, -90.0], degrees=True)
                                   .as_matrix(), [0.05, 0.0, 0.08])
BOARD_IN_BASE = transforms.matrix(np.eye(3), [0.4, 0.3, 0.02])


def board_views(count, seed):
    """Return varied camera_T_board: distances, tilts (never frontal) about both axes, rolls."""
    rng = np.random.default_rng(seed)
    return [pose(TARGET, rng.uniform(0.55, 0.8), rng.choice([-1.0, 1.0]) * rng.uniform(20.0, 35.0),
                 rng.uniform(-30.0, 30.0), rng.uniform(-60.0, 60.0),
                 (rng.uniform(-0.05, 0.05), rng.uniform(-0.03, 0.03))) for _ in range(count)]


def make_view(index, robot, truth, noise_px, rng, scale=1.0):
    """Return the HandEyeView of a true board pose seen with noise (board printed at scale)."""
    points = TARGET.board.chessboardCorners.astype(float)
    pixels = project(points * scale, truth) + rng.normal(0.0, noise_px, (len(points), 2))
    rvec, tvec, rms = detection.solve(points, pixels, CAMERA, NO_DISTORTION)
    camera_T_board = transforms.from_rvec(rvec, tvec)
    tilt, distance = detection.tilt_and_distance(camera_T_board, TARGET)
    board = detection.BoardPose(camera_T_board, rvec.reshape(3), tvec.reshape(3), len(points), rms,
                                tilt, distance, found(points, pixels), [])
    return HandEyeView(index, f'image_{index:03d}.jpg', robot, None, board, points, pixels)


SHIFTS = ([0.05, 0.0, 0.0], [0.0, 0.05, 0.0], [0.0, 0.0, 0.04], [-0.04, 0.03, 0.0])


def eye_to_hand(count=20, noise_px=0.2, seed=3, scale=1.0):
    """
    Return views of an eye-to-hand calibration whose answer is CAMERA_IN_BASE.

    After count turned views come pure translations of the robot from the first one (SHIFTS).
    """
    rng = np.random.default_rng(seed)
    robots = [CAMERA_IN_BASE @ truth @ transforms.inverse(BOARD_IN_TOOL)
              for truth in board_views(count, seed)]
    if count:
        robots += [transforms.matrix(robots[0][:3, :3], robots[0][:3, 3] + np.array(shift))
                   for shift in SHIFTS]
    views = []
    for index, robot in enumerate(robots, start=1):
        truth = transforms.inverse(CAMERA_IN_BASE) @ robot @ BOARD_IN_TOOL
        views.append(make_view(index, robot, truth, noise_px, rng, scale))
    return views


def eye_in_hand(count=20, noise_px=0.2, seed=5):
    """Return views of an eye-in-hand calibration whose answer is CAMERA_IN_TOOL."""
    rng = np.random.default_rng(seed)
    views = []
    for index, truth in enumerate(board_views(count, seed), start=1):
        robot = BOARD_IN_BASE @ transforms.inverse(truth) @ transforms.inverse(CAMERA_IN_TOOL)
        views.append(make_view(index, robot, truth, noise_px, rng))
    return views
