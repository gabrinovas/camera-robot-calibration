# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Relative motions of a camera-robot calibration: what they tell without knowing the camera pose.

A_i = base_T_tool (robot pose) and B_i = camera_T_board (board pose) of view i. Eye to hand (the
camera is fixed): M_A = A_j A_i^-1 and M_B = B_j B_i^-1. Eye in hand (the camera is on the tool):
M_A = A_j^-1 A_i and M_B = B_j B_i^-1. Both motions of a pair are the same motion seen from two
frames, so their rotation angles and their screw pitches match whatever the camera pose is.
"""

from collections import namedtuple

from camera_robot_calibration import transforms
from camera_robot_calibration.structure import XYZ
import numpy as np
from scipy.spatial.transform import Rotation

Motion = namedtuple('Motion', 'first second robot board')


def relative_motions(robots, boards, eye_in_hand):
    """Return the Motion of every pair of views."""
    motions = []
    for second in range(len(robots)):
        for first in range(second):
            if eye_in_hand:
                robot = transforms.inverse(robots[second]) @ robots[first]
            else:
                robot = robots[second] @ transforms.inverse(robots[first])
            board = boards[second] @ transforms.inverse(boards[first])
            motions.append(Motion(first, second, robot, board))
    return motions


def rotation_invariant(motions, min_rotation_deg):
    """Return [(first, second, |angle robot - angle board| in degrees)] of the turning pairs."""
    return [(motion.first, motion.second,
             abs(transforms.angle_deg(motion.robot) - transforms.angle_deg(motion.board)))
            for motion in motions if transforms.angle_deg(motion.robot) >= min_rotation_deg]


def per_view_invariant(invariants, views):
    """Return the median rotation invariant of the pairs of every view {view: degrees}."""
    values = {view: [] for view in range(views)}
    for first, second, value in invariants:
        values[first].append(value)
        values[second].append(value)
    return {view: float(np.median(items)) for view, items in values.items() if items}


def _pitch(transform):
    rotvec = Rotation.from_matrix(transform[:XYZ, :XYZ]).as_rotvec()
    return float(rotvec @ transform[:XYZ, XYZ] / np.linalg.norm(rotvec))


def scale_ratio(motions, pure_translation_max_deg, min_rotation_deg):
    """
    Return (ratio from pure translations or None, ratio from screw pitches or None).

    ratio = board motion / robot motion: 1 when the board is the size the dataset says, about 1 /
    scale when the printed board is scale times that size. Neither depends on the camera pose.
    """
    robot, board = [], []
    pitch_robot, pitch_board = [], []
    for motion in motions:
        angle = transforms.angle_deg(motion.robot)
        if angle <= pure_translation_max_deg:
            robot.append(np.linalg.norm(motion.robot[:XYZ, XYZ]))
            board.append(np.linalg.norm(motion.board[:XYZ, XYZ]))
        elif angle >= min_rotation_deg:
            pitch_robot.append(_pitch(motion.robot))
            pitch_board.append(_pitch(motion.board))
    return _slope(robot, board), _slope(pitch_robot, pitch_board)


def _slope(x, y):
    x, y = np.asarray(x), np.asarray(y)
    if not len(x) or not np.any(x):
        return None
    return float(x @ y / (x @ x))


def diversity(motions, min_rotation_deg):
    """Return the range of the motions: angles, spread of their axes and translations."""
    turning = [motion for motion in motions
               if transforms.angle_deg(motion.robot) >= min_rotation_deg]
    angles = [transforms.angle_deg(motion.robot) for motion in motions]
    translations = [float(np.linalg.norm(motion.robot[:XYZ, XYZ])) for motion in motions]
    axes = np.array([Rotation.from_matrix(motion.robot[:XYZ, :XYZ]).as_rotvec() for motion in
                     turning])
    spread = 0.0
    if len(axes):
        units = axes / np.linalg.norm(axes, axis=1, keepdims=True)
        eigenvalues = np.linalg.eigvalsh(units.T @ units)
        spread = float(eigenvalues[0] / eigenvalues[-1])
    return {'max_angle_deg': max(angles) if angles else 0.0,
            'turning_pairs': len(turning), 'axis_spread': spread,
            'max_translation_m': max(translations) if translations else 0.0}
