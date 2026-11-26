# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Rigid transforms as 4x4 matrices: built, inverted, compared, averaged and described.

a_T_b takes a point from frame b to frame a. Quaternions are [x, y, z, w] and Euler angles are
roll, pitch, yaw about the fixed axes x, y, z (the convention of ROS tf).
"""

from camera_robot_calibration.structure import HOMOGENEOUS, POSE, XYZ
import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def matrix(rotation, translation):
    """Return the 4x4 transform of a 3x3 rotation and a translation."""
    transform = np.eye(HOMOGENEOUS)
    transform[:XYZ, :XYZ] = np.asarray(rotation, dtype=float)
    transform[:XYZ, XYZ] = np.asarray(translation, dtype=float).reshape(XYZ)
    return transform


def from_rvec(rvec, tvec):
    """Return the transform of an OpenCV rotation vector and translation (a board pose)."""
    rotation, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(XYZ, 1))
    return matrix(rotation, tvec)


def from_quaternion(position, quaternion):
    """Return the transform of a position [x, y, z] and a quaternion [x, y, z, w]."""
    return matrix(Rotation.from_quat(np.asarray(quaternion, dtype=float)).as_matrix(), position)


def inverse(transform):
    """Return the inverse of a rigid transform."""
    rotation = transform[:XYZ, :XYZ]
    return matrix(rotation.T, -rotation.T @ transform[:XYZ, XYZ])


def angle_deg(transform):
    """Return the angle in degrees of the rotation of a transform (or of a 3x3 rotation)."""
    rotation = np.asarray(transform)[:XYZ, :XYZ]
    return float(np.degrees(Rotation.from_matrix(rotation).magnitude()))


def difference(first, second):
    """Return (distance in meters, angle in degrees) between two transforms."""
    distance = float(np.linalg.norm(first[:XYZ, XYZ] - second[:XYZ, XYZ]))
    return distance, angle_deg(first[:XYZ, :XYZ] @ second[:XYZ, :XYZ].T)


def quaternion_of(transform):
    """Return the quaternion [x, y, z, w] of a transform, with w >= 0."""
    quaternion = Rotation.from_matrix(transform[:XYZ, :XYZ]).as_quat()
    return -quaternion if quaternion[-1] < 0 else quaternion


def euler_of(transform):
    """Return (roll, pitch, yaw) in radians about the fixed axes x, y, z."""
    return Rotation.from_matrix(transform[:XYZ, :XYZ]).as_euler('xyz')


def pose_vector(transform):
    """Return the transform as [rotation vector, translation] (6 values)."""
    return np.concatenate([Rotation.from_matrix(transform[:XYZ, :XYZ]).as_rotvec(),
                           transform[:XYZ, XYZ]])


def from_pose_vector(vector):
    """Return the transform of [rotation vector, translation]."""
    vector = np.asarray(vector, dtype=float).reshape(POSE)
    return matrix(Rotation.from_rotvec(vector[:XYZ]).as_matrix(), vector[XYZ:])


def mean(transforms):
    """Return the mean of transforms: the chordal mean of the rotations, the mean translation."""
    rotations = Rotation.from_matrix(np.array([item[:XYZ, :XYZ] for item in transforms]))
    translations = np.array([item[:XYZ, XYZ] for item in transforms])
    return matrix(rotations.mean().as_matrix(), translations.mean(axis=0))


def apply(transform, points):
    """Return the points (N x 3) moved by the transform."""
    points = np.asarray(points, dtype=float).reshape(-1, XYZ)
    return points @ transform[:XYZ, :XYZ].T + transform[:XYZ, XYZ]
