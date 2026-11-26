# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""The views of a camera-robot dataset: every picture with its robot pose and the board in it."""

from collections import namedtuple
import os

from camera_robot_calibration.dataset import folder_of, pictures
from camera_robot_calibration.detection import board_pose, check_size
from camera_robot_calibration.poses_io import load_poses
import cv2

# picture number and file name, base_T_tool, joints (or None), the BoardPose and its points
HandEyeView = namedtuple('HandEyeView', 'index name robot_pose joints board object_points '
                                        'image_points')


def view_of(index, name, pose, found):
    """Return the HandEyeView of a picture with its Pose and its BoardPose."""
    return HandEyeView(index, name, pose.matrix, pose.joints, found,
                       found.detection.object_points, found.detection.image_points)


def detect_views(root, target, camera_matrix, distortion, image_size, filters, say):
    """
    Return (views, refused {picture: why}) of a dataset.

    filters: whether the reprojection and tilt limits refuse views (False: they only warn).
    """
    poses = load_poses(folder_of(root, 'robot_poses'))
    views, refused = [], {}
    for number, path in pictures(root):
        name = os.path.basename(path)
        if number not in poses:
            refused[name] = f'there is no robot pose number {number}'
        else:
            image = cv2.imread(path)
            if image is None:
                refused[name] = 'it cannot be read as a picture'
            else:
                check_size(image, image_size)
                found, why = board_pose(image, target, camera_matrix, distortion, filters)
                if found is None:
                    refused[name] = why
                else:
                    views.append(view_of(number, name, poses[number], found))
                    say(f'{name}: {found.num_points} points, RMS {found.rms_px:.2f} px, tilt '
                        f'{found.tilt_deg:.1f} deg')
                    continue
        say(f'{name}: not used, {refused[name]}')
    return views, refused
