# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Synthetic datasets on disk: pictures, robot poses, manifest and the intrinsic file."""

from camera_robot_calibration import dataset, intrinsics_io, poses_io, transforms
import cv2
import hand_eye_synthetic as synthetic
from synthetic import CAMERA, CHARUCO, NO_DISTORTION, picture, SIZE

SERIAL = '000111'
FRAMES = {'base': 'base_link', 'tool': 'tool0', 'camera': 'camera_color_optical_frame'}


def manifest(board=CHARUCO):
    """Return the manifest of a synthetic eye-to-hand dataset."""
    return {'kind': 'hand_eye',
            'camera': {'name': 'test_camera', 'serial': SERIAL, 'image_width': SIZE[0],
                       'image_height': SIZE[1]},
            'board': dict(board), 'created': '2026-11-26 12:00:00', 'notes': {},
            'frames': dict(FRAMES), 'eye_in_hand': False, 'work_plane_z_m': 0.02,
            'metadata': {'robot_model': 'test_robot', 'cell': 'test_cell'}}


def hand_eye_dataset(root, count=12):
    """Write a synthetic eye-to-hand dataset in root; return the intrinsic file to use with it."""
    robots = [synthetic.CAMERA_IN_BASE @ truth @ transforms.inverse(synthetic.BOARD_IN_TOOL)
              for truth in synthetic.board_views(count, seed=11)]
    robots += [transforms.matrix(robots[0][:3, :3], robots[0][:3, 3] + shift)
               for shift in synthetic.SHIFTS]
    for number, robot in enumerate(robots, start=1):
        truth = transforms.inverse(synthetic.CAMERA_IN_BASE) @ robot @ synthetic.BOARD_IN_TOOL
        path = dataset.picture_path(str(root), number)
        dataset.os.makedirs(dataset.folder_of(str(root), 'pictures'), exist_ok=True)
        cv2.imwrite(path, picture(synthetic.TARGET, truth))
        poses_io.write_pose(dataset.folder_of(str(root), 'robot_poses'), number, robot,
                            (FRAMES['base'], FRAMES['tool']), None)
    dataset.write_manifest(str(root), manifest())
    result = intrinsics_io.result_of(SERIAL, CAMERA, NO_DISTORTION, SIZE, 0.1, dict(CHARUCO),
                                     {'status': 'ok'}, 'calibration')
    (in_use, _), _ = intrinsics_io.write(str(root.parent / 'intrinsics'), result, True)
    return in_use
