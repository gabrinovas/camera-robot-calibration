# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
What a saved camera-robot calibration keeps of its views (board_poses).

Every view with its robot pose, board pose and points, so that the calibration can be computed
again from disk, and every picture with its detection drawn. What a save replaces goes to the
archive first.
"""

import os
import time

from camera_robot_calibration import archive, results_io, targets
from camera_robot_calibration.config_loader import setting
from camera_robot_calibration.dataset import folder_of
from camera_robot_calibration.targets.drawing import draw_detection
import cv2
import yaml


def _entry(view, status, why):
    board = view.board
    return {'index': view.index, 'picture': view.name, 'status': status, 'why': why,
            'robot_pose': results_io.rows(view.robot_pose),
            'board_pose': {'rvec': [float(v) for v in board.rvec],
                           'tvec': [float(v) for v in board.tvec]},
            'pnp_rms_px': float(board.rms_px), 'tilt_deg': float(board.tilt_deg),
            'distance_m': float(board.distance_m),
            'image_points': [[float(u), float(v)] for u, v in view.image_points],
            'object_points': [[float(x), float(y), float(z)] for x, y, z in view.object_points]}


def pairs_of(report, all_views, refused, target, intrinsics):
    """Return the content of the pairs file: every view, used, excluded or refused."""
    used = {view.name for view in report['views']}
    entries = []
    for view in all_views:
        if view.name in used:
            entries.append(_entry(view, 'used', ''))
        else:
            entries.append(_entry(view, 'excluded', report['excluded'][view.name]))
    return {'created': time.strftime(setting('layout', 'date_format')),
            'board': targets.describe(target), 'intrinsics': intrinsics.path,
            'eye_in_hand': report['eye_in_hand'], 'views': entries, 'refused': dict(refused)}


def save(root, report, all_views, refused, target, intrinsics, content):
    """
    Save a calibration and return {what: path or paths}.

    The board_poses of before are archived, then the pairs and the drawn pictures are written,
    and last the result (in use and dated).
    """
    moved = archive.archive(root, ['board_poses'], time.time())
    folder = folder_of(root, 'board_poses')
    os.makedirs(folder, exist_ok=True)
    pairs = os.path.join(folder, setting('layout', 'pairs_file'))
    with open(pairs, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(pairs_of(report, all_views, refused, target, intrinsics), stream,
                       default_flow_style=None, sort_keys=False, width=float('inf'))
    for view in all_views:
        picture = cv2.imread(os.path.join(folder_of(root, 'pictures'), view.name))
        drawn = draw_detection(picture, view.board.detection, (view.board.rvec, view.board.tvec),
                               intrinsics.camera_matrix, intrinsics.distortion)
        name = os.path.splitext(view.name)[0]
        cv2.imwrite(os.path.join(folder, setting('layout', 'detected_picture').format(name=name)),
                    drawn)
    written, kept = results_io.write_result(folder_of(root, 'results'), content)
    return {'archived': moved, 'pairs': pairs, 'result': written, 'previous_result': kept}
