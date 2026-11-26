# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
A calibration dataset: one folder with its manifest, its pictures and its robot poses.

The robot poses are those of a camera-robot calibration, one per picture. The manifest
(capture.yaml) makes the dataset self-contained: camera unit and resolution, the full definition of
the board, and for a camera-robot calibration the frames, eye_in_hand, the height of the work
plane and the metadata that the result must carry (for example robot_model and cell).
"""

import glob
import os
import re

from camera_robot_calibration.config_loader import ConfigError, setting
import yaml

HAND_EYE, INTRINSIC = 'hand_eye', 'intrinsic'


def folder_of(root, name):
    """Return the path of a folder of a dataset (pictures, robot_poses, board_poses, ...)."""
    return os.path.join(root, setting('layout', 'folders', name))


def check_manifest(manifest, path):
    """Return a manifest after checking it says everything; path names it in the errors."""
    fields = setting('layout', 'manifest_fields')
    where = f"the manifest '{path}'"

    def need(content, names, what):
        missing = [name for name in names if not isinstance(content, dict) or name not in content]
        if missing:
            raise ConfigError(f'[Fail-Fast] {what} of {where} does not say its {missing}')

    need(manifest, fields['common'], 'The top level')
    if manifest['kind'] not in setting('layout', 'kinds'):
        raise ConfigError(f"[Fail-Fast] {where} has kind '{manifest['kind']}'")
    need(manifest['camera'], fields['camera'], 'camera')
    if manifest['kind'] == HAND_EYE:
        need(manifest, fields['hand_eye'], 'The top level')
        need(manifest['frames'], fields['frames'], 'frames')
    return manifest


def read_manifest(root):
    """Return the manifest of a dataset; fail if it is missing or incomplete."""
    path = os.path.join(root, setting('layout', 'manifest'))
    if not os.path.isfile(path):
        raise ConfigError(f"[Fail-Fast] '{root}' has no manifest ({setting('layout', 'manifest')})"
                          ': it says the camera, the board and the frames of the dataset')
    with open(path, 'r', encoding='utf-8') as stream:
        return check_manifest(yaml.safe_load(stream), path)


def write_manifest(root, manifest):
    """Write the manifest of a dataset after checking it; return its file."""
    path = os.path.join(root, setting('layout', 'manifest'))
    check_manifest(manifest, path)
    os.makedirs(root, exist_ok=True)
    with open(path, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(manifest, stream, default_flow_style=None, sort_keys=False)
    return path


def image_size(manifest):
    """Return (width, height) of the pictures of a dataset."""
    return manifest['camera']['image_width'], manifest['camera']['image_height']


def pictures(root):
    """Return [(number, path)] of the pictures of a dataset, by number."""
    found = []
    pattern = re.compile(setting('layout', 'picture_index'))
    for name in setting('layout', 'picture_patterns'):
        for path in glob.glob(os.path.join(folder_of(root, 'pictures'), name)):
            match = pattern.search(os.path.basename(path))
            if match is None:
                raise ConfigError(f"[Fail-Fast] The picture '{path}' has no number in its name")
            found.append((int(match.group(1)), path))
    numbers = [number for number, _ in found]
    if len(set(numbers)) != len(numbers):
        raise ConfigError(f"[Fail-Fast] Two pictures of '{root}' have the same number")
    return sorted(found)


def next_number(root):
    """Return the number of the next picture of a dataset."""
    numbers = [number for number, _ in pictures(root)]
    return max(numbers) + 1 if numbers else 1


def picture_path(root, number):
    """Return the path a picture with that number is written to."""
    return os.path.join(folder_of(root, 'pictures'), setting('layout', 'picture').format(
        index=number))


def delete_view(root, number):
    """Delete a picture and its robot pose (both files of the pose); return what was deleted."""
    deleted = [path for found, path in pictures(root) if found == number]
    pose = os.path.join(folder_of(root, 'robot_poses'), setting('layout', 'pose').format(
        index=number))
    deleted += [path for path in (f'{pose}.yaml', f'{pose}.txt') if os.path.isfile(path)]
    for path in deleted:
        os.remove(path)
    return deleted
