# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Robot poses of a camera-robot dataset: one file per picture, with the same number.

A pose is base_T_tool when the picture was taken, written as YAML (what is read) and as one line
of text. It also keeps the joint positions when the capture recorded them, so that the pose can be
computed again with other kinematics of the robot (None in older datasets, which lack them).
"""

from collections import namedtuple
import glob
import os
import time

from camera_robot_calibration import transforms
from camera_robot_calibration.config_loader import ConfigError, setting
import yaml

JOINTS = 'joints'
# number, file, base_T_tool (4 x 4), time of the capture, joints {names, positions} or None
Pose = namedtuple('Pose', 'index file matrix timestamp joints')


def write_pose(folder, index, base_T_tool, frames, joints):
    """Write pose number index; frames = (base, tool); joints {names, positions} or None."""
    pose = {'index': int(index), 'timestamp': time.time(), 'frame_id': '_to_'.join(frames),
            'position': [float(value) for value in base_T_tool[:3, 3]],
            'orientation': [float(value) for value in transforms.quaternion_of(base_T_tool)]}
    if joints is not None:
        pose[JOINTS] = {'names': list(joints['names']),
                        'positions': [float(value) for value in joints['positions']]}
    name = os.path.join(folder, setting('layout', 'pose').format(index=index))
    os.makedirs(folder, exist_ok=True)
    with open(f'{name}.yaml', 'w', encoding='utf-8') as stream:
        yaml.safe_dump(pose, stream, default_flow_style=None, sort_keys=False)
    with open(f'{name}.txt', 'w', encoding='utf-8') as stream:
        stream.write(' '.join(f'{value:.6f}' for value in pose['position'] + pose['orientation']))
    return f'{name}.yaml'


def read_pose(path):
    """Return the Pose of a file; fail naming what it lacks."""
    with open(path, 'r', encoding='utf-8') as stream:
        content = yaml.safe_load(stream)
    fields = setting('layout', 'pose_fields')
    missing = [field for field in fields if not isinstance(content, dict) or field not in content]
    if missing:
        raise ConfigError(f"[Fail-Fast] The robot pose '{path}' does not say its {missing}")
    joints = content[JOINTS] if JOINTS in content else None
    return Pose(int(content['index']), path,
                transforms.from_quaternion(content['position'], content['orientation']),
                float(content['timestamp']), joints)


def load_poses(folder):
    """Return {index: Pose} of the poses stored in a folder."""
    poses = {}
    for path in sorted(glob.glob(os.path.join(folder, setting('layout', 'pose_pattern')))):
        pose = read_pose(path)
        if pose.index in poses:
            raise ConfigError(f'[Fail-Fast] Two robot poses have the number {pose.index} in '
                              f"'{folder}'")
        poses[pose.index] = pose
    return poses
