# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Archive instead of delete.

What a new capture or a new result replaces goes to <dataset>/archive/<date>/, never away.
"""

import os
import shutil
import time

from camera_robot_calibration.config_loader import setting


def archive_folder(root, stamp):
    """Return the archive folder of a dataset for a time stamp (seconds since the epoch)."""
    date = time.strftime(setting('layout', 'history_date_format'), time.localtime(stamp))
    return os.path.join(root, setting('layout', 'folders', 'archive'), date)


def archive(root, names, stamp):
    """
    Move folders of a dataset into its archive folder of a time stamp; return where they went.

    names are folders of the layout (pictures, robot_poses, board_poses...); only the ones that
    hold files are moved.
    """
    moved = []
    destination = archive_folder(root, stamp)
    for name in names:
        source = os.path.join(root, setting('layout', 'folders', name))
        if os.path.isdir(source) and os.listdir(source):
            os.makedirs(destination, exist_ok=True)
            target = os.path.join(destination, os.path.basename(source))
            if os.path.exists(target):
                raise FileExistsError(f"[Fail-Fast] '{target}' already exists: nothing moved")
            shutil.move(source, target)
            os.makedirs(source)
            moved.append(target)
    return moved


def archive_capture(root, names, stamp):
    """
    Archive the folders of a capture and its manifest, which a new capture replaces.

    The manifest goes with the folders, so that the archive is a dataset of its own; it stays
    in place when nothing was archived.
    """
    moved = archive(root, names, stamp)
    manifest = os.path.join(root, setting('layout', 'manifest'))
    if moved and os.path.isfile(manifest):
        target = os.path.join(archive_folder(root, stamp), os.path.basename(manifest))
        shutil.move(manifest, target)
        moved.append(target)
    return moved
