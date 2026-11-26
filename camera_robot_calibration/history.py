# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Calibration files in use and their dated copies, the history no calibration is ever lost from.

A calibration is written as a dated copy and, when it is to be used, as the file in use. Before
the file in use is replaced, it gets its own dated copy if it has none yet. A dated copy is never
written over.
"""

import os
import shutil
import time

from camera_robot_calibration.config_loader import ConfigError, setting
import yaml


def stamp_of(path):
    """Return the time stamp of a calibration file (its timestamp, else its calibration_date)."""
    with open(path, 'r', encoding='utf-8') as stream:
        content = yaml.safe_load(stream)
    if isinstance(content, dict) and 'timestamp' in content:
        return float(content['timestamp'])
    if isinstance(content, dict) and 'calibration_date' in content:
        return time.mktime(time.strptime(str(content['calibration_date']),
                                         setting('layout', 'date_format')))
    raise ConfigError(f"[Fail-Fast] '{path}' says no calibration_date: its dated copy cannot "
                      'be named')


def dated_path(folder, pattern, stamp):
    """Return the dated copy (pattern with {date}) of a calibration with that time stamp."""
    date = time.strftime(setting('layout', 'history_date_format'), time.localtime(stamp))
    return os.path.join(folder, pattern.format(date=date))


def write(folder, names, content, in_use):
    """
    Write a calibration dated and, when in_use, as the file in use; return (written, kept).

    names are the result and history names of the layout. kept is the dated copy of the file in
    use that was replaced (None when nothing was replaced).
    """
    os.makedirs(folder, exist_ok=True)
    current = os.path.join(folder, names['result'])
    kept = None
    if in_use and os.path.isfile(current):
        kept = dated_path(folder, names['history'], stamp_of(current))
        if not os.path.exists(kept):
            shutil.copy2(current, kept)
    dated = dated_path(folder, names['history'], content['timestamp'])
    if os.path.exists(dated):
        raise FileExistsError(f"[Fail-Fast] '{dated}' already exists: a calibration is never "
                              'written over another one')
    written = ((current,) if in_use else ()) + (dated,)
    for path in written:
        with open(path, 'w', encoding='utf-8') as stream:
            yaml.safe_dump(content, stream, default_flow_style=None, sort_keys=False,
                           width=float('inf'))
    return written, kept
