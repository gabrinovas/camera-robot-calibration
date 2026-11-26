# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Rules of the repository: no hardcoded values, no emojis, no ROS nor driver imports."""

import json
import pathlib

from camera_robot_calibration.config_loader import setting
from camera_robot_calibration.devtools.emoji_scan import scan
from camera_robot_calibration.devtools.hardcoded_scan import scan_tree, unallowed
from camera_robot_calibration.devtools.import_scan import forbidden_imports

ROOT = pathlib.Path(__file__).resolve().parents[1]
PACKAGE = 'camera_robot_calibration'
ALLOW = json.loads((ROOT / 'test' / 'hardcoded_allowlist.json').read_text(encoding='utf-8'))


def test_no_hidden_defaults_nor_numeric_literals():
    found = unallowed(scan_tree(ROOT, [PACKAGE]), ALLOW)
    report = '\n'.join(f'{path}:{line} [{kind}] {text}' for path, line, kind, text in found)
    assert found == [], report


def test_the_allowlist_has_no_stale_entries():
    present = {(path, text) for path, _, kind, text in scan_tree(ROOT, [PACKAGE])
               if kind == 'literal'}
    stale = [(path, value) for path, values in ALLOW.items() if not path.startswith('_')
             for value in values if (path, value) not in present]
    assert stale == []


def test_no_emojis_anywhere():
    assert scan(ROOT) == []


def test_the_core_imports_no_ros_no_robot_and_no_camera_driver():
    forbidden = setting('devtools', 'agnostic', 'forbidden_imports')
    assert forbidden_imports(ROOT / PACKAGE, forbidden) == []
