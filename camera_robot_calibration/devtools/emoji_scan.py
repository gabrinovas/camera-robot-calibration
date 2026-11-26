# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Scan of text files for emojis (rule: no emojis in code, logs, texts or documents)."""

import pathlib

from camera_robot_calibration.config_loader import setting


def is_emoji(character):
    """Return whether a character is in one of the emoji ranges of config/devtools.yaml."""
    code = ord(character)
    return any(first <= code <= last for first, last in setting('devtools', 'emoji', 'ranges'))


def scan(root):
    """Return (relative path, line, character) of every emoji in the checked files under root."""
    settings = setting('devtools', 'emoji')
    root, skipped = pathlib.Path(root), set(settings['skip_parts'])
    found = []
    for path in sorted(root.rglob('*')):
        relative = path.relative_to(root)
        if not path.is_file() or path.suffix not in settings['suffixes'] \
                or set(relative.parts) & skipped:
            continue
        lines = path.read_text(encoding='utf-8').splitlines()
        for number, line in enumerate(lines, start=1):
            found.extend((str(relative), number, character) for character in line
                         if is_emoji(character))
    return found
