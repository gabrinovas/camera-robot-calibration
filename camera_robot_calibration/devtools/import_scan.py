# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Scan of the imports of a package, for rules like: the core never imports ROS nor drivers."""

import ast
import pathlib


def imported_modules(path):
    """Return the top-level names of the modules a source file imports."""
    tree = ast.parse(pathlib.Path(path).read_text(encoding='utf-8'), str(path))
    names = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name.split('.')[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module and not node.level:
            names.add(node.module.split('.')[0])
    return names


def forbidden_imports(folder, forbidden):
    """Return (relative path, module) of every import of the forbidden modules under a folder."""
    folder = pathlib.Path(folder)
    found = []
    for path in sorted(folder.rglob('*.py')):
        for name in sorted(imported_modules(path)):
            if any(name == item or name.startswith(item) for item in forbidden):
                found.append((str(path.relative_to(folder)), name))
    return found
