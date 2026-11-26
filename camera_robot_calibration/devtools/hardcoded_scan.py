# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Scan of Python sources for hidden defaults and numeric literals (rule: no hardcoded values).

Findings are (relative path, line, kind, text):
    get_default      .get(key, default) without the marker comment on its line
    getattr_default  getattr(obj, name, default) without the marker comment
    default_arg      constant default argument other than None / False
    literal          numeric literal that is not exempt nor in the allow-list
Exempt literals: the trivial ones, powers of ten up to 1e-3 (numerical guards), and literals used
to index, to format text or in presentation calls. What is exempt is in config/devtools.yaml.
"""

import ast
import math
import pathlib

from camera_robot_calibration.config_loader import setting

EPSILON_MAX = 1e-3
EPSILON_TOLERANCE = 1e-9


def _settings():
    return setting('devtools', 'hardcoded')


def _number(node):
    if isinstance(node, ast.Constant) and isinstance(node.value, (int, float)) \
            and not isinstance(node.value, bool):
        return node.value
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        value = _number(node.operand)
        return -value if value is not None else None
    return None


def _is_epsilon(value):
    size = abs(float(value))
    return 0.0 < size <= EPSILON_MAX and \
        abs(math.log10(size) - round(math.log10(size))) < EPSILON_TOLERANCE


def _parents(tree):
    return {child: node for node in ast.walk(tree) for child in ast.iter_child_nodes(node)}


def _call_name(call):
    function = call.func
    if isinstance(function, ast.Attribute):
        return function.attr
    return function.id if isinstance(function, ast.Name) else ''


def _exempt(node, parents, settings):
    value = _number(node)
    if value in settings['trivial'] or _is_epsilon(value):
        return True
    current = node
    while current in parents:
        parent = parents[current]
        if isinstance(parent, (ast.Subscript, ast.Slice, ast.JoinedStr, ast.FormattedValue)):
            return True
        if isinstance(parent, ast.Call) and _call_name(parent) in settings['presentation_calls']:
            return True
        if isinstance(parent, ast.keyword) and parent.arg in settings['presentation_keywords']:
            return True
        if isinstance(parent, (ast.stmt, ast.arguments)):
            return False
        current = parent
    return False


def _defaults(node, settings):
    arguments = node.args
    positional = arguments.args[len(arguments.args) - len(arguments.defaults):]
    pairs = list(zip(positional, arguments.defaults))
    pairs += [(name, default) for name, default in zip(arguments.kwonlyargs, arguments.kw_defaults)
              if default is not None]
    return [(name, default) for name, default in pairs
            if isinstance(default, ast.Constant) and default.value is not None
            and default.value is not False and name.arg not in settings['option_args']]


def scan_file(path, relative):
    """Return the findings of one source file."""
    settings = _settings()
    source = pathlib.Path(path).read_text(encoding='utf-8')
    lines = source.splitlines()
    tree = ast.parse(source, relative)
    parents = _parents(tree)
    found = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and settings['marker'] not in lines[node.lineno - 1]:
            name = _call_name(node)
            if name == 'get' and isinstance(node.func, ast.Attribute) and len(node.args) == 2:
                found.append((relative, node.lineno, 'get_default', ast.unparse(node)))
            if name == 'getattr' and isinstance(node.func, ast.Name) and len(node.args) == 3:
                found.append((relative, node.lineno, 'getattr_default', ast.unparse(node)))
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            for name, default in _defaults(node, settings):
                found.append((relative, node.lineno, 'default_arg',
                              f'{node.name}({name.arg}={default.value!r})'))
        value = _number(node)
        if value is not None and not isinstance(parents.get(node), (ast.UnaryOp, ast.arguments)) \
                and not _exempt(node, parents, settings):
            found.append((relative, node.lineno, 'literal', repr(value)))
    return found


def scan_tree(root, folders):
    """Return the findings of every Python file under the folders of a repository root."""
    root, skipped = pathlib.Path(root), set(_settings()['skip_parts'])
    found = []
    for folder in folders:
        if not (root / folder).is_dir():
            raise FileNotFoundError(f"[Fail-Fast] '{folder}' is not a folder of {root}")
        for path in sorted((root / folder).rglob('*.py')):
            relative = str(path.relative_to(root))
            if not set(pathlib.Path(relative).parts) & skipped:
                found.extend(scan_file(path, relative))
    return found


def unallowed(found, allow):
    """Drop the literals that the allow-list ({path: {repr(value): reason}}) justifies."""
    allowed = {path: values for path, values in allow.items() if not path.startswith('_')}
    return [item for item in found
            if not (item[2] == 'literal' and item[0] in allowed and item[3] in allowed[item[0]])]
