# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Configuration of the core: the YAML files of its config folder, read once.

Every value the core works with is in one of those files. A file or a value that is missing
stops the program with a "[Fail-Fast]" error that names it: no value is hidden in the code.
"""

import functools
from importlib import resources

import yaml

PACKAGE = 'camera_robot_calibration'
FOLDER = 'config'


class ConfigError(RuntimeError):
    """A configuration file, or a value of one, is missing or is not what the core needs."""


@functools.lru_cache(maxsize=None)
def load_package(package, name):
    """Return the content of config/<name>.yaml of a Python package (read once)."""
    resource = resources.files(package).joinpath(FOLDER).joinpath(f'{name}.yaml')
    where = f'{FOLDER}/{name}.yaml of {package}'
    if not resource.is_file():
        raise ConfigError(f"[Fail-Fast] The configuration file '{where}' does not exist")
    content = yaml.safe_load(resource.read_text(encoding='utf-8'))
    if not isinstance(content, dict):
        raise ConfigError(f"[Fail-Fast] The configuration file '{where}' holds no values")
    return content


def load(name):
    """Return the content of the configuration file <name>.yaml of the core (read once)."""
    return load_package(PACKAGE, name)


def package_setting(package, name, *keys):
    """Return the value keys[0].keys[1]... of config/<name>.yaml of a package (core or not)."""
    return require(load_package(package, name), *keys, where=f'{FOLDER}/{name}.yaml of {package}')


def require(content, *keys, where):
    """Return content[keys[0]][keys[1]]...; fail naming the first key that is missing."""
    value = content
    for depth, key in enumerate(keys):
        if not isinstance(value, dict) or key not in value:
            path = '.'.join(str(part) for part in keys[:depth + 1])
            raise ConfigError(f"[Fail-Fast] '{path}' is missing in {where}")
        value = value[key]
    return value


def setting(name, *keys):
    """Return the value keys[0].keys[1]... of the configuration file <name>.yaml of the core."""
    return require(load(name), *keys, where=f'{FOLDER}/{name}.yaml of {PACKAGE}')


def cv_constant(module, name, where):
    """Return the OpenCV constant called name (cv2.CALIB_*, cv2.aruco.DICT_*); fail if unknown."""
    if not isinstance(name, str) or not hasattr(module, name):
        raise ConfigError(f"[Fail-Fast] '{name}' ({where}) is not a constant of {module.__name__}")
    return getattr(module, name)


def cv_flags(module, names, where):
    """Return the OR of the OpenCV flags called names."""
    flags = 0
    for name in names:
        flags |= cv_constant(module, name, where)
    return flags
