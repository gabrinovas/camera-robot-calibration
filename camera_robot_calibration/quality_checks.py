# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
A check of the quality of a calibration, as results store it and reports show it.

name, value and limit are texts for people; passed says whether the value is within the limit.
The warning of a check is the sentence a report gives when it does not pass.
"""


def check(name, value, limit, passed, warning):
    """Return (a check as the result stores it, its warning)."""
    return {'name': name, 'value': value, 'limit': limit, 'passed': bool(passed)}, warning


def failed(found):
    """Return the warnings of the checks of [(check, warning)] that did not pass, in order."""
    return [warning for item, warning in found if not item['passed']]


def stored(found):
    """Return the checks of [(check, warning)] as the result stores them."""
    return [item for item, _ in found]
