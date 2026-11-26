# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Sizes of the geometry the core works with: dimensions, never tuning values."""

XYZ = 3  # a point, a translation or a rotation vector in space
HOMOGENEOUS = 4  # a homogeneous transform is 4 x 4
PIXEL = 2  # a point in a picture: u, v
QUATERNION = 4  # x, y, z, w
POSE = 6  # a pose as rotation vector + translation
MARKER_CORNERS = 4  # corners of an ArUco / AprilTag marker
COLOR_IMAGE = 3  # dimensions of a colour picture: rows, columns, channels
METERS_PER_INCH = 0.0254  # exact, by definition of the inch
