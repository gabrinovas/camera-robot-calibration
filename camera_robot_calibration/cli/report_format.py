# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Text reports of the command-line tools: what a calibration gave and how far to trust it."""


PASSED, NOT_PASSED = 'OK', 'WARNING'
STATE_WIDTH = len(NOT_PASSED)


def _pose(content):
    translation, euler = content['translation'], content['rotation_euler_deg']
    return (f"x {translation['x']:.4f}  y {translation['y']:.4f}  z {translation['z']:.4f} m;  "
            f"roll {euler['roll']:.2f}  pitch {euler['pitch']:.2f}  yaw {euler['yaw']:.2f} deg")


def _optional(value, text):
    return 'not available' if value is None else text.format(**value)


def check_lines(quality):
    """Return one line per check of a quality section (results saved before checks have none)."""
    if 'checks' not in quality:
        return []
    return ['Checks:'] + [f"  {PASSED if item['passed'] else NOT_PASSED:<{STATE_WIDTH}} "
                          f"{item['name']}: {item['value']} ({item['limit']})"
                          for item in quality['checks']]


def hand_eye_lines(content, previous):
    """Return the lines of a camera-robot report; previous: (m, deg) to the saved one or None."""
    quality, views = content['quality'], content['views']
    scale = ', '.join(f'{source} {value:.4f}' for source, value in quality['board_scale'].items()
                      if value is not None)
    lines = [f"Camera in {content['parent_frame']}: {_pose(content)}",
             f"Status: {quality['status']}",
             *[f'  warning: {item}' for item in quality['warnings']],
             f"Views: {len(views['used'])} used, {len(views['excluded'])} excluded, "
             f"{len(views['refused'])} refused",
             f"Reprojection RMS: {quality['reprojection_rms_px']:.3f} px",
             f"Board pose spread: {quality['board_spread_mm']:.2f} mm / "
             f"{quality['board_spread_deg']:.3f} deg",
             'Rotation invariant: ' + _optional(quality['rotation_invariant_deg'],
                                                'mean {mean_deg:.3f}, max {max_deg:.3f} deg'),
             f'Board scale (printed / stated): {scale}',
             f"Sigma of the camera: {quality['sigma_position_mm']:.2f} mm / "
             f"{quality['sigma_rotation_deg']:.3f} deg",
             'Error on the work plane: ' + _optional(quality['work_plane_error_mm'],
                                                     'mean {mean:.2f}, max {max:.2f} mm'),
             'Leave one out: ' + _optional(quality['leave_one_out_rms_px'],
                                           'mean {mean:.3f}, max {max:.3f} px')]
    lines += check_lines(quality)
    for method, solution in content['solutions']['closed_forms'].items():
        lines.append(f"  {method}: {solution['difference_mm']:.2f} mm / "
                     f"{solution['difference_deg']:.3f} deg from the result")
    for name, why in {**views['excluded'], **views['refused']}.items():
        lines.append(f'  {name}: {why}')
    if previous is not None:
        lines.append(f'Saved result: {previous[0] * 1000.0:.2f} mm / {previous[1]:.3f} deg away')
    return lines


def intrinsic_lines(result):
    """Return the lines of an intrinsic report (factory values have no quality)."""
    matrix, quality = result['camera_matrix'], result['quality']
    lines = [f"Source: {result['source']}",
             f"fx {matrix[0][0]:.2f}  fy {matrix[1][1]:.2f}  cx {matrix[0][2]:.2f}  "
             f"cy {matrix[1][2]:.2f} px",
             f"Distortion: {[round(value, 5) for value in result['distortion_coefficients']]}"]
    if quality is None:
        return lines
    lines += [f"Status: {quality['status']}",
              *[f'  warning: {item}' for item in quality['warnings']],
              f"Reprojection RMS: {quality['rms_px']:.3f} px with {quality['pictures_used']} "
              f'pictures; coverage {quality["coverage"]:.0%}',
              'Std: ' + ', '.join(f'{name} {value:.2f}' for name, value in
                                  quality['std_px'].items()) + ' px']
    lines += check_lines(quality)
    lines += [f'  {name}: {why}' for name, why in quality['refused'].items()]
    return lines
