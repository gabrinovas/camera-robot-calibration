# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
hand_eye_report: a camera-robot calibration computed from a dataset.

    hand_eye_report <dataset> --intrinsics <file> [--no-view-filters] [--json] [--write]

Nothing is written unless --write is given; then the calibration is saved exactly as the app
saves it (pairs, drawn pictures, result in use and dated, the previous one kept).
"""

import argparse
import json
import sys

from camera_robot_calibration import results_io, views_io
from camera_robot_calibration.cli.report_format import hand_eye_lines
from camera_robot_calibration.config_loader import ConfigError
from camera_robot_calibration.hand_eye_checks import CalibrationError
from camera_robot_calibration.hand_eye_dataset import compute, previous_difference


def arguments(argv):
    """Return the parsed command line."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('dataset', help='folder of the dataset (with its capture.yaml)')
    parser.add_argument('--intrinsics', required=True, help='intrinsic calibration file to use')
    parser.add_argument('--no-view-filters', action='store_true',
                        help='keep the views the reprojection and tilt limits would refuse')
    parser.add_argument('--json', action='store_true', help='print the result as JSON')
    parser.add_argument('--write', action='store_true', help='save the calibration')
    return parser.parse_args(argv)


def main(argv=None):
    """Run the tool; return its exit code."""
    args = arguments(argv)
    say = (lambda text: print(text, file=sys.stderr)) if args.json else print
    try:
        manifest, target, intrinsics, views, refused, report = compute(
            args.dataset, args.intrinsics, not args.no_view_filters, say)
        content = results_io.result_of(report, manifest, intrinsics, target, refused)
        previous = previous_difference(args.dataset, report['camera_pose'])
        if args.json:
            print(json.dumps(content, indent=2))
        else:
            print('\n'.join(hand_eye_lines(content, previous)))
        if args.write:
            saved = views_io.save(args.dataset, report, views, refused, target, intrinsics,
                                  content)
            say(f"Written: {saved['result'][0]} (dated copy {saved['result'][1]})")
            if saved['previous_result']:
                say(f"The result replaced is kept as {saved['previous_result']}")
    except (CalibrationError, ConfigError, FileNotFoundError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
