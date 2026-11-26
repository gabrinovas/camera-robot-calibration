# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
intrinsic_report: the intrinsic calibration of a camera from a dataset of pictures.

    intrinsic_report <dataset> [--write]

Nothing is written unless --write is given; then the result is written in the dataset folder as
the calibration in use and as a dated copy.
"""

import argparse
import sys

from camera_robot_calibration import intrinsics_io
from camera_robot_calibration.cli.report_format import intrinsic_lines
from camera_robot_calibration.config_loader import ConfigError
from camera_robot_calibration.intrinsic_dataset import compute


def arguments(argv):
    """Return the parsed command line."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('dataset', help='folder of the dataset (with its capture.yaml)')
    parser.add_argument('--write', action='store_true', help='write the result')
    return parser.parse_args(argv)


def main(argv=None):
    """Run the tool; return its exit code."""
    args = arguments(argv)
    try:
        result = compute(args.dataset, print)
        print('\n'.join(intrinsic_lines(result)))
        if args.write:
            (in_use, dated), kept = intrinsics_io.write(args.dataset, result, True)
            print(f'Written: {in_use} (dated copy {dated})')
            if kept:
                print(f'The calibration replaced is kept as {kept}')
    except (ConfigError, FileNotFoundError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
