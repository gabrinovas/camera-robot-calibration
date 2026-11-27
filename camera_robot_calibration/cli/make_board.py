# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
make_board: a board of a boards file drawn to exact scale, as PNG or PDF.

    make_board <boards file> <name> --dpi <dots per inch> --output <file.png | file.pdf>

The boards file has a 'boards' mapping of names to definitions, or to entries that keep the
definition under 'definition' (as a board catalogue does). Below the board come a 100 mm
ruler and its definition: print at 100 % (no "fit to page") and check the ruler with a caliper.
"""

import argparse
import os
import sys

from camera_robot_calibration import targets
from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.structure import METERS_PER_INCH
import cv2
import numpy as np
from PIL import Image
import yaml

PDF = '.pdf'
DEFINITION = 'definition'
BLACK = 0


def arguments(argv):
    """Return the parsed command line."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('boards', help='YAML file with a boards mapping')
    parser.add_argument('name', help='name of the board in that file')
    parser.add_argument('--dpi', type=int, required=True, help='resolution of the print')
    parser.add_argument('--output', required=True, help='file to write (.png or .pdf)')
    return parser.parse_args(argv)


def definition_of(path, name):
    """Return the definition of a board of a boards file, with its name."""
    with open(path, 'r', encoding='utf-8') as stream:
        content = yaml.safe_load(stream)
    boards = content['boards'] if isinstance(content, dict) and 'boards' in content else None
    if not isinstance(boards, dict) or name not in boards:
        raise ConfigError(f"[Fail-Fast] '{path}' has no board called '{name}'")
    entry = boards[name]
    # a catalogue entry may keep the definition under 'definition', beside what it says of it
    return dict(entry[DEFINITION] if DEFINITION in entry else entry, name=name)


def ruler_and_label(width_px, pixels_per_meter, text):
    """Return the white band with a ruler of ticks and a line of text, to go under the board."""
    settings = setting('drawing', 'board_image')
    ruler, label = settings['ruler'], settings['label']

    def px(meters):
        return max(1, round(meters * pixels_per_meter))

    height = px(ruler['gap_m'] + ruler['tick_length_m'] + label['gap_m'] + label['height_m'] +
                ruler['gap_m'])
    band = np.full((height, width_px), np.iinfo(np.uint8).max, dtype=np.uint8)
    left, base = px(settings['margin_m']), px(ruler['gap_m'] + ruler['tick_length_m'])
    cv2.line(band, (left, base), (left + px(ruler['length_m']), base), BLACK, px(ruler['line_m']))
    for tick in range(round(ruler['length_m'] / ruler['tick_m']) + 1):
        x = left + px(tick * ruler['tick_m'])
        cv2.line(band, (x, base), (x, base - px(ruler['tick_length_m'])), BLACK,
                 px(ruler['line_m']))
    scale = cv2.getFontScaleFromHeight(cv2.FONT_HERSHEY_SIMPLEX, px(label['height_m']),
                                       px(ruler['line_m']))
    cv2.putText(band, text, (left, base + px(label['gap_m'] + label['height_m'])),
                cv2.FONT_HERSHEY_SIMPLEX, scale, BLACK, px(ruler['line_m']), cv2.LINE_AA)
    return band


def main(argv=None):
    """Run the tool; return its exit code."""
    args = arguments(argv)
    try:
        definition = definition_of(args.boards, args.name)
        target = targets.make_target(definition)
        pixels_per_meter = args.dpi / METERS_PER_INCH
        margin = round(setting('drawing', 'board_image', 'margin_m') * pixels_per_meter)
        board = targets.draw(target, pixels_per_meter, margin).image
        text = ' '.join(f'{key}={value}' for key, value in definition.items())
        page = np.vstack([board, ruler_and_label(board.shape[1], pixels_per_meter, text)])
        image = Image.fromarray(page)
        if os.path.splitext(args.output)[1].lower() == PDF:
            image.save(args.output, 'PDF', resolution=float(args.dpi))
        else:
            image.save(args.output, dpi=(args.dpi, args.dpi))
        print(f'Written {args.output}: {page.shape[1]} x {page.shape[0]} pixels at {args.dpi} '
              f'dpi; check the ruler (100 mm) after printing at 100 %')
    except (ConfigError, FileNotFoundError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
