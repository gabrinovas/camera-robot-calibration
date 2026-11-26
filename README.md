# camera-robot-calibration

Intrinsic and camera-robot (hand-eye) calibration that does not depend on the robot or the camera.

The package is pure Python (numpy, OpenCV, SciPy, PyYAML, Pillow). It never imports ROS, a robot driver or a camera
driver; a test enforces it. It is laid out as a ROS 2 `ament_python` package so that `colcon` builds it next to the
programs that use it, and it also works as a plain Python package.

What the calling program supplies:
- the pictures,
- the robot poses (`base_T_tool`, optionally with the joint positions),
- and a manifest that says the camera unit, the board, the frames and whether the camera is on the tool.

What the package does with them:
- detects the board,
- checks the data,
- computes the calibration,
- says how reliable it is,
- and writes the result.

## Contents
- [Install](#install)
- [Boards](#boards)
- [Documents](#documents)
- [Tools](#tools)
- [Capture protocol](#capture-protocol)
- [Python API](#python-api)
- [Configuration](#configuration)
- [Development](#development)

## Install

With colcon, in a ROS 2 workspace:

```bash
colcon build --symlink-install --packages-select camera_robot_calibration
ros2 run camera_robot_calibration hand_eye_report --help
```

Without ROS:

```bash
pip install .
python3 -m camera_robot_calibration.cli.hand_eye_report --help
```

The supported OpenCV is 4.5 or 4.6, which have the old `cv2.aruco` API. Every call to `cv2.aruco` lives in
`targets/aruco_api.py`, so supporting OpenCV 4.7 or later means changing only that module.

## Boards

A board is a mapping with a `type` and the fields of that type. The lengths are in meters, **measured on the print**.
A print made with "fit to page" is smaller than stated: a board printed at 93.6 % gives a camera about 40 mm away
from where it is. Measure 9 squares with a caliper (they should span 9 x the square length) before you trust a print.
The tool `make_board` prints at exact scale, with a 100 mm ruler to check the print.

| Type | Fields | Unique orientation |
|---|---|---|
| `charuco` | `columns`, `rows`, `square_length_m`, `marker_length_m`, `dictionary` | Always |
| `aruco_grid` (OpenCV GridBoard, AprilTag dictionaries included) | `markers_x`, `markers_y`, `marker_length_m`, `marker_separation_m`, `dictionary`, `first_marker` | Always |
| `chessboard` | `inner_columns`, `inner_rows`, `square_length_m` | Only when `inner_columns + inner_rows` is odd |
| `circles` | `pattern` (`symmetric` or `asymmetric`), `columns`, `rows`, `spacing_m` | Only asymmetric with an odd number of rows |

- **Orientation.** A camera-robot calibration refuses a board whose orientation cannot be told apart: seen turned
  half a turn, its pose would be wrong by 180 degrees. An intrinsic calibration only warns about it.
- **Kalibr AprilGrid.** It is not supported.
- **Board pose.** IPPE gives the candidates (`solvePnPGeneric`), each one is refined with `solvePnPRefineLM` in
  float64, and the candidate with the lowest reprojection RMS is kept.
- **ChArUco corners.** They are interpolated with the camera matrix and the distortion, after
  `refineDetectedMarkers`.

## Documents
- [Datasets and results](docs/datasets_and_results.md): the dataset folder, the manifest, the robot poses, the result
  files and their history.
- [How the calibrations are computed](docs/method.md): conventions, checks of the data, closed forms, reprojection
  refinement, reliability, and the intrinsic solver.
- [Audit of 2026-11](docs/audit_2026-11.md): what was wrong with the calibration this package replaces, and the
  numbers of the recalculation.

## Tools

| Tool | What it does |
|---|---|
| `hand_eye_report <dataset> --intrinsics <file> [--no-view-filters] [--json] [--write]` | Computes the camera-robot calibration of a dataset and prints it. With `--write` it saves it: pairs, drawn pictures, and the result in use and dated, keeping the one replaced. |
| `intrinsic_report <dataset> [--write]` | Computes the intrinsic calibration of a dataset of pictures. With `--write` it becomes the calibration in use, written with a dated copy. |
| `make_board <boards file> <name> --dpi <dpi> --output <png or pdf>` | Draws a board at exact scale, with a 100 mm ruler and a label. |

Nothing is written without `--write`.

## Capture protocol

- **Board.** It is rigid and flat, measured, and screwed or glued to a plate. A board that bends makes the rotation
  check fail.
- **Tilt.** Between 20 and 45 degrees; never from the front.
- **Rotations.** Turns of 30 degrees or more about three different axes between views.
- **Robot.** It is still at every picture.
- **Where.** Views near the zone where the calibration will be used, at the working distance.
- **How many.** 15 to 25 camera-robot views.
- **Intrinsics.** The board reaches every part of the picture, corners included.

## Python API

```python
from camera_robot_calibration import hand_eye_dataset, intrinsic_dataset, intrinsics_io, results_io, views_io

manifest, target, intrinsics, views, refused, report = hand_eye_dataset.compute(dataset, intrinsics_file,
                                                                                True, print)
content = results_io.result_of(report, manifest, intrinsics, target, refused)
views_io.save(dataset, report, views, refused, target, intrinsics, content)   # what --write does

result = intrinsic_dataset.compute(intrinsic_dataset_folder, print)
intrinsics_io.write(intrinsic_dataset_folder, result, True)                     # in use and dated
```

Other entry points:
- `targets.make_target` and `targets.detect`;
- `detection.board_pose` (the board pose in one picture, with the limits);
- `dataset` (manifests, pictures, deleting a view);
- `archive`;
- `poses_io`.

## Configuration

Every value comes from the YAML files in `camera_robot_calibration/config/`:

| File | What it sets |
|---|---|
| `detection.yaml` | Point and marker minimums, reprojection and tilt limits, PnP settings |
| `targets.yaml` | Board types and their fields, detector settings |
| `intrinsic.yaml` | Flags, view filter, standard deviation warnings, coverage |
| `hand_eye.yaml` | Checks, solvers, refinement, uncertainty |
| `layout.yaml` | Names of the dataset folders and files, date formats |
| `drawing.yaml` | How detections and printable boards are drawn |
| `devtools.yaml` | Settings of the repository checks |

A missing key fails with a `[Fail-Fast]` message that names it; nothing has a silent default.

## Development

```bash
python3 -m pytest -p no:cacheprovider test
```

The tests:
- calibrate synthetic cameras and robots of known answers;
- check the orientation of every board type;
- run the flake8, pep257 and copyright checks of ROS 2;
- run the scans of `camera_robot_calibration/devtools`: no numeric literal or hidden default outside the justified
  allow-list, no emojis, and no ROS, robot or camera-driver imports.

No source file is longer than 200 lines.

## License

MIT, see [LICENSE](LICENSE).
