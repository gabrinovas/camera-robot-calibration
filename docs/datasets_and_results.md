# Datasets and results

The folders and files a capture leaves and a calibration writes, and what each one says. The names come from `camera_robot_calibration/config/layout.yaml`.

## Datasets

A dataset is one folder. Its names come from `config/layout.yaml`:

```
<dataset>/
  capture.yaml                 manifest: what the calibration needs to know
  pictures/image_NNN.jpg       the pictures
  robot_poses/pose_NNN.yaml    base_T_tool of each picture (same number), optionally with the joints
  board_poses/                 written when a calibration is saved: every view and the pictures with the board drawn
  calibration_results/         the result in use and its dated copies
  archive/<date>/              what a new capture or a new save replaced
```

The manifest (`capture.yaml`):

| Key | Content |
|---|---|
| `kind` | `hand_eye` or `intrinsic` |
| `camera` | `name`, `serial`, `image_width`, `image_height` |
| `board` | The full board definition |
| `created` | Date of the capture |
| `notes` | Free information, for example `reconstructed: true` |
| `frames` | `hand_eye` only: `base`, `tool`, `camera` |
| `eye_in_hand` | `hand_eye` only: whether the camera is on the tool |
| `work_plane_z_m` | `hand_eye` only: height of the work plane above the base, used to predict the error there |
| `metadata` | `hand_eye` only: copied into the result, for the programs that check it (for example the robot model and the cell) |

A robot pose says `index`, `timestamp`, `position`, `orientation` (x, y, z, w) and optionally `joints` (`names`,
`positions`). With the joints, the poses can be computed again with other kinematics of the robot.

Nothing is ever deleted silently:
- the first picture of a new capture archives the pictures, poses, board poses and manifest of the one before;
- saving a calibration archives the board poses it replaces.

## Results

`calibration_results/camera_extrinsics.yaml` holds everything known about a calibration:
- the transform (`transform_matrix` takes a point from the camera frame to `parent_frame`), its inverse,
  translation, quaternion and Euler angles;
- the frames and `eye_in_hand`;
- the metadata of the manifest, at the top level (a key that clashes with a key of the result fails);
- the board and the intrinsics used;
- the solution and the closed forms with their differences;
- the quality section: status, warnings, checks, reprojection RMS, consistency, scale, motion, sigma,
  work-plane error and leave-one-out. Each check (`checks`) says its `name`, the `value` found, its `limit`
  (both as text) and whether it `passed`; the warnings are the texts of the checks that did not pass, then the
  notes of single views. Sigma, work-plane error and leave-one-out are predictions of the fit, so they have no
  limit and are not checks. Results saved before 2026-11-27 have no `checks`;
- every view: used, excluded or refused, with the reason.

Each result is written twice: as the result in use and as a dated copy. Before the result in use is replaced, it
gets a dated copy of its own if it has none, and a dated copy is never written over.

## Intrinsic calibrations

The result (`camera_intrinsics.yaml`, in use and dated, in the folder of the camera unit) says:
- the camera matrix, the distortion and the image size;
- the reprojection error, the dates and the board;
- the quality: status, warnings and checks (the standard deviations of fx, fy, cx and cy, and the coverage of
  the picture), as in camera-robot results;
- `source`: `calibration`, or `factory` for the values a camera stores. Factory values have no board and no
  reprojection error.

The reader requires this format and fails naming what a file lacks.

