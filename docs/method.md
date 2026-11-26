# How the calibrations are computed

## Camera-robot calibration

The conventions:
- **Eye to hand.** The camera is fixed and the board is on the tool: `B_i = X^-1 A_i Y`, with `X = base_T_camera`
  and `Y = tool_T_board`.
- **Eye in hand.** The camera is on the tool and the board is fixed: `B_i = X^-1 A_i^-1 Y`, with
  `X = tool_T_camera` and `Y = base_T_board`.

The steps of `hand_eye_pipeline.run`:
1. **Views.** Every picture is detected. The views with too few points, a reprojection RMS above the limit, or a
   board seen almost from the front (less than 15 degrees between the board normal and the ray to its centre) are
   refused, and the reason is said. `--no-view-filters` keeps them.
2. **Checks of the data.** These use only relative motions, so they do not depend on the answer:
   - the rotation angle of the robot motion against the one of the board motion (a bad view or a bent board);
   - the board scale, from pure translations and from screw pitches (a print of the wrong size shows up here);
   - the diversity of the rotation axes;
   - the consistency of the board pose.
3. **Closed forms.** PARK is the starting point and HORAUD the contrast (OpenCV `calibrateHandEye`). Views that are
   outliers by the rotation invariant are excluded.
4. **Reprojection refinement.** `X` and `Y` are fitted to the pixels with a robust loss (`soft_l1`). The board scale
   is estimated too, but only as a diagnostic. This is the only result written: it is the maximum-likelihood
   estimate, while the closed forms work on board poses already estimated.
5. **Reliability:**
   - the covariance from the Jacobian, as the sigma of the camera position and rotation;
   - the error predicted on a grid of the work plane;
   - leave-one-out (each view predicted from a calibration without it);
   - the disagreement with the closed forms.

`config/hand_eye.yaml` sets every threshold. With `on_check_failure: warn` a failed check is a warning, and with
`fail` it stops the calibration. An invalid transform always stops it.

## Intrinsic calibration

`intrinsic_solver.solve` runs two passes:
1. it calibrates with `calibrateCameraExtended`;
2. it detects the marker boards again with the camera matrix found, drops the views whose RMS is above
   `max_view_rms_px` (once), and calibrates again.

The flags come from `config/intrinsic.yaml`; the default is `CALIB_FIX_K3`. The quality section gives the standard
deviation of fx, fy, cx and cy, and the coverage of the picture on a 6 x 4 grid.
