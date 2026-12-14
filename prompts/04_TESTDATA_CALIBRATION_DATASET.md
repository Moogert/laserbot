Write a standalone Python script (`gen_calibration_dataset.py`) using NumPy that simulates an 8-pose Eye-in-Hand ($T_{\text{flange}}^{\text{scanner}}$) and `1.000 m` Laser Datum ($T_{\text{flange}}^{\text{laser}}$) calibration dataset for a UR12e + wrist-mounted MIRACO cell:

1. **Calibration Artifact on `z = -0.55 m` Pedestal Worktable:**
   - Place a precision `320 mm × 260 mm` reference plate centered at `(0.60, 0.00, -0.55)` in UR12e Base Frame featuring:
     - A flat machined datum plane (`z = -0.53 m`)
     - **4 asymmetric raised conical/hemispherical 3D fiducial bosses** at non-collinear heights (`25 mm`, `35 mm`, `45 mm`, `55 mm`) and asymmetric XY offsets (uniquely resolving 6-DOF pose with zero $180^\circ$ symmetry ambiguity)
     - High-contrast matte fiducial rings (`RGB: 240, 240, 240` on `RGB: 45, 45, 50`) for combined geometric + photometric centroid extraction, plus 3 laser alignment witness targets for `1.000 m` focal spot verification.
2. **8-Pose Multi-Viewpoint Capture (`~0.45–0.65 m` MIRACO Scan Standoff):**
   - Generate 8 kinematically valid UR12e flange poses $T_{\text{base}}^{\text{flange}}$ (`x, y, z` + axis-angle `rx, ry, rz` matching Universal Robots RTDE pose convention, plus 4×4 homogeneous matrix) spanning $\pm 25^\circ$ roll, pitch, and yaw around the target so the $AX = XB$ / point-to-plane bundle adjustment problem is well-conditioned across all 3 rotational axes.
3. **Ground-Truth Transforms & Output (`test_data/04_calibration/`):**
   - Transform the artifact into MIRACO's local frame at each pose using a realistic ground-truth $T_{\text{flange}}^{\text{scanner}}$ (e.g., `[+0.065, -0.085, +0.042] m` offset + tilted mount) and add realistic MIRACO depth jitter (`sigma = 0.06 mm`).
   - Also simulate 3 laser witness observations from `1.000 m` standoff poses using ground-truth $T_{\text{flange}}^{\text{laser}}$.
   - Export `pose_00.json`..`pose_07.json`, `scan_00.ply`..`scan_07.ply` (binary little-endian `.ply`), `laser_witness_observations.json`, and `ground_truth_calib.json` so automated `ctest` checks can assert recovery of $T_{\text{flange}}^{\text{scanner}}$ and $T_{\text{flange}}^{\text{laser}}$ within `< 0.20 mm` translation and `< 0.05°` rotation error.
