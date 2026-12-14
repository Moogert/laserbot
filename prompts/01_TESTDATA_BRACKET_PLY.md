Write a standalone Python script (`gen_bracket_ply.py`) using NumPy that generates binary little-endian `.ply` point clouds (`float32 x, y, z, nx, ny, nz` + `uint8 r, g, b`) simulating a Revopoint MIRACO scan of an industrial stepped L-bracket in our **pedestal-mounted UR12e cell**:

1. **Pedestal Cell Coordinate System (Critical for 100 cm Standoff Reach):**
   - The UR12e base sits at `(0, 0, 0)` on a `0.55 m` pedestal, placing the flat **Worktable Plane** (`1.2 m × 1.2 m`, neutral gray `RGB: 120, 125, 130`) at **`z = -0.55 m`** in UR12e Base Frame so `1.000 m` normal-offset laser poses remain comfortably inside the UR12e's `1.30 m` reach sphere (`~0.80–0.95 m` radial distance).
2. **Target Part Geometry:**
   - A `400 mm × 300 mm × 150 mm` stepped steel bracket resting on the `z = -0.55 m` table, centered at `(0.60, 0.00, -0.55)` in UR12e Base Frame:
     - Horizontal top deck at `z = -0.40 m`
     - `45°` chamfered bevel facing back toward the robot (`normal = (-0.7071, 0.0, 0.7071)`), connecting the top deck to a lower step/front wall
     - Two circular **through-holes (`25 mm` radius)** on the top deck (where points fall through onto the `z = -0.55 m` table below) so the segmentation and toolpath planner must avoid firing through the voids.
3. **Defect Mask (`Auto-Guess` Ground Truth):**
   - Color a `120 mm × 80 mm` contiguous patch spanning the top deck and `45°` bevel in reddish-brown oxidation (`RGB: 165, 65, 40`), keeping clean steel surfaces metallic gray (`RGB: 180, 185, 190`).
4. **MIRACO Realism & Unified Sidecar Outputs (`test_data/01_bracket/`):**
   - Sample surfaces at `0.75 mm` pitch (configurable via `--pitch-mm`), add realistic MIRACO Gaussian depth jitter (`sigma = 0.08 mm`) along surface normals, and simulate capture from a stationary Eye-in-Hand scan pose at `~0.50 m` scanner standoff (`flange_pose` looking at `(0.60, 0.0, -0.45)`).
   - Output three synchronized files:
     - `01_bracket_ground_truth_base.ply` (noise-free UR12e Base Frame cloud)
     - `01_bracket_scanner.ply` (noisy MIRACO local-frame cloud transformed by inverse $T_{\text{base}}^{\text{flange}} \cdot T_{\text{flange}}^{\text{scanner}}$)
     - `01_bracket_capture_pose.json` (recording $T_{\text{base}}^{\text{flange}}$, $T_{\text{flange}}^{\text{scanner}}$, $T_{\text{flange}}^{\text{laser}}$, `z_table = -0.55`, hole centers/radii, rust patch area in $\text{cm}^2$, and expected `PASS` collision/IK verdict).
