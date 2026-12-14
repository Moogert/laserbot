Write a standalone Python script (`gen_curved_panel_ply.py`) using NumPy to generate binary little-endian `.ply` point clouds (`float32 x, y, z, nx, ny, nz` + `uint8 r, g, b`) of a doubly-curved aerospace/automotive panel that exceeds a single pass/tile field:

1. **Pedestal Geometry (Reach-Safe for 100 cm Optical Standoff):**
   - Place the `1.4 m × 1.4 m` worktable plane at **`z = -0.55 m`** in UR12e Base Frame (robot base at `(0, 0, 0)`).
   - Center a `800 mm (Y) × 550 mm (X)` smooth doubly-curved dome panel at `(0.62, 0.00, -0.55)` mounted on four corner standoffs, with peak crown height `0.20 m` above the table (`z_peak = -0.35 m`, radius of curvature `~1.25 m`) so every `1.000 m` normal-offset laser pose stays within `0.85–1.12 m` of the UR12e base (`< 1.30 m` max reach).
2. **Exact Analytical Normals:**
   - Compute exact analytical outward unit normals `(nx, ny, nz)` from the partial derivatives of $z(x, y)$ at `1.0 mm` default pitch (`--pitch-mm`) so CPU/CUDA normal-estimation accuracy can be benchmarked directly against ground truth.
3. **Target Coating Swath:**
   - Paint a high-contrast oxidized/coated diagonal swath (`600 mm × 350 mm`, `RGB: 170, 70, 45` vs. surrounding panel `RGB: 185, 190, 195`) across the curved surface, requiring multi-pass continuous rastering (`MODE_BWT_SWEEP` at `100 mm` swath width) or `4–6` overlapping `250 mm × 250 mm` tiles (`MODE_GALVO_TILE`) with smooth quaternion SLERP of the `1.000 m` standoff normal.
4. **Unified Sidecar Outputs (`test_data/02_curved_panel/`):**
   - Emit `02_curved_panel_ground_truth_base.ply`, `02_curved_panel_scanner.ply` (with `0.10 mm` normal noise in MIRACO local frame from a `0.55 m` scan pose), and `02_curved_panel_capture_pose.json` containing $T_{\text{base}}^{\text{flange}}$, $T_{\text{flange}}^{\text{scanner}}$, $T_{\text{flange}}^{\text{laser}}$, exact coated surface area ($\text{cm}^2$), theoretical BWT sweep pass count (`100 mm` width, `15%` overlap), theoretical `250 mm × 250 mm` galvo tile count, and `PASS` IK/collision expectation.
