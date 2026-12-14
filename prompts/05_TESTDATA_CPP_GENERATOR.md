Write a self-contained C++20 utility (`robotics-rt/tools/gen_test_clouds.cpp`) with **zero external dependencies** (portable standard library only; compatible with `-march=sandybridge` / no AVX2 required) that generates deterministic binary little-endian `.ply` datasets directly into `test_data/` for offline `ctest` and VMware/URSim validation:

1. **Binary `.ply` & JSON Sidecar Writer:**
   - Write standard binary little-endian `.ply` files with `float x, y, z, nx, ny, nz` and `uint8_t r, g, b` (in meters).
   - For every generated scene, emit **all three standardized files** matching the Python test suite schema:
     - `<scene>_scanner.ply` (MIRACO local-frame scan from a `~0.50 m` Eye-in-Hand capture pose with deterministic PRNG normal jitter)
     - `<scene>_ground_truth_base.ply` (clean UR12e Base Frame cloud with **`z_table = -0.55 m`** pedestal geometry so `1.000 m` laser standoff poses stay inside the UR12e `1.30 m` workspace)
     - `<scene>_capture_pose.json` (UR12e RTDE pose `[x, y, z, rx, ry, rz]`, 4×4 $T_{\text{base}}^{\text{flange}}$, $T_{\text{flange}}^{\text{scanner}}$, $T_{\text{flange}}^{\text{laser}}$, `z_table = -0.55`, target patch metadata, and expected IK/collision verdict).
2. **CLI Benchmark Scenes (`--all`, `--flat`, `--bracket`, `--curved`, `--obstacle`, `--calib`, `--out-dir <path>`, `--seed <u64>`):**
   - `01_flat_coupon`: `300 mm × 200 mm` plate on `z = -0.55 m` table centered at `(0.58, 0.0, -0.54)` with a `100 mm × 80 mm` central oxidation patch (`RGB: 165, 65, 40`) — fast sanity check for single-pass `MODE_BWT_SWEEP` and single-tile `MODE_GALVO_TILE`.
   - `02_stepped_bracket`: `400 mm × 300 mm × 150 mm` stepped bracket (`z = -0.40 m` top deck) with a `45°` inward bevel and two `25 mm`-radius through-holes — tests multi-plane segmentation and void/hole avoidance.
   - `03_curved_hull`: `800 mm × 550 mm` doubly-curved dome (`z_peak = -0.35 m`) with analytical partial-derivative normals and a diagonal target swath — tests multi-pass sweep / multi-tile decomposition and `1.000 m` normal SLERP.
   - `04_deep_pocket`: Recessed pocket (`z = -0.50 m`) surrounded by `350 mm` walls (`z = -0.15 m`), raycast occlusion shadow gaps, and a `60°` outward gusset trap — verifies that `STATE_PATH_AND_COLLISION` rejects unreachable/colliding trajectories and never bridges across missing scan shadows.
   - `05_calib_8pose`: 8-viewpoint fiducial plate dataset (`scan_00.ply`..`scan_07.ply` + `pose_00.json`..`pose_07.json` + `ground_truth_calib.json`) — verifies the C++ Eye-in-Hand calibration solver end-to-end without Python installed.
