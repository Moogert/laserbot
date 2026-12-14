Write a standalone Python script (`gen_collision_trap_ply.py`) using NumPy to generate binary little-endian `.ply` point clouds (`float32 x, y, z, nx, ny, nz` + `uint8 r, g, b`) designed to stress-test **collision rejection, occlusion-boundary safety, and UR12e IK reach limits**:

1. **Geometry on the `z = -0.55 m` Pedestal Worktable:**
   - Build a heavy industrial housing (`500 mm × 500 mm`) centered at `(0.68, 0.00, -0.55)` in UR12e Base Frame:
     - Recessed pocket floor at `z = -0.50 m` (`50 mm` above the `z = -0.55 m` table)
     - Three tall `350 mm` vertical outer walls rising to `z = -0.15 m`, plus an interior `300 mm` tall central dividing rib (`z = -0.20 m`)
     - An angled interior gusset tilted **`60°` outward** (`normal` pointing away from the UR12e base toward `+X`) tucked directly beside the tall wall — deliberately forcing a naive `1.000 m` normal-offset pose either **beyond the UR12e's `1.30 m` reach sphere** (`> 1.45 m`) or **colliding the wrist/MIRACO/laser capsule into the `350 mm` wall / central rib**.
2. **Simulated MIRACO Line-of-Sight Occlusion:**
   - Raycast from a realistic wrist-mounted MIRACO viewpoint (`(0.35, -0.15, -0.05)` looking into the pocket) and cull occluded points behind the central rib and tight inner corners, leaving realistic **occlusion shadow holes** in the scan to verify that segmentation and toolpath generation never interpolate/fire blindly across un-scanned voids.
3. **Dual-Subzone Target Marking:**
   - Color two target oxidation patches (`RGB: 165, 65, 40`):
     - **Zone A (Safe Floor Patch):** Accessible from straight overhead (`1.000 m` normal offset clears walls) — optional `--safe-only` flag omits Zone B to test narrow-clearance `PASS`.
     - **Zone B (Trap Gusset Patch, enabled by default):** Forces `STATE_PATH_AND_COLLISION` to flag `COLLISION_OR_IK_FAULT` and **block `STATE_AWAITING_APPROVAL`**.
4. **Unified Sidecar Outputs (`test_data/03_collision_trap/`):**
   - Emit `03_collision_trap_ground_truth_base.ply`, `03_collision_trap_scanner.ply` (occluded + noisy MIRACO local frame), and `03_collision_trap_capture_pose.json` recording exact obstacle bounding boxes, occluded shadow regions, calibration transforms, and expected `BLOCK_APPROVAL` (`COLLISION_DETECTED` / `IK_OUT_OF_REACH`) test assertions.
