# Big-Boi-Laser (`LaserBot`) Master Prompt Suite — v3

Updated prompt bundle incorporating all mechanical, optical, perception, and acceleration decisions settled in our design workshop:
1. **Unified `0.800 m` (`F800mm`) Optical Standoff** across `cell_config.json`, `bigboi_workcell.urdf.xacro`, `gen_test_clouds.cpp`, and kinematics checks.
2. **Multi-Sided 3D Surfel Patch Segmentation & PCA Tangent Rastering** (upgraded from 2.5D XY grid to handle vertical walls, 45° bevels, and multi-sided housings).
3. **Field Noisy-Depth RGB Fallback** (`PromptDA` / edge-aware Sparse-Z+RGB completion + Known-FK 2-pose RGB stereo when solar IR washout drops valid `Z16` below 5%).
4. **Configurable EoAT Mounting Modes & Hardware Interlocks:**
   - Supports both **Co-Pointing (`12°` toe-in)** and **`90°` Side-Turret** MIRACO mounts (`turret_90_mode`) with swept-trajectory `J5`/`J6` collision checking.
   - Enforces the **spring-return upward-hinged matte-black blast visor** (`DI_SHUTTER_CLOSED` in series with RelFar `CN6 Pin 3/4`), **cross-jet air knife**, **slotted downdraft/side-draft table extraction**, and **`150–300 ms` post-zap plume purge delay**.
5. **Headless CAD & GPU Acceleration Tooling:**
   - **`sculta` (`sculta-mcp`)** & **Autodesk Fusion Desktop MCP (`127.0.0.1:27182/mcp`)** for generating parametric EoAT brackets, MIRACO proxy models (`200 × 50 × 110 mm` envelope, `1/4"-20` mount, `45 mm` USB-C clearance), McMaster metric hardware assemblies, and binary `.stl` collision hulls.
   - **Optional `Zagitta/gpu-unlock`** in `usb_boot/initramfs` for consumer GeForce RTX 20/30/40 cards running FP16/BF16 vision inference (`PromptDA` / `SAM 2`).

## Files Included
- `00_MASTER_BUILD_PROMPT_V3.md` — Complete end-to-end build prompt for `robotics-rt/` and `usb_boot/`.
- `01_UPGRADE_MULTISIDED_3D_AND_RGB_FALLBACK.md` — Focused upgrade prompt for Antigravity to upgrade existing `Moogert/laserbot` code to 3D surfel patches, `0.800 m` unified standoff, `90°` turret sweep checks, and two-tier RGB fallback.
- `02_CAD_SCULTA_AND_FUSION_EOAT_PROMPT.md` — Prompt for `sculta-mcp` / Fusion MCP to generate the MIRACO parametric proxy CAD, ribbed 6061-T6 EoAT bracket, upward-hinged blast visor, and URDF `.stl` collision meshes.
- `03_TESTDATA_SUITE_PROMPT.md` — Unified Python + C++20 (`tools/gen_test_clouds.cpp`) synthetic `.ply` test-data generator prompt including multi-sided 3D housings and solar-washout benchmarks.
