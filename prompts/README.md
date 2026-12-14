# Big-Boi-Laser Prompts Bundle (v2 — HP Z820 + BWT BLE + MIRACO Dual-USB Aligned)

This directory contains the revised prompt suite for building and testing the **Big-Boi-Laser** robotics runtime (`UR12e` + `Revopoint MIRACO` + `BWT/FWH30-D10C BLE Cleaning Head` / optional `2D Galvo` @ `100 cm` optical standoff), aligned with:
1. **Existing `Moogert/big-boi-laser` Repository:** Preserves the fail-closed safety state machine, `OutputState::UNKNOWN` uncertainty rules, priority stop preemption, append-only traffic audit logs, and 14-byte chunked ASCII BLE GATT protocol (`0000fff0` / `0000fff6`: `RBWT`, `REN`, `WCPR`/`RCPR`, `WCMF`/`RCMF`, `WCDC`/`RCDC`, `RNWAVE 0..8`, `WEN Y`/`WEN N`).
2. **Host Hardware (`HP Z820 Workstation`):** Tuned for dual-socket `Intel Xeon E5-2670 v1` (Sandy Bridge-EP, 16C/32T, `AVX` only — **no `AVX2`/`FMA`**), `120 GB DDR3 ECC RAM`, NUMA-pinned 500 Hz `SCHED_FIFO` RTDE over dedicated Intel `e1000e` Gigabit NICs (`82579LM` + `82574L`), TI `104c:8241` USB 3.0 xHCI, hybrid Legacy-BIOS + UEFI bootable USB, and first-class OpenMP CPU execution (since legacy `Quadro 4000` Fermi GPUs do not support CUDA 12 / Linux 6.12+, while keeping `cuda_backend.cu` ready for drop-in RTX GPUs).
3. **Verified MIRACO Dual-Mode USB Hardware IDs:**
   - **Data Transfer / ADB Mode (`2207:0006`):** Rockchip WinUSB/ADB (`Class FF/42/01`) for pulling on-device SLAM-fused `.ply` scans captured at `35–60 cm` standoff.
   - **PC Mode (`2207:0005`):** Standard USB Composite UVC (`Class 0e`) exposing `DepthCam` (`MI_00`) and `RGBCam` (`MI_02`).
4. **UR12e `1300 mm` Reach + `100 cm` Standoff Kinematics:** Standardizes a `0.55 m` robot base pedestal (`z_table = -0.55 m` in UR12e Base Frame) and unified `{scanner.ply, ground_truth_base.ply, capture_pose.json}` sidecars across all Python and C++20 synthetic generators so `100 cm` normal-offset trajectories sit cleanly within `0.75–1.05 m` radial reach instead of violating the `1.30 m` workspace sphere.

## Prompt Files

- `00_MASTER_BUILD_PROMPT.md` — Main architectural build prompt for `robotics-rt/` inside `Moogert/big-boi-laser` (C++20 + OpenMP AVX CPU primary / CUDA optional + BlueZ BWT safety bridge + UR12e 500 Hz RTDE + MIRACO USB + hybrid BIOS/UEFI & VMware `.vmdk` image builder).
- `01_TESTDATA_BRACKET_PLY.md` — Python generator prompt (`gen_bracket_ply.py`) for a multi-face industrial L-bracket on the `z = -0.55 m` worktable with through-holes and a simulated oxidation patch.
- `02_TESTDATA_CURVED_PANEL_PLY.md` — Python generator prompt (`gen_curved_panel_ply.py`) for a doubly-curved panel testing both continuous `BwtCleaningSweepMode` raster passes and `250 mm × 250 mm` `GalvoTileMode` normal SLERP.
- `03_TESTDATA_COLLISION_TRAP_PLY.md` — Python generator prompt (`gen_collision_trap_ply.py`) for a deep recessed housing with `350 mm` walls, `60°` gusset IK/collision traps, and raycast MIRACO occlusion shadows.
- `04_TESTDATA_CALIBRATION_DATASET.md` — Python generator prompt (`gen_calibration_dataset.py`) for an 8-pose Eye-in-Hand ($T_{\text{flange}}^{\text{scanner}}$) + `100 cm` laser datum ($T_{\text{flange}}^{\text{laser}}$) calibration benchmark.
- `05_TESTDATA_CPP_GENERATOR.md` — Zero-dependency C++20 synthetic benchmark suite generator prompt (`robotics-rt/tools/gen_test_clouds.cpp`) emitting matching scanner-frame `.ply`, ground-truth base `.ply`, and `capture_pose.json` artifacts for offline `ctest` and VMware/URSim runs.
