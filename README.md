# LaserBot (`Big-Boi-Laser`)

**Autonomous Eye-in-Hand 3D Surface Scanning, Multi-Contaminant Segmentation, Collision-Verified Multi-Robot Path Planning & `2000W–3000W` Dual-Axis Galvo Laser Cleaning System**

![LaserBot 3D Production HMI](docs/images/hmi_3d_multi_contaminant.png)

---

## Overview

**LaserBot** is a Split-Plane C++20 robotics perception, planning, and safety-gated execution platform built for automated industrial surface preparation using:

* **3D Vision Sensor:** **Revopoint MIRACO** structured-light RGB-D + `850 nm` NIR stereo scanner streaming **headlessly over native OS UVC** (`USB\VID_2207&PID_0005` — zero proprietary SDK or license dongle required).
* **Laser Cleaning Head:** **Shenzhen RelFar `FWH20-DC30A-V4-T`** Intelligent Double-Pendulum (`300 × 300 mm` XY galvo @ `20,000 mm/s`, `F800mm` = `0.800 m` focal standoff, `0.96 kg`, `1070 ± 20 nm`, `9` hardware waveforms `0..8`, `Handheld Laser Control System V4` mainboard).
* **Manipulator Support:** Config-driven **Multi-Robot Kinematics** supporting closed-form analytical IK for **Universal Robots (`UR12e`, `UR20`, `UR5e`)** and 6-DOF Damped Least-Squares Jacobian IK + vendor `URDF/Xacro` for **KUKA, FANUC, ABB, and Yaskawa** arms.

---

## Key Capabilities

1. **Split-Plane Efficiency & Fail-Closed Reliability:**
   * **Plane 1 (In-Process C++20 Perception & Planning):** Zero-copy point-cloud transformation, table removal, normal estimation, contaminant classification, raster toolpath generation, and parallel OpenMP IK/collision verification (`8–55 ms` on 16-core Xeon). ROS 2 (`rviz2` / `foxglove_bridge`) receives decimated visualization topics asynchronously off the critical path.
   * **Plane 2 (Deterministic Motion & Hardware Safety Interlocks):** Static, pre-approved trajectories execute over `500 Hz` RTDE (`SDU ur_rtde`) with direct 24V hardware gating (`CN6.Pin2 Start`, `CN6.Pin3/4 Safety Relay`, `CN8.Pin3/4/5 Status`) and a fail-closed laser state machine (`OutputState::UNKNOWN` on comm loss, preemptive `WEN N` stop queue purge, `1–99%` duty cap).
2. **Multi-Contaminant Targeting (`Rust` | `Grease` | `Grime`) + Threshold, Buffer & Moddable Boundary:**
   * Automatically estimates clean bare-metal baseline reflectance and classifies **Ferric Rust** (orange-red), **Hydrocarbon Grease / Oil Films** (amber-gold), and **Shop Dirt / Soot Grime** (lime-green).
   * **User-Adjustable Threshold (`45%` default, `10–85%`)** to tune sensitivity for faint oil halos vs. heavy mill scale.
   * **Hole- & Wall-Safe Buffer (`+8 mm` default, `-10` to `+25 mm`):** Coplanar morphological dilation/erosion (`dot(n_i, n_seed) >= 0.85`) expands feathering margins onto solid metal while **never** entering machined bolt holes/bores or climbing `90°` walls.
   * **3D Moddable Boundary Fence:** Auto-fits around active contaminants on load; operators can **`Shift + Left-Drag` directly on the 3D part** (or edit `X1/X2/Y1/Y2`) to crop cleaning strictly to a target zone.
3. **Smart Guess Galvo Pattern Mode (`Waveforms 0..8`):**
   * Computes 2D PCA aspect ratio, surface area, normal spread,interior hole void ratio, and dominant contaminant physics to automatically select the optimal RelFar `FWH20` galvo pattern, scan width, pass stepover, power, and pulse frequency—rendering the **true 3D galvo waveform footprint** on the part at the end of the laser cone.
4. **Multi-Sided 3D Surfel Planner & Two-Tier Field RGB Fallback (`segmentation_and_planner.hpp`, `rgb_depth_fallback.hpp`):**
   * **6-Face 3D Surfel Charts (`+Z, -Z, +X, -X, +Y, -Y`):** Unfolds horizontal decks, `45°` bevels, and perpendicular vertical walls without 2D XY projection collisions, generating orthogonal `0.800 m` standoff raster passes across multi-sided housings (`08_multisided_housing`).
   * **Two-Tier Solar-Washout / Glare RGB Fallback:** Tier 1 uses Edge-Aware Joint-Bilateral RGB-guided tangent completion (`radius <= 60 mm`, plus optional `PromptDA-Small` ONNX Runtime hook) across wide glare spots without bridging bolt holes; Tier 2 (`Known-FK 2-Pose RGB Stereo`) triangulates metric depth via `7×7` ZNCC + subpixel refinement (`120 mm` wrist baseline) when valid `Z16` drops `< 5%`, automatically capping TCP cruise speed to **`<= 60 mm/s`** over inferred surfels.
   * **Configurable EoAT Mounts (`turret_90_mode`) & Parametric `.STEP`/`.STL` CAD:** Supports both Co-Pointing (`12°` toe-in) and `90°` Side-Turret scanner mounts with swept-arc QBH wrap checks, `220 ms` post-zap fume purge delay, and parametric EoAT CAD meshes (`robotics-rt/urdf/meshes/`).
5. **Guided 8-Pose Eye-in-Hand Calibration (`CALIB` Tab):**
   * Recovers flange-to-scanner extrinsic $T_{\text{flange}}^{\text{scanner}}$ (`0.081 mm` translation / `0.020°` rotation error on 8-pose synthetic benchmark) with live 3D camera frustum convergence and 1-click persistence to `cell_config.json`.
6. **Production Trajectory Physics, Shop Recipes & `URScript` Exporter:**
   * **Viterbi DP IK Branch Continuity:** Dynamic programming across all collision-free analytical IK branches guarantees flip-free continuous passes (`zero` `180°` wrist flips on `J4`/`J6` that yank the `QBH` fiber optic umbilical).
   * **Tangent Lead-In / Lead-Out (`15–18 mm`) & `+45 mm` Air-Rapid Retracts:** Accelerates the arm to constant cruise velocity *before* gating `CN6.2` ON and shuts `CN6.2` OFF *before* decelerating, preventing pass-endpoint burn craters.
   * **Thermal Skip-Pass Ordering & Material Recipes:** Built-in presets for `structural_steel` (`>3 mm`), `auto_sheet_08mm` (stride-3 interleaved pass knitting `0 → 3 → 6 → 1...` + `35%` power cap to prevent thin sheet-metal warping), and `cast_degrease`, plus 1-click `.SCRIPT` (`URScript`) export and **`650 nm` Red-Guide Dry Run** mode (`DO[2]=True`, `DO[0]=False`).
7. **Closed-Loop `Scan → Plan → Zap → Verify` QA & Micro-Touchup:**
   * Re-evaluates residual `Rust` / `Grease` / `Grime` after each pass, computes `Clean %`, writes JSON QA audit records (`logs/qa_cycle_latest.json`), and automatically plans compact micro-touchup passes on surviving stubborn islands up to `max_passes`.
8. **Modular `MODULES` Switchboard for Component & Combo Bench Testing (`SubsystemToggles`):**
   * Switch **any** individual algorithm or layer `ON`/`OFF` live (`Sun/Dark Infill`, `Surface Buffer`, `Smart Guess Galvo`, `Viterbi DP IK`, `Lead-In/Out + Air-Rapid`, `Skip-Pass Knit`, `1D Speed Mod`, `Verify Touchup`, and `Sim-Only Collision Gate Bypass`)—or use 1-click combo presets (**`All Prod (9/9)`**, **`Bare Minimal`**, **`Vision Only`**, **`Motion Only`**).
9. **1-Button Adaptive Next-Best-View (`Auto-Scan`) & Live 3D Scan-Plan Inspector (`adaptive_scan_planner.hpp`):**
   * **Zero-Preset 3D Frontier Set-Cover:** Captures an overhead Scout frame (`+0.78 m`), extracts 3D **`CLIFF_WALL`** (orange), **`SHADOW_VOID`** (magenta), and **`FOV_CLIP_EDGE`** (electric blue) frontiers across *any* arbitrary object shape/yaw, scores an **18-pose candidate viewpoint dome** (with optional local **`Qwen2.5-VL-3B`** System-2 semantic prior on `127.0.0.1:11434`), and selects minimal collision-verified viewpoints (`1` shot on flat coupons, `3` oblique views on beveled brackets, `3–5` wall orbits on rotated L-castings/drums/housings, `5`-view mosaic + tank stops on `1.5 m` panels).
   * **Interactive Scan-Step Scrubber (`[▶ Replay]` & `[Random Part]`):** Animates the 3D `UR12e` arm with open MIRACO blast visor across `View 0..K`, displays accepted vs. IK/capsule-rejected dome nodes, and progressively builds the 3D point cloud step-by-step.
   * **Stationary `UR12e @ F800mm` Size Envelope Gate:** Dynamically enforces max single-stop flat (`680 × 950 mm`) and multi-sided 3D (`380 × 420 × 450 mm`) cleaning envelopes, automatically flagging tracked-base stops or `+X` rear-wall turntable indexing when exceeded.
10. **Fail-Closed MIRACO Blast-Shutter Interlock & Local Debug Logging:**
   * Hardware/software mutual exclusion between `DO_SCAN_SHUTTER`, `DI_SHUTTER_CLOSED` (`CN6.3/4`), and `CN8.3` (`Processing`), plus millisecond-timestamped diagnostics in `robotics-rt/logs/bigboi_debug.log` (`Log: Debug` drawer).

---

## System Architecture

```mermaid
flowchart LR
    subgraph Vision["Headless UVC 3D Vision"]
        MIR["Revopoint MIRACO\nUSB 2207:0005\nZ16 + 850nm IR + 2000x1500 RGB"] --> UVC["miraco_uvc_capture\nMetric RGB-D+IR + Telemetry"]
    end

    subgraph Plane1["Plane 1: In-Process C++20 Perception & Planning"]
        UVC --> SEG["Domain-Adaptive Segmenter\nRust / Grease / Grime\nThreshold + Hole-Safe Buffer + 3D ROI"]
        SEG --> PAT["Smart Guess Pattern Engine\nRelFar Waveforms 0..8"]
        PAT --> IK["Multi-Robot IK & Collision Gate\nUR Analytical / 6-DOF Jacobian\nCapsule + Table + Beam Occlusion"]
    end

    subgraph Plane2["Plane 2: Operator Gate & Hardwired Safety"]
        IK --> HMI["3D WebGL Production HMI\n127.0.0.1:48220 + Local Debug Log"]
        HMI -->|Explicit Human APPROVE| RT["500 Hz Robot Driver (ur_rtde)\n+ 24V RelFar CN6/CN8 Hardware Gate"]
    end
```

---

## Quick Start

### Option A — Windows (MSVC 2019 / 2022 + PowerShell)

Build all four C++20 executables, generate the synthetic benchmark parts + 8-pose calibration suite, run all `56` automated verification assertions, and launch the 3D Production HMI in a single command:

```powershell
powershell -ExecutionPolicy Bypass -File .\robotics-rt\scripts\build_and_run_windows.ps1 -StartServer
```

Open the tokenized loopback URL printed in the console (e.g. `http://127.0.0.1:48220/?token=...`).

### Option B — Ubuntu 24.04 LTS / ROS 2 Jazzy (CMake + OpenMP)

```bash
cd robotics-rt
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j$(nproc)
ctest --output-on-failure
./operator_server --port 48220 --repo-root ../..
```

To build the optional ROS 2 visualization bridge (`bigboi_viz_node` for RViz2 / Foxglove):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths robotics-rt/ros2_bigboi_viz
```

---

## Repository Structure

```text
laserbot/
├── README.md                                  # Project overview & quick-start guide
├── docs/
│   ├── ARCHITECTURE_AND_SAFETY.md             # Split-Plane architecture, RelFar CN6/CN8 wiring & safety FSM
│   ├── MIRACO_UVC_AND_VISION_MODES.md         # Headless MIRACO UVC protocol, multi-contaminant & daylight/low-light vision
│   ├── UBUNTU_ROS2_VM_SETUP.md                # Ubuntu 24.04 + ROS 2 Jazzy VMware setup, URDF & open-source stack
│   ├── images/                                # Verified 3D HMI & live MIRACO RGB-D screenshots
│   └── legacy-ble-audit/                      # BWT / handheld laser BLE protocol & safety audit notes
├── robotics-rt/
│   ├── CMakeLists.txt                         # Cross-platform C++20 + OpenMP + AVX1 build configuration
│   ├── config/
│   │   └── cell_config.json                   # Hot-swappable robot profiles (UR12e, UR20, UR5e, KUKA KR10) & FWH20 config
│   ├── include/
│   │   ├── math3d.hpp                         # SE(3) transforms, Rodrigues, UR axis-angle & binary RGBA/IR PLY I/O
│   │   ├── debug_logger.hpp                   # Thread-safe local debug logger (logs/bigboi_debug.log + JSON ring buffer)
│   │   ├── cell_config.hpp                    # Persistent multi-robot DH/capsule & RelFar FWH20 configuration loader
│   │   ├── calibration_solver.hpp             # Multi-pose Kabsch/SVD Eye-in-Hand extrinsic solver (T_flange_scanner)
│   │   ├── ur12_kinematics_collision.hpp      # Closed-form UR IK + 6-DOF Jacobian DLS IK + 90-deg turret sweep & collision gate
│   │   ├── rgb_depth_fallback.hpp             # Two-tier edge-aware RGB glare completion & Known-FK 2-pose ZNCC RGB stereo
│   │   ├── segmentation_and_planner.hpp       # 3D multi-sided surfel Rust/Grease/Grime detector, buffer & Smart Guess planner
│   │   ├── trajectory_physics_and_exporter.hpp# Viterbi IK continuity, Lead-In/Out, Skip-Pass recipes, URScript & Verify-Touchup
│   │   ├── large_object_stitcher_and_zones.hpp# Multi-pose car surfel fusion, coverage planner & mobile tank Stop-and-Clean zones
│   │   ├── adaptive_scan_planner.hpp          # 1-button Scout -> 3D frontier set-cover NBV, envelope gate & VLM advisor
│   │   ├── closed_loop_sensor_modulator.hpp   # 1 kHz pyrometer thermal cutoff/foldback + plasma-plume speed optimizer
│   │   └── bwt_safety_fsm.hpp                 # Fail-closed laser + MIRACO shutter safety FSM & preemptive stop queue
│   ├── src/remote/
│   │   └── operator_server.cpp                # Loopback-authenticated HTTP/JSON/binary point-cloud HMI backend
│   ├── webui/
│   │   └── index.html                         # Zero-dependency shaded 3D WebGL Production HMI
│   ├── urdf/
│   │   └── bigboi_workcell.urdf.xacro         # Vendor-agnostic ROS 2 / MoveIt 2 workcell macro (UR + MIRACO + RelFar FWH20)
│   ├── ros2_bigboi_viz/                       # ROS 2 Jazzy PointCloud2 & MarkerArray visualization node
│   ├── tools/
│   │   └── gen_test_clouds.cpp                # Deterministic 3D synthetic benchmark & 8-pose calibration generator
│   ├── tests/
│   │   └── synthetic_pipeline_tests.cpp       # 56-assertion modular & A/B combo C++20 verification suite
│   └── scripts/
│       ├── build_and_run_windows.ps1          # One-command Windows build, test & HMI launcher
│       └── sync_and_build_vm.ps1              # Automated rsync/SCP + remote build script for Ubuntu 24.04 ROS 2 VM
├── scanner-bench/
│   ├── miraco_uvc_capture.cpp                 # Pure Windows MediaFoundation UVC RGB-D + 850nm IR headless capture tool
│   ├── uvc_mf_probe.cpp                       # UVC stream format & resolution enumerator
│   ├── inspect_miraco_ply.py                  # PLY vertex layout & coordinate frame inspector
│   └── miraco_A23B12265D6I01M27_factory_calib.json # Extracted factory Near/Far intrinsics & Depth-to-RGB extrinsics
└── prompts/                                   # Modular specification & synthetic dataset engineering prompts (00..05)
```

---

## Smart Guess Galvo Pattern Mapping (`RelFar FWH20-DC30A-V4-T`)

| Part / Contaminant Morphology | Recommended RelFar Waveform | Width / Step | Freq / Duty | Engineering Rationale |
| :--- | :--- | :--- | :--- | :--- |
| **Wide Flat Plate** (`01_flat_coupon`) | **`4: Rect-Hatch (▦)`** | `68 / 58 mm` | `1500 Hz / 40%` | Maximizes `cm²/s` area throughput across unobstructed flat steel |
| **Bevel + Bolt Holes** (`02_stepped_bracket`) | **`3: Fill-Disc (⊘)`** | `25 / 20 mm` | `2500 Hz / 25%` | Isotropic rotating-chord disc prevents corner overburn around `50 mm` holes & `45°` bevels |
| **Curved Dome Shell** (`03_curved_panel`) | **`5: Circ-Hatch (⊕)`** | `45 / 35 mm` | `1800 Hz / 35%` | Eliminates directional stripe banding while keeping outer rays inside `F800mm` Rayleigh focus |
| **Narrow Fillet / Pocket Strip** (`04a_pocket_safe`) | **`6: Sine-Wave (〰)`** | `30 / 23 mm` | `2000 Hz / 30%` | Tight sinusoidal oscillation cleans narrow weld toes without clipping adjacent walls |
| **Isolated Small Pit** (`< 32 cm²`) | **`7: Radial-Star (✳)`** | `26 / 20 mm` | `2200 Hz / 35%` | Multi-angle star sweep clears deep localized corrosion pits |
| **Grease / Oil Film Dominant** (`06_housing`) | **`8: Spiral-Star (◎)`** | `40 / 31 mm` | `3500 Hz / 22%` | High-kHz, lower-duty spiral vaporizes hydrocarbon films evenly without flare-up or soot |

---

## Automated Verification Suite (`56 / 56` Assertions)

`synthetic_pipeline_tests` validates every subsystem before hardware motion is enabled:

* **Module A — Eye-in-Hand Calibration:** Recovers $T_{\text{flange}}^{\text{scanner}}$ across 8 noisy poses to **`0.0814 mm`** translation and **`0.0204°`** rotation error.
* **Module B & C — Segmentation, Hole Suppression & Collision Gate:** Verifies `GATE OK` on safe geometries (`01`, `02`, `03`, `04a`), strict `≥ 25 mm` through-hole void masking (`zero` laser waypoints inside machined holes), fail-closed rejection on `04b_collision_trap`, and cross-module loading of real MIRACO UVC `.ply` captures.
* **Module D — Fail-Closed Laser Safety FSM:** Verifies `14-byte` BLE chunking, 3-fragment split-frame reassembly, `1–99%` conservative duty-cycle guard, preemptive `WEN N` stop queue purge, and `OutputState::UNKNOWN` preservation on comm drop.
* **Module E — Config-Driven Multi-Robot Profiles:** Verifies live config switching across `UR20` (`1750 mm` analytical IK) and generic 6-DOF `KUKA KR10 R1420` (Damped Least-Squares Jacobian IK) at `0.800 m` standoff.
* **Module F — Smart Guess Pattern Classifier:** Asserts deterministic RelFar waveform selection across planar, beveled/drilled, doubly-curved, and narrow-strip targets.
* **Module G — Daylight & Low-Light Vision Modes:** Verifies `MIXED_SPARSE_Z_RGB` tangent completion under solar IR washout (while preserving `50 mm` hole safety) and `LOW_LIGHT_ACTIVE_IR` (`< 8 lux`) segmentation via `850 nm` oxide absorption.
* **Module H — Multi-Contaminant, Threshold, Buffer & Boundary:** Verifies simultaneous `Rust` + `Grease` + `Grime` classification, `Grease`-only `Spiral-Star` switching with `+14 mm` bore-safe buffer dilation, `55% -> 20%` oil-halo threshold sensitivity, and 3D custom boundary cropping.
* **Module I — Production Trajectory Physics & `URScript` Exporter:** Verifies `auto_sheet_08mm` stride-3 thermal skip-pass ordering & `35%` power cap, strict `CN6.2 = OFF` lockout during `AIR_RAPID` / `LEAD_IN` / `LEAD_OUT`, Viterbi DP joint-space continuity (`< 35°` max in-pass step across `45°` bevels), and `Red-Guide Dry Run` `.script` verification (`zero` `DO[0]=True` commands).
* **Module J — Closed-Loop `Verify → Touchup` QA Cycle:** Verifies multi-pass ablation, post-pass residual island detection (`~93%` after Pass 1), compact micro-touchup trajectory planning, and `≥ 99.5%` `VERIFIED_CLEAN` completion on Pass 2.
* **Module K — Large-Object Multi-Pose Car Stitching & Mobile Tank Zones:** Verifies frustum coverage planning, 3-view robot-FK metric voxel fusion across a `1.48 m` automotive door (`0.14 mm` plane overlap RMS, zero SLAM drift), and 3-stop mobile tank zone partitioning with `25 mm` seam feathering.
* **Module L — `1 kHz` Closed-Loop Thermal & Plume Control Law:** Verifies strict 3-priority control (`135°C` thin-sheet thermal cutoff -> heavy-plume feedrate dwell -> bare-metal `+35%` speed boost).
* **Module M — Modular Feature Switches & A/B Combo Isolation:** Verifies `Bare Minimal`, `Vision Only`, and `Motion Only` combo presets, individual `Sun/Dark Infill` `ON` vs. `OFF` isolation, and `Sim-Only Collision Bypass` visualization with hard live-laser lockout.
* **Module N — Multi-Sided 3D Surfels, `90°` Turret Sweep, Dresspack & `24`-Ring `AX=XB` Calib:** Verifies unified `0.800 m` standoff defaults, 3-face orthogonal planning on `08_multisided_housing` (`+Z`, `-X`, `+Y`), `90°` turret swept-arc/QBH wrap gates, Tier-1/Tier-2 RGB glare/stereo fallback, `J1/J5/J6` dresspack bend limits, and reference-free Revopoint `24`-coded-ring `AX = XB` (`0.0067 mm`) + `650 nm` focal TCP touch-off (`0.0078 mm`).
* **Module O — 1-Button Adaptive NBV `Auto-Scan` & Workcell Envelope Gate:** Verifies `1_SHOT_FLAT` (`1` view), `OBLIQUE_SHADOW_FILL` (`3` views, `0.059 mm` RMS), `3D_MULTISIDED_ORBIT` (`4` views recovering all `3` faces), `WIDE_PANEL_MOSAIC` (`5` views + `3` tank stops), arbitrary rotated L-casting & `360°` cylindrical brake drum NBV set-cover (`96–100%` frontier coverage), and stationary `UR12e @ F800mm` envelope sizing (`680×950 mm` flat, `380×420×450 mm` 3D).

---

## Detailed Documentation & Educational Decks

* **[Shop-Tech Simplified Visual Quick Guide](docs/Shop_Tech_Visual_Quick_Guide.md)** *(Low-text, big-diagram field assembly, color wire hookup & 1-button USB/calib cards)*
* **[EoAT Shop-Floor Mechanical Assembly, Fastener BOM & Torque Manual](docs/EoAT_Field_Assembly_and_Torque_Manual.md)** *(Exploded 29-body CAD views, `UR12e` `800 mm` workcell assembly, orthogonal `CN6`/`CN8` schematic, star-torque & `2.0 mm` split-clamp kerf specs)*
* **[Camera-to-IK Computational Pipeline — Interactive 13-Slide HTML Deck](docs/LaserBot_Computational_Pipeline_Camera_to_IK.html)** *(Intro-to-Robotics walkthrough with live pinhole, NBV frustum planner, 2R IK branch, `800 mm` focus, and Viterbi trellis simulators)*
* **[Camera-to-IK Computational Pipeline — 13-Slide PowerPoint (`.pptx`)](docs/LaserBot_Computational_Pipeline_Camera_to_IK.pptx)** *(Widescreen `16:9` deck with chalkboard speaker notes)*
* **[Architecture, RelFar `CN6`/`CN8` Wiring & Safety Specification](docs/ARCHITECTURE_AND_SAFETY.md)**
* **[Revopoint MIRACO Headless UVC Protocol & Daylight/Low-Light Vision Guide](docs/MIRACO_UVC_AND_VISION_MODES.md)**
* **[Ubuntu 24.04 LTS + ROS 2 Jazzy VMware Setup & Open-Source Integration](docs/UBUNTU_ROS2_VM_SETUP.md)**
