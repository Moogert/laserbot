We are building **Big-Boi-Laser** (`Moogert/big-boi-laser` -> `robotics-rt/`): a high-efficiency, high-reliability **Split-Plane** industrial robotics system for Eye-in-Hand 3D surface scanning (**Revopoint MIRACO**), automated rust/coating segmentation, collision-verified multi-robot trajectory generation, and **RelFar `FWH20-DC30A-V4-T`** dual-axis galvo laser cleaning (`F800mm` = `0.800 m` focal standoff, `300 × 300 mm` scan field, `≤3000W`).

### Architectural Principle: Split-Plane Efficiency & Reliability (Don't Reinvent Wheels, Never Put DDS in the Safety Loop!)

Combine **battle-tested C++ open-source robotics libraries in-process** (zero DDS point-cloud serialization overhead, zero custom wheel-reinvention) with a **strictly isolated, zero-dynamic-allocation Real-Time Execution & Hardware I/O Plane**:

1. **Plane 1 — High-Efficiency In-Process C++20 Planning & Perception Plane (Open-Source Libraries):**
   - **Multi-Robot Kinematics & Exact CAD Mesh Collision (`Pinocchio` / `MoveIt 2` C++ API + `HPP-FCL`/`Coal` + Vendor `URDF/Xacro`):**
     - Load any 6-DOF robot (`UR12e`, `UR20`, `FANUC`, `KUKA`, `ABB`, `Yaskawa`) via `urdf/bigboi_workcell.urdf.xacro` and `config/cell_config.json` without recompiling C++!
     - Use official vendor URDF + convex-hull CAD meshes in `HPP-FCL` (including the `0.96 kg` RelFar `FWH20-DC30A-V4-T` head + `180 mm` QBH fiber/water/air umbilical keep-out volume and the `0.800 m` optical beam cone) and `Pinocchio` / `MoveIt 2` IK (`OPW`/`UR` analytical plugin where available, damped Jacobian fallback otherwise).
   - **Point-Cloud Processing & Hole-Aware Surface Toolpathing (`Eigen3` + `PCL` OpenMP + SwRI `Noether`):**
     - Run `pcl::VoxelGrid`, RANSAC table removal (`z_table = -0.55 m`), `pcl::NormalEstimationOMP`, HSV/RGB oxidation masking, and **ROS-Industrial `noether`** (`ros-industrial/noether`) mesh/point-cloud raster toolpath planning **in-process in shared C++ memory** (no multi-megabyte `PointCloud2` IPC copies on the critical path; publish decimated clouds asynchronously to **ROS 2 Jazzy / `rviz2` / `foxglove_bridge`** for diagnostics only).
     - Automatically respect `25 mm+` bolt holes, occlusion shadows, and multi-plane creases (`> 20°`).
   - **Eye-in-Hand Calibration (`OpenCV` `cv::aruco::CharucoDetector` + `cv::calibrateHandEye`):**
     - Use `CALIB_HAND_EYE_DANIILIDIS` / Horn SVD across 8 viewpoints to solve $T_{\text{flange}}^{\text{scanner}}$ (`< 0.15 mm` RMS) and persist to `config/cell_config.json`.
   - **Host SIMD Rule (`HP Z820` Compatibility):** Dual Xeon E5-2670 v1 (Sandy Bridge) supports `AVX` / `SSE4.2` only (**never** pass `-mavx2` or `-mfma`; use `-march=sandybridge` or `-march=x86-64-v2`). Keep CUDA optional (`IComputeBackend`) for drop-in RTX GPUs.

2. **Plane 2 — Hard-Realtime Deterministic Execution & Hardware Safety Plane (Zero ROS/DDS Jitter!):**
   - **Pre-Verified Static Trajectory Handoff:** Once Plane 1 verifies 100% of waypoints (IK, QBH umbilical wrist bounds, `HPP-FCL` mesh clearance, and `0.800 m` beam line-of-sight) and the technician clicks **`APPROVE`** on the minimal production HMI, hand a flat, `mlockall`-pinned trajectory buffer to the `SCHED_FIFO` `IRobotMotionDriver` (`SDU ur_rtde` 500 Hz for Universal Robots, swappable for KUKA RSI / FANUC Stream Motion / ABB EGM).
   - **RelFar `FWH20-DC30A-V4-T` (`Handheld Laser Control System V4`) Hardware-First Control:**
     - **Deterministic Pass Gating (`< 1 ms`):** Drive **`CN6.Pin2 (Start)` / `CN6.Pin1 (GND)`** directly from the robot controller's high-speed 24V Digital Output synchronized with TCP velocity—never rely on Wi-Fi (`RDWelder`) or BLE latency to start/stop passes near edges or holes!
     - **Hardwired Safety Interlocks:** Route **`CN6.Pin3 (Injector)` + `CN6.Pin4 (Interlock)`** through the cell's dual-channel E-Stop / door interlock / **front clamshell dust-cap open microswitch**; wire **`CN8.Pin3/4/5` (`Processing / Standby / Alarm` 0V OC outputs)** straight to Robot Digital Inputs so any protective-glass over-temp (`>50°C`), chiller alarm (`CN7.2`), or air-pressure drop (`CN9.2`, `<0.5 MPa`) halts motion in hardware.
     - **Pre-Pass Parameter Staging (`CN4` RS485 / `HMI` RS232 / Fail-Closed Wireless Protocol):** Stage scan width/length (`<= 300 × 300 mm`), scan speed (`<= 20,000 mm/s`), power %, PWM freq (`1–5000 Hz`), duty (`1–99%`), and waveform (`0..8`) *only while output is confirmed OFF*, with preemptive stop queue and append-only audit logging.

3. **Scanner Ingestion (`Revopoint MIRACO` Pure `V4L2` / UVC Single-Shot):**
   - Use standard Linux `V4L2` (`VID 2207 : PID 0005`) with zero proprietary SDK license dependencies:
     - `DepthCam` (`MI_00`): `800 × 1200 @ 30 fps` `Y16 ` (`960 KB` on-ASIC `0.1 mm` `Z16` depth + `480 KB` Left IR + `480 KB` Right IR).
     - `RGBCam` (`MI_02`): `2000 × 1500 @ 30 fps` `NV12` / `MJPG`, registered via `miraco_A23B12265D6I01M27_factory_calib.json`.
   - Capture static frames at 1–3 stopped robot viewpoints (`0.35–0.65 m` standoff) and fuse via exact robot encoder FK poses (eliminating visual SLAM drift on bare steel). Also support Revo Scan `.ply` (`28-byte RGBA`, `mm`, `-Z` forward) and `--sim-scan` synthetic clouds.
