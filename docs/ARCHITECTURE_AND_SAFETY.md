# System Architecture, RelFar `FWH20` Wiring & Safety Specification

## 1. Split-Plane Architecture Principle

Industrial Class-4 (`2000W–3000W`, `1070 nm`) robotic laser cleaning requires both **rapid 3D perception/planning** and **hard-realtime fail-closed safety**. Putting ROS 2 DDS middleware on the multi-megabyte point-cloud critical path adds serialization jitter, while putting pub/sub topics or wireless links inside the beam-shutoff loop violates industrial laser safety.

LaserBot strictly separates the stack into two planes:

1. **Plane 1 — In-Process C++20 Perception & Planning Plane:**
   * Runs point-cloud coordinate transforms, table stripping, normal estimation, multi-contaminant segmentation (`Rust` / `Grease` / `Grime`), Smart Guess galvo waveform selection, raster pass generation, and parallel OpenMP IK + collision verification **in shared C++ memory** (`~8–55 ms`).
   * Designed to link open-source C++ libraries directly in-process (`Eigen3`, `PCL`, SwRI `noether`, `OpenCV calibrateHandEye`, `MoveIt 2` / `Pinocchio` + `HPP-FCL` convex-hull CAD collision) while publishing only lightweight decimated status/visualization topics to ROS 2 (`ros2_bigboi_viz` -> `RViz2` / `Foxglove`).
2. **Plane 2 — Isolated Real-Time Execution & 24V Hardware Safety Plane:**
   * Executes only static, operator-approved joint trajectories (`allWaypointsApproved == true` + explicit human `APPROVE` click) over a deterministic `500 Hz` robot driver (`SDU ur_rtde` on Linux `SCHED_FIFO` with `mlockall`, or vendor RSI/EGM).
   * Gates laser emission exclusively via **hardwired 24V industrial I/O** on the RelFar `Handheld Laser Control System V4` mainboard.

---

## 2. RelFar `FWH20-DC30A-V4-T` Hardware & Electrical Integration

### Optical & Mechanical Parameters (`cell_config.json`)
* **Model:** Shenzhen RelFar `FWH20-DC30A-V4-T` Intelligent Double-Pendulum Cleaning Head
* **Wavelength / Rated Power:** `1070 ± 20 nm` fiber (horizontal `QBH` lock), `≤ 3000W` CW
* **Collimation / Focus Lenses:** `D16*F40mm` collimator, **`D20*F800mm` (`0.800 m` focal standoff)** focus drawer, `D30*2` replaceable protective glass
* **Dual-Axis XY Galvo:** `300 mm × 300 mm` scan field, up to `20,000 mm/s` scan speed, `9` built-in waveforms (`0..8`)
* **Head Mass:** `0.96 kg` (excluding armored QBH fiber, `6 mm` water in/out lines, and `6 mm` `0.5–0.8 MPa` dry oil-free air line)

### V4 Mainboard Deterministic Robot I/O Pinout (Manual Ch. 6)

| Connector & Pin | Signal Name | Electrical Type | Robot / Cell Wiring & Safety Role |
| :--- | :--- | :--- | :--- |
| **`CN6 Pin 1 / Pin 2`** | `GND` / `Start` | 24V Input | **Primary Beam Pass Gate:** Wire from Robot Digital Output (`DO_LASER_GATE`) to trigger emission strictly along verified cleaning segments. |
| **`CN6 Pin 3 / Pin 4`** | `Injector` / `Interlock` | Safety Loop | **Cell Safety Interlock:** Defaults to handheld nozzle contact. For `0.800 m` non-contact robotic cleaning, wire in series through the **dual-channel cell door E-Stop safety relay + nozzle flip-cover microswitch** (or configure `[Enabling the safety lock]`, Manual p. 29). |
| **`CN8 Pin 2 / Pin 1`** | `Auxi.air` / `OVCC (+24V)` | OC Output (`≤500 mA`) | Drives the `0.5–0.8 MPa` oil/water-filtered protective air solenoid (`Delay in enabling/disenabling gas`, Manual p. 29). |
| **`CN8 Pin 3`** | `Output1 (Green)` | 0V Active-Low OC | **Processing Feedback:** Wire to Robot Digital Input (`DI_LASER_ACTIVE`)—also gates out MIRACO UVC scanning during emission. |
| **`CN8 Pin 4`** | `Output2 (Yellow)` | 0V Active-Low OC | **Standby Ready Feedback:** Wire to Robot Digital Input (`DI_LASER_STANDBY`). |
| **`CN8 Pin 5`** | `Output3 (Red)` | 0V Active-Low OC | **Hardware Alarm Feedback:** Wire to Robot Digital Input (`DI_LASER_ALARM`) -> triggers immediate robot protective stop on lens overtemp (`>50°C`), chiller fault (`CN7.2`), or gas underpressure (`CN9.2`). |
| **`CN4 Pin 2 / Pin 3`** | `485+` / `485-` | RS485 Serial | Optional wired parameter readback/preset selection (preferred over `RDWelder` Wi-Fi AP/STA in high-EMI cells). |

### Mandatory Pre-Emission Checks (Manual Ch. 1, 4, 8)
1. **Front Clamshell Dust Cover:** Must be physically open before laser emission (fit a mechanical limit switch in the `CN6` interlock chain).
2. **Protective Glass Temperature Limit:** Set `[Lens temperature alarm enabling] = Enabled` and `[Lens temperature alarm limit value] = 50°C` (Manual p. 32, password `666888`).
3. **Cooling & Assist Gas:** Verify active chiller flow (`CN7.Pin2`) and dry, oil-free compressed air (`0.5–0.8 MPa`, `CN9.Pin2`) before arming.

---

## 3. Fail-Closed Software Safety Invariants (`bwt_safety_fsm.hpp`)

* **Preemptive Stop Priority:** Issuing `RequestStop` (`E-STOP` or gate abort) immediately purges all queued parameter/waveform commands and places `WEN N` / gate-low at the front of the transmit queue.
* **Conservative Duty Cap:** Enforces `[1% .. 99%]` PWM duty cycle limits (`100%` rejected in validation) and explicit identity verification (`RBWT -> BWTLASER`) prior to entering `ReadyStandby`.
* **Honest Uncertainty on Comm Loss:** Any transport disconnect transitions immediately to `LaserSafetyState::CommunicationLost` and sets `OutputState::UNKNOWN`—never falsely reporting `OFF` until hardware feedback confirms shutoff.
* **Loopback-Only Tokenized Operator Console:** `operator_server` binds strictly to `127.0.0.1` (never `0.0.0.0`) and requires constant-time `X-BigBoi-Token` authentication on all `/api/*` endpoints.

---

## 4. Multi-Robot Kinematics & Workcell Fixturing Notes

* **Config-Driven Arm Swapping (`robotics-rt/config/cell_config.json`):**
  * `"kinematic_family": "ur"` (`ur12e`, `ur20`, `ur5e`) uses exact 8-branch closed-form analytical inverse kinematics (`< 5 µs/pose`).
  * `"kinematic_family": "generic_6dof"` (`kuka_kr10_r1420` or any custom DH table) uses multi-seed 6-DOF Levenberg-Marquardt Damped Least-Squares Jacobian IK.
* **`F800mm` (`0.800 m`) Lateral Fixturing Rule for UR Arms:**
  * Universal Robots arms have a vertical overhead wrist-singularity cylinder of radius $d_4$ (`174.15 mm` on `UR12e`) centered on the J1 base axis (`X = 0, Y = 0`).
  * At `0.800 m` standoff, a `45°` bevel facing the base backs the wrist off by `0.800 × cos(45°) = 0.566 m`. Fixturing beveled parts `~20–25 cm` off the `Y = 0` centerline (e.g. `Y ≈ -0.22 m`) completely clears the overhead J1 cylinder across all focal lengths (`0.60–1.00 m`).
* **Workstation SIMD Compatibility (`HP Z820`):**
  * Dual `Intel Xeon E5-2670 v1` (Sandy Bridge-EP) CPUs support `AVX` and `SSE4.2` **only** (no `AVX2` or `FMA`). `CMakeLists.txt` and build scripts enforce `/arch:AVX` (MSVC) and `-march=sandybridge` (GCC/Clang) to prevent illegal-instruction (`SIGILL`) faults.

---

## 5. Spring-Return MIRACO Blast-Shutter Interlock (`CN6.3/4` + `CN8.3`)

* **Normally-Closed Actuator (`DO_SCAN_SHUTTER`):** A cushioned spring-return mini pneumatic cylinder (`0.5–0.8 MPa`, teed from the RelFar air line) or spring-loaded rotary visor holds a `3 mm` matte-black anodized aluminum blast door **CLOSED** at `0V` (including E-Stop or power loss) and opens **only** during the `~0.5 s` UVC scan window.
* **Hardwired Closed-Seat Limit Switch (`DI_SHUTTER_CLOSED`):** Wired **in series** with RelFar `CN6 Pin 3/4` (`Injector/Interlock`), physically preventing `2000W` emission unless the visor is 100% seated over the MIRACO lenses.
* **Mutual-Exclusion Relay (`CN8.Pin3`):** `CN8 Pin 3` (`Processing == 0V`) blocks 24V power to the shutter solenoid hardware coil—and `BwtLaserSafetyController::requestOpenShutter()` enforces the identical mutual exclusion in software.

---

## 6. Mobile Tracked Base + `360°` LiDAR Laser Safety (`ANSI Z136.1` / `IEC 60825-1` / `ISO 13849`)

1. **Navigation LiDAR Eye Safety (`Livox Mid-360`):**
   * The `905 nm` navigation LiDAR itself is **IEC 60825-1 Class 1 Eye-Safe** (safe around bare eyes).
2. **Protecting the LiDAR Sensor From `1070 nm` (`2000W`) Scatter:**
   * Mount the `360°` LiDAR on a rear mast with a **solid sheet-metal shadow baffle** blocking direct line-of-sight to the active laser spot (or add a `1064–1080 nm OD6` notch window) so specular `1070 nm` glints cannot saturate or damage its `905 nm` SPAD array.
3. **Class-4 (`2000W`) Human & Facility Safety — Navigation LiDAR ≠ Safety Scanner:**
   * A `$750` `Livox Mid-360` is **not** `SIL 2 / PLd` (`IEC 61496-3`) safety-rated, and a `2000W` `1070 nm` beam has a **Nominal Hazard Zone (`NHZ`) of `30–100+ m` line-of-sight**—far beyond any `3–5 m` proximity stop!
   * **Required Mobile Cell Controls:**
     * Operate inside a **modular / roll-around Class-4 Laser Curtain Bay** (`IEC 60825-4` rated blackout curtains) with a dual-channel door interlock wired into `CN6 Pin 3/4`, warning beacon (`CN8`), and **`OD7+ @ 1060–1080 nm`** laser safety eyewear inside the curtain perimeter.
     * Pair the navigation LiDAR (`FAST-LIO2` SLAM) with a **SIL 2 / PLd Safety Laser Scanner** (e.g. `SICK nanoScan3` / `Keyence SZ-V` dual-OSSD outputs wired directly into UR Safeguard Stop + RelFar `CN6 Pin 3/4`) for certified human-intrusion E-Stop inside the work zone.


---

## 7. Production Trajectory Physics, `URScript` & Closed-Loop `Verify → Touchup` (`trajectory_physics_and_exporter.hpp`)

1. **Viterbi Dynamic-Programming (`DP`) Joint-Space Continuity:**
   * Evaluates capsule/table clearance across **all** umbilical-safe analytical IK branches per waypoint and solves minimum weighted joint displacement ($J_4\text{–}J_6$ weighted `1.8×–2.6×`), eliminating `180°` mid-pass wrist flips (`max_in_pass_jump = 6.83°` across `45°` bevels).
2. **Constant-Velocity `LEAD_IN` / `LEAD_OUT` & `+45 mm` `AIR_RAPID` Retracts:**
   * Extends passes tangentially by `15–18 mm` (`CN6.2 = OFF`) so the manipulator reaches steady cruise speed *before* emission starts and gates `CN6.2 = OFF` *before* decelerating, with `+45 mm` normal retracts between passes.
3. **Thermal Skip-Pass Ordering & Shop Material Recipes:**
   * `structural_steel` (sequential stride `1`, `85 mm/s`, `maxPasses=3`), `auto_sheet_08mm` (stride `3` interleaved pass knitting `0, 3, 6, 1, 4...`, `145 mm/s`, `35%` power cap, `maxPasses=2` to prevent `0.8 mm` panel warping), and `cast_degrease` (stride `2`, `115 mm/s`).
4. **Deterministic `URScript` & `650 nm` Red-Guide Dry Run:**
   * Exports executable `.script` programs (`movej` rapids + blended `movel` cruise segments + `DI[0]` shield seat checks) with a 1-click **`Dry: RED`** mode that energizes `DO[2]` (`CN2.8` red pointer) while hard-locking `DO[0]` (`CN6.2` `2000W` gate) to `False`.
5. **Closed-Loop `Scan → Plan → Zap → Verify` QA Audit:**
   * Measures post-pass contaminant removal (`Clean %`), auto-plans compact micro-touchup passes on surviving heavy oxide/grease islands (`138 → 22` waypoints on `06_housing`), enforces `recipe.maxPasses` thermal caps, and writes `robotics-rt/logs/qa_cycle_latest.json`.
