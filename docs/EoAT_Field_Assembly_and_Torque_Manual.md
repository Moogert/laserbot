# LaserBot `UR12e` EoAT — Field Assembly, BOM & Torque Manual

> [!IMPORTANT]
> **Total Verified Wrist Payload:** **`2.396 kg`** (`1.071 kg` machined `6061-T6` + stainless fasteners, `0.960 kg` RelFar `FWH20-DC30A-V4-T`, `0.365 kg` Revopoint MIRACO) at **`CoG = [+32.5, -11.2, +35.9 mm]`** in `UR12e` `tool0`. Enter these exact values in **PolyScope → Installation → General → Payload** before enabling `Freedrive` or motion!

---

## 1. Visual Overview & CAD Reference Views

````carousel
![Full UR12e Workcell with Articulated Triflex Dresspack, 360 mm Spring Retractor & 800.0 mm Laser Beam](cad/images/09_ur12e_workcell_with_dresspack_iso.png)
<!-- slide -->
![Close-Up: DC-01 Forearm Split-Collars, 360 mm Spring-Retractor Rods, Bellmouth Trumpet & USB-C Harness](cad/images/08_dresspack_wrist_swan_neck_closeup.png)
<!-- slide -->
![3D Exploded Fastener, Split-Clamp, Dowel & Hinge-Shaft Stackup (29 Bodies)](cad/images/04_eoat_exploded_assembly.png)
<!-- slide -->
![Assembled EoAT — Split-Clamp Cap, Pinch Kerf, MIRACO Sled & Hinged Blast Visor](cad/images/01_eoat_assembled_iso.png)
<!-- slide -->
![Bottom Mating View — ISO 9409-1-50-4-M6 Pilot Recess, Ø6 H7 Pin & Wrench Access Ports](cad/images/02_eoat_bottom_iso9409_flange.png)
<!-- slide -->
![Rear Split-Clamp & R150 mm QBH Optical Fiber Strain-Relief Saddle](cad/images/03_eoat_split_clamp_qbh_closeup.png)
````

---

## 2. Bolt-Circle Star Sequence & Split-Clamp Kerf Diagram

![Bolt Star Sequence, Wrench Access & Split-Clamp Torque Schematic](cad/images/torque_star_sequence.svg)

---

## 3. Complete Physical Bill of Materials (CNC Stock + Fasteners)

### 3A. Machined `6061-T6` Aluminum Components (`docs/cad/`)

| Item | Component Name | Material / Finish | Raw Stock Size | Qty | Mass |
| :--- | :--- | :--- | :--- | :---: | :---: |
| **01** | `01_ISO9409_Wrist_Flange_Adapter` | `6061-T6` Clear Anodize | `Ø70 × 18 mm` round bar | 1 | `89.7 g` |
| **02** | `02_EoAT_6061_Master_Bridge` | `6061-T6` Type-II Blue Anodize | `160 × 215 × 32 mm` plate | 1 | `429.7 g` |
| **03A** | `03A_RelFar_Split_Clamp_Lower` | `6061-T6` Black Anodize | `95 × 55 × 22 mm` bar | 1 | `98.4 g` |
| **03B** | `03B_RelFar_Split_Clamp_Cap_and_QBH` | `6061-T6` Clear Anodize (Smooth `R150`) | `95 × 135 × 45 mm` billet | 1 | `91.3 g` |
| **05** | `05_MIRACO_Bolted_Cradle_and_Solenoid` | `6061-T6` Black Anodize | `85 × 80 × 75 mm` billet | 1 | `238.3 g` |
| **07** | `07_FailClosed_Blast_Visor_Door` | `6061-T6` Gold/Amber Anodize | `180 × 65 × 18 mm` plate/sheet | 1 | `96.4 g` |

### 3B. Standard Fasteners, Pins & Mechatronic Hardware (`ISO` / Off-the-Shelf)

| Callout | Fastener / Hardware Specification | Standard / Spec | Drive / Tool | Location | Qty |
| :--- | :--- | :--- | :--- | :--- | :---: |
| **F-01** | `M6 × 1.0 × 20 mm` Socket Head Cap Screw | `ISO 4762` Class `12.9` or `A4-80` | `5.0 mm` Hex | Adapter → `UR12e` `tool0` (`Ø50` BCD) | 4 |
| **P-01** | `Ø6.0 mm (m6) × 14 mm` Hardened Dowel Pin | `ISO 8734` / `DIN 6325` `18-8` SS | Press / Slip | `0°` (`+25, 0 mm`) `tool0` clocking bore | 1 |
| **F-02** | `M5 × 0.8 × 16 mm` Socket Head Cap Screw | `ISO 4762` `A4-80` Stainless | `4.0 mm` Hex | Master Bridge → Wrist Adapter (`Ø54` BCD) | 4 |
| **F-03** | `M5 × 0.8 × 30 mm` Socket Head Cap Screw | `ISO 4762` `A4-80` Stainless | `4.0 mm` Hex | Lower Split Saddle → Bridge Rib Pads | 4 |
| **F-04** | `M5 × 0.8 × 45 mm` Socket Head Cap Screw | `ISO 4762` `A4-80` Stainless | `4.0 mm` Hex | Upper Split Cap → Lower Saddle (Pinch) | 2 |
| **F-05** | `M5 × 0.8 × 16 mm` SHCS + Viton Washer | `ISO 4762` + `75A` Viton (`1.5 mm`) | `4.0 mm` Hex | MIRACO Sled Flange → Master Bridge | 4 |
| **F-06** | `1/4"-20 UNC × 5/8"` Captive Socket Screw | `ASME B18.3` `18-8` Stainless | `3/16"` Hex | Sled Underside → MIRACO Tripod Boss | 1 |
| **P-02** | `Ø4.0 mm × 14 mm` Stainless Locating Pin | `ISO 8734` `18-8` Stainless | Slip Fit | Sled → MIRACO Anti-Rotation Bore | 1 |
| **P-03** | `Ø5.0 mm (g6) × 92 mm` Ground Hinge Shaft | `ISO 2338` Precision Ground `303` SS | `DIN 6799` Clip | Blast Visor 3-Knuckle Hinge + `2×` E-Clips | 1 |
| **E-01** | `24V DC` Spring-Return Linear/Rotary Solenoid | Continuous-Duty `100% ED`, `8–12 N` | `2× M4 × 10` | Rear Sled Boss (`DO_SCAN_SHUTTER`) | 1 |
| **E-02** | Normally-Open Magnetic Reed / Microswitch | `24V` Safety-Rated (`CN6.3/4` Loop) | `2× M3 × 8` | Visor Closed Stop (`DI_SHUTTER_CLOSED`) | 1 |
| **F-07** | `M16 × 2.0 × 65 mm` Base Anchor Bolts | `ISO 4014` Grade `10.9` + Nord-Lock | `24 mm` Socket | Robot Pedestal → Steel Worktable / Slab | 4 |

---

## 4. Calibrated Torque & Threadlocker Specification Table

> [!CAUTION]
> **DO NOT OVERTORQUE `F-04` (RelFar Split-Clamp Pinch Bolts) or `F-06` (`1/4"-20` MIRACO Camera Bolt)!**
> Crushing the RelFar `FWH20` aluminum housing beyond **`3.5 N·m`** can distort the internal dual-pendulum galvo bearing preload; exceeding **`2.2 N·m`** on `1/4"-20` risks stripping the MIRACO's internal brass/magnesium tripod insert.

| Callout | Joint Interface | Thread | Threadlocker / Prep | Target Torque ($\text{N}\cdot\text{m}$) | Target Torque ($\text{in-lb}$ / $\text{ft-lb}$) | Tightening Pattern |
| :--- | :--- | :---: | :--- | :---: | :---: | :--- |
| **F-07** | Pedestal Base → Optical Table | `M16 × 2.0` | Nord-Lock Wedge Washer (Dry) | **`165 N·m`** | `122 ft-lb` | `1 → 3 → 2 → 4` Cross |
| **F-01** | Wrist Adapter → `UR12e` `tool0` | `M6 × 1.0` | **Loctite 243** (Blue, 1 drop) | **`9.5 N·m`** | `84 in-lb` | **`1 → 3 → 2 → 4` Star** (2 stages: `5 N·m` → `9.5 N·m`) |
| **F-02** | Master Bridge → Wrist Adapter | `M5 × 0.8` | **Loctite 243** (Blue, 1 drop) | **`5.0 N·m`** | `44 in-lb` | **`1 → 3 → 2 → 4` Star** into 6061-T6 |
| **F-03** | Lower RelFar Saddle → Bridge Ribs | `M5 × 0.8` | **Loctite 243** (Blue, 1 drop) | **`5.0 N·m`** | `44 in-lb` | Diagonal `X`-Pattern |
| **F-04** | **RelFar Split-Clamp Pinch Cap** | `M5 × 0.8` | **Loctite 222** (Purple Low-Strength) | **`3.2 – 3.5 N·m`** | **`28 – 31 in-lb`** | **Alternate L/R `½`-turn**; keep even `2.0 mm` kerf! |
| **F-05** | MIRACO Sled → Master Bridge | `M5 × 0.8` | **Loctite 243** + Viton Washer | **`4.2 N·m`** | `37 in-lb` | Diagonal `X`-Pattern (do not extrude Viton) |
| **F-06** | **MIRACO `1/4"-20` Tripod Boss** | `1/4"-20` | **DRY** (Viton friction pad on sled) | **`2.0 – 2.2 N·m`** | **`18 – 19 in-lb`** | Snug via bottom `Ø14 mm` wrench port |

---

## 5. Step-by-Step Shop-Floor Assembly Sequence

```mermaid
flowchart LR
    S1["1. Bench Sub-Assemble\nAdapter + Bridge (F-02)"] --> S2["2. Bolt Lower Saddle\n& MIRACO Sled (F-03, F-05)"]
    S2 --> S3["3. Hinge Blast Visor\nØ5 Shaft + Spring + Reed"]
    S3 --> S4["4. Mount EoAT to UR12e\nPin P-01 + Star 4xM6 (F-01)"]
    S4 --> S5["5. Seat RelFar & QBH\nPinch Cap (F-04 @ 3.5 Nm)"]
    S5 --> S6["6. Mount MIRACO (F-06)\n& Run 8-Pose Hand-Eye"]
```

### Step 1 — Bench-Mate Wrist Adapter (`01`) to Master Bridge (`02`)
1. Clean all machined `6061-T6` mating faces with **99% isopropyl alcohol (IPA)** to remove cutting fluid and anodizing dust.
2. Seat `02_EoAT_6061_Master_Bridge` onto `01_ISO9409_Wrist_Flange_Adapter` (`Z = 14 mm` face), aligning the four **`Ø11.5 mm` wrench-access pass-through holes** directly over the `Ø11 mm` `M6` counterbores.
3. Apply one small drop of **Loctite 243 (Blue)** to the `4× M5 × 16 mm` screws (**`F-02`**) and torque in a **`1 → 3 → 2 → 4` star pattern** to **`5.0 N·m` (`44 in-lb`)**.

### Step 2 — Install Lower RelFar Saddle (`03A`) & MIRACO Bolted Sled (`05`)
1. Place `03A_RelFar_Split_Clamp_Lower` onto the two machined bridge rib pads (`Z = 44 mm`), install `4× M5 × 30 mm` SHCS (**`F-03`**) with **Loctite 243**, and torque diagonally to **`5.0 N·m` (`44 in-lb`)**.
2. Place `1.5 mm` Viton damping washers under the `05_MIRACO_Bolted_Cradle` flange ears, thread `4× M5 × 16 mm` SHCS (**`F-05`**) with **Loctite 243**, and torque to **`4.2 N·m` (`37 in-lb`)**.

### Step 3 — Assemble Fail-Closed Blast Visor (`07`), Torsion Spring & `CN6.3/4` Switch
1. Align the left and right outer knuckles of `07_FailClosed_Blast_Visor_Door` straddling the center knuckle of `05_MIRACO_Bolted_Cradle`.
2. Slide the **`Ø5.0 × 92 mm` ground stainless shaft (`P-03`)** with a light film of **PTFE dry lube** (never wet grease, which traps laser ablation dust!) through all three knuckles and snap **`DIN 6799` E-clips** onto both shaft ends.
3. Hook the stainless return spring so that **with `0V` power (`E-Stop` or power loss), the visor snaps firmly to `0°` Closed**, closing the **`CN6.3/4` safety switch (`E-02`)**. Verify with a multimeter:
   * Visor **Closed (`0°`)** → `CN6.Pin3` to `CN6.Pin4` = **`< 0.5 Ω` (CONTINUITY — Laser Permitted)**
   * Visor lifted **`> 3 mm`** → **`OPEN CIRCUIT (RelFar `CN6` Hard-Locked OFF)`**

### Step 4 — Bolt Sub-Assembly onto `UR12e` `tool0` Wrist Flange
1. Put `UR12e` in ** Protective Stop / Servo-Locked Hold** at a comfortable chest-high wrist posture.
2. Insert the **`Ø6.0 × 14 mm` clocking dowel pin (`P-01`)** into the `0°` (`+X`) H7 bore on `UR12e` `tool0`.
3. Mate the `Ø31.5 mm` female pilot recess of `01_ISO9409_Wrist_Flange_Adapter` flush onto the `UR12e` `tool0` boss (`0.00 mm` rock—verify with a `0.05 mm` feeler gauge).
4. Pass a **`5.0 mm` hex bit** straight through the **`Ø11.5 mm` Master Bridge access ports** to tighten the `4× M6 × 20 mm` screws (**`F-01`**, **Loctite 243**) in two star passes:
   * **Snug Pass (`1 → 3 → 2 → 4`):** `5.0 N·m` (`44 in-lb`)
   * **Final Torque (`1 → 3 → 2 → 4`):** **`9.5 N·m` (`84 in-lb`)** — mark heads with **torque-seal paint** across cap-to-counterbore!

### Step 5 — Seat RelFar `FWH20` Laser Head (`04`) & `QBH` Fiber Without Disconnecting Optics
1. **Keep the factory `QBH` optical fiber mated to the gun** (never open a `QBH` quartz block in a dusty shop!). Lay a `0.5 mm` Kapton/silicone thermal liner strip in `03A_RelFar_Split_Clamp_Lower` and set the `RelFar FWH20` body into the open U-saddle so the copper nozzle tip projects **`110.0 mm`** ahead of `tool0`.
2. Place `03B_RelFar_Split_Clamp_Cap_and_QBH` over the gun, threading the `2× M5 × 45 mm` horizontal pinch bolts (**`F-04`**, **Loctite 222 Purple**).
3. Tighten left and right pinch bolts **alternating `½`-turn at a time** to **`3.2 – 3.5 N·m` (`28 – 31 in-lb`)**, checking with a caliper/feeler that the **`2.0 mm` split kerf gap** stays parallel (`±0.15 mm`).
4. Dress the armored `QBH` fiber + `2× Ø6 mm` chiller water lines + clean dry air (`CDA`) tube smoothly along the **`R150 mm` rear strain-relief saddle** and secure with Velcro/nylon P-clips (**never zip-tie an armored optical fiber tight!**), leaving a generous service loop across `UR12e` `J4–J6` tested across `±135°` wrist rotation.

### Step 6 — Mount Revopoint MIRACO (`06`) & Calibrate on the 24-Coded-Ring Near-Mode Board
1. Seat the MIRACO onto `05_MIRACO_Bolted_Cradle` over the **`Ø4 mm` anti-rotation pin (`P-02`)**.
2. Insert a **`3/16"` Allen key** up through the **`Ø14 mm` bottom access port** in the Master Bridge and tighten the captive **`1/4"-20` screw (`F-06`, DRY)** to **`2.0 – 2.2 N·m` (`18 – 19 in-lb`)**.
3. Connect the right-angle **USB-C 3.2 screw-locking cable** and set PolyScope payload (`2.40 kg`, `CoG = [+32.5, -11.2, +35.9 mm]`).
4. **Unwrap & Clamp the Factory Revopoint Near-Mode Calibration Board (`4×6` = 24 Coded Rings):** Remove the protective plastic sleeve (prevents `850 nm` IR specular glare) and clamp the rigid board flat onto the slotted worktable around `X ≈ 0.58 m, Y ≈ -0.15 m` (`Z = -0.550 m` — no ruler measurement of table coordinates required!).
5. **8-Pose Near-Mode Sweep (`220 – 280 mm` Standoff):** Run the 8-pose calibration sweep in UVC Mode 6 (`fx = fy = 1147.035 px`) with `±20°–25°` multi-axis wrist roll/pitch/yaw. `RevopointCodedBoardCalibrator` decodes the 24 unique binary-arc ring IDs (`0..23`, ignoring the 15 plain interstitial dots and zero `180°` flip ambiguity even on clipped views) and solves $T_{\text{flange}}^{\text{scanner}}$ via reference-free $A_k X = X B_k$.
6. **`0.800 m` `650 nm` Red-Pointer Laser TCP Touch-Off (`ID 0, 5, 18, 23`):** Raise the arm to `~0.800 m` (`F800mm` focal standoff), enable **`Dry: RED` (`DO[2]=True`, `CN6.2` `2000W` hard-locked OFF)**, and jog the `650 nm` red dot onto the 4 corner coded-ring centers (`ID 0, 5, 18, 23`) to lock $T_{\text{flange}}^{\text{laser}}$ before live ablation!

---

## 6. Cable Management Dresspack & 3D Rotational Limit Simulation

> [!WARNING]
> **Critical Hardware Finding from 3D Elastic Simulation (`4,899` Wrist Postures):**
> A **rigid fixed clamp** on the forearm (`0 mm` stroke) fails across **`86.1%`** of wrist postures—either buckling the `2000W` `QBH` silica fiber below its **`150.0 mm` minimum bend radius** on inward `J6` rolls or yanking taut on outward `J6` rolls. Installing the **`360 mm`-stroke Forearm Spring Retractor (`DC-01`) + `115 mm` Overhead Bellmouth Trumpet** (`485 mm` behind `J4`) maintains a self-tensioned **`550–910 mm`** overhead swan-neck arch (`R_min = 193.9 mm` at nominal `q6 = 0°` and `+218 mm` clearance to the `2000W` laser cone).

![3D Elastic Umbilical Simulation — QBH Bend Radius, Retractor Stroke & Safe Joint Envelope](cad/images/07_cable_rotational_limits_simulation.svg)

### 6A. Dresspack Hardware Bill of Materials (`06_Dresspack_Clamps` & `07_Umbilicals`)

| Callout | Component | Spec / Equivalent COTS | Mounting Location & Torque | Qty |
| :--- | :--- | :--- | :--- | :---: |
| **DC-01** | Forearm Split-Collar Pair + `360 mm` Spring Retractor + PTFE Bellmouth Trumpet | `Ø96 mm` `PA12`/`6061` collars (`115 mm` riser) + `igus TR.RSP.40` twin fiberglass rods | `86 mm` & `345 mm` ahead of `J3` Elbow (`M5` pinch @ **`3.0 N·m`**) | 1 set |
| **DC-02** | Upper-Arm Split-Collar Saddles + `igubal` Swivel Rings | `Ø116 mm` `PA12`/`6061` collars (`72 mm` lateral standoff) + `TRE.40` swivel | `22%` & `76%` along `612.7 mm` Upper Arm (`M5` @ **`3.0 N·m`**) | 2 |
| **DC-03** | Pedestal Base Strain-Relief Bulkhead | `Ø230 mm` collar + flared anchor saddle | `Z = -450 mm` on pedestal (`M6` @ **`6.5 N·m`**) | 1 |
| **CD-01** | Articulated Multi-Axis Laser Conduit | `igus Triflex R TRE.40` (`Ø34–40 mm`, mechanical **`R_min = 150 mm`** lock) | Houses armored `QBH` fiber + `2× Ø8 mm` chiller water + `Ø6 mm` `CDA` | `3.2 m` |
| **CD-02** | Shielded Sensor & Safety Branch | `Ø10.5 mm` EMI-braided sleeve (`R_min = 45 mm`), routed **separate** from `2000W` power | Active screw-locking `USB-C 3.2` (`5 Gbps`) + `4-wire 24V` solenoid/reed | `3.4 m` |

### 6B. Enforced PolyScope & C++20 Planner Joint Rotational Limits

Enter these exact joint position limits in **PolyScope → Installation → Safety → Joint Limits** (already synced into `robotics-rt/config/cell_config.json` and `ur12_kinematics_collision.hpp`):

| UR12e Joint | Factory UR Limit | **Enforced Dresspack Limit** | Limiting Physical Mechanism |
| :--- | :---: | :---: | :--- |
| **`J1` (Base Pan)** | `±360°` | **`-165°` to `+165°`** (`±2.880 rad`) | Prevents `CD-01` conduit wrapping around pedestal above `DC-03` bulkhead |
| **`J4` (Wrist 1 Pitch)** | `±360°` | **`-180°` to `-20°`** *(working band)* | Keeps EoAT `QBH` saddle oriented into overhead swan-neck hemisphere |
| **`J5` (Wrist 2 Bend)** | `±360°` | **`+11.5°` to `+137.5°`** (`[0.20, 2.40] rad`) | `< 11.5°` kinks `QBH` into forearm; **`> 137.5°` folds `QBH` below `R = 150 mm`** |
| **`J6` (Wrist 3 Roll — Co-Pointing)** | `±360°` | **`-135°` to `+135°` peak** (`±110°` cont.) | `360 mm` retractor hard stop (`910 mm` max payout) & `≤ 180°/m` hose twist |
| **`J6` (`90°` Side-Turret Mode)** | `±360°` | **`±45°` effective zap window** | `90°` scan-to-zap index consumes `90°` of `135°` budget *(keep Co-Pointing default)* |

---

## 7. Shop-Floor DIN-Rail & Class-4 `CN6`/`CN8` Safety Interlock Wiring

> [!CAUTION]
> **Pure-Hardware Series Interlock Rule (`IEC 60825-1` / `ISO 13849-1 Cat. 3 PLd`):**
> Never rely on PC software, USB, Ethernet, or URScript alone to block a `2000W` (`1070 nm`) Class-4 beam. Wire **`CN6.Pin3 → K1 (33–34) → SW-NOZ (Clamshell Dust Cover Open) → SW-VIS1 (MIRACO Blast Visor `0°` Closed) → CN6.Pin4`** as a **dry physical series loop** so opening the cell door, pressing E-Stop, closing the nozzle cap, or lifting the scanner visor `> 3 mm` drops the fiber laser enable in **`< 2 ms`** in hardware.

![Shop-Floor Orthogonal DIN-Rail & Class-4 CN6/CN8 Safety Interlock Schematic](cad/images/10_electrical_interlock_wiring_schematic.svg)

### 7A. Master Point-to-Point Wire Schedule (`W-01` – `W-14` & `CD-01/02`)

| Wire Tag | From Terminal | To Terminal | Signal & Fail-Closed Polarity | Spec / Gauge |
| :--- | :--- | :--- | :--- | :--- |
| **`W-01`** | `K1` Safety Relay (`13–14`, `23–24`) | `UR12e` `SI0` / `SI1` | Dual-channel `24VDC` Safeguard Stop (`OPEN` = immediate Cat-1 stop) | `2× 18 AWG` Red |
| **`W-02`** | `UR12e` `DO[0]` (`24V`) | RelFar `CN6.Pin2` (`Start`) | **Primary `2000W` Beam Gate** (`CN6.Pin1` = `0V` return; `HIGH` *only* on `LASER_CRUISE`) | `18 AWG` Grn/Blk |
| **`W-03`** | `UR12e` `DO[1]` (`24V`) | `K2-IN` Mutex Relay Coil | Requests MIRACO visor open (`0V` default = spring-seated **CLOSED**) | `18 AWG` Amber |
| **`W-04`** | `UR12e` `DO[2]` (`24V`) | RelFar `CN2.Pin8` / Source | **`650 nm` Red Guide Pointer** (`Dry: RED` touch-off & dry-run trace; `CN6.2` OFF) | `20 AWG` Pink |
| **`W-05`** | EoAT `SW-VIS2` (Ch-B NO) | `UR12e` `DI[0]` (`24V`) | Visor `0°` Closed Proof (`LOW` = URScript halts in `< 8 ms` before firing) | `22 AWG` Cyan |
| **`W-06`** | RelFar `CN8.Pin5` (`Out3 Red`) | `UR12e` `DI[1]` (via pull-up) | **Laser Healthy / No-Alarm** (`LOW` trips protective stop on lens `>50°C`, chiller, or air) | `22 AWG` Red/Wht |
| **`W-07`** | RelFar `CN8.Pin3` (`Out1 Grn`) | `UR12e` `DI[2]` + `K2` Lockout | **Processing Active** (`0V` active-low opens `K2-NC` so visor *cannot* open during beam!) | `22 AWG` Grn/Wht |
| **`W-08`** | `UR12e` `AO[0]` (`0–10V`) | Laser Source `DA+ / AGND` | `1 kHz` real-time power modulation (`≤ 3.5V` = `35%` cap on `0.8 mm` auto sheet) | `22 AWG` STP |
| **`W-09`** | EoAT `PYRO-1` (`4–20 mA`) | `UR12e` `AI[0]` | Spot IR pyrometer (`0–350°C`; `≥ 135°C` triggers instant `THERMAL_CUTOFF`) | `22 AWG` STP |
| **`W-10`** | Appliance PC `ETH0` | `UR12e` Control Box `LAN` | `192.168.56.1 ↔ .101` deterministic `500 Hz` RTDE / `30002` / `30003` | `Cat6A` S/FTP |
| **`W-11`** | Appliance PC `USB-RS485` | RelFar `CN4.Pin2/3` (`485+/485-`) | Terminated (`120 Ω`) wired waveform/telemetry link (replaces Wi-Fi/BLE in EMI bays) | `22 AWG` STP |
| **`W-12A..C`** | RelFar `CN6.Pin3` (`Injector`) | `K1:33-34` → `SW-NOZ` → `SW-VIS1` → `CN6.Pin4` | **Hardwired Series Safety Loop** (Door + E-Stop + Nozzle Open + Visor Closed) | `18 AWG` Red |
| **`W-13`** | `K2-NC` Contact | EoAT `SOL-1+` (`+ 1N4007` diode) | `24VDC` blast-visor open solenoid (`1N4007` / `24V TVS` clamped right at coil!) | `20 AWG` Amber |
| **`W-14`** | RelFar `CN8.Pin1/2` (`Auxi.air`) | EoAT `SOL-CDA` (`+ 1N4007`) | `0.5–0.8 MPa` oil-free optic air-knife valve (pre/post-purge delay in V4 menu) | `20 AWG` Blue |

### 7B. `0W` Multimeter Pre-Power Sign-Off (Before Energizing `2000W` Chiller/Source)
1. **Visor Closed (`0°`) + Nozzle Cap Open + Cell Door Closed:** Measure `< 0.8 Ω` continuity from `CN6.Pin3` to `CN6.Pin4`, and `24VDC` (`HIGH`) at `UR12e DI[0]`.
2. **Lift MIRACO Blast Visor `3 mm` with a `3 mm` Hex Key:** Confirm `CN6.Pin3–CN6.Pin4` snaps to **`OL` (Open Circuit)** and `UR12e DI[0]` drops to `0V`.
3. **Press Cell E-Stop or Crack Enclosure Door:** Confirm `K1` drops both `UR12e SI0/SI1` and `CN6.Pin3–CN6.Pin4` simultaneously.

---

## 8. Repeatable Field-Tech Bootable ISO (`usb_boot/build_field_iso.sh`)

To deploy identical, zero-configuration Linux controller appliances across multiple shop cells (or re-image a spare PC in 10 minutes):
* **Build Seed + Single-Stick Bootable ISO (in Ubuntu 24.04 / WSL):**
  ```bash
  # Fast offline NoCloud Seed + Prebuilt Binary Payload ISO (~25 MB, <10s):
  bash usb_boot/build_field_iso.sh --seed-only

  # Full single-stick Hybrid UEFI + BIOS Ubuntu 24.04.1 LTS Field Appliance ISO:
  bash usb_boot/build_field_iso.sh --download-ubuntu-2404
  ```
* **What Every Field Stick Pre-Configures Automatically:**
  1. **Boot Menu Choice:** `1. Automated Appliance Install` (prompts before wiping target disk) or `2. Live Bench Diagnostics (RAM-Only — touches zero hard drives)`.
  2. **Zero-Sudo Hardware Rules:** Installs `/etc/udev/rules.d/99-revopoint-miraco.rules` (`VID 2207` USB autosuspend disabled + `/dev/ttyRelFar485` symlink).
  3. **Real-Time Scheduling & Network:** Installs `linux-lowlatency`, `@realtime` `SCHED_FIFO:80` + `mlockall`, static `192.168.56.1/24` UR12e RTDE NIC, and enables `laserbot-hmi.service` on boot.


