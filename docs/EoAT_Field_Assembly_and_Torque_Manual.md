# LaserBot `UR12e` EoAT â€” Field Assembly, BOM & Torque Manual

> [!IMPORTANT]
> **Total Verified Wrist Payload:** **`2.396 kg`** (`1.071 kg` machined `6061-T6` + stainless fasteners, `0.960 kg` RelFar `FWH20-DC30A-V4-T`, `0.365 kg` Revopoint MIRACO) at **`CoG = [+32.5, -11.2, +35.9 mm]`** in `UR12e` `tool0`. Enter these exact values in **PolyScope â†’ Installation â†’ General â†’ Payload** before enabling `Freedrive` or motion!

---

## 1. Visual Overview & CAD Reference Views


![Full UR12e Workcell with Articulated Triflex Dresspack, 360 mm Spring Retractor & 800.0 mm Laser Beam](cad/images/09_ur12e_workcell_with_dresspack_iso.png)

![Close-Up: DC-01 Forearm Split-Collars, 360 mm Spring-Retractor Rods, Bellmouth Trumpet & USB-C Harness](cad/images/08_dresspack_wrist_swan_neck_closeup.png)

![3D Exploded Fastener, Split-Clamp, Dowel & Hinge-Shaft Stackup (29 Bodies)](cad/images/04_eoat_exploded_assembly.png)

![Assembled EoAT â€” Split-Clamp Cap, Pinch Kerf, MIRACO Sled & Hinged Blast Visor](cad/images/01_eoat_assembled_iso.png)

![Bottom Mating View â€” ISO 9409-1-50-4-M6 Pilot Recess, Ã˜6 H7 Pin & Wrench Access Ports](cad/images/02_eoat_bottom_iso9409_flange.png)

![Rear Split-Clamp & R150 mm QBH Optical Fiber Strain-Relief Saddle](cad/images/03_eoat_split_clamp_qbh_closeup.png)


---

## 2. Bolt-Circle Star Sequence & Split-Clamp Kerf Diagram

![Bolt Star Sequence, Wrench Access & Split-Clamp Torque Schematic](cad/images/torque_star_sequence.svg)

---

## 3. Complete Physical Bill of Materials (CNC Stock + Fasteners)

### 3A. Machined `6061-T6` Aluminum Components (`docs/cad/`)

| Item | Component Name | Material / Finish | Raw Stock Size | Qty | Mass |
| :--- | :--- | :--- | :--- | :---: | :---: |
| **01** | `01_ISO9409_Wrist_Flange_Adapter` | `6061-T6` Clear Anodize | `Ã˜70 Ã— 18 mm` round bar | 1 | `89.7 g` |
| **02** | `02_EoAT_6061_Master_Bridge` | `6061-T6` Type-II Blue Anodize | `160 Ã— 215 Ã— 32 mm` plate | 1 | `429.7 g` |
| **03A** | `03A_RelFar_Split_Clamp_Lower` | `6061-T6` Black Anodize | `95 Ã— 55 Ã— 22 mm` bar | 1 | `98.4 g` |
| **03B** | `03B_RelFar_Split_Clamp_Cap_and_QBH` | `6061-T6` Clear Anodize (Smooth `R150`) | `95 Ã— 135 Ã— 45 mm` billet | 1 | `91.3 g` |
| **05** | `05_MIRACO_Bolted_Cradle_and_Solenoid` | `6061-T6` Black Anodize | `85 Ã— 80 Ã— 75 mm` billet | 1 | `238.3 g` |
| **07** | `07_FailClosed_Blast_Visor_Door` | `6061-T6` Gold/Amber Anodize | `180 Ã— 65 Ã— 18 mm` plate/sheet | 1 | `96.4 g` |

### 3B. Standard Fasteners, Pins & Mechatronic Hardware (`ISO` / Off-the-Shelf)

| Callout | Fastener / Hardware Specification | Standard / Spec | Drive / Tool | Location | Qty |
| :--- | :--- | :--- | :--- | :--- | :---: |
| **F-01** | `M6 Ã— 1.0 Ã— 20 mm` Socket Head Cap Screw | `ISO 4762` Class `12.9` or `A4-80` | `5.0 mm` Hex | Adapter â†’ `UR12e` `tool0` (`Ã˜50` BCD) | 4 |
| **P-01** | `Ã˜6.0 mm (m6) Ã— 14 mm` Hardened Dowel Pin | `ISO 8734` / `DIN 6325` `18-8` SS | Press / Slip | `0Â°` (`+25, 0 mm`) `tool0` clocking bore | 1 |
| **F-02** | `M5 Ã— 0.8 Ã— 16 mm` Socket Head Cap Screw | `ISO 4762` `A4-80` Stainless | `4.0 mm` Hex | Master Bridge â†’ Wrist Adapter (`Ã˜54` BCD) | 4 |
| **F-03** | `M5 Ã— 0.8 Ã— 30 mm` Socket Head Cap Screw | `ISO 4762` `A4-80` Stainless | `4.0 mm` Hex | Lower Split Saddle â†’ Bridge Rib Pads | 4 |
| **F-04** | `M5 Ã— 0.8 Ã— 45 mm` Socket Head Cap Screw | `ISO 4762` `A4-80` Stainless | `4.0 mm` Hex | Upper Split Cap â†’ Lower Saddle (Pinch) | 2 |
| **F-05** | `M5 Ã— 0.8 Ã— 16 mm` SHCS + Viton Washer | `ISO 4762` + `75A` Viton (`1.5 mm`) | `4.0 mm` Hex | MIRACO Sled Flange â†’ Master Bridge | 4 |
| **F-06** | `1/4"-20 UNC Ã— 5/8"` Captive Socket Screw | `ASME B18.3` `18-8` Stainless | `3/16"` Hex | Sled Underside â†’ MIRACO Tripod Boss | 1 |
| **P-02** | `Ã˜4.0 mm Ã— 14 mm` Stainless Locating Pin | `ISO 8734` `18-8` Stainless | Slip Fit | Sled â†’ MIRACO Anti-Rotation Bore | 1 |
| **P-03** | `Ã˜5.0 mm (g6) Ã— 92 mm` Ground Hinge Shaft | `ISO 2338` Precision Ground `303` SS | `DIN 6799` Clip | Blast Visor 3-Knuckle Hinge + `2Ã—` E-Clips | 1 |
| **E-01** | `24V DC` Spring-Return Linear/Rotary Solenoid | Continuous-Duty `100% ED`, `8â€“12 N` | `2Ã— M4 Ã— 10` | Rear Sled Boss (`DO_SCAN_SHUTTER`) | 1 |
| **E-02** | Normally-Open Magnetic Reed / Microswitch | `24V` Safety-Rated (`CN6.3/4` Loop) | `2Ã— M3 Ã— 8` | Visor Closed Stop (`DI_SHUTTER_CLOSED`) | 1 |
| **F-07** | `M16 Ã— 2.0 Ã— 65 mm` Base Anchor Bolts | `ISO 4014` Grade `10.9` + Nord-Lock | `24 mm` Socket | Robot Pedestal â†’ Steel Worktable / Slab | 4 |

---

## 4. Calibrated Torque & Threadlocker Specification Table

> [!CAUTION]
> **DO NOT OVERTORQUE `F-04` (RelFar Split-Clamp Pinch Bolts) or `F-06` (`1/4"-20` MIRACO Camera Bolt)!**
> Crushing the RelFar `FWH20` aluminum housing beyond **`3.5 NÂ·m`** can distort the internal dual-pendulum galvo bearing preload; exceeding **`2.2 NÂ·m`** on `1/4"-20` risks stripping the MIRACO's internal brass/magnesium tripod insert.

| Callout | Joint Interface | Thread | Threadlocker / Prep | Target Torque ($\text{N}\cdot\text{m}$) | Target Torque ($\text{in-lb}$ / $\text{ft-lb}$) | Tightening Pattern |
| :--- | :--- | :---: | :--- | :---: | :---: | :--- |
| **F-07** | Pedestal Base â†’ Optical Table | `M16 Ã— 2.0` | Nord-Lock Wedge Washer (Dry) | **`165 NÂ·m`** | `122 ft-lb` | `1 â†’ 3 â†’ 2 â†’ 4` Cross |
| **F-01** | Wrist Adapter â†’ `UR12e` `tool0` | `M6 Ã— 1.0` | **Loctite 243** (Blue, 1 drop) | **`9.5 NÂ·m`** | `84 in-lb` | **`1 â†’ 3 â†’ 2 â†’ 4` Star** (2 stages: `5 NÂ·m` â†’ `9.5 NÂ·m`) |
| **F-02** | Master Bridge â†’ Wrist Adapter | `M5 Ã— 0.8` | **Loctite 243** (Blue, 1 drop) | **`5.0 NÂ·m`** | `44 in-lb` | **`1 â†’ 3 â†’ 2 â†’ 4` Star** into 6061-T6 |
| **F-03** | Lower RelFar Saddle â†’ Bridge Ribs | `M5 Ã— 0.8` | **Loctite 243** (Blue, 1 drop) | **`5.0 NÂ·m`** | `44 in-lb` | Diagonal `X`-Pattern |
| **F-04** | **RelFar Split-Clamp Pinch Cap** | `M5 Ã— 0.8` | **Loctite 222** (Purple Low-Strength) | **`3.2 â€“ 3.5 NÂ·m`** | **`28 â€“ 31 in-lb`** | **Alternate L/R `Â½`-turn**; keep even `2.0 mm` kerf! |
| **F-05** | MIRACO Sled â†’ Master Bridge | `M5 Ã— 0.8` | **Loctite 243** + Viton Washer | **`4.2 NÂ·m`** | `37 in-lb` | Diagonal `X`-Pattern (do not extrude Viton) |
| **F-06** | **MIRACO `1/4"-20` Tripod Boss** | `1/4"-20` | **DRY** (Viton friction pad on sled) | **`2.0 â€“ 2.2 NÂ·m`** | **`18 â€“ 19 in-lb`** | Snug via bottom `Ã˜14 mm` wrench port |

---

## 5. Step-by-Step Shop-Floor Assembly Sequence

```mermaid
flowchart LR
    S1["1. Bench Sub-Assemble\nAdapter + Bridge (F-02)"] --> S2["2. Bolt Lower Saddle\n& MIRACO Sled (F-03, F-05)"]
    S2 --> S3["3. Hinge Blast Visor\nÃ˜5 Shaft + Spring + Reed"]
    S3 --> S4["4. Mount EoAT to UR12e\nPin P-01 + Star 4xM6 (F-01)"]
    S4 --> S5["5. Seat RelFar & QBH\nPinch Cap (F-04 @ 3.5 Nm)"]
    S5 --> S6["6. Mount MIRACO (F-06)\n& Run 8-Pose Hand-Eye"]
```

### Step 1 â€” Bench-Mate Wrist Adapter (`01`) to Master Bridge (`02`)
1. Clean all machined `6061-T6` mating faces with **99% isopropyl alcohol (IPA)** to remove cutting fluid and anodizing dust.
2. Seat `02_EoAT_6061_Master_Bridge` onto `01_ISO9409_Wrist_Flange_Adapter` (`Z = 14 mm` face), aligning the four **`Ã˜11.5 mm` wrench-access pass-through holes** directly over the `Ã˜11 mm` `M6` counterbores.
3. Apply one small drop of **Loctite 243 (Blue)** to the `4Ã— M5 Ã— 16 mm` screws (**`F-02`**) and torque in a **`1 â†’ 3 â†’ 2 â†’ 4` star pattern** to **`5.0 NÂ·m` (`44 in-lb`)**.

### Step 2 â€” Install Lower RelFar Saddle (`03A`) & MIRACO Bolted Sled (`05`)
1. Place `03A_RelFar_Split_Clamp_Lower` onto the two machined bridge rib pads (`Z = 44 mm`), install `4Ã— M5 Ã— 30 mm` SHCS (**`F-03`**) with **Loctite 243**, and torque diagonally to **`5.0 NÂ·m` (`44 in-lb`)**.
2. Place `1.5 mm` Viton damping washers under the `05_MIRACO_Bolted_Cradle` flange ears, thread `4Ã— M5 Ã— 16 mm` SHCS (**`F-05`**) with **Loctite 243**, and torque to **`4.2 NÂ·m` (`37 in-lb`)**.

### Step 3 â€” Assemble Fail-Closed Blast Visor (`07`), Torsion Spring & `CN6.3/4` Switch
1. Align the left and right outer knuckles of `07_FailClosed_Blast_Visor_Door` straddling the center knuckle of `05_MIRACO_Bolted_Cradle`.
2. Slide the **`Ã˜5.0 Ã— 92 mm` ground stainless shaft (`P-03`)** with a light film of **PTFE dry lube** (never wet grease, which traps laser ablation dust!) through all three knuckles and snap **`DIN 6799` E-clips** onto both shaft ends.
3. Hook the stainless return spring so that **with `0V` power (`E-Stop` or power loss), the visor snaps firmly to `0Â°` Closed**, closing the **`CN6.3/4` safety switch (`E-02`)**. Verify with a multimeter:
   * Visor **Closed (`0Â°`)** â†’ `CN6.Pin3` to `CN6.Pin4` = **`< 0.5 Î©` (CONTINUITY â€” Laser Permitted)**
   * Visor lifted **`> 3 mm`** â†’ **`OPEN CIRCUIT (RelFar `CN6` Hard-Locked OFF)`**

### Step 4 â€” Bolt Sub-Assembly onto `UR12e` `tool0` Wrist Flange
1. Put `UR12e` in ** Protective Stop / Servo-Locked Hold** at a comfortable chest-high wrist posture.
2. Insert the **`Ã˜6.0 Ã— 14 mm` clocking dowel pin (`P-01`)** into the `0Â°` (`+X`) H7 bore on `UR12e` `tool0`.
3. Mate the `Ã˜31.5 mm` female pilot recess of `01_ISO9409_Wrist_Flange_Adapter` flush onto the `UR12e` `tool0` boss (`0.00 mm` rockâ€”verify with a `0.05 mm` feeler gauge).
4. Pass a **`5.0 mm` hex bit** straight through the **`Ã˜11.5 mm` Master Bridge access ports** to tighten the `4Ã— M6 Ã— 20 mm` screws (**`F-01`**, **Loctite 243**) in two star passes:
   * **Snug Pass (`1 â†’ 3 â†’ 2 â†’ 4`):** `5.0 NÂ·m` (`44 in-lb`)
   * **Final Torque (`1 â†’ 3 â†’ 2 â†’ 4`):** **`9.5 NÂ·m` (`84 in-lb`)** â€” mark heads with **torque-seal paint** across cap-to-counterbore!

### Step 5 â€” Seat RelFar `FWH20` Laser Head (`04`) & `QBH` Fiber Without Disconnecting Optics
1. **Keep the factory `QBH` optical fiber mated to the gun** (never open a `QBH` quartz block in a dusty shop!). Lay a `0.5 mm` Kapton/silicone thermal liner strip in `03A_RelFar_Split_Clamp_Lower` and set the `RelFar FWH20` body into the open U-saddle so the copper nozzle tip projects **`110.0 mm`** ahead of `tool0`.
2. Place `03B_RelFar_Split_Clamp_Cap_and_QBH` over the gun, threading the `2Ã— M5 Ã— 45 mm` horizontal pinch bolts (**`F-04`**, **Loctite 222 Purple**).
3. Tighten left and right pinch bolts **alternating `Â½`-turn at a time** to **`3.2 â€“ 3.5 NÂ·m` (`28 â€“ 31 in-lb`)**, checking with a caliper/feeler that the **`2.0 mm` split kerf gap** stays parallel (`Â±0.15 mm`).
4. Dress the armored `QBH` fiber + `2Ã— Ã˜6 mm` chiller water lines + clean dry air (`CDA`) tube smoothly along the **`R150 mm` rear strain-relief saddle** and secure with Velcro/nylon P-clips (**never zip-tie an armored optical fiber tight!**), leaving a generous service loop across `UR12e` `J4â€“J6` tested across `Â±135Â°` wrist rotation.

### Step 6 â€” Mount Revopoint MIRACO (`06`) & Run 8-Pose Calibration
1. Seat the MIRACO onto `05_MIRACO_Bolted_Cradle` over the **`Ã˜4 mm` anti-rotation pin (`P-02`)**.
2. Insert a **`3/16"` Allen key** up through the **`Ã˜14 mm` bottom access port** in the Master Bridge and tighten the captive **`1/4"-20` screw (`F-06`, DRY)** to **`2.0 â€“ 2.2 NÂ·m` (`18 â€“ 19 in-lb`)**.
3. Connect the right-angle **USB-C 3.2 screw-locking cable**, set PolyScope payload (`2.40 kg`, `CoG = [+32.5, -11.2, +35.9 mm]`), and run the **8-Pose Eye-in-Hand Calibration (`CALIB` tab)** in the LaserBot HMI before first `Dry: RED` (`650 nm`) pointer verification!

---

## 6. Cable Management Dresspack & 3D Rotational Limit Simulation

> [!WARNING]
> **Critical Hardware Finding from 3D Elastic Simulation (`4,899` Wrist Postures):**
> A **rigid fixed clamp** on the forearm (`0 mm` stroke) fails across **`86.1%`** of wrist posturesâ€”either buckling the `2000W` `QBH` silica fiber below its **`150.0 mm` minimum bend radius** on inward `J6` rolls or yanking taut on outward `J6` rolls. Installing the **`360 mm`-stroke Forearm Spring Retractor (`DC-01`) + `115 mm` Overhead Bellmouth Trumpet** (`485 mm` behind `J4`) maintains a self-tensioned **`550â€“910 mm`** overhead swan-neck arch (`R_min = 193.9 mm` at nominal `q6 = 0Â°` and `+218 mm` clearance to the `2000W` laser cone).

![3D Elastic Umbilical Simulation â€” QBH Bend Radius, Retractor Stroke & Safe Joint Envelope](cad/images/07_cable_rotational_limits_simulation.svg)

### 6A. Dresspack Hardware Bill of Materials (`06_Dresspack_Clamps` & `07_Umbilicals`)

| Callout | Component | Spec / Equivalent COTS | Mounting Location & Torque | Qty |
| :--- | :--- | :--- | :--- | :---: |
| **DC-01** | Forearm Split-Collar Pair + `360 mm` Spring Retractor + PTFE Bellmouth Trumpet | `Ã˜96 mm` `PA12`/`6061` collars (`115 mm` riser) + `igus TR.RSP.40` twin fiberglass rods | `86 mm` & `345 mm` ahead of `J3` Elbow (`M5` pinch @ **`3.0 NÂ·m`**) | 1 set |
| **DC-02** | Upper-Arm Split-Collar Saddles + `igubal` Swivel Rings | `Ã˜116 mm` `PA12`/`6061` collars (`72 mm` lateral standoff) + `TRE.40` swivel | `22%` & `76%` along `612.7 mm` Upper Arm (`M5` @ **`3.0 NÂ·m`**) | 2 |
| **DC-03** | Pedestal Base Strain-Relief Bulkhead | `Ã˜230 mm` collar + flared anchor saddle | `Z = -450 mm` on pedestal (`M6` @ **`6.5 NÂ·m`**) | 1 |
| **CD-01** | Articulated Multi-Axis Laser Conduit | `igus Triflex R TRE.40` (`Ã˜34â€“40 mm`, mechanical **`R_min = 150 mm`** lock) | Houses armored `QBH` fiber + `2Ã— Ã˜8 mm` chiller water + `Ã˜6 mm` `CDA` | `3.2 m` |
| **CD-02** | Shielded Sensor & Safety Branch | `Ã˜10.5 mm` EMI-braided sleeve (`R_min = 45 mm`), routed **separate** from `2000W` power | Active screw-locking `USB-C 3.2` (`5 Gbps`) + `4-wire 24V` solenoid/reed | `3.4 m` |

### 6B. Enforced PolyScope & C++20 Planner Joint Rotational Limits

Enter these exact joint position limits in **PolyScope â†’ Installation â†’ Safety â†’ Joint Limits** (already synced into `robotics-rt/config/cell_config.json` and `ur12_kinematics_collision.hpp`):

| UR12e Joint | Factory UR Limit | **Enforced Dresspack Limit** | Limiting Physical Mechanism |
| :--- | :---: | :---: | :--- |
| **`J1` (Base Pan)** | `Â±360Â°` | **`-165Â°` to `+165Â°`** (`Â±2.880 rad`) | Prevents `CD-01` conduit wrapping around pedestal above `DC-03` bulkhead |
| **`J4` (Wrist 1 Pitch)** | `Â±360Â°` | **`-180Â°` to `-20Â°`** *(working band)* | Keeps EoAT `QBH` saddle oriented into overhead swan-neck hemisphere |
| **`J5` (Wrist 2 Bend)** | `Â±360Â°` | **`+11.5Â°` to `+137.5Â°`** (`[0.20, 2.40] rad`) | `< 11.5Â°` kinks `QBH` into forearm; **`> 137.5Â°` folds `QBH` below `R = 150 mm`** |
| **`J6` (Wrist 3 Roll â€” Co-Pointing)** | `Â±360Â°` | **`-135Â°` to `+135Â°` peak** (`Â±110Â°` cont.) | `360 mm` retractor hard stop (`910 mm` max payout) & `â‰¤ 180Â°/m` hose twist |
| **`J6` (`90Â°` Side-Turret Mode)** | `Â±360Â°` | **`Â±45Â°` effective zap window** | `90Â°` scan-to-zap index consumes `90Â°` of `135Â°` budget *(keep Co-Pointing default)* |


