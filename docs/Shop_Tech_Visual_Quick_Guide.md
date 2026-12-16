# LaserBot — Shop-Tech Visual Quick-Build Guide

> [!CAUTION]
> **3 GOLDEN SAFETY RULES BEFORE YOU START:**
> 1. **Laser Power Breaker OFF** until the whole build and 30-second Beep Test are finished.
> 2. **NEVER unplug the thick orange fiber cable** from the back of the laser gun (shop dust ruins the glass!).
> 3. **Wear Green Laser Safety Glasses (`OD7+`)** anytime the laser key switch is turned ON.

---

## 1. Tools & Bolt Cheat Sheet (Only 3 Wrenches Needed!)

Grab a **`5 mm`**, **`4 mm`**, and **`3/16 inch`** Allen key, **Blue Loctite 243**, **Purple Loctite 222**, and an **inch-pound (`in-lb`) torque wrench**:

![Wrench, Loctite & Torque Cheat Sheet](cad/images/11_simple_bolt_and_wrench_chart.svg)

---

## 2. Picture Walkthrough — How All Parts Fit Together

Flip through the 6 pictures below while you build:

````carousel
![Slide 1 — Exploded View: How the Plates, Laser Clamp & Camera Visor Stack](cad/images/04_eoat_exploded_assembly.png)
<!-- slide -->
![Slide 2 — Bottom View: Round Silver Wrist Adapter + 4x M6 Robot Bolts](cad/images/02_eoat_bottom_iso9409_flange.png)
<!-- slide -->
![Slide 3 — Laser Gun 2-Piece Split Clamp: Drop Gun In — Never Unplug Fiber!](cad/images/03_eoat_split_clamp_qbh_closeup.png)
<!-- slide -->
![Slide 4 — Finished Head Ready to Bolt onto Robot Wrist](cad/images/01_eoat_assembled_iso.png)
<!-- slide -->
![Slide 5 —Overhead Cable Loop & Yellow Trumpet (No Tight Bends!)](cad/images/08_dresspack_wrist_swan_neck_closeup.png)
<!-- slide -->
![Slide 6 — Full Robot Cell with Arm Collars & Spring Slider](cad/images/09_ur12e_workcell_with_dresspack_iso.png)
````

---

## 3. 6-Step Bench & Robot Build

### Step 1 — Build the Aluminum Plate & Camera Door on Your Bench
* Bolt the **silver round adapter** under the **Y-shaped main plate** (`4× M5`, `4 mm` key, **Blue Loctite**, **`49 in-lb`**).
* Bolt the **lower laser saddle** (left side) and **camera cradle** on black rubber washers (right side, **`37 in-lb`**).
* Slide the **stainless hinge pin** through the **black flip-door** + spring so the door **snaps shut on its own**. *(Dry Teflon spray only — no sticky grease!)*

### Step 2 — Bolt the Plate onto the Robot Wrist (Star Pattern!)
* Push the small **`6 mm` silver pin** into the alignment hole on the robot wrist so it can only sit one way.
* Hold the plate flat against the wrist, poke your **`5 mm` Allen bit straight through the 4 round access holes**, and tighten the **`4× M6` bolts** (**Blue Loctite**) in an **X-pattern like car lug nuts** (`1 → 3 → 2 → 4`) to **`84 in-lb`**:

![Star Tightening Order (1 -> 3 -> 2 -> 4)](cad/images/torque_star_sequence.svg)

### Step 3 — Drop In the Laser Gun (Leave the Orange Fiber Attached!)
* Set the laser gun into the U-cradle so the copper tip sticks out **`4-3/8 inches` (`110 mm`)** past the wrist.
* Put the **top clamp cap** on with the **`2× long M5` bolts** (`4 mm` key, **Purple Loctite**). Tighten left and right **a half-turn at a time** to **`30 in-lb`** so the gap stays even on both sides.

### Step 4 — Bolt On the MIRACO Camera (**NO LOCTITE!**)
* Set the camera onto the right cradle over the tiny anti-spin pin.
* Reach up from underneath with your **`3/16 inch` Allen key** and snug the **`1/4"-20` bolt DRY** to **`18 in-lb`** *(finger-snug — do NOT overtighten plastic/magnesium threads!)*.

### Step 5 — Clamp the Cable Collars & Spring Slider onto the Arm
* Clamp the **spring slider + yellow bellmouth trumpet** onto the forearm (`26 in-lb`).
* Route the **thick laser hose** smoothly through the yellow trumpet in a wide loop (**never bend tighter than a basketball / `6"` radius — and use Velcro straps, never tight zip-ties!**).
* Run the **thin camera USB-C cable** down the **opposite side of the arm** and tighten its thumbscrew into the camera.

---

## 4. Plug-and-Play Wire Hookup & 30-Second Beep Test

Follow the 6 color wires below, then run the **30-Second Multimeter Beep Test** at the bottom before turning on power:

![Plug-and-Play Color Wire Hookup & Beep Test](cad/images/12_simple_color_wire_hookup.svg)

---

## 5. First-Time Startup (USB Stick + Spotted Ring Board)

![4-Step Startup: USB Stick + Spotted Ring Board](cad/images/13_simple_usb_and_calib_steps.svg)

1. **Robot Tablet Weight Setting:** On the robot touchscreen (`Installation → Payload`), type **`2.40 kg`**.
2. **Calibrate (`CALIB` Tab):** Take the spotted black board **out of its clear plastic bag**, clamp it flat on the table, click **`Auto-Lock 24 Rings`**, then **`8-Pose AX=XB`**.
3. **Red-Dot Aim Check:** Flip **`Mode: DRY RED`** ON (harmless red laser pointer), jog the red dot onto the **4 corner rings**, click **`Save to Config`**, and test-trace a scrap rusty steel piece before your first live zap!
