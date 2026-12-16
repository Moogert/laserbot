Using `sculta` (`sculta-mcp` or `sculta` CLI) and/or Autodesk Fusion MCP (`http://127.0.0.1:27182/mcp`), generate the parametric CAD models and URDF collision meshes for the **LaserBot End-of-Arm Tooling (EoAT)** in millimeters, aligned with `robotics-rt/urdf/bigboi_workcell.urdf.xacro`:

1. **Revopoint MIRACO Parametric Proxy (`miraco_proxy.step` & `miraco_proxy.stl`):**
   - Model the MIRACO chassis envelope (`200 mm W × 50 mm H × 110 mm D` tapered body with a `176 mm × 52 mm × 44 mm` front optical bar, `750 g` mass properties), bottom `1/4"-20` mounting boss, coaxial `24V` cross-polarized LED ring bezel, and a **`45 mm` rear USB-C strain-relief cable keep-out volume**.
2. **6061-T6 Aluminum EoAT Bracket & Pneumatic Blast Visor (`eoat_bracket.step` & `eoat_bracket.stl`):**
   - **Flange Base Plate:** `10 mm` thick 6061-T6 plate with `ISO 9409-1-50-4-M6` bolt pattern (`50 mm` PCD, `4× Ø6.4 mm` counterbored holes for McMaster `91292A135` + `1× Ø6.0 mm H7` dowel pin hole for McMaster `91595A332`).
   - **Laser Head Saddle:** Positions the RelFar `FWH20-DC30A-V4-T` (`0.96 kg`, `0.800 m` focal standoff) at `[0.0, +75.0, +110.0] mm` with a lower mounting tab for the pneumatic cross-jet air knife (`5779K108`).
   - **Ribbed Scanner Cradle:** Two `6 mm` triangular stiffening gussets supporting the MIRACO at `[+65.0, -85.0, +42.0] mm` with `12°` inward toe-in (plus a variant bracket for the `90°` side-turret orientation `[+85.0, -65.0, +55.0] mm`).
   - **Upward-Hinged Blast Visor:** `3 mm` matte-black anodized 6061-T6 visor hinged at the **upper edge** of the scanner bezel, actuated by a `12 mm` bore × `25 mm` stroke single-acting spring-return air cylinder (McMaster `6498K114` + `6072K11` M4 clevis) with a closed-seat reed switch mount (`6581K14`).
3. **Clearance Verification & Export:**
   - Run geometric clearance checks (`clearance(visor_open, laser_cone) >= 15 mm`, `clearance(miraco_proxy, relfar_head) >= 10 mm`) and export both analytic `.step` files (for Fusion machining drawings) and decimated binary `.stl` collision hulls (`< 5,000` triangles) into `robotics-rt/urdf/meshes/`.
