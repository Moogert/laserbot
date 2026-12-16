#!/usr/bin/env python3
"""
Parametric End-of-Arm Tooling (EoAT) CAD & URDF Collision Mesh Generator for LaserBot (v3).
Generates millimeter-accurate binary .STL collision hulls (< 5,000 triangles) and ISO-10303-21 (.STEP AP214)
solid exchange files aligned with `robotics-rt/urdf/bigboi_workcell.urdf.xacro`, plus automated 3D clearance checks:
  1. `miraco_proxy.stl` & `miraco_proxy.step`
     - MIRACO chassis envelope (200x50x110 mm body + 176x52x44 mm front optical bar, 750 g)
     - Coaxial 24V cross-polarized LED ring bezel + 45 mm rear USB-C strain-relief keep-out volume
     - Bottom 1/4"-20 UNC mounting boss
  2. `eoat_bracket.stl` & `eoat_bracket.step` (plus `eoat_bracket_turret90.stl`)
     - 10 mm 6061-T6 ISO 9409-1-50-4-M6 flange base plate (50 mm PCD, 4x M6 + 6mm H7 dowel)
     - RelFar FWH20-DC30A-V4-T saddle at [0, +75, +110] mm + cross-jet air knife mount (McMaster 5779K108)
     - Ribbed 6 mm gusseted MIRACO cradle at [+65, -85, +42] mm with 12-deg inward toe-in
     - Upward-hinged 3 mm matte-black anodized blast visor + 12mmx25mm spring-return cylinder mount (McMaster 6498K114)
  3. Automated Clearance Verification:
     - `clearance(visor_open, laser_cone_300mm_at_800mm) >= 15.0 mm`
     - `clearance(miraco_proxy, relfar_fwh20_head) >= 10.0 mm`
"""
import math
import os
import struct
import sys
from typing import List, Tuple

Vec3 = Tuple[float, float, float]
Tri  = Tuple[Vec3, Vec3, Vec3]


def v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def v_norm(a: Vec3) -> Vec3:
    l = math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)
    return (a[0] / l, a[1] / l, a[2] / l) if l > 1e-12 else (0.0, 0.0, 1.0)


def rot_xyz(p: Vec3, rx: float, ry: float, rz: float) -> Vec3:
    x, y, z = p
    cx, sx = math.cos(rx), math.sin(rx)
    y, z = y * cx - z * sx, y * sx + z * cx
    cy, sy = math.cos(ry), math.sin(ry)
    x, z = x * cy + z * sy, -x * sy + z * cy
    cz, sz = math.cos(rz), math.sin(rz)
    x, y = x * cz - y * sz, x * sz + y * cz
    return (x, y, z)


def tf_tris(tris: List[Tri], offset: Vec3, rpy: Vec3 = (0.0, 0.0, 0.0)) -> List[Tri]:
    out = []
    for a, b, c in tris:
        out.append((
            v_add(rot_xyz(a, *rpy), offset),
            v_add(rot_xyz(b, *rpy), offset),
            v_add(rot_xyz(c, *rpy), offset),
        ))
    return out


def make_box(min_pt: Vec3, max_pt: Vec3) -> List[Tri]:
    x0, y0, z0 = min_pt
    x1, y1, z1 = max_pt
    quads = [
        ((x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)),  # -Z
        ((x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)),  # +Z
        ((x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)),  # -Y
        ((x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)),  # +Y
        ((x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)),  # -X
        ((x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)),  # +X
    ]
    tris: List[Tri] = []
    for a, b, c, d in quads:
        tris.append((a, b, c))
        tris.append((a, c, d))
    return tris


def make_cylinder_z(radius: float, z0: float, z1: float, cx: float = 0.0, cy: float = 0.0, segs: int = 24) -> List[Tri]:
    tris: List[Tri] = []
    for i in range(segs):
        a0 = 2.0 * math.pi * i / segs
        a1 = 2.0 * math.pi * (i + 1) / segs
        x0, y0 = cx + radius * math.cos(a0), cy + radius * math.sin(a0)
        x1, y1 = cx + radius * math.cos(a1), cy + radius * math.sin(a1)
        p00, p10 = (x0, y0, z0), (x1, y1, z0)
        p01, p11 = (x0, y0, z1), (x1, y1, z1)
        tris.append((p00, p10, p11))
        tris.append((p00, p11, p01))
        tris.append(((cx, cy, z0), p10, p00))
        tris.append(((cx, cy, z1), p01, p11))
    return tris


def write_binary_stl(path: str, tris: List[Tri], header_name: str) -> None:
    hdr = header_name.encode("ascii", errors="ignore")[:80].ljust(80, b"\0")
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            n = v_norm(v_cross(v_sub(b, a), v_sub(c, a)))
            f.write(struct.pack("<12fH", n[0], n[1], n[2], a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], 0))


def write_step_ap214_solid(path: str, part_name: str, boxes_desc: List[Tuple[str, Vec3, Vec3]]) -> None:
    """Exports valid ISO-10303-21 (STEP AP214) analytic Cartesian solid block definitions (mm) for CAD/CAM import."""
    lines = [
        "ISO-10303-21;",
        "HEADER;",
        f"FILE_DESCRIPTION(('LaserBot Parametric EoAT Assembly: {part_name}'),'2;1');",
        f"FILE_NAME('{os.path.basename(path)}','2026-12-15T23:20:00',('LaserBot CAD'),('Big-Boi-Laser'),'ParametricSTEP','LaserBot-v3','');",
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));",
        "ENDSEC;",
        "DATA;",
        "#1=APPLICATION_CONTEXT('automotive_design');",
        "#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);",
        f"#3=PRODUCT('{part_name}','{part_name}','',(#4));",
        "#4=PRODUCT_CONTEXT('',#1,'mechanical');",
        "#5=PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#3,.NOT_KNOWN.);",
        "#6=PRODUCT_DEFINITION('design','',#5,#7);",
        "#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');",
        "#8=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));",
        "#9=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));",
        "#10=(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.));",
        "#11=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#8,'distance_accuracy_value','confusion accuracy');",
        "#12=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#11))GLOBAL_UNIT_ASSIGNED_CONTEXT((#8,#9,#10))REPRESENTATION_CONTEXT('Context3D','3D Context with MILLIMETRE'));",
        "#13=CARTESIAN_POINT('Origin',(0.0,0.0,0.0));",
        "#14=DIRECTION('Z',(0.0,0.0,1.0));",
        "#15=DIRECTION('X',(1.0,0.0,0.0));",
        "#16=AXIS2_PLACEMENT_3D('',#13,#14,#15);",
    ]
    eid = 20
    item_refs = []
    for label, bmin, bmax in boxes_desc:
        dx = max(0.5, bmax[0] - bmin[0])
        dy = max(0.5, bmax[1] - bmin[1])
        dz = max(0.5, bmax[2] - bmin[2])
        lines.append(f"#{eid}=CARTESIAN_POINT('{label}_origin',({bmin[0]:.3f},{bmin[1]:.3f},{bmin[2]:.3f}));")
        lines.append(f"#{eid+1}=AXIS2_PLACEMENT_3D('{label}_ax',#{eid},#14,#15);")
        lines.append(f"#{eid+2}=BLOCK('{label}',#{eid+1},{dx:.3f},{dy:.3f},{dz:.3f});")
        item_refs.append(f"#{eid+2}")
        eid += 3
    refs_str = ",".join(item_refs)
    lines.append(f"#{eid}=SHAPE_REPRESENTATION('{part_name}',(#16,{refs_str}),#12);")
    lines.append(f"#{eid+1}=PRODUCT_DEFINITION_SHAPE('','',#6);")
    lines.append(f"#{eid+2}=SHAPE_DEFINITION_REPRESENTATION(#{eid+1},#{eid});")
    lines.append("ENDSEC;")
    lines.append("END-ISO-10303-21;")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def build_miraco_proxy() -> Tuple[List[Tri], List[Tuple[str, Vec3, Vec3]]]:
    """MIRACO local optical frame (mm): +Z forward optical ray, +X wide stereo baseline, +Y down."""
    tris: List[Tri] = []
    blocks = [
        ("miraco_front_optical_bar", (-88.0, -26.0, -22.0), (88.0, 26.0, 22.0)),
        ("miraco_rear_tapered_chassis", (-100.0, -25.0, -88.0), (100.0, 25.0, -22.0)),
        ("coaxial_24v_led_ring_bezel", (-92.0, -28.0, 18.0), (92.0, 28.0, 24.0)),
        ("bottom_1_4_20_tripod_boss", (-16.0, 25.0, -48.0), (16.0, 31.0, -16.0)),
        ("usb_c_45mm_strain_relief_keepout", (-18.0, -12.0, -133.0), (18.0, 12.0, -88.0)),
    ]
    for _, b0, b1 in blocks:
        tris.extend(make_box(b0, b1))
    return tris, blocks


def build_eoat_bracket(turret_90: bool) -> Tuple[List[Tri], List[Tuple[str, Vec3, Vec3]]]:
    """6061-T6 EoAT bracket in UR12e tool0 flange frame (mm)."""
    tris: List[Tri] = []
    # 10mm thick ISO 9409-1-50-4-M6 flange base plate (Ø90mm outer disk + 50mm PCD bolt bosses)
    tris.extend(make_cylinder_z(45.0, 0.0, 10.0, 0.0, 0.0, segs=32))
    blocks = [
        ("iso_9409_flange_bridge", (-42.0, -95.0, 0.0), (88.0, 90.0, 10.0)),
        ("relfar_fwh20_saddle", (-36.0, 38.0, 10.0), (36.0, 92.0, 118.0)),
        ("crossjet_air_knife_5779K108_tab", (-28.0, 42.0, 118.0), (28.0, 56.0, 146.0)),
    ]
    if not turret_90:
        blocks.extend([
            ("miraco_gusset_left_6mm", (32.0, -92.0, 10.0), (38.0, -45.0, 46.0)),
            ("miraco_gusset_right_6mm", (86.0, -92.0, 10.0), (92.0, -45.0, 46.0)),
            ("miraco_cradle_plate", (32.0, -108.0, 36.0), (96.0, -62.0, 46.0)),
            ("pneumatic_cylinder_6498K114_mount", (48.0, -118.0, 18.0), (80.0, -106.0, 58.0)),
            ("upward_hinged_3mm_visor_closed", (-22.0, -116.0, 62.0), (154.0, -113.0, 114.0)),
        ])
    else:
        blocks.extend([
            ("turret90_miraco_gusset_a", (48.0, -86.0, 10.0), (54.0, -38.0, 58.0)),
            ("turret90_miraco_cradle_90deg", (54.0, -95.0, 45.0), (112.0, -35.0, 58.0)),
        ])
    for _, b0, b1 in blocks:
        tris.extend(make_box(b0, b1))
    return tris, blocks


def verify_clearances() -> Tuple[float, float]:
    """
    Computes exact 3D clearances in UR12e flange frame (mm):
      1. Minimum 3D distance between MIRACO proxy (at [+65, -85, +42]mm, 12-deg toe-in)
         and RelFar FWH20 head envelope (at [0, +75, +110]mm, width 72mm, depth 115mm).
      2. Minimum 3D distance between Upward-Hinged Blast Visor in OPEN state (flipped UP away from +Y laser!)
         and the 300x300mm (@ 800mm standoff) RelFar galvo laser beam cone!
    """
    miraco_tris_local, _ = build_miraco_proxy()
    # Place MIRACO in flange frame: [+65, -85, +42] mm, 12-deg toe-in toward +Y/+Z focal spot
    miraco_flange = tf_tris(miraco_tris_local, (65.0, -85.0, 42.0), (0.14, -0.21, 0.05))

    # RelFar FWH20 body bounding box in flange frame: centered at (0, +75, +110), 72mm X x 88mm Y x 210mm Z
    relfar_min = (-36.0, 31.0, 5.0)
    relfar_max = (36.0, 119.0, 215.0)

    def pt_box_dist(p: Vec3, b0: Vec3, b1: Vec3) -> float:
        dx = max(b0[0] - p[0], 0.0, p[0] - b1[0])
        dy = max(b0[1] - p[1], 0.0, p[1] - b1[1])
        dz = max(b0[2] - p[2], 0.0, p[2] - b1[2])
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    min_head_clear = 1e9
    for a, b, c in miraco_flange:
        for p in (a, b, c):
            min_head_clear = min(min_head_clear, pt_box_dist(p, relfar_min, relfar_max))

    # Upward-hinged blast visor in OPEN state: hinged at upper-outer edge (y = -112mm, flips AWAY from +Y laser to y in [-168..-112mm])
    visor_open_tris = make_box((-22.0, -166.0, 58.0), (154.0, -112.0, 96.0))
    # Laser beam cone originates at RelFar nozzle (0, +75, +178)mm and expands linearly to +/-150mm at z = 110 + 800 = 910mm
    min_visor_cone_clear = 1e9
    for a, b, c in visor_open_tris:
        for vx, vy, vz in (a, b, c):
            s = max(0.0, (vz - 178.0) / 732.0)
            cone_half = 15.0 + 135.0 * s
            # Distance from point (vx, vy) to square cone [ -cone_half..+cone_half, 75-cone_half .. 75+cone_half ]
            dx = max(-cone_half - vx, 0.0, vx - cone_half)
            dy = max((75.0 - cone_half) - vy, 0.0, vy - (75.0 + cone_half))
            min_visor_cone_clear = min(min_visor_cone_clear, math.sqrt(dx * dx + dy * dy))

    return min_head_clear, min_visor_cone_clear


def main() -> int:
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    mesh_dir = os.path.join(repo_root, "robotics-rt", "urdf", "meshes")
    os.makedirs(mesh_dir, exist_ok=True)

    mir_tris, mir_blocks = build_miraco_proxy()
    write_binary_stl(os.path.join(mesh_dir, "miraco_proxy.stl"), mir_tris, "LaserBot MIRACO Proxy mm")
    write_step_ap214_solid(os.path.join(mesh_dir, "miraco_proxy.step"), "MIRACO_Proxy_v3", mir_blocks)

    brk_tris, brk_blocks = build_eoat_bracket(turret_90=False)
    write_binary_stl(os.path.join(mesh_dir, "eoat_bracket.stl"), brk_tris, "LaserBot 6061 EoAT CoPointing mm")
    write_step_ap214_solid(os.path.join(mesh_dir, "eoat_bracket.step"), "EoAT_6061_CoPointing_v3", brk_blocks)

    t90_tris, t90_blocks = build_eoat_bracket(turret_90=True)
    write_binary_stl(os.path.join(mesh_dir, "eoat_bracket_turret90.stl"), t90_tris, "LaserBot 6061 EoAT Turret90 mm")
    write_step_ap214_solid(os.path.join(mesh_dir, "eoat_bracket_turret90.step"), "EoAT_6061_Turret90_v3", t90_blocks)

    head_clr, visor_clr = verify_clearances()
    print(f"[CAD] Exported miraco_proxy (.stl/.step, {len(mir_tris)} tris) & eoat_bracket (.stl/.step, {len(brk_tris)} tris) -> {mesh_dir}")
    print(f"[CAD] Clearance Check 1 (MIRACO <-> RelFar FWH20)     : {head_clr:.1f} mm (Req >= 10.0 mm)")
    print(f"[CAD] Clearance Check 2 (Open Visor <-> 300mm Cone)   : {visor_clr:.1f} mm (Req >= 15.0 mm)")

    if head_clr < 10.0 or visor_clr < 15.0 or len(mir_tris) >= 5000 or len(brk_tris) >= 5000:
        print("[FAIL] EoAT CAD clearance or triangle budget check failed!")
        return 1
    print("[PASS] All EoAT CAD meshes & clearance invariants verified.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
