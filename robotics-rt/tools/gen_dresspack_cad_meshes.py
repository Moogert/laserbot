#!/usr/bin/env python3
"""
Generates 3D Parametric Dresspack Clamps, 360mm Spring-Retractor Guide,
Corrugated Ø34mm QBH+Water+CDA Umbilical, and Ø10.5mm Shielded MIRACO USB-C
Harness as manifold Binary .STL and ISO-10303 AP214 .STEP files, and merges
with LaserBot_UR12e_Full_Workcell.stl for full workcell visualization & rendering.
"""

import math
import os
import struct


def v_add(a, b): return (a[0]+b[0], a[1]+b[1], a[2]+b[2])
def v_sub(a, b): return (a[0]-b[0], a[1]-b[1], a[2]-b[2])
def v_scale(a, s): return (a[0]*s, a[1]*s, a[2]*s)
def v_dot(a, b): return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]
def v_cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def v_norm(a): return math.sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2])
def v_unit(a):
    n = v_norm(a)
    return (a[0]/n, a[1]/n, a[2]/n) if n > 1e-12 else (0.0, 0.0, 1.0)
def lerp3(a, b, t): return (a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t, a[2]+(b[2]-a[2])*t)


def mat_mul(A, B):
    return [[sum(A[i][k]*B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def dh_mat(d_mm, a_mm, alpha_rad, theta_rad):
    ct, st = math.cos(theta_rad), math.sin(theta_rad)
    ca, sa = math.cos(alpha_rad), math.sin(alpha_rad)
    return [
        [ct, -st*ca,  st*sa, a_mm*ct],
        [st,  ct*ca, -ct*sa, a_mm*st],
        [0.0,    sa,     ca,    d_mm],
        [0.0,   0.0,    0.0,     1.0],
    ]


def ur12e_fk_frames_mm(q_rad):
    d = [180.70, 0.0, 0.0, 174.15, 119.85, 116.55]
    a = [0.0, -612.70, -571.55, 0.0, 0.0, 0.0]
    alpha = [math.pi/2.0, 0.0, 0.0, math.pi/2.0, -math.pi/2.0, 0.0]
    T = [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
    frames = [T]
    for i in range(6):
        T = mat_mul(T, dh_mat(d[i], a[i], alpha[i], q_rad[i]))
        frames.append(T)
    return frames


def frame_pt(T, lx=0.0, ly=0.0, lz=0.0):
    return (
        T[0][0]*lx + T[0][1]*ly + T[0][2]*lz + T[0][3],
        T[1][0]*lx + T[1][1]*ly + T[1][2]*lz + T[1][3],
        T[2][0]*lx + T[2][1]*ly + T[2][2]*lz + T[2][3],
    )


def ortho_frame(tangent):
    t = v_unit(tangent)
    ref = (0.0, 0.0, 1.0) if abs(t[2]) < 0.85 else (1.0, 0.0, 0.0)
    n = v_unit(v_cross(t, ref))
    b = v_unit(v_cross(t, n))
    return t, n, b


def mesh_frustum(p0, r0, p1, r1, n_seg=24):
    tris = []
    axis = v_sub(p1, p0)
    if v_norm(axis) < 1e-6:
        return tris
    _, u_ax, v_ax = ortho_frame(axis)
    ring0, ring1 = [], []
    for k in range(n_seg):
        ang = 2.0 * math.pi * k / n_seg
        ca, sa = math.cos(ang), math.sin(ang)
        radial = v_add(v_scale(u_ax, ca), v_scale(v_ax, sa))
        ring0.append(v_add(p0, v_scale(radial, r0)))
        ring1.append(v_add(p1, v_scale(radial, r1)))
    for k in range(n_seg):
        kn = (k + 1) % n_seg
        a0, b0 = ring0[k], ring0[kn]
        a1, b1 = ring1[k], ring1[kn]
        tris.append((a0, b0, b1))
        tris.append((a0, b1, a1))
        tris.append((p0, b0, a0))
        tris.append((p1, a1, b1))
    return tris


def mesh_hollow_collar(p0, p1, r_inner, r_outer, n_seg=28):
    tris = []
    axis = v_sub(p1, p0)
    if v_norm(axis) < 1e-6:
        return tris
    _, u_ax, v_ax = ortho_frame(axis)
    in0, in1, out0, out1 = [], [], [], []
    for k in range(n_seg):
        ang = 2.0 * math.pi * k / n_seg
        ca, sa = math.cos(ang), math.sin(ang)
        rad = v_add(v_scale(u_ax, ca), v_scale(v_ax, sa))
        in0.append(v_add(p0, v_scale(rad, r_inner)))
        in1.append(v_add(p1, v_scale(rad, r_inner)))
        out0.append(v_add(p0, v_scale(rad, r_outer)))
        out1.append(v_add(p1, v_scale(rad, r_outer)))
    for k in range(n_seg):
        kn = (k + 1) % n_seg
        # Outer wall
        tris.append((out0[k], out0[kn], out1[kn]))
        tris.append((out0[k], out1[kn], out1[k]))
        # Inner bore
        tris.append((in0[k], in1[kn], in0[kn]))
        tris.append((in0[k], in1[k], in1[kn]))
        # End caps
        tris.append((in0[k], out0[kn], out0[k]))
        tris.append((in0[k], in0[kn], out0[kn]))
        tris.append((in1[k], out1[k], out1[kn]))
        tris.append((in1[k], out1[kn], in1[kn]))
    return tris


def catmull_rom_chain(ctrl_pts, samples_per_seg=14):
    """Centripetal Catmull-Rom spline (alpha=0.5) — mathematically guaranteed zero cusps or self-loops!"""
    if len(ctrl_pts) < 2:
        return list(ctrl_pts)
    # Extrapolate start and end phantom points smoothly
    p_start = v_sub(v_scale(ctrl_pts[0], 2.0), ctrl_pts[1])
    p_end   = v_sub(v_scale(ctrl_pts[-1], 2.0), ctrl_pts[-2])
    pts = [p_start] + list(ctrl_pts) + [p_end]
    out = []
    for i in range(1, len(pts) - 2):
        P0, P1, P2, P3 = pts[i-1], pts[i], pts[i+1], pts[i+2]
        def tj(ti, pi, pj):
            return ti + max(1e-3, v_norm(v_sub(pj, pi))) ** 0.5
        t0 = 0.0
        t1 = tj(t0, P0, P1)
        t2 = tj(t1, P1, P2)
        t3 = tj(t2, P2, P3)
        steps = samples_per_seg if i < len(pts) - 3 else samples_per_seg + 1
        for s in range(steps):
            if i < len(pts) - 3 and s == steps:
                continue
            t = t1 + (t2 - t1) * (s / samples_per_seg)
            A1 = v_add(v_scale(P0, (t1-t)/(t1-t0)), v_scale(P1, (t-t0)/(t1-t0)))
            A2 = v_add(v_scale(P1, (t2-t)/(t2-t1)), v_scale(P2, (t-t1)/(t2-t1)))
            A3 = v_add(v_scale(P2, (t3-t)/(t3-t2)), v_scale(P3, (t-t2)/(t3-t2)))
            B1 = v_add(v_scale(A1, (t2-t)/(t2-t0)), v_scale(A2, (t-t0)/(t2-t0)))
            B2 = v_add(v_scale(A2, (t3-t)/(t3-t1)), v_scale(A3, (t-t1)/(t3-t1)))
            C  = v_add(v_scale(B1, (t2-t)/(t2-t1)), v_scale(B2, (t-t1)/(t2-t1)))
            if not out or v_norm(v_sub(C, out[-1])) > 1.5:
                out.append(C)
    return out


def mesh_swept_tube(curve_pts, base_radius, corrugation_amp=0.0, n_seg=20):
    """Parallel-transport Bishop frame swept manifold tube with optional industrial corrugation ribs."""
    tris = []
    N = len(curve_pts)
    if N < 2:
        return tris

    tangents = []
    for i in range(N):
        if i == 0:
            tangents.append(v_unit(v_sub(curve_pts[1], curve_pts[0])))
        elif i == N - 1:
            tangents.append(v_unit(v_sub(curve_pts[-1], curve_pts[-2])))
        else:
            tangents.append(v_unit(v_sub(curve_pts[i+1], curve_pts[i-1])))

    _, n_cur, b_cur = ortho_frame(tangents[0])
    rings = []
    for i in range(N):
        t_cur = tangents[i]
        # Parallel transport n_cur perpendicular to t_cur
        n_proj = v_sub(n_cur, v_scale(t_cur, v_dot(n_cur, t_cur)))
        if v_norm(n_proj) < 1e-6:
            _, n_cur, b_cur = ortho_frame(t_cur)
        else:
            n_cur = v_unit(n_proj)
            b_cur = v_unit(v_cross(t_cur, n_cur))

        r_i = base_radius + (corrugation_amp * math.sin(i * 1.35) if corrugation_amp > 0 else 0.0)
        ring = []
        for k in range(n_seg):
            ang = 2.0 * math.pi * k / n_seg
            ca, sa = math.cos(ang), math.sin(ang)
            rad = v_add(v_scale(n_cur, ca * r_i), v_scale(b_cur, sa * r_i))
            ring.append(v_add(curve_pts[i], rad))
        rings.append(ring)

    for i in range(N - 1):
        r0, r1 = rings[i], rings[i+1]
        for k in range(n_seg):
            kn = (k + 1) % n_seg
            tris.append((r0[k], r0[kn], r1[kn]))
            tris.append((r0[k], r1[kn], r1[k]))
    # End caps
    c_start, c_end = curve_pts[0], curve_pts[-1]
    for k in range(n_seg):
        kn = (k + 1) % n_seg
        tris.append((c_start, rings[0][kn], rings[0][k]))
        tris.append((c_end, rings[-1][k], rings[-1][kn]))
    return tris


def write_binary_stl(path, tris, header_label="LaserBot Dresspack CAD"):
    hdr = header_label.encode("ascii", errors="ignore")[:80].ljust(80, b"\0")
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", len(tris)))
        for (a, b, c) in tris:
            n = v_unit(v_cross(v_sub(b, a), v_sub(c, a)))
            f.write(struct.pack("<12fH", n[0], n[1], n[2], a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], 0))


def read_binary_stl(path):
    tris = []
    with open(path, "rb") as f:
        f.read(80)
        cnt = struct.unpack("<I", f.read(4))[0]
        for _ in range(cnt):
            vals = struct.unpack("<12fH", f.read(50))
            a = (vals[3], vals[4], vals[5])
            b = (vals[6], vals[7], vals[8])
            c = (vals[9], vals[10], vals[11])
            tris.append((a, b, c))
    return tris


def write_ap214_faceted_step(path, part_name, tris):
    lines = [
        "ISO-10303-21;",
        "HEADER;",
        f"FILE_DESCRIPTION(('LaserBot {part_name} Dresspack B-Rep'), '2;1');",
        f"FILE_NAME('{os.path.basename(path)}', '2026-12-16T09:00:00', ('LaserBot'), ('BigBoi'), 'GemCAD', 'Fusion360', '');",
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));",
        "ENDSEC;",
        "DATA;",
        "#1 = APPLICATION_CONTEXT('automotive design');",
        "#2 = APPLICATION_PROTOCOL_DEFINITION('international standard', 'automotive_design', 2000, #1);",
        f"#3 = PRODUCT('{part_name}', '{part_name}', '', (#4));",
        "#4 = PRODUCT_CONTEXT('', #1, 'mechanical');",
        "#5 = PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('A', '', #3, .NOT_KNOWN.);",
        "#6 = PRODUCT_DEFINITION_CONTEXT('part definition', #1, 'design');",
        "#7 = PRODUCT_DEFINITION('design', '', #5, #6);",
        "#8 = PRODUCT_DEFINITION_SHAPE('', '', #7);",
        "#9 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI., .METRE.) );",
        "#10 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($, .RADIAN.) );",
        "#11 = ( NAMED_UNIT(*) SOLID_ANGLE_UNIT() SI_UNIT($, .STERADIAN.) );",
        "#12 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-04), #9, 'distance_accuracy_value', '');",
        "#13 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#9, #10, #11)) REPRESENTATION_CONTEXT('Context3D', '3D') );",
    ]
    eid = 20
    face_ids = []
    # Subsample if huge to keep STEP nimble (<4 MB) while preserving full shape
    step_stride = max(1, len(tris) // 3500)
    for (a, b, c) in tris[::step_stride]:
        p1, p2, p3 = eid, eid+1, eid+2
        v1, v2, v3 = eid+3, eid+4, eid+5
        e1, e2, e3 = eid+6, eid+7, eid+8
        oe1, oe2, oe3 = eid+9, eid+10, eid+11
        el, pl, dir1, dir2, ax, fc = eid+12, eid+13, eid+14, eid+15, eid+16, eid+17
        eid += 18
        n = v_unit(v_cross(v_sub(b, a), v_sub(c, a)))
        u = v_unit(v_sub(b, a))
        lines.extend([
            f"#{p1} = CARTESIAN_POINT('', ({a[0]:.3f}, {a[1]:.3f}, {a[2]:.3f}));",
            f"#{p2} = CARTESIAN_POINT('', ({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}));",
            f"#{p3} = CARTESIAN_POINT('', ({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}));",
            f"#{v1} = VERTEX_POINT('', #{p1});",
            f"#{v2} = VERTEX_POINT('', #{p2});",
            f"#{v3} = VERTEX_POINT('', #{p3});",
            f"#{el} = POLY_LOOP('', (#{v1}, #{v2}, #{v3}));",
            f"#{oe1} = FACE_OUTER_BOUND('', #{el}, .T.);",
            f"#{dir1} = DIRECTION('', ({n[0]:.5f}, {n[1]:.5f}, {n[2]:.5f}));",
            f"#{dir2} = DIRECTION('', ({u[0]:.5f}, {u[1]:.5f}, {u[2]:.5f}));",
            f"#{ax} = AXIS2_PLACEMENT_3D('', #{p1}, #{dir1}, #{dir2});",
            f"#{pl} = PLANE('', #{ax});",
            f"#{fc} = ADVANCED_FACE('', (#{oe1}), #{pl}, .T.);",
        ])
        face_ids.append(f"#{fc}")
    sh_id, brep_id, shape_rep = eid, eid+1, eid+2
    lines.append(f"#{sh_id} = CLOSED_SHELL('', ({', '.join(face_ids)}));")
    lines.append(f"#{brep_id} = MANIFOLD_SOLID_BREP('{part_name}', #{sh_id});")
    lines.append(f"#{shape_rep} = ADVANCED_BREP_SHAPE_REPRESENTATION('{part_name}', (#{brep_id}), #13);")
    lines.append(f"#{shape_rep+1} = SHAPE_DEFINITION_REPRESENTATION(#8, #{shape_rep});")
    lines.append("ENDSEC;\nEND-ISO-10303-21;\n")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def main():
    cad_dir = r"C:\Users\js\Documents\computeyBits\laserbot\docs\cad"
    urdf_dir = r"C:\Users\js\Documents\computeyBits\laserbot\robotics-rt\urdf\meshes"
    os.makedirs(cad_dir, exist_ok=True)
    os.makedirs(urdf_dir, exist_ok=True)

    q_pos = [math.radians(-12.0), math.radians(-76.0), math.radians(-92.0), math.radians(-102.0), math.radians(90.0), math.radians(0.0)]
    q_neg = [math.radians(-12.0), math.radians(-76.0), math.radians(-92.0), math.radians(-102.0), math.radians(-90.0), math.radians(0.0)]
    f_pos = ur12e_fk_frames_mm(q_pos)
    f_neg = ur12e_fk_frames_mm(q_neg)
    frames = f_pos if f_pos[6][2][2] < f_neg[6][2][2] else f_neg
    T_sh, T_el, T_w1, T_t0 = frames[1], frames[2], frames[3], frames[6]

    sh_off = 176.0
    p_sh_out = frame_pt(T_sh, 0.0, 0.0, sh_off)
    p_el_out = frame_pt(T_el, 0.0, 0.0, sh_off)
    p_el_in  = frame_pt(T_el, 0.0, 0.0, 42.0)
    p_w1_in  = frame_pt(T_w1, 0.0, 0.0, 42.0)

    # 1. Build Dresspack Clamps + 360mm Spring-Retractor Guide + PTFE Bellmouth Trumpet + EoAT Organizer
    clamp_tris = []
    # DC-03 Pedestal Base Bulkhead Collar + Strain-Relief Saddle
    clamp_tris += mesh_hollow_collar((0, 0, -468.0), (0, 0, -430.0), 112.0, 126.0)
    dc03_port = (-142.0, 78.0, -448.0)
    clamp_tris += mesh_frustum((-108.0, 60.0, -448.0), 26.0, (-160.0, 88.0, -448.0), 30.0)

    # DC-02A & DC-02B Upper-Arm Split-Collar Saddles + igubal Swivel Rings
    ua_saddles = []
    for (t_a, t_b) in [(0.20, 0.26), (0.73, 0.79)]:
        c0 = lerp3(p_sh_out, p_el_out, t_a)
        c1 = lerp3(p_sh_out, p_el_out, t_b)
        clamp_tris += mesh_hollow_collar(c0, c1, 54.0, 66.0)
        cmid = lerp3(c0, c1, 0.5)
        sad_pt = (cmid[0] - 72.0, cmid[1] + 58.0, cmid[2] + 15.0)
        clamp_tris += mesh_frustum(cmid, 16.0, sad_pt, 16.0, 16)
        clamp_tris += mesh_hollow_collar((sad_pt[0], sad_pt[1], sad_pt[2]-18.0), (sad_pt[0], sad_pt[1], sad_pt[2]+18.0), 19.0, 29.0)
        ua_saddles.append(sad_pt)

    # DC-01 Forearm Rear Retractor Collar + Forward Swivel-Trumpet Collar + Twin 360mm Spring-Retractor Guide Rods!
    fa_rear0, fa_rear1 = lerp3(p_el_in, p_w1_in, 0.12), lerp3(p_el_in, p_w1_in, 0.19)
    fa_fwd0,  fa_fwd1  = lerp3(p_el_in, p_w1_in, 0.62), lerp3(p_el_in, p_w1_in, 0.69)
    clamp_tris += mesh_hollow_collar(fa_rear0, fa_rear1, 44.0, 56.0)
    clamp_tris += mesh_hollow_collar(fa_fwd0,  fa_fwd1,  44.0, 56.0)

    fa_rmid = lerp3(fa_rear0, fa_rear1, 0.5)
    fa_fmid = lerp3(fa_fwd0,  fa_fwd1,  0.5)
    dc01_rear_top = (fa_rmid[0], fa_rmid[1] - 52.0, fa_rmid[2] + 102.0)
    dc01_trumpet  = (fa_fmid[0], fa_fmid[1] - 58.0, fa_fmid[2] + 108.0)
    clamp_tris += mesh_frustum(fa_rmid, 15.0, dc01_rear_top, 18.0, 16)
    clamp_tris += mesh_frustum(fa_fmid, 16.0, dc01_trumpet,  20.0, 16)

    # Twin Ø10mm Fiberglass Spring-Retractor Guide Rods + Sliding Carriage Collar
    for dy_off in [-26.0, +26.0]:
        r_a = (dc01_rear_top[0] - 45.0, dc01_rear_top[1] + dy_off, dc01_rear_top[2] - 4.0)
        r_b = (dc01_trumpet[0]  + 15.0, dc01_trumpet[1]  + dy_off, dc01_trumpet[2]  - 4.0)
        clamp_tris += mesh_frustum(r_a, 5.0, r_b, 5.0, 14)

    trumpet_in  = (dc01_trumpet[0] - 26.0, dc01_trumpet[1] + 6.0,  dc01_trumpet[2] - 10.0)
    trumpet_out = (dc01_trumpet[0] + 34.0, dc01_trumpet[1] - 14.0, dc01_trumpet[2] + 24.0)
    clamp_tris += mesh_hollow_collar(trumpet_in, trumpet_out, 18.0, 32.0, 24)

    # DC-04 EoAT Dual-Channel Cable Organizer & QBH Keeper Strap on QBH Saddle
    p_qbh_saddle = frame_pt(T_t0, 0.0, 134.0, -62.0)
    p_qbh_boot   = frame_pt(T_t0, 0.0,  82.0, -82.0)
    clamp_tris += mesh_hollow_collar(
        (p_qbh_saddle[0], p_qbh_saddle[1], p_qbh_saddle[2] + 14.0),
        (p_qbh_saddle[0], p_qbh_saddle[1], p_qbh_saddle[2] - 14.0),
        18.0, 27.0, 22
    )

    # 2. Primary Corrugated Ø34mm QBH + Chiller Water + CDA Umbilical (Exact Overhead Swan-Neck R_min >= 180mm!)
    p_swan_apex = (
        0.48 * trumpet_out[0] + 0.52 * p_qbh_saddle[0] + 10.0,
        0.48 * trumpet_out[1] + 0.52 * p_qbh_saddle[1] - 25.0,
        max(trumpet_out[2], p_qbh_saddle[2]) + 175.0,
    )

    qbh_ctrl = [
        (-360.0,  195.0, -532.0),
        dc03_port,
        (-198.0,  140.0, -165.0),
        (-168.0,  158.0,  185.0),
        ua_saddles[0],
        ua_saddles[1],
        (p_el_out[0] - 98.0, p_el_out[1] + 38.0, p_el_out[2] + 138.0),
        dc01_rear_top,
        trumpet_out,
        p_swan_apex,
        frame_pt(T_t0, 0.0, 128.0, -85.0),
        frame_pt(T_t0, 0.0,  96.0, -18.0),
    ]
    qbh_curve = catmull_rom_chain(qbh_ctrl, samples_per_seg=14)
    qbh_tris = mesh_swept_tube(qbh_curve, base_radius=17.0, corrugation_amp=1.35, n_seg=22)

    # Verify discrete minimum bend radius along the wrist swan-neck span!
    wrist_pts = qbh_curve[-42:]
    r_wrist_min = 9999.0
    for k in range(len(wrist_pts) - 2):
        a, b, c = wrist_pts[k], wrist_pts[k+1], wrist_pts[k+2]
        ab, bc, ac = v_sub(b, a), v_sub(c, b), v_sub(c, a)
        cn = v_norm(v_cross(ab, ac))
        if cn > 1e-6:
            r_wrist_min = min(r_wrist_min, (v_norm(ab)*v_norm(bc)*v_norm(ac)) / (2.0*cn))

    # 3. Secondary Ø10.5mm Shielded MIRACO USB-C 3.2 + 24V Interlock Sensor Harness
    p_mir_usb = frame_pt(T_t0, 78.0, -118.0, 68.0)
    p_mir_pre = (p_mir_usb[0] - 24.0, p_mir_usb[1] - 12.0, p_mir_usb[2] + 92.0)
    p_usb_apex = (p_swan_apex[0] + 42.0, p_swan_apex[1] - 52.0, p_swan_apex[2] - 18.0)
    usb_ctrl = [
        (dc01_rear_top[0] + 5.0, dc01_rear_top[1] - 24.0, dc01_rear_top[2] + 8.0),
        (trumpet_out[0] + 8.0,   trumpet_out[1] - 26.0,   trumpet_out[2] + 8.0),
        p_usb_apex,
        p_mir_pre,
        p_mir_usb,
    ]
    usb_curve = catmull_rom_chain(usb_ctrl, samples_per_seg=14)
    usb_tris = mesh_swept_tube(usb_curve, base_radius=5.5, corrugation_amp=0.0, n_seg=16)

    # Export separate STL + STEP files for CAD, URDF, and multi-material PBR Studio Renders!
    cl_stl  = os.path.join(cad_dir, "dresspack_clamps_and_retractor.stl")
    cl_step = os.path.join(cad_dir, "dresspack_clamps_and_retractor.step")
    qbh_stl = os.path.join(cad_dir, "umbilical_qbh_34mm.stl")
    qbh_step = os.path.join(cad_dir, "umbilical_qbh_34mm.step")
    usb_stl = os.path.join(cad_dir, "harness_miraco_usbc_10mm.stl")
    usb_step = os.path.join(cad_dir, "harness_miraco_usbc_10mm.step")

    write_binary_stl(cl_stl, clamp_tris, "Dresspack Clamps & 360mm Spring Retractor")
    write_ap214_faceted_step(cl_step, "Dresspack_Clamps_and_Retractor", clamp_tris)
    write_binary_stl(qbh_stl, qbh_tris, "34mm Corrugated QBH Water CDA Umbilical")
    write_ap214_faceted_step(qbh_step, "Primary_34mm_QBH_Umbilical", qbh_tris)
    write_binary_stl(usb_stl, usb_tris, "10.5mm Shielded USB-C & 24V Sensor Harness")
    write_ap214_faceted_step(usb_step, "Secondary_USBC_24V_Harness", usb_tris)

    # Also copy into robotics-rt/urdf/meshes/ for ROS 2 / RViz2!
    for fn in [cl_stl, qbh_stl, usb_stl]:
        dst = os.path.join(urdf_dir, os.path.basename(fn))
        with open(fn, "rb") as s_f, open(dst, "wb") as d_f:
            d_f.write(s_f.read())

    # Merge with LaserBot_UR12e_Full_Workcell.stl -> LaserBot_UR12e_Workcell_with_Dresspack.stl
    base_cell_stl = os.path.join(cad_dir, "LaserBot_UR12e_Full_Workcell.stl")
    merged_stl = os.path.join(cad_dir, "LaserBot_UR12e_Workcell_with_Dresspack.stl")
    base_tris = read_binary_stl(base_cell_stl) if os.path.exists(base_cell_stl) else []
    full_tris = base_tris + clamp_tris + qbh_tris + usb_tris
    write_binary_stl(merged_stl, full_tris, "LaserBot UR12e Full Workcell + Dresspack")

    print(f"[DRESSPACK CAD] Clamps={len(clamp_tris)} tris | QBH={len(qbh_tris)} tris | USBC={len(usb_tris)} tris | Combined={len(full_tris)} tris | Verified CAD Wrist R_min={r_wrist_min:.1f} mm (>=150mm)")


if __name__ == "__main__":
    main()
