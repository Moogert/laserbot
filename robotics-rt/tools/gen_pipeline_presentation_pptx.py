#!/usr/bin/env python3
"""
Generates a 13-Slide Widescreen (16:9) PowerPoint Presentation (.pptx):
  `docs/LaserBot_Computational_Pipeline_Camera_to_IK.pptx`

Target Audience:
  Undergraduate engineering/CS students with ONE semester of Intro to Robotics
  (vectors, dot/cross products, 4x4 homogeneous transforms, DH tables, basic Jacobians).
  Bridges approachable physical intuition with exact production C++20 equations & diagrams.
"""
import os
import sys
from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN, MSO_ANCHOR
from pptx.enum.shapes import MSO_SHAPE

# Dark Industrial Engineering Palette
BG_DARK     = RGBColor(11, 15, 23)     # #0B0F17
CARD_BG     = RGBColor(20, 27, 39)     # #141B27
CARD_ALT    = RGBColor(26, 36, 52)     # #1A2434
BORDER_DIM  = RGBColor(48, 62, 84)     # #303E54
TEXT_MAIN   = RGBColor(235, 241, 248)  # #EBF1F8
TEXT_MUTED  = RGBColor(148, 163, 184)  # #94A3B8
ACCENT_BLUE = RGBColor(56, 174, 255)   # #38AEFF
ACCENT_GRN  = RGBColor(63, 185, 80)    # #3FB950
ACCENT_AMB  = RGBColor(245, 179, 36)   # #F5B324
ACCENT_RED  = RGBColor(255, 92, 57)    # #FF5C39
ACCENT_PURP = RGBColor(188, 120, 255)  # #BC78FF


def set_slide_bg(slide, color=BG_DARK):
    bg = slide.background
    fill = bg.fill
    fill.solid()
    fill.fore_color.rgb = color


def add_header(slide, tag_text: str, title_text: str, subtitle_text: str = ""):
    # Top accent bar
    bar = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0), Inches(0), Inches(13.333), Inches(0.08))
    bar.fill.solid()
    bar.fill.fore_color.rgb = ACCENT_BLUE
    bar.line.fill.background()

    # Stage Pill
    pill = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(0.55), Inches(0.28), Inches(2.6), Inches(0.34))
    pill.fill.solid()
    pill.fill.fore_color.rgb = CARD_ALT
    pill.line.color.rgb = ACCENT_BLUE
    pill.line.width = Pt(1.0)
    tf_p = pill.text_frame
    tf_p.word_wrap = False
    tf_p.margin_left = tf_p.margin_right = tf_p.margin_top = tf_p.margin_bottom = Pt(2)
    p = tf_p.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = tag_text
    r.font.size = Pt(10.5)
    r.font.bold = True
    r.font.color.rgb = ACCENT_BLUE
    r.font.name = "Consolas"

    # Title
    tb = slide.shapes.add_textbox(Inches(0.52), Inches(0.66), Inches(12.3), Inches(0.65))
    tf = tb.text_frame
    tf.word_wrap = True
    p_t = tf.paragraphs[0]
    rt = p_t.add_run()
    rt.text = title_text
    rt.font.size = Pt(25)
    rt.font.bold = True
    rt.font.color.rgb = TEXT_MAIN
    rt.font.name = "Segoe UI"

    if subtitle_text:
        p_s = tf.add_paragraph()
        rs = p_s.add_run()
        rs.text = subtitle_text
        rs.font.size = Pt(13.5)
        rs.font.color.rgb = TEXT_MUTED
        rs.font.name = "Segoe UI"


def add_footer(slide, slide_num: int, total_slides: int = 13):
    tb = slide.shapes.add_textbox(Inches(0.55), Inches(7.05), Inches(12.2), Inches(0.35))
    tf = tb.text_frame
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.RIGHT
    r = p.add_run()
    r.text = f"LaserBot Computational Pipeline (Camera Hardware → Inverse Kinematics)   |   Slide {slide_num} / {total_slides}"
    r.font.size = Pt(9.5)
    r.font.color.rgb = TEXT_MUTED
    r.font.name = "Segoe UI"


def add_card(slide, x, y, w, h, title: str, bullets: list, accent=ACCENT_BLUE, mono_box: str = ""):
    card = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    card.fill.solid()
    card.fill.fore_color.rgb = CARD_BG
    card.line.color.rgb = BORDER_DIM
    card.line.width = Pt(1.2)

    # Top colored strip inside card
    strip = slide.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(x + 0.18), Inches(y + 0.14), Inches(0.45), Inches(0.06))
    strip.fill.solid()
    strip.fill.fore_color.rgb = accent
    strip.line.fill.background()

    tb = slide.shapes.add_textbox(Inches(x + 0.16), Inches(y + 0.24), Inches(w - 0.32), Inches(h - 0.32))
    tf = tb.text_frame
    tf.word_wrap = True

    p0 = tf.paragraphs[0]
    r0 = p0.add_run()
    r0.text = title
    r0.font.size = Pt(15)
    r0.font.bold = True
    r0.font.color.rgb = accent
    r0.font.name = "Segoe UI"

    for b in bullets:
        p = tf.add_paragraph()
        p.space_before = Pt(6)
        r = p.add_run()
        r.text = "•  " + b
        r.font.size = Pt(12.2)
        r.font.color.rgb = TEXT_MAIN
        r.font.name = "Segoe UI"

    if mono_box:
        p_m = tf.add_paragraph()
        p_m.space_before = Pt(9)
        rm = p_m.add_run()
        rm.text = mono_box
        rm.font.size = Pt(11.0)
        rm.font.color.rgb = ACCENT_AMB
        rm.font.name = "Consolas"


def add_flow_box(slide, x, y, w, h, step_lbl: str, name: str, sub: str, fill_col=CARD_ALT, border_col=ACCENT_BLUE):
    box = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y), Inches(w), Inches(h))
    box.fill.solid()
    box.fill.fore_color.rgb = fill_col
    box.line.color.rgb = border_col
    box.line.width = Pt(1.6)
    tf = box.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = MSO_ANCHOR.MIDDLE

    p0 = tf.paragraphs[0]
    p0.alignment = PP_ALIGN.CENTER
    r0 = p0.add_run()
    r0.text = step_lbl
    r0.font.size = Pt(9.5)
    r0.font.bold = True
    r0.font.color.rgb = border_col
    r0.font.name = "Consolas"

    p1 = tf.add_paragraph()
    p1.alignment = PP_ALIGN.CENTER
    r1 = p1.add_run()
    r1.text = name
    r1.font.size = Pt(12.5)
    r1.font.bold = True
    r1.font.color.rgb = TEXT_MAIN
    r1.font.name = "Segoe UI"

    if sub:
        p2 = tf.add_paragraph()
        p2.alignment = PP_ALIGN.CENTER
        r2 = p2.add_run()
        r2.text = sub
        r2.font.size = Pt(9.8)
        r2.font.color.rgb = TEXT_MUTED
        r2.font.name = "Segoe UI"


def add_arrow(slide, x, y, w=0.28, h=0.24, col=TEXT_MUTED):
    arr = slide.shapes.add_shape(MSO_SHAPE.RIGHT_ARROW, Inches(x), Inches(y), Inches(w), Inches(h))
    arr.fill.solid()
    arr.fill.fore_color.rgb = col
    arr.line.fill.background()


def set_notes(slide, text: str):
    notes_slide = slide.notes_slide
    notes_slide.notes_text_frame.text = text


def build_deck(out_path: str, screenshot_path: str) -> None:
    prs = Presentation()
    prs.slide_width  = Inches(13.333)
    prs.slide_height = Inches(7.500)
    blank = prs.slide_layouts[6]

    # =========================================================================
    # SLIDE 1: TITLE & MOTIVATION
    # =========================================================================
    s1 = prs.slides.add_slide(blank)
    set_slide_bg(s1)
    bar = s1.shapes.add_shape(MSO_SHAPE.RECTANGLE, Inches(0), Inches(0), Inches(13.333), Inches(0.10))
    bar.fill.solid(); bar.fill.fore_color.rgb = ACCENT_RED; bar.line.fill.background()

    tb1 = s1.shapes.add_textbox(Inches(0.65), Inches(1.05), Inches(6.6), Inches(5.4))
    tf1 = tb1.text_frame; tf1.word_wrap = True
    p = tf1.paragraphs[0]; r = p.add_run()
    r.text = "LASERBOT // COMPUTATIONAL PIPELINE"
    r.font.size = Pt(13); r.font.bold = True; r.font.color.rgb = ACCENT_BLUE; r.font.name = "Consolas"

    p = tf1.add_paragraph(); p.space_before = Pt(12); r = p.add_run()
    r.text = "From Camera Photons to\nCollision-Free Inverse Kinematics"
    r.font.size = Pt(34); r.font.bold = True; r.font.color.rgb = TEXT_MAIN; r.font.name = "Segoe UI"

    p = tf1.add_paragraph(); p.space_before = Pt(16); r = p.add_run()
    r.text = (
        "How an Eye-in-Hand 3D scanner, 4×4 coordinate transforms, surface normal PCA, "
        "and multi-branch Inverse Kinematics guide a 2000W laser cleaning robot—explained "
        "step-by-step using Intro-to-Robotics math."
    )
    r.font.size = Pt(15); r.font.color.rgb = TEXT_MUTED; r.font.name = "Segoe UI"

    p = tf1.add_paragraph(); p.space_before = Pt(24); r = p.add_run()
    r.text = "Prerequisite Toolkit You Already Know:\n  ✓ 3D Vectors, Dot & Cross Products\n  ✓ 4×4 Homogeneous Transforms (T_A^B)\n  ✓ Denavit-Hartenberg (DH) Chains & Jacobians"
    r.font.size = Pt(12.5); r.font.color.rgb = ACCENT_GRN; r.font.name = "Consolas"

    if os.path.exists(screenshot_path):
        s1.shapes.add_picture(screenshot_path, Inches(7.35), Inches(1.25), width=Inches(5.45))
    else:
        add_card(s1, 7.35, 1.25, 5.45, 4.5, "System Hardware Stack", [
            "Sensor: Revopoint MIRACO (850nm IR Stereo + 2000×1500 RGB over USB UVC)",
            "Laser: RelFar FWH20 Dual-Axis Galvo (0.800 m focal standoff, <=3000W)",
            "Robot: 6-DOF UR12e / UR20 / KUKA KR10 (500 Hz RTDE control)"
        ], ACCENT_RED)
    add_footer(s1, 1)
    set_notes(s1, "Welcome! Every concept in this industrial 2000W laser robot builds directly on first-semester robotics: pinhole projection, 4x4 homogeneous matrices, cross products, and analytical/Jacobian IK.")

    # =========================================================================
    # SLIDE 2: END-TO-END PIPELINE OVERVIEW
    # =========================================================================
    s2 = prs.slides.add_slide(blank); set_slide_bg(s2)
    add_header(s2, "OVERVIEW // SPLIT-PLANE", "The 7-Stage Journey: Raw USB Bytes → Safe Joint Angles",
               "Why we follow 'Scan → Plan → Zap': compute the whole trajectory in ~50 ms, verify safety, then fire.")
    stages = [
        ("STAGE 1", "UVC Hardware", "Z16 Depth + IR\n+ 2000×1500 RGB", ACCENT_BLUE),
        ("STAGE 2", "Back-Project", "(u,v,Z) → (x,y,z)\n+ Cross-Prod Normals", ACCENT_BLUE),
        ("STAGE 3", "Eye-in-Hand &\nAuto-Scan", "T_bf×T_fs + NBV\n1..5 View Fusion", ACCENT_PURP),
        ("STAGE 4", "3D Surfels", "Rust/Grease/Grime\n+ 6-Face Unfolding", ACCENT_AMB),
        ("STAGE 5", "Toolpath Pose", "P + 0.800m * n\n→ Target 4×4 Pose", ACCENT_AMB),
        ("STAGE 6", "6-DOF IK", "8-Branch UR IK\nor Jacobian DLS", ACCENT_GRN),
        ("STAGE 7", "Viterbi & Gate", "No Wrist Flips +\nCapsule Collision", ACCENT_RED),
    ]
    x_pos = 0.48
    for idx, (st, nm, sb, col) in enumerate(stages):
        add_flow_box(s2, x_pos, 1.95, 1.56, 1.65, st, nm, sb, CARD_ALT, col)
        if idx < len(stages) - 1:
            add_arrow(s2, x_pos + 1.59, 2.66, 0.21, 0.22, col)
        x_pos += 1.82

    add_card(s2, 0.55, 4.05, 5.95, 2.75, "Plane 1: Perception & Planning (~20–70 ms in C++20)", [
        "Runs in shared C++ memory using OpenMP parallel threads (zero network lag).",
        "Transforms 75,000+ 3D points into the Robot Base Frame in < 5 ms.",
        "Outputs a static, verified array of 6-joint configurations q = [q1..q6]."
    ], ACCENT_BLUE, "Code: scanner-bench/miraco_uvc_capture.cpp → segmentation_and_planner.hpp")

    add_card(s2, 6.80, 4.05, 5.98, 2.75, "Plane 2: Real-Time Motion & Hardwired Safety (500 Hz)", [
        "Never runs noisy vision algorithms inside the live 2000W laser loop!",
        "Streams pre-approved moves while gating 24V digital pin CN6.2 ('Laser Start').",
        "Physical reed switch on scanner visor breaks laser safety loop if open."
    ], ACCENT_RED, "Code: trajectory_physics_and_exporter.hpp & bwt_safety_fsm.hpp")
    add_footer(s2, 2)
    set_notes(s2, "Highlight the Split-Plane principle: separating heavy 3D point-cloud math (Plane 1) from hard-realtime 500 Hz robot control and 24V hardware interlocks (Plane 2).")

    # =========================================================================
    # SLIDE 3: STAGE 1 — CAMERA HARDWARE (STRUCTURED-IR STEREO + RGB)
    # =========================================================================
    s3 = prs.slides.add_slide(blank); set_slide_bg(s3)
    add_header(s3, "STAGE 1 // SENSOR PHYSICS", "Inside the 3D Scanner: Active Stereo Triangulation",
               "How the Revopoint MIRACO measures 0.1 mm metric depth over standard OS USB Video Class (UVC).")
    add_card(s3, 0.55, 1.65, 6.0, 5.1, "Why Ordinary RGB Cameras Lose Depth—And How Stereo Fixes It", [
        "A single camera squashes a 3D ray onto 1 pixel (u, v)—you lose distance Z.",
        "MIRACO uses TWO红外 (850 nm IR) cameras separated by a fixed baseline B, plus an 850 nm VCSEL dot projector that paints ~30,000 micro-dots onto featureless metal.",
        "Matching a dot between Left-IR (u_L) and Right-IR (u_R) gives disparity d = u_L - u_R.",
        "Simple similar triangles give depth directly on the scanner's ASIC chip:"
    ], ACCENT_BLUE, "Z = (f_ir * Baseline) / (u_L - u_R)\n\nUSB Stream 1 (DepthCam, 800×1200 Y16):\n  • Top 800×600    = Z16 metric depth (units of 0.1 mm!)\n  • Bottom 800×600 = 850nm Left-IR reflectance image\nUSB Stream 2 (RGBCam, 2000×1500 NV12):\n  • High-res color for rust, grease & grime detection")

    add_card(s3, 6.85, 1.65, 5.9, 2.4, "Hardware Quirk #1: Cold-Wake Projector Warmup", [
        "When idle, the 850 nm laser dot projector powers down to stay cool.",
        "Grabbing Frame #1 immediately yields Z = 0! Our driver polls up to 36 frames (~0.7s) until valid Z16 pixels exceed 2.5% of the field of view."
    ], ACCENT_AMB)

    add_card(s3, 6.85, 4.25, 5.9, 2.5, "Hardware Quirk #2: Sunlight vs. Pitch-Dark Bays", [
        "Bright sunlight (>50,000 lux) floods 850 nm IR sensors → Z16 dropouts!",
        "Pitch-dark shop bays (<8 lux) blind RGB, BUT 850 nm active IR works perfectly in total darkness—so we pack IR brightness into the PLY alpha byte!"
    ], ACCENT_GRN)
    add_footer(s3, 3)
    set_notes(s3, "Explain similar-triangles stereo depth Z = f*B/d. Emphasize why active structured light is needed on smooth sheet metal that has no visual texture.")

    # =========================================================================
    # SLIDE 4: STAGE 2 — PINHOLE BACK-PROJECTION & SURFACE NORMALS
    # =========================================================================
    s4 = prs.slides.add_slide(blank); set_slide_bg(s4)
    add_header(s4, "STAGE 2 // 3D GEOMETRY", "From Pixels (u, v, Z) to 3D Points & Surface Normals",
               "Inverting the Pinhole Camera Matrix K and taking cross products on the pixel grid.")
    add_card(s4, 0.55, 1.65, 6.0, 5.1, "1. Inverting the Pinhole Camera Model", [
        "In Intro Robotics, forward projection maps 3D camera coords (X_c, Y_c, Z_c) to pixel (u, v) using focal lengths (f_x, f_y) and optical center (c_x, c_y).",
        "Since Z16 gives us Z_c = 0.0001 * raw_z16 (in meters!), we invert the equations in 3 lines of C++:",
        "To color that 3D point, we transform P_cam into the RGB lens frame (R_d2c * P_cam + t_d2c) and sample (R, G, B)!"
    ], ACCENT_BLUE, "Z_c = 0.0001 * raw_z16   // 0.1 mm → meters\nX_c = (u - c_x) * Z_c / f_x\nY_c = (v - c_y) * Z_c / f_y")

    add_card(s4, 6.85, 1.65, 5.9, 5.1, "2. Why Surface Normals Matter (Cross Product!)", [
        "A cleaning laser must hit the part perpendicular to the metal (0° incidence) so energy stays focused.",
        "For pixel (u, v), look at its right neighbor P(u+1, v) and down neighbor P(u, v+1) on the depth image:",
        "Two tangent vectors on the metal surface are t_x = P_right - P and t_y = P_down - P.",
        "Their cross product points straight out of the surface!"
    ], ACCENT_GRN, "// OpenCV/UVC optical axes: +X right, +Y down, +Z into scene\n// Outward normal pointing BACK toward camera (-Z):\nVec3 n_cam = normalize( (P_down - P) × (P_right - P) );\n\n// Sanity check: n_cam.z < 0 (faces camera!)")
    add_footer(s4, 4)
    set_notes(s4, "Point out how directly cross products from Calc 3 / Intro Robotics show up here: (P_down - P) x (P_right - P) gives the exact 3D surface normal at every pixel without slow mesh triangulation!")

    # =========================================================================
    # SLIDE 5: STAGE 3 — EYE-IN-HAND COORDINATE FRAMES & CALIBRATION
    # =========================================================================
    s5 = prs.slides.add_slide(blank); set_slide_bg(s5)
    add_header(s5, "STAGE 3 // SE(3) TRANSFORMS", "The Coordinate Frame Chain & Eye-in-Hand Calibration",
               "How a point measured in the moving camera frame lands in the stationary Robot Base Frame.")

    add_flow_box(s5, 0.70, 1.75, 2.5, 1.15, "WORLD / BASE", "Robot Base {B}", "Origin (0,0,0) at J1", CARD_ALT, ACCENT_BLUE)
    add_arrow(s5, 3.30, 2.22, 0.45, 0.24, ACCENT_BLUE)
    add_flow_box(s5, 3.85, 1.75, 2.7, 1.15, "KNOWN FROM FK(q)", "Wrist Flange {F}", "T_base_flange(q1..q6)", CARD_ALT, ACCENT_GRN)
    add_arrow(s5, 6.65, 2.22, 0.45, 0.24, ACCENT_PURP)
    add_flow_box(s5, 7.20, 1.75, 2.7, 1.15, "CALIBRATED EXTRINSIC", "MIRACO {S}", "T_flange_scanner", CARD_ALT, ACCENT_PURP)
    add_arrow(s5, 10.00, 2.22, 0.45, 0.24, ACCENT_AMB)
    add_flow_box(s5, 10.55, 1.75, 2.2, 1.15, "UVC POINT", "P_scanner", "[X_c, Y_c, Z_c, 1]^T", CARD_ALT, ACCENT_AMB)

    add_card(s5, 0.55, 3.25, 6.0, 3.55, "Chaining 4×4 Homogeneous Matrices", [
        "Every rigid transform T = [ R (3×3) , t (3×1) ; 0 , 1 ] rotates and translates 3D points in one matrix multiply.",
        "Note carefully: normal vectors only rotate (no translation!), because shifting a part doesn't tilt its surface:"
    ], ACCENT_BLUE, "P_base = T_base_flange(q) * T_flange_scanner * P_scanner\nn_base = R_base_flange(q) * R_flange_scanner * n_scanner")

    add_card(s5, 6.85, 3.25, 5.9, 3.55, "24-Coded-Ring Board & Reference-Free AX = XB", [
        "Why calibrate? A 0.2° bracket tilt error over an 800 mm laser standoff misses the rust spot by 2.8 mm!",
        "Revopoint 4×6 Near-Mode Board (24 unique 12-bit binary-arc rings at 220–280 mm) gives zero 180° flip ambiguity even under partial FOV clipping.",
        "Park–Martin SO(3) Lie-algebra + Horn quaternion SVD solves A_ij * X = X * B_ij to 0.007 mm / 0.002° with ZERO table ruler measurements, plus 650 nm red-pointer 4-corner TCP lock!"
    ], ACCENT_PURP, "Code: RevopointCodedBoardCalibrator in calibration_solver.hpp")
    add_footer(s5, 5)
    set_notes(s5, "Walk left-to-right across the 4 boxes. Students sometimes forget why normals multiply by R instead of T: point out homogeneous 4th coordinate 1 for points vs 0 for vectors!")

    # =========================================================================
    # SLIDE 6: STAGE 3B — 1-BUTTON ADAPTIVE NEXT-BEST-VIEW (AUTO-SCAN)
    # =========================================================================
    s5b = prs.slides.add_slide(blank); set_slide_bg(s5b)
    add_header(s5b, "STAGE 3B // ACTIVE PERCEPTION", "1-Button Adaptive Auto-Scan: Next-Best-View (NBV) Planning",
               "How one overhead 'Scout' snapshot automatically chooses 1 to 5 collision-free camera views for any part.")
    add_card(s5b, 0.55, 1.65, 6.0, 5.1, "Step 1: Overhead Scout & 20 mm Frontier Map", [
        "Looking straight down from +0.78 m sees a flat plate completely—but misses vertical walls on tall blocks and leaves shadow rims inside deep bolt holes.",
        "LaserBot bins Scout Pose 0 into a 20 mm height map h(x, y) and measures 4 geometric clues in < 3 ms:",
        "  • Vertical Cliff Frontiers: neighbor height drop Δz > 45 mm (unseen side walls!).",
        "  • Interior Void Rims & Normal Spread: empty hole cells surrounded by metal, or bevel spread > 10°.",
        "  • Frustum Clipping & IR Glare: metal touching FOV edges (±0.54·Z) or >18% IR saturation."
    ], ACCENT_PURP, "Code: AdaptiveScanPlanner::analyzeScoutCloud()\n      in include/adaptive_scan_planner.hpp")

    add_card(s5b, 6.85, 1.65, 5.9, 5.1, "Step 2: 18-Pose Candidate Dome, VLM Prior & Size Limits", [
        "Evaluates 12 wall-orbit + 6 oblique viewpoints around ANY shape/yaw (rotated L-casting, drum, channel) via greedy frontier set-cover!",
        "Optional local Spatial VLM (Qwen2.5-VL-3B via 127.0.0.1:11434) weights occluded azimuths; C++20 IK + 5-capsule gate rejects unsafe poses.",
        "UR12e @ F800mm Stationary Limits: Flat <= 680×950 mm, 3D Multi-Sided <= 380×420×450 mm (auto-flags Tank Stops if wider!).",
        "Zero-drift 3.5 mm voxel fusion + interactive HMI [▶ Replay] animates arm & progressive cloud build!"
    ], ACCENT_BLUE, "P_world = T_world_base * T_base_flange(q_k) * T_flange_scanner * P_cam")
    add_footer(s5b, 6)
    set_notes(s5b, "Students love active perception: instead of hardcoding a camera path per part, the robot uses its first Scout image to compute where its own blind spots are, verifies IK + collision for those camera poses, and fuses all views drift-free using forward kinematics!")

    # =========================================================================
    # SLIDE 7: STAGE 4A — CONTAMINANT PHYSICS & DAYLIGHT FALLBACK
    # =========================================================================
    s6 = prs.slides.add_slide(blank); set_slide_bg(s6)
    add_header(s6, "STAGE 4A // PERCEPTION", "Detecting Rust, Grease & Grime + Surviving Sunlight",
               "Combining optical reflectance physics with Two-Tier RGB Depth Fallback when IR washes out.")
    add_card(s6, 0.55, 1.65, 6.0, 5.1, "3-Class Contaminant Classifier (Relative to Bare Steel)", [
        "First, estimate clean bare-metal brightness on the part (80th percentile luma ~175–185).",
        "Rust (Oxidation): High red-excess chroma (R - 0.5*(G+B)) + medium 850nm NIR oxide absorption.",
        "Grease / Heavy Oil: Very low diffuse luma (< 64) + strong hydrocarbon 850nm IR absorption.",
        "Shop Dirt / Grime: Matte mid-tone luma drop (36+ below clean steel) without ferric orange tint."
    ], ACCENT_AMB, "User Controls:\n  • Threshold Slider (45% default, 10..85%)\n  • Shift + Drag 3D Box to isolate target zone")

    add_card(s6, 6.85, 1.65, 5.9, 5.1, "What If Sunlight Washes Out the IR Depth Sensor?", [
        "Tier 1 (Edge-Aware RGB Joint-Bilateral Infill): Across solar glare holes (up to 120 mm wide), weight nearby valid 3D surfels by BOTH spatial distance AND RGB color similarity—fills glare on rust while stopping cold at dark bolt holes!",
        "Tier 2 (Known-FK 2-Pose RGB Stereo): If valid Z16 < 5%, shift the robot wrist 120 mm sideways (exact baseline from robot encoders!) and run 7×7 ZNCC stereo on the two RGB frames!",
        "Safety Rule: Cap robot speed <= 60 mm/s over RGB-inferred cells."
    ], ACCENT_BLUE, "Code: include/rgb_depth_fallback.hpp")
    add_footer(s6, 7)
    set_notes(s6, "Great real-world robotics lesson: sensors fail outdoors! Because our camera is mounted on a precision robot arm, the arm itself gives us a sub-0.1mm stereo baseline whenever active IR is blinded by the sun.")

    # =========================================================================
    # SLIDE 7: STAGE 4B — 3D MULTI-SIDED SURFELS & HOLE-SAFE BUFFERS
    # =========================================================================
    s7 = prs.slides.add_slide(blank); set_slide_bg(s7)
    add_header(s7, "STAGE 4B // 3D SPATIAL HASHING", "6-Face 3D Surfel Charts & Hole-Safe Buffer Dilation",
               "Why a flat 2D (x, y) map fails on vertical walls—and how dot products protect bolt holes.")
    add_card(s7, 0.55, 1.65, 6.0, 5.1, "Unfolding 3D Parts Into 6 Orthogonal Surfel Charts", [
        "If you project a gearbox housing onto a 2D (x, y) floor grid, an entire 250 mm tall vertical wall squashes into a single 5 mm pixel row!",
        "Instead, we bin each point's normal vector n into 6 signed face charts (+Z, -Z, +X, -X, +Y, -Y) at 5 mm pitch:",
        "Now top decks, 45° bevels, and perpendicular side walls each get crisp 5 mm × 5 mm surfels with zero collision!"
    ], ACCENT_BLUE, "struct GridKey { int face, iu, iv; };\n  • Face 0 (+Z Top/Bevel) : (u =  x, v =  y)\n  • Face 3 (-X Front Wall): (u = -y, v =  z)\n  • Face 4 (+Y Side Wall) : (u = -x, v =  z)")

    add_card(s7, 6.85, 1.65, 5.9, 5.1, "Geometry-Safe Overscan Buffer (+8 mm Default)", [
        "Operators want a small +8 mm feathering buffer around rust patches so edges clean completely.",
        "Naive 2D dilation is dangerous: it expands laser paths into Empty Bolt Holes (shooting the worktable!) or up 90° Vertical Walls (occluding the beam!).",
        "Our 2-Rule Gate before adding neighbor cell N to buffer:",
        "  1. Solid Metal Proof: N.totalCount > 0 (never enters air/holes!).",
        "  2. Coplanar Dot-Product Gate: dot(n_neighbor, n_seed) >= 0.85 (cos 31°)—stops right at 90° corners!"
    ], ACCENT_GRN, "if (n_nbr.dot(n_seed) < 0.85) continue; // Wall-safe!")
    add_footer(s7, 8)
    set_notes(s7, "Notice how a single dot product (dot >= 0.85) solves a tricky 3D manufacturing problem in one line of code!")

    # =========================================================================
    # SLIDE 8: STAGE 5 — PCA WAVEFORMS & CONSTRUCTING TARGET 6D POSES
    # =========================================================================
    s8 = prs.slides.add_slide(blank); set_slide_bg(s8)
    add_header(s8, "STAGE 5 // TOOLPATH GEOMETRY", "Smart Galvo Waveforms & Building 6-DOF Wrist Targets",
               "Turning a 3D surface point + normal (P_surf, n) into an exact 4×4 Flange Matrix T_base_flange.")
    add_card(s8, 0.55, 1.65, 5.9, 5.1, "1. PCA Eigenvalues Pick the Galvo Waveform (0..8)", [
        "Compute the 2×2 covariance matrix of contaminated surfel positions; its eigenvalues (λ1, λ2) give major/minor span & aspect ratio.",
        "Wide flat plate → 4: Rect-Hatch (max cm²/s throughput).",
        "Narrow weld fillet (AR > 2.8) → 6: Sine-Wave.",
        "Bevel / bolt holes → 3: Fill-Disc; Grease film → 8: High-kHz Spiral."
    ], ACCENT_AMB, "Serpentine Raster Passes:\nStep across u by effectiveStepoverM,\nalternate +v / -v direction each pass.")

    add_card(s8, 6.75, 1.65, 6.0, 5.1, "2. From Surface Point to Robot Wrist Target (T_base_flange)", [
        "The RelFar FWH20 focus lens has a focal length of F = 0.800 m.",
        "Step A: Back the laser aperture 0.800 m out along the surface normal:",
        "Step B: Point the laser's optical +Z axis straight back at P_surf using Gram-Schmidt cross products (`lookAtOpticalZ`).",
        "Step C: Right-multiply by the inverse of the laser bracket offset to get the exact 4×4 pose the ROBOT WRIST must reach!"
    ], ACCENT_BLUE, "P_laser = P_surf + 0.800 * n_surf\nT_base_laser  = lookAtOpticalZ(P_laser, P_surf, upHint)\nT_base_flange = T_base_laser * inverse(T_flange_laser)")
    add_footer(s8, 9)
    set_notes(s8, "That bottom equation T_base_flange = T_base_laser * inv(T_flange_laser) is the bridge from 3D Computer Vision into Inverse Kinematics!")

    # =========================================================================
    # SLIDE 9: STAGE 6A — CLOSED-FORM 8-BRANCH ANALYTICAL IK (UR12e / UR20)
    # =========================================================================
    s9 = prs.slides.add_slide(blank); set_slide_bg(s9)
    add_header(s9, "STAGE 6A // ANALYTICAL IK", "Closed-Form 8-Branch Inverse Kinematics (UR Family)",
               "Solving T_0^6(q1..q6) = T_target in < 5 microseconds using geometric decoupling.")
    add_card(s9, 0.55, 1.65, 6.1, 5.1, "How Geometric Decoupling Finds All 8 Exact Solutions", [
        "Unlike a textbook spherical wrist, a Universal Robot has a wrist offset d4 = 174.15 mm—yet it STILL solves in closed form!",
        "1. Wrist Center P_05 = P_06 - d6 * z_06 → Base pan q1 has 2 tangent-circle solutions (Shoulder Left / Right: ×2): cos(φ) = d4 / R_xy.",
        "2. Knowing q1 gives Wrist-2 angle q5 = ±acos(T_16(2,2)) (Wrist Up / Down: ×2) and q6 from atan2.",
        "3. Remaining planar 2-link arm (a2 = -612.7 mm, a3 = -571.6 mm) solves via the Law of Cosines for q3 = ±acos(...) (Elbow Up / Down: ×2)!"
    ], ACCENT_GRN, "Total Exact Branches = 2 × 2 × 2 = 8 Solutions!\nVerified via FK check: ||FK(q) - T_target|| < 0.1 mm")

    add_card(s9, 6.95, 1.65, 5.8, 5.1, "3 Classic Singularities You Can See Physically!", [
        "1. Overhead Shoulder Cylinder (R_xy < d4 = 174 mm): P_05 enters the dead cylinder above J1 → acos(d4/R_xy) has NO real solution! (Fix: offset parts ~22 cm laterally in Y).",
        "2. Elbow Stretched Flat (q3 = 0): Target beyond |a2| + |a3| = 1.184 m forearm+upper-arm reach.",
        "3. Wrist Alignment (sin(q5) ≈ 0): J4 and J6 axes become collinear—infinite combinations of (q4 + q6) spin violently!"
    ], ACCENT_RED, "Code: inverseKinematicsUrFamily() in\ninclude/ur12_kinematics_collision.hpp")
    add_footer(s9, 10)
    set_notes(s9, "Students love seeing the Law of Cosines and tangent circles turn an intimidating 6-DOF matrix equation into 2x2x2 = 8 geometric choices!")

    # =========================================================================
    # SLIDE 10: STAGE 6B — NUMERICAL JACOBIAN IK (ANY 6-DOF ROBOT)
    # =========================================================================
    s10 = prs.slides.add_slide(blank); set_slide_bg(s10)
    add_header(s10, "STAGE 6B // NUMERICAL IK", "What About KUKA, FANUC, or ABB? Damped Least-Squares IK",
               "Swapping robot brands in cell_config.json using the 6×6 Geometric Jacobian.")
    add_card(s10, 0.55, 1.65, 6.0, 5.1, "Building the 6×6 Geometric Jacobian J(q)", [
        "From Forward Kinematics, joint i spins around unit axis z_{i-1} located at 3D point p_{i-1}.",
        "How does spinning joint i nudge the end-effector p_6?",
        "  • Linear velocity column : J_v,i = z_{i-1} × (p_6 - p_{i-1})",
        "  • Angular velocity column: J_w,i = z_{i-1}",
        "Compute 6D pose error e = [ p_target - p_cur ; 0.5 * Σ (c_k × t_k) ] and iterate until ||dp|| < 0.1 mm!"
    ], ACCENT_BLUE, "45 Newton-like iterations take ~35 microseconds\nin C++20—works for ANY 6-axis DH table!")

    add_card(s10, 6.85, 1.65, 5.9, 5.1, "Why 'Damped' Least-Squares (Levenberg-Marquardt)?", [
        "Pure Newton-Raphson uses Δq = J^-1 * e. Near a singularity, det(J) → 0 and J^-1 explodes to infinity!",
        "Adding a tiny damping constant λ^2 = 10^-3 inside (J J^T + λ^2 I) keeps the matrix smoothly invertible everywhere:",
        "Plus, for spherical-wrist arms (KUKA KR10), we also generate the exact twin wrist branch (q4 + π, -q5, q6 + π) so the path planner has flip-free choices!"
    ], ACCENT_PURP, "Solve:  (J * J^T + λ^2 * I) * y = e\nUpdate: Δq = J^T * y   (clamped to ±0.35 rad/iter)")
    add_footer(s10, 11)
    set_notes(s10, "Compare Analytical vs Numerical IK: Analytical gives all 8 branches instantly for UR arms; Damped Least-Squares works on any arbitrary 6-DOF DH table.")

    # =========================================================================
    # SLIDE 11: STAGE 7 — VITERBI DP CONTINUITY & CAPSULE COLLISION
    # =========================================================================
    s11 = prs.slides.add_slide(blank); set_slide_bg(s11)
    add_header(s11, "STAGE 7 // TRAJECTORY PHYSICS", "Stopping 180° Wrist Flips (Viterbi DP) & Capsule Collision",
               "Why solving IK one point at a time breaks real hardware—and how Dynamic Programming fixes it.")
    add_card(s11, 0.55, 1.65, 6.0, 5.1, "The '180° Wrist-Flip' Trap & Viterbi Solution", [
        "At each of N = 150 waypoints, up to 8 IK branches reach the exact same laser pose.",
        "If you greedily pick a branch waypoint-by-waypoint, crossing a 45° bevel can force J4 & J6 to violently spin 180° mid-pass—ripping the heavy QBH fiber-optic cable!",
        "Viterbi Dynamic Programming treats the N waypoints × 8 branches as a shortest-path trellis:",
        "Finds the single globally smoothest joint sequence in 0.08 ms (max step = 6.8° across 45° bevels!)."
    ], ACCENT_GRN, "Cost(a → b) = Σ w_j * wrapPi(q_{k,b}[j] - q_{k-1,a}[j])^2\n  (Wrist/Umbilical weights w_4..w_6 = 1.8× .. 2.6×)")

    add_card(s11, 6.85, 1.65, 5.9, 5.1, "Bolted EoAT CAD, Dresspack Sim & Capsule Gate", [
        "29-Body 6061-T6 EoAT (2.40 kg) + 360 mm Forearm Spring Retractor Sim (4,899 poses): keeps QBH fiber R_min = 193.9 mm >= 150 mm via enforced J1 <= ±165°, J5 in [11.5°..137.5°], J6 <= ±135°!",
        "5-Capsule Collision Gate: Rejects <15 mm table/part clearance or converging F800mm beam occlusion.",
        "Burn-Free Motion Phases: AIR_RAPID (+45 mm, OFF) → LEAD_IN (-15 mm, OFF) → LASER_CRUISE (ON!) → LEAD_OUT (+15 mm, OFF)."
    ], ACCENT_RED, "Thin 0.8mm Car Sheet Recipe: Stride-3 Skip-Pass (0,3,6,1,4...)")
    add_footer(s11, 12)
    set_notes(s11, "Explain lead-in/lead-out intuitively: just like spray-painting a car door, you start moving your hand BEFORE pulling the trigger and release the trigger BEFORE stopping your hand!")

    # =========================================================================
    # SLIDE 12: SUMMARY & HANDS-ON CODE MAP
    # =========================================================================
    s12 = prs.slides.add_slide(blank); set_slide_bg(s12)
    add_header(s12, "SUMMARY // HANDS-ON LAB", "Explore Every Equation Live: Code Map & MODULES Bench",
               "Toggle individual stages ON/OFF in the 3D WebGL HMI to watch how each algorithm behaves.")
    add_card(s12, 0.55, 1.65, 6.2, 5.1, "Where Each Concept Lives in Moogert/laserbot", [
        "Pinhole Z16 + 850nm IR UVC: scanner-bench/miraco_uvc_capture.cpp",
        "4×4 SE(3), Axis-Angle & PLY: robotics-rt/include/math3d.hpp",
        "24-Ring Coded Board & AX=XB: robotics-rt/include/calibration_solver.hpp",
        "1-Button Adaptive NBV Scan: robotics-rt/include/adaptive_scan_planner.hpp",
        "3D Surfels, Buffer & PCA: robotics-rt/include/segmentation_and_planner.hpp",
        "Solar Glare & ZNCC Stereo: robotics-rt/include/rgb_depth_fallback.hpp",
        "8-Branch UR & Dresspack IK: robotics-rt/include/ur12_kinematics_collision.hpp",
        "Fusion 360 EoAT & Cable Sim: docs/cad/ + tools/sim_cable_dresspack_limits.py"
    ], ACCENT_BLUE, "Automated Verification: 56 / 56 C++20 Assertions Passing")

    add_card(s12, 7.00, 1.65, 5.75, 5.1, "Try It Yourself in the `SCAN` & `MODULES` HMI!", [
        "Click [Auto-Scan] → Watch Gold Scout + Cyan NBV camera frustums adapt from 1 view (flat) to 4–5 views (3D/door).",
        "Click [Bare Minimal] → Strips everything down to raw points + constant-speed raster + greedy IK.",
        "Toggle [Viterbi DP IK] OFF vs. ON → Watch max joint jump drop to 6.8° across beveled edges.",
        "Toggle [Surface Buffer] → Watch the sky-blue +8 mm halo expand onto solid metal while avoiding bolt holes!"
    ], ACCENT_GRN, "Run in 1 command:\n.\\robotics-rt\\scripts\\build_and_run_windows.ps1 -StartServer")
    add_footer(s12, 13)
    set_notes(s12, "Wrap up by showing students they can trigger [Auto-Scan] and toggle every single layer ON and OFF live in the browser to build physical intuition!")

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    prs.save(out_path)
    print(f"[PPTX] Generated 13-slide widescreen deck ({os.path.getsize(out_path):,} bytes) -> {out_path}")


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    default_out = os.path.join(repo_root, "docs", "LaserBot_Computational_Pipeline_Camera_to_IK.pptx")
    default_img = os.path.join(repo_root, "docs", "images", "hmi_3d_multi_contaminant.png")
    out_file = sys.argv[1] if len(sys.argv) > 1 else default_out
    img_file = sys.argv[2] if len(sys.argv) > 2 else default_img
    build_deck(out_file, img_file)
