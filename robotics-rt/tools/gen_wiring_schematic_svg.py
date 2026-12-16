#!/usr/bin/env python3
"""
Generates an industrial, strictly orthogonal (Manhattan-routed, zero net-label soup)
DIN-Rail & Class-4 Laser Safety Interlock Wiring Schematic (.svg):
  `docs/cad/images/10_electrical_interlock_wiring_schematic.svg`

Covers all 5 physical subsystems:
  1. 24VDC Cabinet Bus & Cat-3 / PLd Dual-Channel Safety Relay (K1: Pilz PNOZ s3 / AB MSR127RP)
  2. UR12e Control Box I/O (SI0/SI1 Safeguard, DO[0..2], DI[0..2], AO[0] 0-10V, AI[0] Pyro)
  3. RelFar V4 Mainboard (CN6 Beam Gate & Series Interlock, CN8 Air/Status/Alarm, CN7 Chiller, CN9 CDA, CN4 RS485)
  4. EoAT & Dresspack Field Devices (CD-01 QBH/CDA/Water, CD-02 Active USB-C 3.2, SOL-1 Visor + Flyback Diode, SW-VISOR)
  5. HP Z820 / Field-Tech Bootable Appliance PC (500 Hz RTDE Ethernet + USB-RS485 + USB-C 3.2 UVC)
"""
import html
import os
import sys


def build_svg(out_path: str) -> None:
    W, H = 1640, 1130
    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" font-family="Segoe UI, Roboto, Consolas, sans-serif">',
        '<defs>',
        '  <marker id="arrRed" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,1 L7,4 L0,7 Z" fill="#ff5c5c"/></marker>',
        '  <marker id="arrGrn" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,1 L7,4 L0,7 Z" fill="#3fb950"/></marker>',
        '  <marker id="arrBlu" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,1 L7,4 L0,7 Z" fill="#38bdf8"/></marker>',
        '  <marker id="arrAmb" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,1 L7,4 L0,7 Z" fill="#f59e0b"/></marker>',
        '  <marker id="arrPur" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,1 L7,4 L0,7 Z" fill="#c084fc"/></marker>',
        '  <marker id="arrMag" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,1 L7,4 L0,7 Z" fill="#f472b6"/></marker>',
        '</defs>',
        f'<rect x="0" y="0" width="{W}" height="{H}" fill="#0b1018"/>',
        # Subtle engineering grid
        '<g stroke="#141d2b" stroke-width="1">',
    ]
    for gx in range(40, W, 40):
        lines.append(f'  <line x1="{gx}" y1="74" x2="{gx}" y2="{H-56}"/>')
    for gy in range(80, H - 50, 40):
        lines.append(f'  <line x1="20" y1="{gy}" x2="{W-20}" y2="{gy}"/>')
    lines.append('</g>')

    # Title Banner
    lines += [
        '<rect x="20" y="16" width="1600" height="52" rx="8" fill="#131b28" stroke="#2c3b52" stroke-width="1.5"/>',
        '<text x="38" y="39" fill="#f1f5f9" font-size="17" font-weight="700">LASERBOT // SHOP-FLOOR DIN-RAIL &amp; CLASS-4 LASER SAFETY INTERLOCK SCHEMATIC (UR12e + RelFar FWH20 V4 + MIRACO)</text>',
        '<text x="38" y="58" fill="#94a3b8" font-size="12" font-family="Consolas, monospace">All Safety Loops Fail-Closed (0V / Open = Beam OFF &amp; Blast Visor Spring-Seated) · Separate EMI-Shielded Sensor Conduit CD-02 · Drawing Rev 1.4</text>',
        '<rect x="1395" y="26" width="210" height="32" rx="6" fill="#2a1215" stroke="#ff5c5c" stroke-width="1.2"/>',
        '<text x="1500" y="47" fill="#ff8a8a" font-size="12" font-weight="700" text-anchor="middle">IEC 60825-1 CLASS 4 · 2000W</text>',
    ]

    def block(x, y, w, h, hdr_col, title, sub):
        lines.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="#111824" stroke="{hdr_col}" stroke-width="1.8"/>')
        lines.append(f'<rect x="{x}" y="{y}" width="{w}" height="38" rx="8" fill="{hdr_col}" fill-opacity="0.18"/>')
        lines.append(f'<line x1="{x}" y1="{y+38}" x2="{x+w}" y2="{y+38}" stroke="{hdr_col}" stroke-width="1.2"/>')
        lines.append(f'<text x="{x+14}" y="{y+21}" fill="#f8fafc" font-size="13.5" font-weight="700">{title}</text>')
        lines.append(f'<text x="{x+14}" y="{y+34}" fill="#94a3b8" font-size="10.5" font-family="Consolas, monospace">{sub}</text>')

    def pin_left(x, y, code, desc, col="#cbd5e1"):
        c_esc = html.escape(code)
        d_esc = html.escape(desc)
        lines.append(f'<circle cx="{x}" cy="{y}" r="4.5" fill="#0b1018" stroke="{col}" stroke-width="2"/>')
        lines.append(f'<text x="{x+10}" y="{y+4}" fill="#f1f5f9" font-size="11.5" font-weight="700" font-family="Consolas, monospace">{c_esc}</text>')
        if desc:
            lines.append(f'<text x="{x+82}" y="{y+4}" fill="#94a3b8" font-size="11">{d_esc}</text>')

    def pin_right(x, y, code, desc, col="#cbd5e1"):
        c_esc = html.escape(code)
        d_esc = html.escape(desc)
        lines.append(f'<circle cx="{x}" cy="{y}" r="4.5" fill="#0b1018" stroke="{col}" stroke-width="2"/>')
        lines.append(f'<text x="{x-10}" y="{y+4}" fill="#f1f5f9" font-size="11.5" font-weight="700" font-family="Consolas, monospace" text-anchor="end">{c_esc}</text>')
        if desc:
            lines.append(f'<text x="{x-88}" y="{y+4}" fill="#94a3b8" font-size="11" text-anchor="end">{d_esc}</text>')

    def wire(pts, col, width=2.2, dash="", marker="", label="", lx=0, ly=0):
        d = "M " + " L ".join(f"{px},{py}" for px, py in pts)
        da = f' stroke-dasharray="{dash}"' if dash else ""
        mk = f' marker-end="url(#{marker})"' if marker else ""
        lines.append(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="{width}" stroke-linejoin="round"{da}{mk}/>')
        if label:
            l_esc = html.escape(label)
            tw = len(label) * 6.5 + 12
            lines.append(f'<rect x="{lx - tw/2:.1f}" y="{ly - 10}" width="{tw:.1f}" height="16" rx="3" fill="#0b1018" stroke="{col}" stroke-width="0.9"/>')
            lines.append(f'<text x="{lx}" y="{ly+2}" fill="{col}" font-size="10" font-weight="700" font-family="Consolas, monospace" text-anchor="middle">{l_esc}</text>')

    # =========================================================================
    # COLUMN 1 (Left, x=30..420): UR12e Control Box + Field-Tech Ubuntu RT PC
    # =========================================================================
    block(30, 92, 390, 560, "#38bdf8", "1. UR12e CONTROL BOX (24VDC SAFETY &amp; STD I/O)", "Cabinet TB-UR · 500 Hz RTDE · Enforced J1 ±165°, J5 ≤137.5°")
    pin_right(420, 155, "SI0/SI1", "Dual-Ch Safeguard (24V)", "#ff5c5c")
    pin_right(420, 190, "EI0/EI1", "System E-Stop (24V)", "#ff5c5c")
    pin_right(420, 245, "DO[0]",   "2000W Laser Gate", "#3fb950")
    pin_right(420, 295, "DO[1]",   "Visor Open Coil", "#f59e0b")
    pin_right(420, 345, "DO[2]",   "650nm Red Guide", "#f472b6")
    pin_right(420, 405, "DI[0]",   "Visor Closed Proof", "#38bdf8")
    pin_right(420, 455, "DI[1]",   "RelFar No-Alarm", "#ff5c5c")
    pin_right(420, 505, "DI[2]",   "Laser Active FB", "#3fb950")
    pin_right(420, 555, "AO[0]",   "0–10V Power Mod", "#c084fc")
    pin_right(420, 605, "AI[0]",   "4–20mA Pyro", "#c084fc")

    # Internal URscript guard callout inside UR12e box (left half x=44..192, clear of right-aligned pin labels!)
    lines += [
        '<rect x="44" y="235" width="150" height="148" rx="6" fill="#0d1420" stroke="#233248"/>',
        '<text x="52" y="254" fill="#38bdf8" font-size="10" font-weight="700" font-family="Consolas, monospace">URScript Rules:</text>',
        '<text x="52" y="272" fill="#cbd5e1" font-size="9.5" font-family="Consolas, monospace">• DO[0]=1 ONLY on</text>',
        '<text x="52" y="286" fill="#cbd5e1" font-size="9.5" font-family="Consolas, monospace">  LASER_CRUISE</text>',
        '<text x="52" y="304" fill="#cbd5e1" font-size="9.5" font-family="Consolas, monospace">• Halts &lt;8ms if</text>',
        '<text x="52" y="318" fill="#cbd5e1" font-size="9.5" font-family="Consolas, monospace">  DI[0]/DI[1]==0</text>',
        '<text x="52" y="336" fill="#f472b6" font-size="9.5" font-family="Consolas, monospace">• Dry: DO[0]==0,</text>',
        '<text x="52" y="350" fill="#f472b6" font-size="9.5" font-family="Consolas, monospace">  DO[2]==1</text>',
    ]

    block(30, 680, 390, 370, "#3fb950", "2. FIELD-TECH APPLIANCE PC (HP Z820 / BOOT ISO)", "Ubuntu 24.04 Live/Install ISO · PREEMPT_RT · ROS 2 Jazzy")
    pin_right(420, 745, "ETH0",   "Cat6A 500 Hz RTDE (30002/3)", "#38bdf8")
    pin_right(420, 805, "RS485",  "Isolated USB-RS485 (120Ω)", "#f59e0b")
    pin_right(420, 995, "USB3.2", "Active Lock USB-C (5 Gbps)", "#3fb950")
    pin_right(420, 1030,"PE-GND", "Cabinet Star Chassis Earth", "#94a3b8")

    # =========================================================================
    # COLUMN 2 (Center, x=560..1040): DIN-Rail Safety Relay K1/K2 + RelFar V4
    # =========================================================================
    block(560, 92, 480, 250, "#ff5c5c", "3. DIN-RAIL SAFETY RELAY K1 (CAT-3 / PLd) &amp; MUTEX K2", "Pilz PNOZ s3 / AB MSR127RP + CN8.3 Solenoid Lockout Relay")
    pin_left(560, 155, "13-14",    "Dual OSSD -> UR SI0/SI1", "#ff5c5c")
    pin_left(560, 195, "S11-22",   "Door + E-Stop + LiDAR", "#ff5c5c")
    pin_left(560, 295, "K2-IN",    "DO[1] Visor Req", "#f59e0b")
    pin_right(1040, 165, "K1:33",  "Safety Send", "#ff5c5c")
    pin_right(1040, 205, "K1:34",  "Series Ret", "#ff5c5c")
    pin_right(1040, 295, "K2-NC",  "Visor Coil Out", "#f59e0b")

    # Door + E-stop pill inside K1
    lines += [
        '<rect x="652" y="232" width="290" height="42" rx="5" fill="#1d1216" stroke="#ff5c5c" stroke-dasharray="4,3"/>',
        '<text x="797" y="249" fill="#fca5a5" font-size="10.2" font-weight="700" text-anchor="middle">Enclosure Door + Dual E-Stop + nanoScan3</text>',
        '<text x="797" y="265" fill="#94a3b8" font-size="9.8" font-family="Consolas, monospace" text-anchor="middle">Dual-Channel NC into K1 (S11-S12 / S21-S22)</text>',
    ]

    block(560, 372, 480, 590, "#f59e0b", "4. RELFAR FWH20-DC30A-V4-T MAINBOARD &amp; 2000W SOURCE", "Manual Ch. 6 V4 I/O · Lens Temp Limit = 50°C (Pwd 666888)")
    pin_left(560, 435, "CN6.2",   "Start (24V Beam Gate)", "#3fb950")
    pin_left(560, 468, "CN6.1",   "0V Signal GND", "#94a3b8")
    pin_left(560, 515, "CN8.5",   "Out3 Red (Alarm)", "#ff5c5c")
    pin_left(560, 555, "CN8.3",   "Out1 Grn (Active)", "#3fb950")
    pin_left(560, 605, "CN2.8",   "650nm Red Guide", "#f472b6")
    pin_left(560, 655, "DA+",     "0–10V Power Mod", "#c084fc")
    pin_left(560, 745, "CN4.2/3", "RS485 A+/B-", "#f59e0b")
    pin_left(560, 795, "CN7.1/2", "Chiller Flow OK", "#38bdf8")
    pin_left(560, 840, "CN9.1/2", "≥0.5 MPa CDA OK", "#38bdf8")

    pin_right(1040, 445, "CN6.3",  "Injector Send", "#ff5c5c")
    pin_right(1040, 505, "CN6.4",  "Interlock Ret", "#ff5c5c")
    pin_right(1040, 595, "CN8.1/2","24V Auxi.air", "#38bdf8")
    pin_right(1040, 695, "QBH-OUT","2000W Fiber", "#ff5c5c")

    # Chiller & CDA local loop badge inside RelFar lower left (above y=962 bottom border!)
    lines += [
        '<rect x="580" y="872" width="440" height="74" rx="6" fill="#0d1420" stroke="#263549"/>',
        '<text x="594" y="892" fill="#38bdf8" font-size="10.8" font-weight="700">Chiller &amp; Clean Dry Air (CDA) Pre-Arm Loops (CN7 &amp; CN9):</text>',
        '<text x="594" y="911" fill="#cbd5e1" font-size="10.2" font-family="Consolas, monospace">• Chiller Alarm Dry-Contact -&gt; CN7.1/CN7.2 (Trips CN8.5 if flow drops)</text>',
        '<text x="594" y="929" fill="#cbd5e1" font-size="10.2" font-family="Consolas, monospace">• Oil-Free Air Pressure Switch (≥0.5 MPa) -&gt; CN9.1/CN9.2</text>',
    ]

    # =========================================================================
    # COLUMN 3 (Right, x=1180..1610): UR12e Wrist EoAT & Dresspack Conduits
    # =========================================================================
    block(1180, 92, 430, 535, "#f59e0b", "5. WRIST EoAT HARDWARE (6061-T6 BOLTED HEAD)", "Payload = 2.40 kg · 360mm Forearm Retractor (DC-01)")
    pin_left(1180, 175, "SW-NOZ",  "Clamshell Nozzle Open Switch", "#ff5c5c")
    pin_left(1180, 235, "SW-VIS1", "Blast Visor 0° Closed (Ch-A)", "#ff5c5c")
    pin_left(1180, 295, "SOL-1+",  "24V Visor Coil", "#f59e0b")
    pin_left(1180, 365, "SW-VIS2", "Visor Closed Proof (Ch-B -> DI0)", "#38bdf8")
    pin_left(1180, 445, "SOL-CDA", "0.6 MPa Optic Air Knife Valve", "#38bdf8")
    pin_left(1180, 525, "PYRO-1",  "IR Spot Pyrometer (0–350°C)", "#c084fc")
    pin_left(1180, 585, "FWH20",   "QBH Saddle (R_min = 193.9 mm)", "#ff5c5c")

    # Flyback diode callout box inside EoAT
    lines += [
        '<rect x="1385" y="274" width="210" height="44" rx="5" fill="#1f1a10" stroke="#f59e0b"/>',
        '<text x="1490" y="292" fill="#fcd34d" font-size="10.2" font-weight="700" text-anchor="middle">1N4007 / 24V TVS Across SOL-1</text>',
        '<text x="1490" y="308" fill="#94a3b8" font-size="9.6" font-family="Consolas, monospace" text-anchor="middle">Clamps inductive spike near USB</text>',
    ]

    block(1180, 665, 430, 385, "#3fb950", "6. REVOPOINT MIRACO (CD-02 EMI-ISOLATED)", "UVC Mode 6 Near-Mode · Separated ≥50mm from CD-01")
    pin_left(1180, 995, "USB-C",   "Right-Angle Screw-Lock USB 3.2", "#3fb950")
    pin_left(1180, 1030,"SHIELD",  "360° Braid -> Cabinet Star PE ONLY", "#94a3b8")
    lines += [
        '<rect x="1200" y="720" width="390" height="118" rx="6" fill="#0d1420" stroke="#233a2f"/>',
        '<text x="1215" y="742" fill="#4ade80" font-size="11.5" font-weight="700">EMI &amp; Ground-Loop Prevention Rule:</text>',
        '<text x="1215" y="763" fill="#cbd5e1" font-size="10.5" font-family="Consolas, monospace">• Route CD-02 (USB-C + 24V Visor) on opposite side</text>',
        '<text x="1215" y="780" fill="#cbd5e1" font-size="10.5" font-family="Consolas, monospace">  of arm from CD-01 (QBH + Laser Power).</text>',
        '<text x="1215" y="800" fill="#cbd5e1" font-size="10.5" font-family="Consolas, monospace">• Isolate 05_MIRACO_Cradle on Viton washers; ground</text>',
        '<text x="1215" y="817" fill="#cbd5e1" font-size="10.5" font-family="Consolas, monospace">  braided shield ONLY at Cabinet PE-GND (no loop!).</text>',
    ]

    # =========================================================================
    # ORTHOGONAL MANHATTAN WIRE ROUTING (Zero Crossing Ambiguity, All Tagged!)
    # =========================================================================
    # Bus Channel X coordinates between Col 1 (420) and Col 2 (560):
    #   x = 444, 460, 476, 492, 508, 524, 540
    # Bus Channel X coordinates between Col 2 (1040) and Col 3 (1180):
    #   x = 1066, 1088, 1110, 1132, 1154

    # W-01: K1 Dual OSSD -> UR12e SI0/SI1 Safeguard Stop
    wire([(560, 155), (420, 155)], "#ff5c5c", 2.6, "", "arrRed", "W-01 Dual-OSSD", 490, 145)

    # W-02: UR12e DO[0] -> RelFar CN6.2 (Primary 2000W Laser Gate)
    wire([(420, 245), (532, 245), (532, 435), (560, 435)], "#3fb950", 2.6, "", "arrGrn", "W-02 DO[0] Gate", 488, 232)

    # W-03: UR12e DO[1] -> K2-IN (Miraco Blast Visor Open Request)
    wire([(420, 295), (560, 295)], "#f59e0b", 2.2, "", "arrAmb", "W-03 DO[1]", 482, 283)

    # W-04: UR12e DO[2] -> RelFar CN2.8 (650nm Red Guide Pointer)
    wire([(420, 345), (496, 345), (496, 605), (560, 605)], "#f472b6", 2.2, "", "arrMag", "W-04 650nm", 522, 619)

    # W-05: EoAT SW-VIS2 (Ch-B) -> UR12e DI[0] (routed cleanly via y=356 gap between Box 3 & Box 4!)
    wire([(1180, 365), (1148, 365), (1148, 356), (474, 356), (474, 405), (420, 405)], "#38bdf8", 2.0, "6,3", "arrBlu", "W-05 Visor DI[0]", 800, 356)

    # W-06: RelFar CN8.5 (Red Alarm) -> UR12e DI[1]
    wire([(560, 515), (458, 515), (458, 455), (420, 455)], "#ff5c5c", 2.2, "", "arrRed", "W-06 Alarm", 510, 502)

    # W-07: RelFar CN8.3 (Green Active) -> UR12e DI[2]
    wire([(560, 555), (442, 555), (442, 505), (420, 505)], "#3fb950", 2.0, "", "arrGrn", "W-07 Active", 510, 569)

    # W-08: UR12e AO[0] (0-10V) -> Laser Source DA+/GND
    wire([(420, 555), (478, 555), (478, 655), (560, 655)], "#c084fc", 2.2, "", "arrPur", "W-08 0-10V", 516, 669)

    # W-09: EoAT Pyrometer PYRO-1 -> UR12e AI[0] (routed cleanly along y=645 gap!)
    wire([(1180, 525), (1132, 525), (1132, 645), (438, 645), (438, 605), (420, 605)], "#c084fc", 2.0, "6,3", "arrPur", "W-09 Pyro 4-20mA (<135°C)", 800, 645)

    # W-10: Appliance PC ETH0 -> UR12e Control Box (500 Hz RTDE Ethernet)
    wire([(420, 745), (456, 745), (456, 652), (360, 652)], "#38bdf8", 2.4, "", "arrBlu", "W-10 Cat6A RTDE", 488, 704)

    # W-11: Appliance PC USB-RS485 -> RelFar CN4.2/3 (485+ / 485-)
    wire([(420, 805), (520, 805), (520, 745), (560, 745)], "#f59e0b", 2.2, "", "arrAmb", "W-11 RS485 STP", 488, 819)

    # W-12: HARDWIRED SERIES SAFETY LOOP: CN6.3 -> K1(33-34) -> SW-NOZ -> SW-VIS1 -> CN6.4 (Pure Hardware!)
    wire([(1040, 445), (1066, 445), (1066, 165), (1040, 165)], "#ff5c5c", 2.8, "", "arrRed", "W-12A CN6.3", 1104, 412)
    wire([(1040, 205), (1092, 205), (1092, 175), (1180, 175)], "#ff5c5c", 2.8, "", "arrRed", "W-12B Door OK", 1122, 156)
    wire([(1180, 185), (1112, 185), (1112, 235), (1180, 235)], "#ff5c5c", 2.8, "", "arrRed", "Nozzle+Visor", 1112, 210)
    wire([(1180, 245), (1086, 245), (1086, 505), (1040, 505)], "#ff5c5c", 2.8, "", "arrRed", "W-12C CN6.4", 1118, 505)

    # W-13: K2-NC -> EoAT SOL-1+ (24VDC Blast Visor Open Coil, blocked whenever CN8.3 is active!)
    wire([(1040, 295), (1180, 295)], "#f59e0b", 2.4, "", "arrAmb", "W-13 24V Visor", 1110, 281)

    # W-14: RelFar CN8.1/2 -> SOL-CDA (0.6 MPa Optic Air Knife Solenoid)
    wire([(1040, 595), (1154, 595), (1154, 445), (1180, 445)], "#38bdf8", 2.2, "", "arrBlu", "W-14 Auxi.air", 1116, 610)

    # CD-01: Armored QBH 2000W Optical Fiber (R_min >= 150 mm)
    wire([(1040, 695), (1164, 695), (1164, 585), (1180, 585)], "#ff5c5c", 4.2, "", "arrRed", "CD-01 QBH Fiber (R≥150mm)", 1110, 714)

    # CD-02: Active Screw-Locking USB-C 3.2 Gen1 + Shield Drain -> Appliance PC (routed cleanly BELOW Box 4 at y=995 & y=1030!)
    wire([(1180, 995), (420, 995)], "#3fb950", 3.0, "", "arrGrn", "CD-02 Active Screw-Lock USB-C 3.2 (5 Gbps, Separate Conduit)", 800, 985)
    wire([(1180, 1030), (420, 1030)], "#94a3b8", 1.8, "5,4", "arrBlu", "360° Braid Shield -> Star PE ONLY (Open at EoAT)", 800, 1044)

    # Footer Legend Bar
    lines += [
        f'<rect x="20" y="{H-46}" width="1600" height="34" rx="6" fill="#131b28" stroke="#263549"/>',
        f'<text x="36" y="{H-24}" fill="#ff5c5c" font-size="11" font-weight="700">■ RED: Cat-3 Safety / CN6 Series Loop (18 AWG)</text>',
        f'<text x="415" y="{H-24}" fill="#3fb950" font-size="11" font-weight="700">■ GREEN: Beam Gate / Active USB-C 3.2</text>',
        f'<text x="705" y="{H-24}" fill="#f59e0b" font-size="11" font-weight="700">■ AMBER: 24V Visor Solenoid / RS485</text>',
        f'<text x="985" y="{H-24}" fill="#38bdf8" font-size="11" font-weight="700">■ CYAN: 24V DI / CDA / RTDE</text>',
        f'<text x="1235" y="{H-24}" fill="#c084fc" font-size="11" font-weight="700">■ PURPLE: Analog 0–10V &amp; Pyro (22 AWG STP)</text>',
        '</svg>',
    ]

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"[SCHEMATIC] Wrote orthogonal DIN-rail & CN6/CN8 safety schematic -> {out_path}")


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    default_svg = os.path.join(repo_root, "docs", "cad", "images", "10_electrical_interlock_wiring_schematic.svg")
    build_svg(sys.argv[1] if len(sys.argv) > 1 else default_svg)
