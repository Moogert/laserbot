#!/usr/bin/env python3
"""
Generates 3 high-clarity, big-font, shop-tech visual instruction diagrams (.svg):
  1. `11_simple_bolt_and_wrench_chart.svg` — Bolt sizes, Allen keys, Loctite bottle colors & torque (in-lb)
  2. `12_simple_color_wire_hookup.svg`     — Simple 6-color "Plug A into B" hookup & beep test
  3. `13_simple_usb_and_calib_steps.svg`   — 4-panel visual USB stick boot & spotted-board setup
"""
import os


def write_svg(path: str, content: str) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(content)
    print(f"[VISUAL] Wrote {path}")


def gen_bolt_chart(out_dir: str) -> None:
    svg = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 540" width="1280" height="540" font-family="Segoe UI, Arial, sans-serif">
  <rect width="1280" height="540" fill="#0d131d"/>
  <rect x="20" y="18" width="1240" height="56" rx="10" fill="#172234" stroke="#38bdf8" stroke-width="2"/>
  <text x="42" y="53" fill="#ffffff" font-size="24" font-weight="800">WRENCH, LOCTITE &amp; TORQUE CHEAT SHEET (4 BOLT TYPES TOTAL)</text>

  <!-- Card 1: M6 Robot Wrist Bolts -->
  <g transform="translate(24, 94)">
    <rect width="292" height="420" rx="12" fill="#131b29" stroke="#38bdf8" stroke-width="2"/>
    <rect width="292" height="46" rx="12" fill="#38bdf8" fill-opacity="0.2"/>
    <text x="146" y="31" fill="#7dd3fc" font-size="18" font-weight="800" text-anchor="middle">1. ROBOT WRIST (4x M6)</text>
    <!-- Bolt illustration -->
    <rect x="118" y="72" width="56" height="28" rx="4" fill="#94a3b8" stroke="#e2e8f0" stroke-width="2"/>
    <rect x="131" y="100" width="30" height="92" rx="3" fill="#cbd5e1"/>
    <line x1="131" y1="120" x2="161" y2="120" stroke="#475569" stroke-width="3"/>
    <line x1="131" y1="136" x2="161" y2="136" stroke="#475569" stroke-width="3"/>
    <line x1="131" y1="152" x2="161" y2="152" stroke="#475569" stroke-width="3"/>
    <line x1="131" y1="168" x2="161" y2="168" stroke="#475569" stroke-width="3"/>
    <text x="146" y="220" fill="#ffffff" font-size="19" font-weight="800" text-anchor="middle">M6 x 20mm Bolt</text>
    <text x="146" y="248" fill="#cbd5e1" font-size="16" text-anchor="middle">Allen Wrench: <tspan fill="#38bdf8" font-weight="800">5 mm</tspan></text>
    <!-- Blue Loctite pill -->
    <rect x="36" y="270" width="220" height="42" rx="8" fill="#1e3a8a" stroke="#60a5fa" stroke-width="2"/>
    <text x="146" y="297" fill="#ffffff" font-size="16" font-weight="800" text-anchor="middle">BLUE Loctite 243 (1 Drop)</text>
    <!-- Big Torque Box -->
    <rect x="26" y="328" width="240" height="72" rx="10" fill="#0b1018" stroke="#3fb950" stroke-width="2"/>
    <text x="146" y="358" fill="#4ade80" font-size="24" font-weight="800" text-anchor="middle">84 in-lb (9.5 N·m)</text>
    <text x="146" y="384" fill="#94a3b8" font-size="14" text-anchor="middle">Tighten in Star Pattern (1-3-2-4)</text>
  </g>

  <!-- Card 2: M5 Frame & Cradle Bolts -->
  <g transform="translate(338, 94)">
    <rect width="292" height="420" rx="12" fill="#131b29" stroke="#60a5fa" stroke-width="2"/>
    <rect width="292" height="46" rx="12" fill="#60a5fa" fill-opacity="0.2"/>
    <text x="146" y="31" fill="#93c5fd" font-size="18" font-weight="800" text-anchor="middle">2. BRIDGE &amp; CRADLE (M5)</text>
    <rect x="122" y="78" width="48" height="24" rx="4" fill="#94a3b8" stroke="#e2e8f0" stroke-width="2"/>
    <rect x="134" y="102" width="24" height="78" rx="3" fill="#cbd5e1"/>
    <line x1="134" y1="122" x2="158" y2="122" stroke="#475569" stroke-width="3"/>
    <line x1="134" y1="138" x2="158" y2="138" stroke="#475569" stroke-width="3"/>
    <line x1="134" y1="154" x2="158" y2="154" stroke="#475569" stroke-width="3"/>
    <text x="146" y="220" fill="#ffffff" font-size="19" font-weight="800" text-anchor="middle">M5 x 16mm / 20mm</text>
    <text x="146" y="248" fill="#cbd5e1" font-size="16" text-anchor="middle">Allen Wrench: <tspan fill="#38bdf8" font-weight="800">4 mm</tspan></text>
    <rect x="36" y="270" width="220" height="42" rx="8" fill="#1e3a8a" stroke="#60a5fa" stroke-width="2"/>
    <text x="146" y="297" fill="#ffffff" font-size="16" font-weight="800" text-anchor="middle">BLUE Loctite 243 (1 Drop)</text>
    <rect x="26" y="328" width="240" height="72" rx="10" fill="#0b1018" stroke="#3fb950" stroke-width="2"/>
    <text x="146" y="358" fill="#4ade80" font-size="24" font-weight="800" text-anchor="middle">49 in-lb (5.5 N·m)</text>
    <text x="146" y="384" fill="#94a3b8" font-size="14" text-anchor="middle">(Cradle on rubber washers: 37 in-lb)</text>
  </g>

  <!-- Card 3: Laser Gun Split Clamp -->
  <g transform="translate(652, 94)">
    <rect width="292" height="420" rx="12" fill="#131b29" stroke="#c084fc" stroke-width="2"/>
    <rect width="292" height="46" rx="12" fill="#c084fc" fill-opacity="0.2"/>
    <text x="146" y="31" fill="#e9d5ff" font-size="18" font-weight="800" text-anchor="middle">3. LASER CLAMP (2x LONG M5)</text>
    <rect x="122" y="64" width="48" height="24" rx="4" fill="#94a3b8" stroke="#e2e8f0" stroke-width="2"/>
    <rect x="134" y="88" width="24" height="108" rx="3" fill="#cbd5e1"/>
    <line x1="134" y1="138" x2="158" y2="138" stroke="#475569" stroke-width="3"/>
    <line x1="134" y1="154" x2="158" y2="154" stroke="#475569" stroke-width="3"/>
    <line x1="134" y1="170" x2="158" y2="170" stroke="#475569" stroke-width="3"/>
    <text x="146" y="220" fill="#ffffff" font-size="19" font-weight="800" text-anchor="middle">M5 x 45mm Pinch Bolt</text>
    <text x="146" y="248" fill="#cbd5e1" font-size="16" text-anchor="middle">Allen Wrench: <tspan fill="#c084fc" font-weight="800">4 mm</tspan></text>
    <!-- Purple Loctite -->
    <rect x="36" y="270" width="220" height="42" rx="8" fill="#581c87" stroke="#c084fc" stroke-width="2"/>
    <text x="146" y="297" fill="#ffffff" font-size="16" font-weight="800" text-anchor="middle">PURPLE Loctite 222 (Light)</text>
    <rect x="26" y="328" width="240" height="72" rx="10" fill="#0b1018" stroke="#f59e0b" stroke-width="2"/>
    <text x="146" y="358" fill="#fbbf24" font-size="24" font-weight="800" text-anchor="middle">30 in-lb (3.4 N·m)</text>
    <text x="146" y="384" fill="#94a3b8" font-size="14" text-anchor="middle">Snug Left &amp; Right Evenly!</text>
  </g>

  <!-- Card 4: Camera Tripod Screw -->
  <g transform="translate(966, 94)">
    <rect width="290" height="420" rx="12" fill="#131b29" stroke="#ff5c5c" stroke-width="2"/>
    <rect width="290" height="46" rx="12" fill="#ff5c5c" fill-opacity="0.22"/>
    <text x="145" y="31" fill="#fecaca" font-size="18" font-weight="800" text-anchor="middle">4. MIRACO CAMERA (1 BOLT)</text>
    <rect x="117" y="88" width="56" height="24" rx="4" fill="#94a3b8" stroke="#e2e8f0" stroke-width="2"/>
    <rect x="131" y="112" width="28" height="58" rx="3" fill="#cbd5e1"/>
    <line x1="131" y1="130" x2="159" y2="130" stroke="#475569" stroke-width="3"/>
    <line x1="131" y1="146" x2="159" y2="146" stroke="#475569" stroke-width="3"/>
    <text x="145" y="220" fill="#ffffff" font-size="19" font-weight="800" text-anchor="middle">1/4"-20 Camera Bolt</text>
    <text x="145" y="248" fill="#cbd5e1" font-size="16" text-anchor="middle">Allen Wrench: <tspan fill="#fbbf24" font-weight="800">3/16 inch</tspan></text>
    <!-- DRY NO LOCTITE WARNING -->
    <rect x="28" y="270" width="234" height="42" rx="8" fill="#7f1d1d" stroke="#ff5c5c" stroke-width="2"/>
    <text x="145" y="297" fill="#ffffff" font-size="16" font-weight="800" text-anchor="middle">NO LOCTITE! (INSTALL DRY)</text>
    <rect x="25" y="328" width="240" height="72" rx="10" fill="#0b1018" stroke="#ff5c5c" stroke-width="2"/>
    <text x="145" y="358" fill="#fca5a5" font-size="24" font-weight="800" text-anchor="middle">18 in-lb (2.0 N·m)</text>
    <text x="145" y="384" fill="#fca5a5" font-size="13.5" font-weight="700" text-anchor="middle">Finger-Snug Only! Don't Strip!</text>
  </g>
</svg>"""
    write_svg(os.path.join(out_dir, "11_simple_bolt_and_wrench_chart.svg"), svg)


def gen_simple_wire_hookup(out_dir: str) -> None:
    svg = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 680" width="1280" height="680" font-family="Segoe UI, Arial, sans-serif">
  <rect width="1280" height="680" fill="#0d131d"/>
  <rect x="20" y="18" width="1240" height="56" rx="10" fill="#172234" stroke="#3fb950" stroke-width="2"/>
  <text x="42" y="53" fill="#ffffff" font-size="24" font-weight="800">PLUG-AND-PLAY WIRE &amp; HOSE MAP (KEEP BIG FIBER &amp; CAMERA USB SEPARATE!)</text>

  <!-- Left Box: Robot & Computer Cabinet -->
  <rect x="30" y="100" width="320" height="450" rx="14" fill="#131b29" stroke="#38bdf8" stroke-width="2.5"/>
  <text x="190" y="136" fill="#7dd3fc" font-size="20" font-weight="800" text-anchor="middle">ROBOT &amp; PC CABINET</text>
  <text x="52" y="195" fill="#4ade80" font-size="16" font-weight="700">● Out 0 (Green Wire)</text>
  <text x="52" y="255" fill="#fbbf24" font-size="16" font-weight="700">● Out 1 (Yellow Wire)</text>
  <text x="52" y="315" fill="#f472b6" font-size="16" font-weight="700">● Out 2 (Pink Wire)</text>
  <text x="52" y="375" fill="#38bdf8" font-size="16" font-weight="700">● In 0  (Blue Wire)</text>
  <text x="52" y="455" fill="#4ade80" font-size="16" font-weight="700">● Blue USB 3.2 Port</text>
  <text x="52" y="515" fill="#94a3b8" font-size="15" font-weight="700">● LAN Port (192.168.56.1)</text>

  <!-- Center Box: Laser Chiller / RelFar Box -->
  <rect x="480" y="100" width="320" height="330" rx="14" fill="#131b29" stroke="#f59e0b" stroke-width="2.5"/>
  <text x="640" y="136" fill="#fcd34d" font-size="20" font-weight="800" text-anchor="middle">LASER CONTROL BOX</text>
  <text x="640" y="195" fill="#4ade80" font-size="16" font-weight="700" text-anchor="middle">CN6 Pin 2 (Laser Trigger)</text>
  <text x="640" y="315" fill="#f472b6" font-size="16" font-weight="700" text-anchor="middle">CN2 Pin 8 (Red Aiming Dot)</text>
  <rect x="505" y="348" width="270" height="62" rx="8" fill="#2a1215" stroke="#ff5c5c" stroke-width="2"/>
  <text x="640" y="374" fill="#fca5a5" font-size="16" font-weight="800" text-anchor="middle">CN6 Pin 3 &amp; Pin 4</text>
  <text x="640" y="396" fill="#fecaca" font-size="13.5" text-anchor="middle">Safety Loop (Door + Visor Closed)</text>

  <!-- Right Box: Wrist Tool Head -->
  <rect x="930" y="100" width="320" height="450" rx="14" fill="#131b29" stroke="#ff5c5c" stroke-width="2.5"/>
  <text x="1090" y="136" fill="#fca5a5" font-size="20" font-weight="800" text-anchor="middle">TOOL HEAD ON ROBOT</text>
  <text x="1228" y="210" fill="#ff8a8a" font-size="16" font-weight="700" text-anchor="end">Thick Orange Laser Fiber ●</text>
  <text x="1228" y="232" fill="#94a3b8" font-size="13" text-anchor="end">(NEVER bend tighter than a basketball!)</text>
  <text x="1228" y="280" fill="#fbbf24" font-size="16" font-weight="700" text-anchor="end">Visor Open Solenoid ●</text>
  <text x="1228" y="375" fill="#ff5c5c" font-size="16" font-weight="700" text-anchor="end">Visor Closed Switch ●</text>
  <text x="1228" y="455" fill="#4ade80" font-size="16" font-weight="700" text-anchor="end">MIRACO Camera USB-C ●</text>
  <text x="1228" y="477" fill="#94a3b8" font-size="13" text-anchor="end">(Run on OTHER side of arm + lock screw!)</text>

  <!-- Orthogonal Bold Color Wires -->
  <!-- Green Start -->
  <path d="M 350,190 L 480,190" fill="none" stroke="#3fb950" stroke-width="5"/>
  <!-- Yellow Visor Solenoid (over top of laser box) -->
  <path d="M 350,250 L 430,250 L 430,82 L 860,82 L 860,275 L 930,275" fill="none" stroke="#fbbf24" stroke-width="4.5"/>
  <!-- Pink Red Dot -->
  <path d="M 350,310 L 480,310" fill="none" stroke="#f472b6" stroke-width="4.5"/>
  <!-- Red Safety Loop -->
  <path d="M 800,380 L 885,380 L 885,370 L 930,370" fill="none" stroke="#ff5c5c" stroke-width="5"/>
  <!-- Blue Visor Proof to Robot In 0 -->
  <path d="M 930,390 L 885,390 L 885,442 L 420,442 L 420,370 L 350,370" fill="none" stroke="#38bdf8" stroke-width="4" stroke-dasharray="9,5"/>
  <!-- Thick Laser Fiber -->
  <path d="M 800,205 L 930,205" fill="none" stroke="#ff5c5c" stroke-width="9"/>
  <!-- Camera USB -->
  <path d="M 930,455 L 350,455" fill="none" stroke="#3fb950" stroke-width="5"/>

  <!-- Bottom Multimeter Beep Box -->
  <rect x="30" y="572" width="1220" height="88" rx="12" fill="#1a2418" stroke="#4ade80" stroke-width="2.5"/>
  <text x="54" y="606" fill="#4ade80" font-size="20" font-weight="800">30-SECOND MULTIMETER BEEP TEST (DO THIS WITH LASER POWER OFF!):</text>
  <text x="54" y="638" fill="#ffffff" font-size="17">1. Put meter on <tspan fill="#fbbf24" font-weight="800">BEEP</tspan> across <tspan fill="#fca5a5" font-weight="800">CN6 Pin 3 &amp; Pin 4</tspan>: Visor Closed = <tspan fill="#4ade80" font-weight="800">BEEPS!</tspan>   |   2. Prop Visor open with a pencil = <tspan fill="#ff5c5c" font-weight="800">STOPS BEEPING!</tspan></text>
</svg>"""
    write_svg(os.path.join(out_dir, "12_simple_color_wire_hookup.svg"), svg)


def gen_calib_4panel(out_dir: str) -> None:
    svg = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 430" width="1280" height="430" font-family="Segoe UI, Arial, sans-serif">
  <rect width="1280" height="430" fill="#0d131d"/>
  <rect x="20" y="16" width="1240" height="52" rx="10" fill="#172234" stroke="#f59e0b" stroke-width="2"/>
  <text x="42" y="49" fill="#ffffff" font-size="23" font-weight="800">FIRST-TIME STARTUP IN 4 EASY STEPS (USB STICK + SPOTTED BOARD)</text>

  <!-- Step 1 -->
  <g transform="translate(22, 86)">
    <rect width="295" height="322" rx="12" fill="#131b29" stroke="#38bdf8" stroke-width="2"/>
    <circle cx="42" cy="40" r="20" fill="#38bdf8"/><text x="42" y="47" fill="#0b1018" font-size="20" font-weight="900" text-anchor="middle">1</text>
    <text x="74" y="47" fill="#ffffff" font-size="18" font-weight="800">BOOT USB STICK</text>
    <rect x="92" y="84" width="110" height="56" rx="8" fill="#1e293b" stroke="#7dd3fc" stroke-width="2"/>
    <rect x="202" y="98" width="26" height="28" rx="3" fill="#cbd5e1"/>
    <text x="147" y="118" fill="#7dd3fc" font-size="14" font-weight="800" text-anchor="middle">LASERBOT</text>
    <text x="147" y="185" fill="#e2e8f0" font-size="15.5" text-anchor="middle">Plug in LaserBot USB stick</text>
    <text x="147" y="210" fill="#e2e8f0" font-size="15.5" text-anchor="middle">&amp; turn on PC.</text>
    <text x="147" y="248" fill="#4ade80" font-size="15" font-weight="700" text-anchor="middle">Pick #1 to Install PC</text>
    <text x="147" y="272" fill="#94a3b8" font-size="14" text-anchor="middle">(or #2 for Quick Test Mode)</text>
  </g>

  <!-- Step 2 -->
  <g transform="translate(336, 86)">
    <rect width="295" height="322" rx="12" fill="#131b29" stroke="#3fb950" stroke-width="2"/>
    <circle cx="42" cy="40" r="20" fill="#3fb950"/><text x="42" y="47" fill="#0b1018" font-size="20" font-weight="900" text-anchor="middle">2</text>
    <text x="74" y="47" fill="#ffffff" font-size="18" font-weight="800">CLAMP RING BOARD</text>
    <!-- Mini 4x6 ring board icon -->
    <rect x="68" y="76" width="160" height="96" rx="6" fill="#090d14" stroke="#94a3b8" stroke-width="2"/>
    <circle cx="96" cy="100" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/><circle cx="128" cy="100" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/><circle cx="160" cy="100" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/><circle cx="196" cy="100" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/>
    <circle cx="96" cy="146" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/><circle cx="128" cy="146" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/><circle cx="160" cy="146" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/><circle cx="196" cy="146" r="7" fill="none" stroke="#ffffff" stroke-width="2.5"/>
    <text x="147" y="202" fill="#fbbf24" font-size="15.5" font-weight="700" text-anchor="middle">Take OFF shiny plastic bag!</text>
    <text x="147" y="232" fill="#e2e8f0" font-size="15" text-anchor="middle">Clamp flat on table.</text>
    <text x="147" y="256" fill="#94a3b8" font-size="14" text-anchor="middle">No tape measure needed—</text>
    <text x="147" y="278" fill="#94a3b8" font-size="14" text-anchor="middle">camera reads the 24 rings!</text>
  </g>

  <!-- Step 3 -->
  <g transform="translate(650, 86)">
    <rect width="295" height="322" rx="12" fill="#131b29" stroke="#f59e0b" stroke-width="2"/>
    <circle cx="42" cy="40" r="20" fill="#f59e0b"/><text x="42" y="47" fill="#0b1018" font-size="20" font-weight="900" text-anchor="middle">3</text>
    <text x="74" y="47" fill="#ffffff" font-size="18" font-weight="800">CLICK 2 BUTTONS</text>
    <rect x="48" y="84" width="200" height="36" rx="6" fill="#1f2937" stroke="#7dd3fc" stroke-width="1.5"/>
    <text x="148" y="107" fill="#7dd3fc" font-size="14.5" font-weight="800" text-anchor="middle">Auto-Lock 24 Rings</text>
    <rect x="48" y="130" width="200" height="36" rx="6" fill="#1f2937" stroke="#4ade80" stroke-width="1.5"/>
    <text x="148" y="153" fill="#4ade80" font-size="14.5" font-weight="800" text-anchor="middle">8-Pose AX=XB</text>
    <text x="147" y="204" fill="#e2e8f0" font-size="15" text-anchor="middle">Hold camera ~10 inches</text>
    <text x="147" y="228" fill="#e2e8f0" font-size="15" text-anchor="middle">(hand-span) above board.</text>
    <text x="147" y="264" fill="#4ade80" font-size="15.5" font-weight="800" text-anchor="middle">Wait for RMS &lt; 0.3 mm ✓</text>
  </g>

  <!-- Step 4 -->
  <g transform="translate(964, 86)">
    <rect width="294" height="322" rx="12" fill="#131b29" stroke="#f472b6" stroke-width="2"/>
    <circle cx="42" cy="40" r="20" fill="#f472b6"/><text x="42" y="47" fill="#0b1018" font-size="20" font-weight="900" text-anchor="middle">4</text>
    <text x="74" y="47" fill="#ffffff" font-size="18" font-weight="800">RED-DOT CHECK</text>
    <line x1="147" y1="76" x2="147" y2="152" stroke="#ff3b5c" stroke-width="4" stroke-dasharray="6,4"/>
    <circle cx="147" cy="158" r="9" fill="#ff2a55"/>
    <text x="147" y="198" fill="#f472b6" font-size="15.5" font-weight="800" text-anchor="middle">Turn ON "Mode: DRY RED"</text>
    <text x="147" y="224" fill="#e2e8f0" font-size="14.5" text-anchor="middle">Raise arm to 31.5 in (80 cm).</text>
    <text x="147" y="248" fill="#e2e8f0" font-size="14.5" text-anchor="middle">Jog harmless red dot onto</text>
    <text x="147" y="272" fill="#ffffff" font-size="15" font-weight="700" text-anchor="middle">4 Corner Rings → Click SAVE!</text>
  </g>
</svg>"""
    write_svg(os.path.join(out_dir, "13_simple_usb_and_calib_steps.svg"), svg)


if __name__ == "__main__":
    repo_img = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "docs", "cad", "images"))
    gen_bolt_chart(repo_img)
    gen_simple_wire_hookup(repo_img)
    gen_calib_4panel(repo_img)
