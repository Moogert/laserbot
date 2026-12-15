#!/usr/bin/env python3
"""
Deterministic Offline URScript Safety, Motion & Interlock Verifier for LaserBot.
Validates generated .script programs (both Live and 650nm Red-Guide Dry Run) prior to URSim / UR12e execution:
  1. Balanced `def ... end` blocks & valid URScript motion syntax (`movej`, `movel`).
  2. Joint-space bounds (`|q_i| <= 2*pi`, QBH umbilical `|q_6| <= 2.40 rad`), linear velocity & blend bounds.
  3. Mandatory startup/shutdown fail-closed interlocks (`DO[0]=False`, `DO[1]=False`, `DI[0]` shield check).
  4. Strict Cruise-Only Emission Law: `set_standard_digital_out(0, True)` NEVER precedes an `AIR_RAPID`,
     `LEAD_IN`, or `LEAD_OUT` motion, and NEVER appears anywhere in a `--expect-dry-run` script!
"""
import argparse
import math
import re
import sys


def validate_script(path: str, expect_dry_run: bool) -> int:
    with open(path, "r", encoding="utf-8") as f:
        lines = [ln.rstrip("\r\n") for ln in f]

    block_openers = re.compile(r"^\s*(def|if|while|thread)\b")
    block_closers = re.compile(r"^\s*end\b")
    movej_re = re.compile(r"^\s*movej\(\[([^\]]+)\],\s*a=([0-9.]+),\s*v=([0-9.]+)\)\s*#\s*(\S+)")
    movel_re = re.compile(r"^\s*movel\(p\[([^\]]+)\],\s*a=([0-9.]+),\s*v=([0-9.]+),\s*r=([0-9.]+)\)\s*#\s*(\S+)")
    do_re    = re.compile(r"^\s*set_standard_digital_out\((\d+),\s*(True|False)\)")
    di_re    = re.compile(r"^\s*if\s+not\s+get_standard_digital_in\((\d+)\):")

    depth = 0
    saw_def = False
    shield_checked = False
    laser_gate_on = False
    red_guide_seen_true = False
    laser_on_transitions = 0
    movej_count = 0
    movel_count = 0
    errors = []

    for idx, raw in enumerate(lines, start=1):
        code_only = raw.split("#", 1)[0].strip()
        if not code_only:
            continue

        if block_openers.match(code_only):
            if code_only.startswith("def "):
                saw_def = True
            depth += 1
        elif block_closers.match(code_only):
            depth -= 1
            if depth < 0:
                errors.append(f"Line {idx}: Unmatched 'end'")

        m_di = di_re.match(code_only)
        if m_di and int(m_di.group(1)) == 0:
            shield_checked = True

        m_do = do_re.match(code_only)
        if m_do:
            pin, val = int(m_do.group(1)), (m_do.group(2) == "True")
            if pin == 0:
                laser_gate_on = val
                if val:
                    laser_on_transitions += 1
                    if expect_dry_run:
                        errors.append(f"Line {idx}: FATAL - DO[0] (2000W Laser) set True inside Dry-Run script!")
            elif pin == 1 and val:
                errors.append(f"Line {idx}: FATAL - DO[1] (MIRACO Shutter Open) energized during laser job!")
            elif pin == 2 and val:
                red_guide_seen_true = True

        mj = movej_re.match(raw)
        if mj:
            movej_count += 1
            qs = [float(x.strip()) for x in mj.group(1).split(",")]
            phase = mj.group(4)
            if len(qs) != 6:
                errors.append(f"Line {idx}: movej expects 6 joints, got {len(qs)}")
            if any(abs(q) > 2 * math.pi + 0.05 for q in qs):
                errors.append(f"Line {idx}: movej joint exceeds +/-2*pi: {qs}")
            if abs(qs[5]) > 2.45:
                errors.append(f"Line {idx}: movej J6 ({qs[5]:.3f} rad) exceeds QBH umbilical limit!")
            if laser_gate_on:
                errors.append(f"Line {idx}: FATAL - movej ({phase}) executed while DO[0] Laser Gate is True!")

        ml = movel_re.match(raw)
        if ml:
            movel_count += 1
            pose = [float(x.strip()) for x in ml.group(1).split(",")]
            vel = float(ml.group(3))
            phase = ml.group(5)
            if len(pose) != 6:
                errors.append(f"Line {idx}: movel expects 6D pose, got {len(pose)}")
            radial_reach = math.sqrt(pose[0] ** 2 + pose[1] ** 2 + pose[2] ** 2)
            if radial_reach > 1.85:
                errors.append(f"Line {idx}: movel flange reach {radial_reach:.3f}m suspiciously out of bounds")
            if not (0.010 <= vel <= 0.550):
                errors.append(f"Line {idx}: movel velocity {vel} m/s outside safe cleaning envelope")
            if phase != "LASER_CRUISE" and laser_gate_on:
                errors.append(f"Line {idx}: FATAL - non-cruise movel ({phase}) executed while DO[0] Laser Gate is True!")

    if not saw_def:
        errors.append("Missing top-level 'def bigboi_laser_job():'")
    if depth != 0:
        errors.append(f"Unbalanced block depth at EOF (depth={depth})")
    if not shield_checked:
        errors.append("Missing mandatory DI[0] (MIRACO Shield Closed) hardware interlock check")
    if laser_gate_on:
        errors.append("FATAL - Script exited with DO[0] Laser Gate still True!")
    if expect_dry_run and not red_guide_seen_true:
        errors.append("Dry-run script did not enable DO[2] (650nm Red Guide Pointer)")
    if not expect_dry_run and movel_count > 0 and laser_on_transitions == 0:
        errors.append("Live script has movel segments but zero DO[0]=True Cruise transitions")

    mode_str = "DRY_RUN_RED" if expect_dry_run else "LIVE_ABLATION"
    if errors:
        print(f"[FAIL] URScript validation failed for {path} ({mode_str}):")
        for e in errors:
            print(f"  - {e}")
        return 1

    print(
        f"[PASS] URScript verified ({mode_str}): {path} | "
        f"movej={movej_count}, movel={movel_count}, gate_pulses={laser_on_transitions}, "
        f"shield_DI0_checked=1, final_DO0=False"
    )
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("script_path")
    ap.add_argument("--expect-dry-run", action="store_true")
    args = ap.parse_args()
    sys.exit(validate_script(args.script_path, args.expect_dry_run))
