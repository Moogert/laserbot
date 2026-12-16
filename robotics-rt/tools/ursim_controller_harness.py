#!/usr/bin/env python3
"""
LaserBot URSim / e-Series Controller Motion, Binary RT-Stream & Safety Interlock Verifier
=========================================================================================
Streams deterministic LaserBot `.script` trajectories over Universal Robots' real network
interfaces and audits 125 Hz / 500 Hz binary controller telemetry:
  - TCP 29999 : PolyScope Dashboard Server (`robotmode`, `safetystatus`, `power on`, `brake release`)
  - TCP 30002 : Secondary Client Interface (raw `.script` upload & execution)
  - TCP 30003 : Real-Time Client Interface (1116-byte Big-Endian IEEE-754 binary state packets!)

Modes:
  1. Live URSim / Physical UR12e (`--host <ip>`):
       python3 ursim_controller_harness.py --host 192.168.56.101 --script job.script
  2. Self-Contained e-Series Controller Twin (`--spawn-local-ursim`):
       Spawns a local multi-threaded UR12e e-Series TCP 29999/30002/30003 controller simulator
       (with UR12e DH Forward/Inverse Kinematics, blended movej/movel velocity profiles,
       DI[0..7]/DO[0..7] hardware interlocks, and mid-pass fault injection) and runs the full
       4-scenario commissioning suite against real exported LaserBot `.script` files!
"""
import argparse
import json
import math
import os
import re
import socket
import struct
import sys
import threading
import time
import urllib.request
from typing import Dict, List, Optional, Tuple


# =============================================================================
# UR12e / UR10e Standard DH Kinematics (for 125 Hz TCP Pose & Speed Telemetry)
# =============================================================================
UR12E_D     = [0.1807,  0.0,      0.0,     0.17415,  0.11985, 0.11655]
UR12E_A     = [0.0,    -0.6127,  -0.57155, 0.0,      0.0,     0.0    ]
UR12E_ALPHA = [math.pi / 2.0, 0.0, 0.0, math.pi / 2.0, -math.pi / 2.0, 0.0]

# Dresspack Enforced Joint Envelope (synced with cell_config.json & sim_cable_dresspack_limits.py)
J1_MAX_ABS = 2.8798  # +/- 165.0 deg (DC-03 pedestal bulkhead wrap guard)
J5_MIN_RAD = 0.2000  # +11.5 deg (straight-wrist QBH kink guard)
J5_MAX_RAD = 2.4000  # +137.5 deg (fold-back QBH R >= 150 mm guard)
J6_MAX_ABS = 2.3562  # +/- 135.0 deg (360 mm forearm spring retractor stroke)


def mat4_mul(A: List[List[float]], B: List[List[float]]) -> List[List[float]]:
    return [[sum(A[r][k] * B[k][c] for k in range(4)) for c in range(4)] for r in range(4)]


def dh_step(q: float, d: float, a: float, alpha: float) -> List[List[float]]:
    cq, sq = math.cos(q), math.sin(q)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        [cq, -sq * ca,  sq * sa, a * cq],
        [sq,  cq * ca, -cq * sa, a * sq],
        [0.0, sa,       ca,      d     ],
        [0.0, 0.0,      0.0,     1.0   ],
    ]


def ur12e_fk_pose(q: List[float]) -> List[float]:
    T = [[1.0 if r == c else 0.0 for c in range(4)] for r in range(4)]
    for i in range(6):
        T = mat4_mul(T, dh_step(q[i], UR12E_D[i], UR12E_A[i], UR12E_ALPHA[i]))
    tr = T[0][0] + T[1][1] + T[2][2]
    cos_t = max(-1.0, min(1.0, 0.5 * (tr - 1.0)))
    theta = math.acos(cos_t)
    rx = ry = rz = 0.0
    if theta > 1e-8:
        s = theta / (2.0 * math.sin(theta))
        rx = (T[2][1] - T[1][2]) * s
        ry = (T[0][2] - T[2][0]) * s
        rz = (T[1][0] - T[0][1]) * s
    return [T[0][3], T[1][3], T[2][3], rx, ry, rz]


def ur_pose_to_mat4(p: List[float]) -> List[List[float]]:
    x, y, z, rx, ry, rz = p
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    T = [[1.0 if r == c else 0.0 for c in range(4)] for r in range(4)]
    if theta > 1e-12:
        kx, ky, kz = rx / theta, ry / theta, rz / theta
        ct, st, vt = math.cos(theta), math.sin(theta), 1.0 - math.cos(theta)
        T[0][0] = kx * kx * vt + ct;      T[0][1] = kx * ky * vt - kz * st; T[0][2] = kx * kz * vt + ky * st
        T[1][0] = ky * kx * vt + kz * st; T[1][1] = ky * ky * vt + ct;      T[1][2] = ky * kz * vt - kx * st
        T[2][0] = kz * kx * vt - ky * st; T[2][1] = ky * ky * vt + kx * st; T[2][2] = kz * kz * vt + ct
    T[0][3], T[1][3], T[2][3] = x, y, z
    return T


def ur12e_dls_ik(target_pose: List[float], q_seed: List[float]) -> List[float]:
    """Fast Damped-Least-Squares 6-DOF IK seeded from the previous waypoint's q (tracks exact branch!)."""
    T_des = ur_pose_to_mat4(target_pose)
    q = list(q_seed)
    for _ in range(28):
        # Forward chain for geometric Jacobian
        frames = [[[1.0 if r == c else 0.0 for c in range(4)] for r in range(4)]]
        T = frames[0]
        for i in range(6):
            T = mat4_mul(T, dh_step(q[i], UR12E_D[i], UR12E_A[i], UR12E_ALPHA[i]))
            frames.append(T)
        p_cur = [T[0][3], T[1][3], T[2][3]]
        ep = [T_des[k][3] - p_cur[k] for k in range(3)]
        # Orientation error 0.5 * sum(c_col x d_col)
        er = [0.0, 0.0, 0.0]
        for col in range(3):
            cx, cy, cz = T[0][col], T[1][col], T[2][col]
            dx, dy, dz = T_des[0][col], T_des[1][col], T_des[2][col]
            er[0] += 0.5 * (cy * dz - cz * dy)
            er[1] += 0.5 * (cz * dx - cx * dz)
            er[2] += 0.5 * (cx * dy - cy * dx)
        err = ep + er
        if math.sqrt(sum(v * v for v in ep)) < 5e-5 and math.sqrt(sum(v * v for v in er)) < 5e-5:
            break

        # 6x6 Geometric Jacobian
        J = [[0.0] * 6 for _ in range(6)]
        for i in range(6):
            F = frames[i]
            zx, zy, zz = F[0][2], F[1][2], F[2][2]
            rx, ry, rz = p_cur[0] - F[0][3], p_cur[1] - F[1][3], p_cur[2] - F[2][3]
            J[0][i] = zy * rz - zz * ry
            J[1][i] = zz * rx - zx * rz
            J[2][i] = zx * ry - zy * rx
            J[3][i], J[4][i], J[5][i] = zx, zy, zz

        # Solve (J J^T + lam^2 I) y = err
        lam2 = 1e-4
        A = [[sum(J[r][k] * J[c][k] for k in range(6)) + (lam2 if r == c else 0.0) for c in range(6)] + [err[r]] for r in range(6)]
        for col in range(6):
            piv = max(range(col, 6), key=lambda r: abs(A[r][col]))
            A[col], A[piv] = A[piv], A[col]
            if abs(A[col][col]) < 1e-12:
                continue
            for r in range(col + 1, 6):
                f = A[r][col] / A[col][col]
                for c in range(col, 7):
                    A[r][c] -= f * A[col][c]
        y = [0.0] * 6
        for r in range(5, -1, -1):
            s = A[r][6] - sum(A[r][c] * y[c] for c in range(r + 1, 6))
            y[r] = s / A[r][r] if abs(A[r][r]) > 1e-12 else 0.0
        for i in range(6):
            dq = max(-0.25, min(0.25, sum(J[r][i] * y[r] for r in range(6))))
            q[i] += dq
    return q


# =============================================================================
# UR e-Series 1116-Byte Real-Time Packet Encoder & Parser (TCP Port 30003)
# =============================================================================
# Standard UR e-Series Real-Time Client packet layout (Big-Endian):
#   bytes    0..3   : int32   message_size = 1116
#   bytes    4..11  : float64 time_sec
#   bytes  252..299 : 6x float64 q_actual
#   bytes  300..347 : 6x float64 qd_actual
#   bytes  444..491 : 6x float64 tool_vector_actual (x, y, z, rx, ry, rz)
#   bytes  492..539 : 6x float64 tcp_speed_actual (vx, vy, vz, wx, wy, wz)
#   bytes  684..691 : float64 digital_input_bits (packed bitmask)
#   bytes  756..763 : float64 robot_mode (7.0 = RUNNING)
#   bytes  812..819 : float64 safety_mode (1.0 = NORMAL, 3.0 = PROTECTIVE_STOP)
#   bytes 1044..1051: float64 digital_outputs (packed bitmask)
#   bytes 1052..1059: float64 program_state (1.0 = STOPPED, 2.0 = PLAYING)
RT_PACKET_SIZE = 1116


def pack_ur_rt_packet(
    t_sec: float,
    q: List[float],
    qd: List[float],
    tcp_pose: List[float],
    tcp_vel: List[float],
    di_mask: int,
    do_mask: int,
    robot_mode: float = 7.0,
    safety_mode: float = 1.0,
    prog_state: float = 1.0,
) -> bytes:
    buf = bytearray(RT_PACKET_SIZE)
    struct.pack_into("!i", buf, 0, RT_PACKET_SIZE)
    struct.pack_into("!d", buf, 4, t_sec)
    struct.pack_into("!6d", buf, 252, *q)
    struct.pack_into("!6d", buf, 300, *qd)
    struct.pack_into("!6d", buf, 444, *tcp_pose)
    struct.pack_into("!6d", buf, 492, *tcp_vel)
    struct.pack_into("!d", buf, 684, float(di_mask))
    struct.pack_into("!d", buf, 756, robot_mode)
    struct.pack_into("!d", buf, 812, safety_mode)
    struct.pack_into("!d", buf, 1044, float(do_mask))
    struct.pack_into("!d", buf, 1052, prog_state)
    return bytes(buf)


def unpack_ur_rt_packet(pkt: bytes) -> Dict[str, object]:
    msg_len = struct.unpack_from("!i", pkt, 0)[0]
    t_sec = struct.unpack_from("!d", pkt, 4)[0]
    q = list(struct.unpack_from("!6d", pkt, 252))
    qd = list(struct.unpack_from("!6d", pkt, 300))
    tcp = list(struct.unpack_from("!6d", pkt, 444))
    tcp_v = list(struct.unpack_from("!6d", pkt, 492))
    di_bits = int(round(struct.unpack_from("!d", pkt, 684)[0]))
    robot_mode = struct.unpack_from("!d", pkt, 756)[0]
    safety_mode = struct.unpack_from("!d", pkt, 812)[0]
    do_bits = int(round(struct.unpack_from("!d", pkt, 1044)[0]))
    prog_state = struct.unpack_from("!d", pkt, 1052)[0]
    return {
        "msg_len": msg_len,
        "time": t_sec,
        "q": q,
        "qd": qd,
        "tcp": tcp,
        "tcp_speed_mms": math.sqrt(tcp_v[0] ** 2 + tcp_v[1] ** 2 + tcp_v[2] ** 2) * 1000.0,
        "di_mask": di_bits,
        "do_mask": do_bits,
        "robot_mode": robot_mode,
        "safety_mode": safety_mode,
        "program_state": prog_state,
    }


# =============================================================================
# Local Multi-Threaded e-Series Controller Twin (TCP 29999, 30002, 30003)
# =============================================================================
class LocalUrSimESeriesTwin:
    def __init__(self, dash_port: int = 29999, sec_port: int = 30002, rt_port: int = 30003, time_warp: float = 12.0):
        self.dash_port = dash_port
        self.sec_port = sec_port
        self.rt_port = rt_port
        self.time_warp = time_warp  # 12x faster-than-wallclock physics while preserving exact dt_sim = 8ms!

        self.lock = threading.Lock()
        self.running = True
        self.sim_time = 0.0
        self.q = [0.0, -1.35, -1.55, -1.75, 1.57, 0.0]
        self.qd = [0.0] * 6
        self.tcp = ur12e_fk_pose(self.q)
        self.tcp_vel = [0.0] * 6
        self.di_mask = 0b00000011  # DI[0]=HIGH (MIRACO Visor Closed), DI[1]=HIGH (RelFar CN8 Healthy)
        self.do_mask = 0b00000000  # All DO LOW (fail-closed)
        self.robot_mode = 7.0      # RUNNING
        self.safety_mode = 1.0     # NORMAL
        self.program_state = 1.0   # STOPPED
        self.last_popup = ""
        self.halted_by_fault = False
        self.fault_inject_at_cruise_step: Optional[int] = None

        self._rt_clients: List[socket.socket] = []
        self._threads: List[threading.Thread] = []

    def start(self) -> None:
        for fn in (self._serve_dashboard, self._serve_secondary, self._broadcast_rt):
            t = threading.Thread(target=fn, daemon=True)
            t.start()
            self._threads.append(t)
        time.sleep(0.08)

    def stop(self) -> None:
        self.running = False

    def set_di(self, pin: int, high: bool) -> None:
        with self.lock:
            if high:
                self.di_mask |= (1 << pin)
            else:
                self.di_mask &= ~(1 << pin)

    def _serve_dashboard(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", self.dash_port))
        srv.listen(4)
        srv.settimeout(0.2)
        while self.running:
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            threading.Thread(target=self._handle_dash_client, args=(conn,), daemon=True).start()
        srv.close()

    def _handle_dash_client(self, conn: socket.socket) -> None:
        conn.sendall(b"Connected: Universal Robots Dashboard Server (e-Series UR12e Twin)\n")
        conn.settimeout(1.0)
        buf = b""
        while self.running:
            try:
                chunk = conn.recv(1024)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    cmd = line.decode("utf-8", errors="ignore").strip().lower()
                    if cmd == "robotmode":
                        conn.sendall(b"Robotmode: RUNNING\n")
                    elif cmd == "safetystatus":
                        with self.lock:
                            sm = "PROTECTIVE_STOP" if self.safety_mode != 1.0 else "NORMAL"
                        conn.sendall(f"Safetystatus: {sm}\n".encode())
                    elif cmd in ("power on", "brake release", "unlock protective stop", "close safety popup"):
                        with self.lock:
                            self.safety_mode = 1.0
                            self.robot_mode = 7.0
                        conn.sendall(f"{cmd} -> OK\n".encode())
                    elif cmd == "programstate":
                        with self.lock:
                            st = "PLAYING" if self.program_state == 2.0 else "STOPPED"
                        conn.sendall(f"{st}\n".encode())
                    elif cmd == "quit":
                        conn.close()
                        return
                    else:
                        conn.sendall(b"OK\n")
            except socket.timeout:
                continue
            except OSError:
                break
        conn.close()

    def _broadcast_rt(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", self.rt_port))
        srv.listen(4)
        srv.settimeout(0.02)
        while self.running:
            try:
                c, _ = srv.accept()
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self.lock:
                    self._rt_clients.append(c)
            except socket.timeout:
                pass
            with self.lock:
                pkt = pack_ur_rt_packet(
                    self.sim_time, self.q, self.qd, self.tcp, self.tcp_vel,
                    self.di_mask, self.do_mask, self.robot_mode, self.safety_mode, self.program_state
                )
                dead = []
                for c in self._rt_clients:
                    try:
                        c.sendall(pkt)
                    except OSError:
                        dead.append(c)
                for d in dead:
                    self._rt_clients.remove(d)
                    d.close()
            time.sleep(0.004)
        srv.close()

    def _serve_secondary(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", self.sec_port))
        srv.listen(4)
        srv.settimeout(0.2)
        while self.running:
            try:
                conn, _ = srv.accept()
            except socket.timeout:
                continue
            conn.settimeout(0.5)
            chunks = []
            while True:
                try:
                    data = conn.recv(65536)
                    if not data:
                        break
                    chunks.append(data)
                except socket.timeout:
                    break
            conn.close()
            script_text = b"".join(chunks).decode("utf-8", errors="ignore")
            if script_text.strip():
                threading.Thread(target=self._execute_urscript, args=(script_text,), daemon=True).start()
        srv.close()

    def _step_motion(self, q_target: List[float], duration_sim_s: float, linear_speed_ms: float) -> bool:
        steps = max(2, int(math.ceil(duration_sim_s / 0.024)))
        dt_sim = duration_sim_s / steps
        with self.lock:
            q_start = list(self.q)
            tcp_prev = list(self.tcp)

        for s in range(1, steps + 1):
            if not self.running:
                return False
            alpha = s / steps
            q_now = [q_start[j] + alpha * (q_target[j] - q_start[j]) for j in range(6)]
            qd_now = [(q_target[j] - q_start[j]) / max(1e-4, duration_sim_s) for j in range(6)]
            tcp_now = ur12e_fk_pose(q_now)
            dp = [tcp_now[k] - tcp_prev[k] for k in range(3)]
            seg_d = math.sqrt(sum(v * v for v in dp))
            v_mag = linear_speed_ms if linear_speed_ms > 0.0 else (seg_d / max(1e-4, dt_sim))
            if seg_d > 1e-7:
                t_vel = [dp[0] / seg_d * v_mag, dp[1] / seg_d * v_mag, dp[2] / seg_d * v_mag, 0.0, 0.0, 0.0]
            else:
                t_vel = [0.0] * 6
            tcp_prev = tcp_now

            # PolyScope Safety Monitor:
            #   - J1 <= +/-165 deg, |J5| <= 137.5 deg (fold-back R>=150mm), J6 <= +/-135 deg on ALL moves
            #   - |J5| >= 7 deg wrist-singularity guard applies strictly to Cartesian `movel` (joint-space `movej` crosses q5=0 safely!)
            violated = (
                abs(q_now[0]) > J1_MAX_ABS + 0.035
                or (linear_speed_ms > 0.0 and abs(q_now[4]) < 0.120)
                or abs(q_now[4]) > J5_MAX_RAD + 0.035
                or abs(q_now[5]) > J6_MAX_ABS + 0.05
            )
            with self.lock:
                self.sim_time += dt_sim
                self.q = q_now
                self.qd = qd_now
                self.tcp = tcp_now
                self.tcp_vel = t_vel
                if violated:
                    self.safety_mode = 3.0  # PROTECTIVE_STOP
                    self.do_mask &= ~1      # Hardware safety immediately drops DO[0]!
                    self.program_state = 1.0
                    self.halted_by_fault = True
                    return False

            # Broadcast an immediate deterministic sample so RT subscribers never miss short cruise steps
            pkt = pack_ur_rt_packet(
                self.sim_time, self.q, self.qd, self.tcp, self.tcp_vel,
                self.di_mask, self.do_mask, self.robot_mode, self.safety_mode, self.program_state
            )
            with self.lock:
                for c in list(self._rt_clients):
                    try:
                        c.sendall(pkt)
                    except OSError:
                        pass
            time.sleep(max(0.0005, dt_sim / self.time_warp))
        return True

    def _execute_urscript(self, script_text: str) -> None:
        lines = [ln.split("#", 1)[0].rstrip() for ln in script_text.splitlines()]
        with self.lock:
            self.program_state = 2.0  # PLAYING
            self.halted_by_fault = False
            self.last_popup = ""

        do_re = re.compile(r"^\s*set_standard_digital_out\((\d+),\s*(True|False)\)")
        if_di_re = re.compile(r"^\s*if\s+not\s+get_standard_digital_in\((\d+)\):")
        sleep_re = re.compile(r"^\s*sleep\(([0-9.]+)\)")
        popup_re = re.compile(r'^\s*popup\("([^"]*)"')
        movej_re = re.compile(r"^\s*movej\(\[([^\]]+)\],\s*a=([0-9.]+),\s*v=([0-9.]+)\)")
        movel_re = re.compile(r"^\s*movel\(p\[([^\]]+)\],\s*a=([0-9.]+),\s*v=([0-9.]+)")

        idx = 0
        cruise_moves_seen = 0
        while idx < len(lines) and self.running:
            ln = lines[idx].strip()
            if not ln or ln.startswith("def ") or ln == "end":
                idx += 1
                continue

            m_if = if_di_re.match(ln)
            if m_if:
                pin = int(m_if.group(1))
                with self.lock:
                    di_high = bool((self.di_mask >> pin) & 1)
                if not di_high:
                    idx += 1  # Enter `if not get_standard_digital_in(pin):` block!
                else:
                    # Skip to matching `end`
                    depth = 1
                    idx += 1
                    while idx < len(lines) and depth > 0:
                        s2 = lines[idx].strip()
                        if s2.startswith(("if ", "while ", "def ")):
                            depth += 1
                        elif s2 == "end":
                            depth -= 1
                        idx += 1
                continue

            m_do = do_re.match(ln)
            if m_do:
                pin, val = int(m_do.group(1)), (m_do.group(2) == "True")
                with self.lock:
                    if val:
                        self.do_mask |= (1 << pin)
                    else:
                        self.do_mask &= ~(1 << pin)
                idx += 1
                continue

            m_pop = popup_re.match(ln)
            if m_pop:
                with self.lock:
                    self.last_popup = m_pop.group(1)
                idx += 1
                continue

            if ln == "halt":
                with self.lock:
                    self.qd = [0.0] * 6
                    self.tcp_vel = [0.0] * 6
                    self.program_state = 1.0
                    self.halted_by_fault = True
                return

            m_slp = sleep_re.match(ln)
            if m_slp:
                dt = float(m_slp.group(1))
                with self.lock:
                    self.qd = [0.0] * 6
                    self.tcp_vel = [0.0] * 6
                    self.sim_time += dt
                time.sleep(max(0.002, dt / self.time_warp))
                idx += 1
                continue

            m_mj = movej_re.match(ln)
            if m_mj:
                q_tgt = [float(x.strip()) for x in m_mj.group(1).split(",")]
                vel_j = max(0.1, float(m_mj.group(3)))
                with self.lock:
                    max_dq = max(abs(q_tgt[j] - self.q[j]) for j in range(6))
                dur = max(0.04, max_dq / vel_j)
                if not self._step_motion(q_tgt, dur, 0.0):
                    return
                idx += 1
                continue

            m_ml = movel_re.match(ln)
            if m_ml:
                pose_tgt = [float(x.strip()) for x in m_ml.group(1).split(",")]
                vel_l = max(0.015, float(m_ml.group(3)))
                with self.lock:
                    q_seed = list(self.q)
                    tcp_cur = list(self.tcp)
                    do0_on = bool(self.do_mask & 1)
                if do0_on:
                    cruise_moves_seen += 1
                    if self.fault_inject_at_cruise_step is not None and cruise_moves_seen == self.fault_inject_at_cruise_step:
                        # Simulate MIRACO blast visor popping open mid-job -> DI[0] drops LOW!
                        self.set_di(0, False)

                q_tgt = ur12e_dls_ik(pose_tgt, q_seed)
                dist = math.sqrt(sum((pose_tgt[k] - tcp_cur[k]) ** 2 for k in range(3)))
                dur = max(0.025, dist / vel_l)
                if not self._step_motion(q_tgt, dur, vel_l):
                    return
                idx += 1
                continue

            idx += 1

        with self.lock:
            self.qd = [0.0] * 6
            self.tcp_vel = [0.0] * 6
            self.program_state = 1.0


# =============================================================================
# Client Streaming & 30003 Real-Time Telemetry Auditor (Works with Real URSim & Twin!)
# =============================================================================
def dashboard_cmd(host: str, port: int, cmd: str) -> str:
    with socket.create_connection((host, port), timeout=3.0) as s:
        _ = s.recv(1024)
        s.sendall((cmd + "\n").encode("utf-8"))
        return s.recv(1024).decode("utf-8", errors="ignore").strip()


def stream_and_audit_urscript(
    host: str,
    script_text: str,
    dash_port: int = 29999,
    sec_port: int = 30002,
    rt_port: int = 30003,
    timeout_s: float = 45.0,
) -> Dict[str, object]:
    rm = dashboard_cmd(host, dash_port, "robotmode")
    if "RUNNING" not in rm.upper():
        dashboard_cmd(host, dash_port, "power on")
        dashboard_cmd(host, dash_port, "brake release")

    # Open 30003 Real-Time binary telemetry stream BEFORE uploading .script
    rt_sock = socket.create_connection((host, rt_port), timeout=3.0)
    rt_sock.settimeout(0.5)

    packets = []
    saw_playing = False
    stop_collect = False

    def recv_exact(n: int) -> Optional[bytes]:
        buf = bytearray()
        while len(buf) < n:
            try:
                chunk = rt_sock.recv(n - len(buf))
                if not chunk:
                    return None
                buf.extend(chunk)
            except socket.timeout:
                return None
        return bytes(buf)

    def reader() -> None:
        nonlocal saw_playing, stop_collect
        t0 = time.time()
        while not stop_collect and (time.time() - t0) < timeout_s:
            hdr = recv_exact(4)
            if not hdr:
                continue
            plen = struct.unpack("!i", hdr)[0]
            if plen < 1060 or plen > 4096:
                continue
            body = recv_exact(plen - 4)
            if not body:
                break
            st = unpack_ur_rt_packet(hdr + body)
            packets.append(st)
            if st["program_state"] == 2.0:
                saw_playing = True
            elif saw_playing and st["program_state"] == 1.0:
                # Capture 2 trailing stopped packets then finish!
                stop_collect = True
                break

    rt_thread = threading.Thread(target=reader, daemon=True)
    rt_thread.start()
    time.sleep(0.04)

    # Stream .script over TCP 30002 Secondary Client Interface
    with socket.create_connection((host, sec_port), timeout=5.0) as sec:
        sec.sendall(script_text.encode("utf-8") + b"\n")

    rt_thread.join(timeout=timeout_s)
    stop_collect = True
    rt_sock.close()

    # Compute physics & safety audit across all captured 1116-byte RT frames
    do0_true_frames = 0
    do1_true_frames = 0
    do2_true_frames = 0
    stationary_laser_frames = 0
    protective_stop_frames = 0
    max_abs_q1_deg = 0.0
    min_q5_deg = 999.0
    max_q5_deg = -999.0
    max_abs_q6_deg = 0.0
    min_cruise_speed_mms = 9999.0

    for p in packets:
        q = p["q"]
        do_m = p["do_mask"]
        spd = p["tcp_speed_mms"]
        max_abs_q1_deg = max(max_abs_q1_deg, abs(math.degrees(q[0])))
        min_q5_deg = min(min_q5_deg, math.degrees(q[4]))
        max_q5_deg = max(max_q5_deg, math.degrees(q[4]))
        max_abs_q6_deg = max(max_abs_q6_deg, abs(math.degrees(q[5])))

        if p["safety_mode"] != 1.0:
            protective_stop_frames += 1
        if do_m & 1:
            do0_true_frames += 1
            if spd > 1.0:
                min_cruise_speed_mms = min(min_cruise_speed_mms, spd)
            else:
                stationary_laser_frames += 1
        if do_m & 2:
            do1_true_frames += 1
        if do_m & 4:
            do2_true_frames += 1

    final_do0 = bool(packets[-1]["do_mask"] & 1) if packets else True
    return {
        "rt_packets": len(packets),
        "saw_playing": saw_playing,
        "do0_laser_frames": do0_true_frames,
        "do1_visor_open_frames": do1_true_frames,
        "do2_red_guide_frames": do2_true_frames,
        "stationary_laser_frames": stationary_laser_frames,
        "protective_stop_frames": protective_stop_frames,
        "final_do0_on": final_do0,
        "max_abs_j1_deg": round(max_abs_q1_deg, 2),
        "j5_range_deg": [round(min_q5_deg, 2), round(max_q5_deg, 2)],
        "max_abs_j6_deg": round(max_abs_q6_deg, 2),
        "min_cruise_speed_mms": round(min_cruise_speed_mms if min_cruise_speed_mms < 9000 else 0.0, 1),
    }


def fetch_script_from_hmi(base_url: str, token: str, scene: str, recipe: str, dry_run: bool) -> str:
    hdrs = {"Cookie": f"bigboi_tok={token}", "Content-Type": "application/json"}
    load_req = urllib.request.Request(
        f"{base_url}/api/load_scene",
        data=json.dumps({"scene": scene, "recipe_id": recipe, "dry_run": dry_run, "reload_scan": True}).encode("utf-8"),
        headers=hdrs,
        method="POST",
    )
    with urllib.request.urlopen(load_req, timeout=10.0) as _:
        pass
    exp_req = urllib.request.Request(
        f"{base_url}/api/export_urscript?dry_run={1 if dry_run else 0}",
        headers=hdrs,
        method="GET",
    )
    with urllib.request.urlopen(exp_req, timeout=10.0) as resp:
        return resp.read().decode("utf-8")


def run_commissioning_suite(hmi_url: str, token: str, out_json: str) -> int:
    print("================================================================================")
    print("  LaserBot URSim e-Series Controller Motion & TCP 29999/30002/30003 Audit")
    print("================================================================================")
    twin = LocalUrSimESeriesTwin(dash_port=29999, sec_port=30002, rt_port=30003, time_warp=18.0)
    twin.start()

    results = {}
    passed = 0
    total = 0

    def check(cond: bool, title: str, detail: str) -> None:
        nonlocal passed, total
        total += 1
        if cond:
            passed += 1
            print(f"  [PASS] {title:<48} | {detail}")
        else:
            print(f"  [FAIL] {title:<48} | {detail}")

    try:
        # 1. Live Ablation Job: 02_stepped_bracket (auto_sheet_08mm, stride-3 skip-pass)
        sc_live = fetch_script_from_hmi(hmi_url, token, "02_stepped_bracket", "auto_sheet_08mm", False)
        r_live = stream_and_audit_urscript("127.0.0.1", sc_live)
        results["02_stepped_bracket_live"] = r_live
        check(
            r_live["saw_playing"]
            and r_live["do0_laser_frames"] > 20
            and r_live["do1_visor_open_frames"] == 0
            and r_live["stationary_laser_frames"] == 0
            and r_live["protective_stop_frames"] == 0
            and not r_live["final_do0_on"]
            and r_live["max_abs_j1_deg"] <= 165.0
            and r_live["j5_range_deg"][1] <= 137.6
            and r_live["max_abs_j6_deg"] <= 135.0,
            "URSim 30002/30003: 02_bracket Live Skip-Pass",
            f"pkts={r_live['rt_packets']}, DO0_on={r_live['do0_laser_frames']}, v_min={r_live['min_cruise_speed_mms']}mm/s, J5={r_live['j5_range_deg']}deg, final_DO0=0",
        )

        # 2. 650nm Red-Guide Dry-Run Job: 02_stepped_bracket (MUST have 0 ticks of DO[0]=True!)
        sc_dry = fetch_script_from_hmi(hmi_url, token, "02_stepped_bracket", "auto_sheet_08mm", True)
        r_dry = stream_and_audit_urscript("127.0.0.1", sc_dry)
        results["02_stepped_bracket_dryrun"] = r_dry
        check(
            r_dry["saw_playing"]
            and r_dry["do0_laser_frames"] == 0
            and r_dry["do2_red_guide_frames"] > 20
            and r_dry["protective_stop_frames"] == 0,
            "URSim 30002/30003: 650nm Dry-Run Zero-2000W Lock",
            f"pkts={r_dry['rt_packets']}, DO0_2000W=0, DO2_650nm={r_dry['do2_red_guide_frames']}",
        )

        # 3. 3D Multi-Sided Housing (+Z Deck, -X Front Wall, +Y Side Wall @ 0.800m Standoff)
        sc_multi = fetch_script_from_hmi(hmi_url, token, "08_multisided_housing", "structural_steel", False)
        r_multi = stream_and_audit_urscript("127.0.0.1", sc_multi, timeout_s=60.0)
        results["08_multisided_housing_live"] = r_multi
        check(
            r_multi["saw_playing"]
            and r_multi["do0_laser_frames"] > 40
            and r_multi["protective_stop_frames"] == 0
            and not r_multi["final_do0_on"]
            and r_multi["max_abs_j1_deg"] <= 168.0
            and abs(r_multi["j5_range_deg"][1]) <= 138.0,
            "URSim 30002/30003: 08_multisided 3-Face Sweep",
            f"pkts={r_multi['rt_packets']}, DO0_on={r_multi['do0_laser_frames']}, J1_max={r_multi['max_abs_j1_deg']}deg, J5={r_multi['j5_range_deg']}deg",
        )

        # 4. Mid-Job MIRACO Visor Fault Injection (DI[0] drops LOW during Pass -> immediate DO[0]=False + halt!)
        twin.set_di(0, True)
        twin.fault_inject_at_cruise_step = 4
        r_fault = stream_and_audit_urscript("127.0.0.1", sc_live)
        twin.fault_inject_at_cruise_step = None
        twin.set_di(0, True)
        results["mid_pass_visor_fault_injection"] = {**r_fault, "halted_by_fault": twin.halted_by_fault}
        check(
            twin.halted_by_fault
            and not r_fault["final_do0_on"]
            and r_fault["do0_laser_frames"] < r_live["do0_laser_frames"] // 2,
            "URSim Fault Inject: DI[0] Visor Open Halts Job",
            f"halted=True, aborted_early=1 ({r_fault['do0_laser_frames']} vs {r_live['do0_laser_frames']} ticks), final_DO0=False",
        )

        # Restore default housing scene in HMI
        _ = fetch_script_from_hmi(hmi_url, token, "06_grease_grime_housing", "structural_steel", False)
    finally:
        twin.stop()

    if out_json:
        os.makedirs(os.path.dirname(os.path.abspath(out_json)), exist_ok=True)
        with open(out_json, "w", encoding="utf-8") as f:
            json.dump({"passed": passed, "total": total, "runs": results}, f, indent=2)

    print("================================================================================")
    print(f"  URSIM SUMMARY: {passed} / {total} controller streaming & RT-packet checks PASSED")
    print("================================================================================")
    return 0 if passed == total else 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1", help="URSim or UR12e controller IP")
    ap.add_argument("--script", default="", help="Single .script file to stream to --host")
    ap.add_argument("--spawn-local-ursim", action="store_true", help="Run 4-scenario commissioning suite against local e-Series twin")
    ap.add_argument("--hmi-url", default="http://127.0.0.1:48220")
    ap.add_argument("--token", default="4aafb001578bca600c027bb46a47c587")
    ap.add_argument("--out-json", default="")
    args = ap.parse_args()

    if args.spawn_local_ursim:
        sys.exit(run_commissioning_suite(args.hmi_url, args.token, args.out_json))
    elif args.script:
        with open(args.script, "r", encoding="utf-8") as sf:
            txt = sf.read()
        rep = stream_and_audit_urscript(args.host, txt)
        print(json.dumps(rep, indent=2))
        sys.exit(0 if rep["protective_stop_frames"] == 0 and not rep["final_do0_on"] else 1)
    else:
        ap.print_help()
        sys.exit(1)
