#pragma once
#include "math3d.hpp"
#include <string>
#include <vector>
#include <map>
#include <array>
#include <fstream>
#include <sstream>
#include <iomanip>

namespace bigboi {

struct RobotProfile {
    std::string id = "ur12e";
    std::string displayName = "UR12e (1300mm / 12.5kg)";
    std::string kinematicFamily = "ur"; // "ur" (analytical) or "generic_6dof" (Jacobian DLS)
    double reachM = 1.300;
    double payloadKg = 12.5;
    std::array<double, 6> dhD     = { 0.1807,  0.0,      0.0,     0.17415,  0.11985, 0.11655 };
    std::array<double, 6> dhA     = { 0.0,    -0.6127,  -0.57155, 0.0,      0.0,     0.0     };
    std::array<double, 6> dhAlpha = { kPi/2.0, 0.0,      0.0,     kPi/2.0, -kPi/2.0, 0.0     };
    std::array<double, 6> linkRadii = { 0.085, 0.075, 0.065, 0.055, 0.055, 0.050 };
    double baseQ1MaxAbs  = 2.8798; // +/-165 deg DC-03 pedestal bulkhead umbilical wrap limit
    double wristQ5Min    = 0.2000; // >= 11.5 deg straight-wrist QBH bend-radius guard (R >= 150mm)
    double wristQ5Max    = 2.4000; // <= 137.5 deg fold-back QBH bend-radius guard (tightened from 2.98 rad via 3D dresspack sim!)
    double wristQ6MaxAbs = 2.3562; // +/-135 deg peak J6 roll (with 360mm forearm spring retractor)
    std::array<double, 3> themeRgb = { 0.24, 0.58, 0.88 };
};

struct LaserHeadSpec {
    std::string model = "FWH20-DC30A-V4-T";
    double focalStandoffM = 0.800; // F800mm standard focus drawer per RelFar manual Sec 1.1
    double maxScanLengthMm = 300.0;
    double maxScanWidthMm = 300.0;
    double maxScanSpeedMms = 20000.0;
    double headMassKg = 0.96;
    double lensTempLimitC = 50.0;
};

// Modular Subsystem Feature Switches for Component-by-Component & Combo Bench Testing
struct SubsystemToggles {
    // Vision & Segmentation Layer
    bool domainInfill      = true; // Mixed Sparse-Z+RGB solar washout completion & Low-Light 850nm NIR gain
    bool bufferDilation    = true; // Surface-constrained coplanar overscan buffer (+8mm default)
    bool smartPattern      = true; // Auto-select RelFar FWH20 galvo waveform 0..8, width, step, power

    // Kinematics & Trajectory Physics Layer
    bool viterbiContinuity = true; // Global Viterbi DP across IK branches (false = stateless per-waypoint IK)
    bool leadInOutRapids   = true; // Tangent 15-18mm non-emitting Lead-In/Out + +45mm Air-Rapid retracts
    bool thermalSkipPass   = true; // Interleaved skip-pass knitting (false = sequential 0,1,2... pass order)
    bool feedModulation    = true; // 1D per-waypoint contaminant density speed scaling + 1kHz sensor law

    // Closed-Loop & Sim-Bench Isolation Layer
    bool autoTouchup       = true; // Post-pass Verify auto-plans micro-touchup on residual islands (false = 1-pass open-loop)
    bool collisionGate     = true; // Obstacle/table/beam-occlusion gate (if false: SIM BENCH VISUALIZATION ONLY; live laser locked!)

    static SubsystemToggles allOn() { return SubsystemToggles{}; }

    static SubsystemToggles bareMinimal() {
        SubsystemToggles t;
        t.domainInfill      = false;
        t.bufferDilation    = false;
        t.smartPattern      = false;
        t.viterbiContinuity = false;
        t.leadInOutRapids   = false;
        t.thermalSkipPass   = false;
        t.feedModulation    = false;
        t.autoTouchup       = false;
        t.collisionGate     = true; // Keep safety collision gate ON unless explicitly bypassed for sim viz
        return t;
    }

    static SubsystemToggles visionOnly() {
        SubsystemToggles t = bareMinimal();
        t.domainInfill   = true;
        t.bufferDilation = true;
        t.smartPattern   = true;
        return t;
    }

    static SubsystemToggles motionOnly() {
        SubsystemToggles t = bareMinimal();
        t.viterbiContinuity = true;
        t.leadInOutRapids   = true;
        t.thermalSkipPass   = true;
        t.feedModulation    = true;
        return t;
    }
};

struct CellConfig {
    std::string activeRobotId = "ur12e";
    double tableZM = -0.55;
    bool turret90Mode = false;        // false = Co-Pointing 12-deg toe-in (default); true = 90-deg side-turret scanner mount
    double plumePurgeDelayMs = 220.0; // Mandatory 150-300ms post-zap fume purge delay before opening MIRACO blast visor
    LaserHeadSpec laser;
    std::array<double, 6> flangeToScannerUr         = { 0.065, -0.085, 0.042, 0.1396, -0.2182, 0.0524 };
    std::array<double, 6> flangeToScannerTurret90Ur = { 0.085, -0.065, 0.055, 0.0000,  1.5708, 0.0000 };
    std::array<double, 6> flangeToLaserUr           = { 0.000,  0.075, 0.110, 0.0,     0.0,    0.0    };
    double codedBoardPitchM = 0.0300;
    std::array<uint16_t, 24> codedBoardCodebook12{{
        0x017, 0x01B, 0x01D, 0x027, 0x02B, 0x02D,
        0x033, 0x035, 0x039, 0x047, 0x04B, 0x04D,
        0x053, 0x055, 0x059, 0x05F, 0x063, 0x065,
        0x069, 0x06F, 0x071, 0x077, 0x07B, 0x07D
    }};
    std::map<std::string, RobotProfile> robots;

    Mat4 T_flange_scanner() const {
        const auto& u = turret90Mode ? flangeToScannerTurret90Ur : flangeToScannerUr;
        return Mat4::fromUrPose(u[0], u[1], u[2], u[3], u[4], u[5]);
    }
    Mat4 T_flange_laser() const {
        const auto& u = flangeToLaserUr;
        return Mat4::fromUrPose(u[0], u[1], u[2], u[3], u[4], u[5]);
    }

    const RobotProfile& activeRobot() const {
        auto it = robots.find(activeRobotId);
        if (it != robots.end()) return it->second;
        static RobotProfile fallback;
        return fallback;
    }

    static CellConfig defaults() {
        CellConfig cfg;
        RobotProfile ur12;
        cfg.robots["ur12e"] = ur12;

        RobotProfile ur20;
        ur20.id = "ur20"; ur20.displayName = "UR20 (1750mm / 20kg)"; ur20.kinematicFamily = "ur";
        ur20.reachM = 1.750; ur20.payloadKg = 20.0;
        ur20.dhD = {0.2363, 0.0, 0.0, 0.2010, 0.1593, 0.1543};
        ur20.dhA = {0.0, -0.8620, -0.7287, 0.0, 0.0, 0.0};
        ur20.linkRadii = {0.105, 0.090, 0.078, 0.065, 0.065, 0.060};
        ur20.themeRgb = {0.20, 0.68, 0.92};
        cfg.robots["ur20"] = ur20;

        RobotProfile ur5;
        ur5.id = "ur5e"; ur5.displayName = "UR5e (850mm / 5kg)"; ur5.kinematicFamily = "ur";
        ur5.reachM = 0.850; ur5.payloadKg = 5.0;
        ur5.dhD = {0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996};
        ur5.dhA = {0.0, -0.4250, -0.3922, 0.0, 0.0, 0.0};
        ur5.linkRadii = {0.070, 0.060, 0.052, 0.045, 0.045, 0.042};
        ur5.themeRgb = {0.35, 0.62, 0.85};
        cfg.robots["ur5e"] = ur5;

        RobotProfile kuka;
        kuka.id = "kuka_kr10_r1420"; kuka.displayName = "KUKA KR10 R1420 (1420mm / 10kg)";
        kuka.kinematicFamily = "generic_6dof";
        kuka.reachM = 1.420; kuka.payloadKg = 10.0;
        kuka.dhD = {0.400, 0.0, 0.0, 0.660, 0.0, 0.080};
        kuka.dhA = {0.150, -0.610, -0.020, 0.0, 0.0, 0.0};
        kuka.dhAlpha = {kPi/2.0, 0.0, kPi/2.0, -kPi/2.0, kPi/2.0, 0.0};
        kuka.linkRadii = {0.095, 0.080, 0.070, 0.060, 0.055, 0.050};
        kuka.themeRgb = {0.95, 0.48, 0.12};
        cfg.robots["kuka_kr10_r1420"] = kuka;

        return cfg;
    }

    // Minimal zero-dependency parser for key fields in cell_config.json (plus custom robot blocks)
    static CellConfig loadFromFile(const std::string& path) {
        CellConfig cfg = defaults();
        std::ifstream ifs(path);
        if (!ifs) return cfg;
        std::string txt((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());

        auto readStr = [&](const std::string& src, const std::string& k, std::string& out) {
            size_t p = src.find("\"" + k + "\"");
            if (p == std::string::npos) return;
            size_t q1 = src.find('"', src.find(':', p) + 1);
            size_t q2 = src.find('"', q1 + 1);
            if (q1 != std::string::npos && q2 != std::string::npos) out = src.substr(q1 + 1, q2 - q1 - 1);
        };
        auto readNum = [&](const std::string& src, const std::string& k, double& out) {
            size_t p = src.find("\"" + k + "\"");
            if (p == std::string::npos) return;
            size_t c = src.find(':', p);
            if (c != std::string::npos) { try { out = std::stod(src.substr(c + 1)); } catch (...) {} }
        };
        auto readArr = [&](const std::string& src, const std::string& k, double* dst, size_t cnt) {
            size_t p = src.find("\"" + k + "\"");
            if (p == std::string::npos) return;
            size_t b1 = src.find('[', p), b2 = src.find(']', b1);
            if (b1 == std::string::npos || b2 == std::string::npos) return;
            std::stringstream ss(src.substr(b1 + 1, b2 - b1 - 1));
            for (size_t i = 0; i < cnt; ++i) {
                std::string tok;
                if (!std::getline(ss, tok, ',')) break;
                try { dst[i] = std::stod(tok); } catch (...) {}
            }
        };

        auto readBool = [&](const std::string& src, const std::string& k, bool& out) {
            size_t p = src.find("\"" + k + "\"");
            if (p == std::string::npos) return;
            size_t c = src.find(':', p);
            if (c != std::string::npos) {
                std::string tail = src.substr(c + 1, 12);
                if (tail.find("true") != std::string::npos) out = true;
                else if (tail.find("false") != std::string::npos) out = false;
            }
        };

        readStr(txt, "active_robot_id", cfg.activeRobotId);
        readNum(txt, "table_z_m", cfg.tableZM);
        readBool(txt, "turret_90_mode", cfg.turret90Mode);
        readNum(txt, "plume_purge_delay_ms", cfg.plumePurgeDelayMs);
        readStr(txt, "model", cfg.laser.model);
        readNum(txt, "focal_standoff_m", cfg.laser.focalStandoffM);
        readNum(txt, "max_scan_speed_mms", cfg.laser.maxScanSpeedMms);
        readArr(txt, "T_flange_scanner_ur_pose", cfg.flangeToScannerUr.data(), 6);
        readArr(txt, "T_flange_laser_ur_pose", cfg.flangeToLaserUr.data(), 6);
        readNum(txt, "coded_board_pitch_m", cfg.codedBoardPitchM);
        {
            double cbTmp[24]{};
            for (size_t i = 0; i < 24; ++i) cbTmp[i] = double(cfg.codedBoardCodebook12[i]);
            readArr(txt, "coded_board_codebook_12", cbTmp, 24);
            for (size_t i = 0; i < 24; ++i) cfg.codedBoardCodebook12[i] = uint16_t(int(std::round(cbTmp[i])) & 0x0FFF);
        }

        // Parse any robot blocks inside "robot_profiles"
        size_t rpPos = txt.find("\"robot_profiles\"");
        if (rpPos != std::string::npos) {
            size_t cur = txt.find('{', rpPos) + 1;
            while (cur < txt.size()) {
                size_t k1 = txt.find('"', cur);
                if (k1 == std::string::npos) break;
                size_t k2 = txt.find('"', k1 + 1);
                if (k2 == std::string::npos) break;
                std::string rid = txt.substr(k1 + 1, k2 - k1 - 1);
                size_t bStart = txt.find('{', k2);
                if (bStart == std::string::npos) break;
                int depth = 1;
                size_t bEnd = bStart + 1;
                while (bEnd < txt.size() && depth > 0) {
                    if (txt[bEnd] == '{') depth++;
                    else if (txt[bEnd] == '}') depth--;
                    bEnd++;
                }
                if (depth != 0) break;
                std::string sub = txt.substr(bStart, bEnd - bStart);
                RobotProfile prof = cfg.robots.count(rid) ? cfg.robots[rid] : RobotProfile{};
                prof.id = rid;
                readStr(sub, "display_name", prof.displayName);
                readStr(sub, "kinematic_family", prof.kinematicFamily);
                readNum(sub, "reach_m", prof.reachM);
                readNum(sub, "payload_kg", prof.payloadKg);
                readArr(sub, "dh_d_m", prof.dhD.data(), 6);
                readArr(sub, "dh_a_m", prof.dhA.data(), 6);
                readArr(sub, "dh_alpha_rad", prof.dhAlpha.data(), 6);
                readArr(sub, "link_radii_m", prof.linkRadii.data(), 6);
                readArr(sub, "theme_rgb", prof.themeRgb.data(), 3);
                double q5mm[2] = {prof.wristQ5Min, prof.wristQ5Max};
                readArr(sub, "wrist_q5_min_max_rad", q5mm, 2);
                prof.wristQ5Min = q5mm[0]; prof.wristQ5Max = q5mm[1];
                readNum(sub, "wrist_q6_max_abs_rad", prof.wristQ6MaxAbs);
                readNum(sub, "base_q1_max_abs_rad", prof.baseQ1MaxAbs);
                cfg.robots[rid] = prof;
                cur = bEnd;
                size_t nextComma = txt.find(',', cur);
                size_t outerClose = txt.find('}', cur);
                if (outerClose != std::string::npos && (nextComma == std::string::npos || outerClose < nextComma)) break;
                cur = (nextComma != std::string::npos) ? nextComma + 1 : txt.size();
            }
        }
        return cfg;
    }

    bool saveToFile(const std::string& path) const {
        std::ofstream os(path);
        if (!os) return false;
        auto writeArr = [&](const double* a, size_t n) {
            os << "[";
            for (size_t i = 0; i < n; ++i) { if (i) os << ", "; os << std::fixed << std::setprecision(5) << a[i]; }
            os << "]";
        };
        os << "{\n"
           << "  \"active_robot_id\": \"" << activeRobotId << "\",\n"
           << "  \"turret_90_mode\": " << (turret90Mode ? "true" : "false") << ",\n"
           << "  \"plume_purge_delay_ms\": " << std::fixed << std::setprecision(1) << plumePurgeDelayMs << ",\n"
           << "  \"cell_geometry\": {\n"
           << "    \"table_z_m\": " << std::fixed << std::setprecision(4) << tableZM << ",\n"
           << "    \"min_table_clearance_m\": 0.015,\n"
           << "    \"min_obstacle_clearance_m\": 0.015\n"
           << "  },\n"
           << "  \"laser_head\": {\n"
           << "    \"manufacturer\": \"Shenzhen RelFar Intelligent Technology Co., Ltd.\",\n"
           << "    \"model\": \"" << laser.model << "\",\n"
           << "    \"focal_standoff_m\": " << std::fixed << std::setprecision(3) << laser.focalStandoffM << ",\n"
           << "    \"max_scan_range_mm\": [" << laser.maxScanLengthMm << ", " << laser.maxScanWidthMm << "],\n"
           << "    \"max_scan_speed_mms\": " << laser.maxScanSpeedMms << ",\n"
           << "    \"head_mass_kg\": " << laser.headMassKg << "\n"
           << "  },\n"
           << "  \"calibrated_transforms\": {\n"
           << "    \"T_flange_scanner_ur_pose\": "; writeArr(flangeToScannerUr.data(), 6); os << ",\n"
           << "    \"T_flange_laser_ur_pose\": "; writeArr(flangeToLaserUr.data(), 6); os << ",\n"
           << "    \"coded_board_pitch_m\": " << std::fixed << std::setprecision(5) << codedBoardPitchM << ",\n"
           << "    \"coded_board_codebook_12\": [";
        for (size_t i = 0; i < 24; ++i) { if (i) os << ", "; os << codedBoardCodebook12[i]; }
        os << "]\n"
           << "  },\n"
           << "  \"robot_profiles\": {\n";
        size_t idx = 0;
        for (const auto& [rid, r] : robots) {
            os << "    \"" << rid << "\": {\n"
               << "      \"display_name\": \"" << r.displayName << "\",\n"
               << "      \"kinematic_family\": \"" << r.kinematicFamily << "\",\n"
               << "      \"reach_m\": " << r.reachM << ",\n"
               << "      \"payload_kg\": " << r.payloadKg << ",\n"
               << "      \"dh_d_m\": "; writeArr(r.dhD.data(), 6); os << ",\n"
               << "      \"dh_a_m\": "; writeArr(r.dhA.data(), 6); os << ",\n"
               << "      \"dh_alpha_rad\": "; writeArr(r.dhAlpha.data(), 6); os << ",\n"
               << "      \"link_radii_m\": "; writeArr(r.linkRadii.data(), 6); os << ",\n"
               << "      \"wrist_q5_min_max_rad\": [" << r.wristQ5Min << ", " << r.wristQ5Max << "],\n"
               << "      \"wrist_q6_max_abs_rad\": " << r.wristQ6MaxAbs << ",\n"
               << "      \"base_q1_max_abs_rad\": " << r.baseQ1MaxAbs << ",\n"
               << "      \"theme_rgb\": "; writeArr(r.themeRgb.data(), 3); os << "\n"
               << "    }" << (++idx < robots.size() ? "," : "") << "\n";
        }
        os << "  }\n}\n";
        return os.good();
    }
};

} // namespace bigboi
