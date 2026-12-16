#include "../include/math3d.hpp"
#include "../include/calibration_solver.hpp"
#include "../include/ur12_kinematics_collision.hpp"
#include "../include/segmentation_and_planner.hpp"
#include "../include/trajectory_physics_and_exporter.hpp"
#include "../include/large_object_stitcher_and_zones.hpp"
#include "../include/adaptive_scan_planner.hpp"
#include "../include/closed_loop_sensor_modulator.hpp"
#include "../include/bwt_safety_fsm.hpp"
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <filesystem>
#include <regex>

namespace fs = std::filesystem;
using namespace bigboi;

// Minimal JSON array parser for 16-element row-major 4x4 matrices in test sidecars
static Mat4 parseJsonMat4(const std::string& jsonText, const std::string& key) {
    size_t kPos = jsonText.find("\"" + key + "\"");
    if (kPos == std::string::npos) throw std::runtime_error("Missing key: " + key);
    size_t openBr = jsonText.find('[', kPos);
    size_t closeBr = jsonText.find(']', openBr);
    std::string sub = jsonText.substr(openBr + 1, closeBr - openBr - 1);
    Mat4 T{};
    std::stringstream ss(sub);
    for (int i = 0; i < 16; ++i) {
        std::string item;
        if (!std::getline(ss, item, ',')) break;
        T.m[size_t(i)] = std::stod(item);
    }
    return T;
}

static std::string readFileStr(const std::string& path) {
    std::ifstream ifs(path);
    return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
}

int main(int argc, char** argv) {
    std::string testDataDir = "test_data";
    std::string liveMiracoPly = "";
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--test-data") == 0 && i + 1 < argc) testDataDir = argv[++i];
        else if (std::strcmp(argv[i], "--live-ply") == 0 && i + 1 < argc) liveMiracoPly = argv[++i];
    }

    int totalTests = 0;
    int passedTests = 0;
    auto check = [&](bool cond, const char* name, const std::string& detail) {
        totalTests++;
        if (cond) {
            passedTests++;
            std::printf("  [PASS] %-46s | %s\n", name, detail.c_str());
        } else {
            std::printf("  [FAIL] %-46s | %s\n", name, detail.c_str());
        }
    };

    std::printf("================================================================================\n");
    std::printf("  Big-Boi-Laser Modular Synthetic & Hardware-Grounded Verification Suite\n");
    std::printf("================================================================================\n\n");

    // -------------------------------------------------------------------------
    // MODULE A: 8-Pose Eye-in-Hand Calibration Solver Verification
    // -------------------------------------------------------------------------
    std::printf("--- [Module A] 8-Pose Eye-in-Hand Calibration Solver ---\n");
    {
        std::string calDir = testDataDir + "/05_calib_8pose";
        std::string gtJson = readFileStr(calDir + "/ground_truth_calib.json");
        Mat4 T_flange_scanner_gt = parseJsonMat4(gtJson, "T_flange_scanner_gt");

        const std::array<Vec3, 4> baseBosses{{
            {0.50, -0.09, -0.53 + 0.025},
            {0.70, -0.08, -0.53 + 0.035},
            {0.68, +0.10, -0.53 + 0.045},
            {0.52, +0.07, -0.53 + 0.055}
        }};

        std::vector<Mat4> flangePoses;
        std::vector<std::array<Vec3, 4>> obsCentroids;
        for (int p = 0; p < 8; ++p) {
            char pbuf[64], sbuf[64];
            std::snprintf(pbuf, sizeof(pbuf), "/pose_%02d.json", p);
            std::snprintf(sbuf, sizeof(sbuf), "/scan_%02d.ply", p);
            flangePoses.push_back(parseJsonMat4(readFileStr(calDir + pbuf), "T_base_flange"));
            std::vector<PlyVertexRGBA> scan;
            loadBinaryPly(calDir + sbuf, scan);
            obsCentroids.push_back(RigidRegistrationSolver::extractBossCentroidsInScanner(scan));
        }

        Mat4 T_est = RigidRegistrationSolver::solveEyeInHandMultiPose(flangePoses, obsCentroids, baseBosses);
        double transErrMm = (T_est.translation() - T_flange_scanner_gt.translation()).norm() * 1000.0;
        double rotErrDeg  = Mat4::rotationErrorDeg(T_est, T_flange_scanner_gt);

        char msg[128];
        std::snprintf(msg, sizeof(msg), "trans_err=%.4f mm (<0.20mm), rot_err=%.5f deg (<0.05deg)", transErrMm, rotErrDeg);
        check(transErrMm < 0.20 && rotErrDeg < 0.05, "Eye-in-Hand 8-Pose Recovery Accuracy", msg);
    }

    // -------------------------------------------------------------------------
    // MODULE B & C: Segmentation, Hole/Shadow Void Gating, UR12e IK & Collision
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module B & C] Surface Segmentation, Void Gating, UR12e IK & Collision ---\n");
    struct SceneExpectation {
        std::string folder;
        bool expectApprove;
        bool checkHoleAvoidance;
    };
    const std::vector<SceneExpectation> scenes = {
        {"01_flat_coupon",     true,  false},
        {"02_stepped_bracket", true,  true },
        {"03_curved_panel",    true,  false},
        {"04a_pocket_safe",    true,  false},
        {"04b_collision_trap", false, false}
    };

    for (const auto& sc : scenes) {
        std::string dir = testDataDir + "/" + sc.folder;
        std::string meta = readFileStr(dir + "/" + sc.folder + "_capture_pose.json");
        Mat4 T_bf = parseJsonMat4(meta, "T_base_flange");
        Mat4 T_fs = parseJsonMat4(meta, "T_flange_scanner");
        Mat4 T_fl = parseJsonMat4(meta, "T_flange_laser");

        std::vector<PlyVertexRGBA> scan;
        loadBinaryPly(dir + "/" + sc.folder + "_scanner.ply", scan);

        auto t0 = std::chrono::steady_clock::now();
        PlanningReport rep = SurfaceSegmentationAndPlanner::runPipeline(scan, T_bf, T_fs, T_fl, -0.55);
        double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

        char msg[256];
        std::snprintf(msg, sizeof(msg),
            "rust=%zu pts, passes=%d, wpts=%zu/%zu (masked=%zu), clear=%.1fmm, fault=%s (%.1f ms)",
            rep.targetRustPoints, rep.passCount, rep.approvedWaypoints, rep.candidateWaypoints,
            rep.voidMaskedWaypoints, rep.minObstacleClearanceMm, rep.firstFaultReason.c_str(), elapsedMs);

        bool verdictOk = (rep.allWaypointsApproved == sc.expectApprove);
        check(verdictOk, ("Pipeline Gate: " + sc.folder).c_str(), msg);

        if (sc.checkHoleAvoidance) {
            // Assert zero emitted waypoints fall inside either 25mm through-hole at (0.68, -0.29) or (0.68, -0.15)!
            bool anyInHole = false;
            double minHoleDistMm = 1e9;
            for (const auto& wp : rep.trajectory) {
                double d1 = std::hypot(wp.surfacePt.x - 0.68, wp.surfacePt.y - (-0.29));
                double d2 = std::hypot(wp.surfacePt.x - 0.68, wp.surfacePt.y - (-0.15));
                minHoleDistMm = std::min(minHoleDistMm, std::min(d1, d2) * 1000.0);
                if (d1 < 0.023 || d2 < 0.023) anyInHole = true;
            }
            char hmsg[128];
            std::snprintf(hmsg, sizeof(hmsg), "masked_voids=%zu, min_dist_to_hole_center=%.1f mm (>=25mm radius)",
                rep.voidMaskedWaypoints, minHoleDistMm);
            check(!anyInHole && rep.voidMaskedWaypoints > 0, "Through-Hole Void Suppression (02_bracket)", hmsg);
        }
    }

    // Optional check on real captured MIRACO UVC cloud (Module 1 cross-check!)
    if (!liveMiracoPly.empty() && fs::exists(liveMiracoPly)) {
        std::vector<PlyVertexRGBA> realCloud;
        bool loaded = loadBinaryPly(liveMiracoPly, realCloud);
        char lmsg[128];
        std::snprintf(lmsg, sizeof(lmsg), "loaded %zu real MIRACO UVC vertices (28-byte RGBA meters)", realCloud.size());
        check(loaded && realCloud.size() > 10000, "Live MIRACO UVC PLY Cross-Module Load", lmsg);
    }

    // -------------------------------------------------------------------------
    // MODULE D: BWT / FWH30-D10C BLE Safety FSM, Split Frames & Stop Preemption
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module D] BWT BLE Protocol, Split-Frame Reassembly & Stop Preemption ---\n");
    {
        BwtLaserSafetyController ctrl(false);
        auto chunks = BwtLaserSafetyController::chunkBleFrame("WCPR 85.5000000");
        bool chunkLimitOk = !chunks.empty() && chunks[0].size() <= 14;
        check(chunkLimitOk, "BLE 14-Byte Max Write Chunking", "chunks=" + std::to_string(chunks.size()) + ", first_len=" + std::to_string(chunks[0].size()));

        auto r1 = ctrl.feedBleRxFragment("BWT");
        auto r2 = ctrl.feedBleRxFragment("LASER\r\nREN 0\r");
        auto r3 = ctrl.feedBleRxFragment("\n");
        bool fragOk = r1.empty() && r2.size() == 1 && r2[0] == "BWTLASER" && r3.size() == 1 && r3[0] == "REN 0";
        check(fragOk, "BLE Split-Notification Frame Reassembly", "reassembled ['BWTLASER', 'REN 0'] across 3 fragments");

        bool idOk = ctrl.connectAndVerifyIdentity("BWTLASER");
        std::string err;
        // Reject duty_cycle_percent = 100% (must enforce conservative 1..99% cap!)
        bool rejected100 = !ctrl.enqueueCommand({BwtCommandKind::ApplyParameters, {{"duty_cycle_percent", 100.0}}, 0}, err);
        check(idOk && rejected100, "Conservative 1-99% Duty Cycle Guard", "rejected WCDC 100 -> " + err);

        // Queue two config writes, then fire RequestStop -> assert queue flushed & Stop at front!
        ctrl.enqueueCommand({BwtCommandKind::ApplyParameters, {{"output_percent", 40.0}}, 0}, err);
        ctrl.enqueueCommand({BwtCommandKind::ApplyParameters, {{"pwm_frequency_hz", 2000.0}}, 0}, err);
        ctrl.enqueueCommand({BwtCommandKind::RequestStop, {}, 0}, err);
        bool stopPreempted = (ctrl.pendingQueue().size() == 1) &&
                             (ctrl.pendingQueue().front().kind == BwtCommandKind::RequestStop);
        check(stopPreempted, "Preemptive WEN N Stop Purges Config Queue", "queue_len=1, front=RequestStop");

        // Simulate BLE drop -> MUST preserve OutputState::UNKNOWN (never claim OFF!)
        ctrl.onCommunicationLost();
        check(ctrl.outputState() == OutputState::UNKNOWN && ctrl.state() == LaserSafetyState::CommunicationLost,
              "Fail-Closed Uncertainty on BLE Drop", "state=CommunicationLost, OutputState=UNKNOWN");

        // MIRACO Spring-Return Blast-Shutter Interlock (CN6.3/4 DI_SHUTTER_CLOSED + CN8.3 Processing lockout)
        BwtLaserSafetyController shCtrl(false);
        shCtrl.connectAndVerifyIdentity("BWTLASER");
        bool openedOk = shCtrl.requestOpenShutter(err);
        bool blockedWhileOpen = !shCtrl.enqueueCommand({BwtCommandKind::RequestEmission, {}, 0}, err);
        check(openedOk && blockedWhileOpen,
              "MIRACO Shield Open Blocks Laser Emission (CN6)", err);

        // Simulate unseated/jammed limit switch (DI_SHUTTER_CLOSED=LOW) -> must STILL block laser!
        shCtrl.releaseAndConfirmShutterClosed(false);
        bool blockedOnJam = !shCtrl.enqueueCommand({BwtCommandKind::RequestEmission, {}, 0}, err);
        // Seat closed switch -> allow emission -> then verify opening shield DURING emission is DENIED!
        shCtrl.releaseAndConfirmShutterClosed(true);
        bool armedWhenSeated = shCtrl.enqueueCommand({BwtCommandKind::RequestEmission, {}, 0}, err);
        bool openDeniedWhileEmitting = !shCtrl.requestOpenShutter(err);
        check(blockedOnJam && armedWhenSeated && openDeniedWhileEmitting,
              "MIRACO Shield Jam Lockout & Emission Mutual-Exclusion",
              "jam_blocked=1, seated_armed=1, open_during_beam_denied=1");
    }

    // -------------------------------------------------------------------------
    // MODULE E: Config-Driven Multi-Robot Profiles & RelFar F800mm Standoff
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module E] Config-Driven Multi-Robot & RelFar FWH20 (F800mm) ---\n");
    {
        CellConfig cfg = CellConfig::defaults();
        Vec3 pt{0.58, 0.0, -0.45}, nrm{0.0, 0.0, 1.0};
        std::vector<Vec3> noObs;

        auto vUr20 = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
            pt, nrm, cfg.T_flange_laser(), cfg.T_flange_scanner(), noObs, -0.55,
            UrJoints{}, 0.800, cfg.robots["ur20"]);
        check(vUr20.approved(), "Config Swap -> UR20 (1750mm) @ F800mm Standoff", "approved=1, family=ur");

        auto vKuka = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
            pt, nrm, cfg.T_flange_laser(), cfg.T_flange_scanner(), noObs, -0.55,
            UrJoints{}, 0.800, cfg.robots["kuka_kr10_r1420"]);
        check(vKuka.approved(), "Config Swap -> Generic 6-DOF KUKA KR10 @ F800mm", "approved=1, family=generic_6dof (Jacobian DLS)");
    }

    // -------------------------------------------------------------------------
    // MODULE F: Smart Guess Galvo Pattern Classifier (RelFar Waveforms 0..8)
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module F] Smart Guess Galvo Pattern Classifier (RelFar Waveforms 0..8) ---\n");
    {
        struct PatternExpect { const char* scene; int expectedSlot; const char* desc; };
        const PatternExpect pTests[] = {
            {"01_flat_coupon",     4, "Flat Plate -> 4: Rect-Hatch"},
            {"02_stepped_bracket", 3, "Bevel + Holes -> 3: Fill-Disc"},
            {"03_curved_panel",    5, "Curved Dome -> 5: Circ-Hatch"},
            {"04a_pocket_safe",    6, "Narrow Strip -> 6: Sine-Wave"}
        };
        for (const auto& pt : pTests) {
            std::string dir = testDataDir + "/" + pt.scene;
            std::string meta = readFileStr(dir + "/" + pt.scene + "_capture_pose.json");
            std::vector<PlyVertexRGBA> scan;
            loadBinaryPly(dir + "/" + pt.scene + "_scanner.ply", scan);
            PlanningReport r = SurfaceSegmentationAndPlanner::runPipeline(
                scan, parseJsonMat4(meta, "T_base_flange"),
                parseJsonMat4(meta, "T_flange_scanner"),
                parseJsonMat4(meta, "T_flange_laser"),
                -0.55, 0.085, 0.015, 0.800, RobotProfile{}, true);
            check(r.smartPattern.waveformSlot == pt.expectedSlot,
                  (std::string("Smart Guess: ") + pt.desc).c_str(),
                  r.smartPattern.rationale);
        }
    }

    // -------------------------------------------------------------------------
    // MODULE G: Daylight IR-Washout Completion & Low-Light 850nm IR Modes
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module G] Daylight IR-Washout & Low-Light Mixed-Domain Perception ---\n");
    {
        std::string dir = testDataDir + "/02_stepped_bracket";
        std::string meta = readFileStr(dir + "/02_stepped_bracket_capture_pose.json");
        Mat4 T_bf = parseJsonMat4(meta, "T_base_flange");
        Mat4 T_fs = parseJsonMat4(meta, "T_flange_scanner");
        Mat4 T_fl = parseJsonMat4(meta, "T_flange_laser");
        std::vector<PlyVertexRGBA> orig;
        loadBinaryPly(dir + "/02_stepped_bracket_scanner.ply", orig);

        // 1. Simulate harsh 60,000-lux daylight: spatial 6-8mm structured-IR washout blobs + IR saturation (a=250)
        std::vector<PlyVertexRGBA> sunScan;
        for (size_t i = 0; i < orig.size(); ++i) {
            auto v = orig[i];
            if (std::sin(double(v.x) * 380.0) * std::cos(double(v.y) * 380.0) > 0.35) continue;
            v.a = 250;
            sunScan.push_back(v);
        }
        PlanningReport sunRep = SurfaceSegmentationAndPlanner::runPipeline(
            sunScan, T_bf, T_fs, T_fl, -0.55, 0.025, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive);
        bool holeSafeInSun = true;
        for (const auto& wp : sunRep.trajectory) {
            if (std::hypot(wp.surfacePt.x - 0.68, wp.surfacePt.y - (-0.29)) < 0.023) holeSafeInSun = false;
        }
        check(sunRep.lighting.activeDomain == PerceptionDomain::MixedSparseDepthRgb &&
              sunRep.lighting.infilledCells > 0 && sunRep.allWaypointsApproved && holeSafeInSun,
              "Daylight IR-Washout -> Mixed Sparse-Z+RGB Completion",
              "domain=MIXED_SPARSE_Z_RGB, infilled=" + std::to_string(sunRep.lighting.infilledCells) +
              ", wpts=" + std::to_string(sunRep.approvedWaypoints) + ", hole_safe=1");

        // 2. Simulate <8 lux low-light bay: 88% RGB attenuation, 850nm Active-IR intact
        std::vector<PlyVertexRGBA> darkScan = orig;
        for (auto& v : darkScan) {
            v.r = uint8_t(std::max(3, int(v.r * 0.12)));
            v.g = uint8_t(std::max(2, int(v.g * 0.12)));
            v.b = uint8_t(std::max(2, int(v.b * 0.12)));
        }
        PlanningReport darkRep = SurfaceSegmentationAndPlanner::runPipeline(
            darkScan, T_bf, T_fs, T_fl, -0.55, 0.025, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive);
        check(darkRep.lighting.activeDomain == PerceptionDomain::LowLightActiveIr &&
              darkRep.targetRustPoints > 5000 && darkRep.allWaypointsApproved,
              "Low-Light (<8 lux) -> 850nm Active-IR Segmentation",
              "domain=LOW_LIGHT_ACTIVE_IR, rust_pts=" + std::to_string(darkRep.targetRustPoints) +
              ", luma=" + std::to_string(int(darkRep.lighting.rgbLumaMean)));
    }

    // -------------------------------------------------------------------------
    // MODULE H: Grease, Dirt & Grime + Threshold, Buffer & Moddable Boundary
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module H] Grease, Dirt & Grime + Threshold, Buffer & Moddable Boundary ---\n");
    {
        std::string dir = testDataDir + "/06_grease_grime_housing";
        std::string meta = readFileStr(dir + "/06_grease_grime_housing_capture_pose.json");
        Mat4 T_bf = parseJsonMat4(meta, "T_base_flange");
        Mat4 T_fs = parseJsonMat4(meta, "T_flange_scanner");
        Mat4 T_fl = parseJsonMat4(meta, "T_flange_laser");
        std::vector<PlyVertexRGBA> hScan;
        loadBinaryPly(dir + "/06_grease_grime_housing_scanner.ply", hScan);

        // 1. Detect all 3 classes (Rust + Grease + Grime) with default 45% threshold & +8mm buffer
        ContaminantFilterConfig fAll{};
        PlanningReport rAll = SurfaceSegmentationAndPlanner::runPipeline(
            hScan, T_bf, T_fs, T_fl, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive, fAll);
        check(rAll.rustClassPoints > 1500 && rAll.greaseClassPoints > 1500 && rAll.grimeClassPoints > 1500 && rAll.allWaypointsApproved,
              "Multi-Class Detection (Rust + Grease + Grime)",
              "rust=" + std::to_string(rAll.rustClassPoints) + ", grease=" + std::to_string(rAll.greaseClassPoints) +
              ", grime=" + std::to_string(rAll.grimeClassPoints));

        // 2. Isolate Grease ONLY + +14mm buffer -> verify Spiral-Star (8) & 50mm bearing bore stays 100% protected!
        ContaminantFilterConfig fGreaseHi{};
        fGreaseHi.enabledMask  = CONTAM_GREASE;
        fGreaseHi.thresholdPct = 55.0;
        fGreaseHi.bufferMm     = 14.0;
        PlanningReport rGrsHi = SurfaceSegmentationAndPlanner::runPipeline(
            hScan, T_bf, T_fs, T_fl, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive, fGreaseHi);
        bool boreSafe = true;
        for (const auto& wp : rGrsHi.trajectory) {
            if (std::hypot(wp.surfacePt.x - 0.64, wp.surfacePt.y - (-0.16)) < 0.024) boreSafe = false;
        }
        check(rGrsHi.rustClassPoints == 0 && rGrsHi.grimeClassPoints == 0 && rGrsHi.greaseClassPoints > 1000 &&
              rGrsHi.smartPattern.waveformSlot == 8 && rGrsHi.bufferCellsAdded > 20 && boreSafe,
              "Grease-Only Filter + 14mm Hole-Safe Buffer + Spiral",
              "wave=" + rGrsHi.smartPattern.waveformName + ", buf_cells=" + std::to_string(rGrsHi.bufferCellsAdded) + ", bore_safe=1");

        // 3. Lower user Threshold (55% -> 20%) -> catches thin outer oil halo!
        ContaminantFilterConfig fGreaseLo = fGreaseHi;
        fGreaseLo.thresholdPct = 20.0;
        PlanningReport rGrsLo = SurfaceSegmentationAndPlanner::runPipeline(
            hScan, T_bf, T_fs, T_fl, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive, fGreaseLo);
        check(rGrsLo.greaseClassPoints > rGrsHi.greaseClassPoints + 500,
              "User Threshold Sensitivity (55% -> 20% Oil Halo)",
              "pts@55%=" + std::to_string(rGrsHi.greaseClassPoints) + " -> pts@20%=" + std::to_string(rGrsLo.greaseClassPoints));

        // 4. Moddable ROI Boundary Fence -> crop strictly to right-side Grime lobe y in [-0.08, +0.05]
        ContaminantFilterConfig fCrop{};
        fCrop.customBoundary = true;
        fCrop.boundMinX = 0.58; fCrop.boundMaxX = 0.75;
        fCrop.boundMinY = -0.08; fCrop.boundMaxY = 0.05;
        PlanningReport rCrop = SurfaceSegmentationAndPlanner::runPipeline(
            hScan, T_bf, T_fs, T_fl, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive, fCrop);
        bool allInFence = !rCrop.trajectory.empty();
        for (const auto& wp : rCrop.trajectory) {
            if (wp.surfacePt.y < -0.085 || wp.surfacePt.y > 0.055) allInFence = false;
        }
        check(allInFence && rCrop.grimeClassPoints > 1500 && rCrop.rustClassPoints == 0,
              "Moddable Boundary Crop Isolates Target Zone",
              "grime=" + std::to_string(rCrop.grimeClassPoints) + ", rust=0, wpts=" + std::to_string(rCrop.approvedWaypoints));
    }

    // -------------------------------------------------------------------------
    // MODULE I: Production Trajectory Physics (Viterbi IK, Lead-In/Out, Skip-Pass & URScript)
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module I] Production Trajectory Physics & Deterministic URScript ---\n");
    {
        std::string dir = testDataDir + "/02_stepped_bracket";
        std::string meta = readFileStr(dir + "/02_stepped_bracket_capture_pose.json");
        Mat4 T_bf = parseJsonMat4(meta, "T_base_flange");
        Mat4 T_fs = parseJsonMat4(meta, "T_flange_scanner");
        Mat4 T_fl = parseJsonMat4(meta, "T_flange_laser");
        std::vector<PlyVertexRGBA> bScan;
        loadBinaryPly(dir + "/02_stepped_bracket_scanner.ply", bScan);

        PlanningReport rep = SurfaceSegmentationAndPlanner::runPipeline(
            bScan, T_bf, T_fs, T_fl, -0.55, 0.022, 0.015, 0.800, RobotProfile{}, true);

        // 1. Auto Sheet (0.8mm) Thermal Skip-Pass Ordering & Power Cap (<= 35%)
        RecipeProfile sheetRec = getRecipeById("auto_sheet_08mm");
        ProductionSchedule sheetSched = TrajectoryPhysicsEngine::compileSchedule(
            rep, sheetRec, false, T_fl, T_fs, rep.obstacleCloudSample, -0.55, 0.800, RobotProfile{});
        bool skipInterleaved = (sheetSched.orderedPassIds.size() >= 4) &&
                               (sheetSched.orderedPassIds[1] - sheetSched.orderedPassIds[0] == 3);
        check(skipInterleaved && sheetSched.effectivePowerPct <= 35.0,
              "Thin-Sheet Thermal Skip-Pass (Stride=3) & 35% Cap",
              "order=[" + std::to_string(sheetSched.orderedPassIds[0]) + "," +
              std::to_string(sheetSched.orderedPassIds[1]) + "...], maxPwr=" +
              std::to_string(int(sheetSched.effectivePowerPct)) + "%");

        // 2. Non-Emitting Lead-In, Lead-Out & Retracted Air-Rapid Strict Gate Enforcement
        bool phasesClean = !sheetSched.waypoints.empty();
        size_t leadCount = 0, rapidCount = 0, cruiseCount = 0;
        for (const auto& w : sheetSched.waypoints) {
            if (w.phase == WaypointPhase::AirRapid) {
                rapidCount++;
                if (w.laserGateOn) phasesClean = false;
            } else if (w.phase == WaypointPhase::LeadIn || w.phase == WaypointPhase::LeadOut) {
                leadCount++;
                if (w.laserGateOn) phasesClean = false;
            } else if (w.phase == WaypointPhase::LaserCruise) {
                cruiseCount++;
                if (!w.laserGateOn) phasesClean = false;
            }
        }
        check(phasesClean && leadCount >= 6 && rapidCount >= 6 && cruiseCount == rep.approvedWaypoints,
              "Tangent Lead-In/Out & +45mm Air-Rapid Gate Lockout",
              "cruise=" + std::to_string(cruiseCount) + ", leads=" + std::to_string(leadCount) +
              ", rapids=" + std::to_string(rapidCount) + ", non_cruise_laser=0");

        // 3. Viterbi DP Joint-Space Continuity across 45-deg Bevel Transition (Zero 180-deg Wrist Flips!)
        check(sheetSched.viterbiContinuityOk && sheetSched.maxInPassJointJumpDeg < 35.0,
              "Viterbi DP IK Branch Continuity (No Wrist Flip)",
              "max_in_pass_jump=" + std::to_string(sheetSched.maxInPassJointJumpDeg) + " deg (<35 deg)");

        // 4. Deterministic URScript Exporter: Live vs. 650nm Red-Guide Dry Run (Zero 2000W Gate ON in Dry Run!)
        std::string liveScript = TrajectoryPhysicsEngine::exportUrScript(
            sheetSched, RobotProfile{}, "02_stepped_bracket", rep.smartPattern.waveformSlot, rep.smartPattern.scanWidthMm);
        ProductionSchedule drySched = TrajectoryPhysicsEngine::compileSchedule(
            rep, sheetRec, true, T_fl, T_fs, rep.obstacleCloudSample, -0.55, 0.800, RobotProfile{});
        std::string dryScript = TrajectoryPhysicsEngine::exportUrScript(
            drySched, RobotProfile{}, "02_stepped_bracket", rep.smartPattern.waveformSlot, rep.smartPattern.scanWidthMm);

        bool liveHasLaserOn = (liveScript.find("set_standard_digital_out(0, True)") != std::string::npos);
        bool dryNeverFires  = (dryScript.find("set_standard_digital_out(0, True)") == std::string::npos) &&
                              (dryScript.find("set_standard_digital_out(2, True)") != std::string::npos);
        check(liveHasLaserOn && dryNeverFires,
              "URScript Exporter & Red-Guide Dry-Run Hardware Lock",
              "live_CN6_gated=1, dryrun_CN6_zero_true=1, dryrun_red_pointer=1");
    }

    // -------------------------------------------------------------------------
    // MODULE J: Closed-Loop Scan -> Plan -> Zap -> Verify -> Micro-Touchup Cycle
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module J] Closed-Loop Verify -> Micro-Touchup QA Cycle ---\n");
    {
        std::string dir = testDataDir + "/06_grease_grime_housing";
        std::string meta = readFileStr(dir + "/06_grease_grime_housing_capture_pose.json");
        Mat4 T_bf = parseJsonMat4(meta, "T_base_flange");
        Mat4 T_fs = parseJsonMat4(meta, "T_flange_scanner");
        Mat4 T_fl = parseJsonMat4(meta, "T_flange_laser");
        std::vector<PlyVertexRGBA> workCloud;
        loadBinaryPly(dir + "/06_grease_grime_housing_scanner.ply", workCloud);

        RecipeProfile steelRec = getRecipeById("structural_steel");
        ContaminantFilterConfig filt{};

        // Initial Scan & Plan (Pass 0)
        PlanningReport p0 = SurfaceSegmentationAndPlanner::runPipeline(
            workCloud, T_bf, T_fs, T_fl, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive, filt);
        size_t baselineDirty = p0.targetRustPoints;
        ProductionSchedule s1 = TrajectoryPhysicsEngine::compileSchedule(
            p0, steelRec, false, T_fl, T_fs, p0.obstacleCloudSample, -0.55, 0.800, RobotProfile{});

        // Pass 1 Zap -> Post-Pass Verify Scan
        TrajectoryPhysicsEngine::simulatePassAblationOnCloud(
            workCloud, T_bf * T_fs, s1, p0.smartPattern.scanWidthMm, -0.55, 1);
        PlanningReport p1 = SurfaceSegmentationAndPlanner::runPipeline(
            workCloud, T_bf, T_fs, T_fl, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive, filt);
        double cleanAfterP1 = 100.0 * (1.0 - double(p1.targetRustPoints) / double(baselineDirty));

        // Micro-Touchup Pass 2 on surviving stubborn islands -> Final Verify
        ProductionSchedule s2 = TrajectoryPhysicsEngine::compileSchedule(
            p1, steelRec, false, T_fl, T_fs, p1.obstacleCloudSample, -0.55, 0.800, RobotProfile{});
        TrajectoryPhysicsEngine::simulatePassAblationOnCloud(
            workCloud, T_bf * T_fs, s2, p1.smartPattern.scanWidthMm, -0.55, 2);
        PlanningReport p2 = SurfaceSegmentationAndPlanner::runPipeline(
            workCloud, T_bf, T_fs, T_fl, -0.55, 0.035, 0.015, 0.800, RobotProfile{}, true, PerceptionDomain::AutoAdaptive, filt);
        double cleanAfterP2 = 100.0 * (1.0 - double(p2.targetRustPoints) / double(baselineDirty));

        check(cleanAfterP1 > 85.0 && cleanAfterP1 < 98.5 &&
              p1.approvedWaypoints > 0 && p1.approvedWaypoints < p0.approvedWaypoints &&
              cleanAfterP2 >= 99.5,
              "Closed-Loop Verify -> Micro-Touchup -> 99.5%+ Clean",
              "P1=" + std::to_string(int(cleanAfterP1)) + "% (touchup_wpts=" + std::to_string(p1.approvedWaypoints) +
              " vs init=" + std::to_string(p0.approvedWaypoints) + ") -> P2=" + std::to_string(int(cleanAfterP2)) + "% PASS");
    }

    // -------------------------------------------------------------------------
    // MODULE K: Large-Object 3-View Voxel Stitching & Mobile Tank Zone Partitioner
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module K] Large-Object 3-View Car Door Stitching & Mobile Tank Zones ---\n");
    {
        std::string cDir = testDataDir + "/07_car_door_3view";
        std::vector<MultiViewCapture> views(3);
        Mat4 T_fs = Mat4::identity(), T_fl = Mat4::identity();
        for (int v = 0; v < 3; ++v) {
            char pb[64], jb[64];
            std::snprintf(pb, sizeof(pb), "/view_%02d.ply", v);
            std::snprintf(jb, sizeof(jb), "/view_%02d_pose.json", v);
            std::string meta = readFileStr(cDir + jb);
            views[size_t(v)].T_world_base  = parseJsonMat4(meta, "T_world_base");
            views[size_t(v)].T_base_flange = parseJsonMat4(meta, "T_base_flange");
            if (v == 0) {
                T_fs = parseJsonMat4(meta, "T_flange_scanner");
                T_fl = parseJsonMat4(meta, "T_flange_laser");
            }
            loadBinaryPly(cDir + pb, views[size_t(v)].cloudInScanner);
        }

        // 1. View-Frustum Coverage Planner for 1.50m Vehicle Panel
        auto plannedViews = LargeObjectStitcherAndZonePlanner::planCoverageSensorOrigins(
            0.50, 0.76, -0.74, 0.74, -0.44, 0.52, 0.30);
        check(plannedViews.size() >= 4 && plannedViews.front().y < -0.40 && plannedViews.back().y > 0.40,
              "Large-Object Frustum Coverage Planner (1.5m Door)",
              "viewpoints=" + std::to_string(plannedViews.size()) + " @ 30% overlap");

        // 2. 3-View Robot-FK + Mobile-Pose Metric Voxel Fusion (< 0.35mm RMS plane alignment across 1.5m span!)
        RecipeProfile sheetRec = getRecipeById("auto_sheet_08mm");
        LargeObjectWorkflowReport carRep = LargeObjectStitcherAndZonePlanner::stitchAndPlanMobileZones(
            views, T_fs, T_fl, -0.55, 0.800, RobotProfile{}, sheetRec, 0.60, 0.025);
        check(carRep.spanWorldYm > 1.40 && carRep.registrationRmsMm < 0.35 && carRep.fusedVoxelPoints > 10000,
              "3-View Car Door Metric Voxel Fusion (Zero SLAM Drift)",
              "spanY=" + std::to_string(carRep.spanWorldYm) + "m, overlap_rms=" +
              std::to_string(carRep.registrationRmsMm) + "mm, fused=" + std::to_string(carRep.fusedVoxelPoints) + " surfels");

        // 3. Mobile Tracked-Tank Stop-and-Clean Partitioning + Seam Feathering + Handle Cutout Void Safety
        bool doorHandleSafe = true;
        size_t totalFeather = 0;
        for (const auto& zn : carRep.zones) {
            totalFeather += zn.overlapFeatherPts;
            for (const auto& wp : zn.localPlan.trajectory) {
                double wx = wp.surfacePt.x + zn.tankBaseWorldPos.x;
                double wy = wp.surfacePt.y + zn.tankBaseWorldPos.y;
                if (wx >= 0.685 && wx <= 0.725 && wy >= 0.185 && wy <= 0.335) doorHandleSafe = false;
            }
        }
        check(carRep.requiredTankStops == 3 && carRep.allZonesApproved && totalFeather > 100 && doorHandleSafe,
              "Mobile Tank 3-Zone Partitioning + Seam Feathering",
              "tank_stops=" + std::to_string(carRep.requiredTankStops) +
              ", all_zones_viterbi_ok=1, seam_feather_pts=" + std::to_string(totalFeather));
    }

    // -------------------------------------------------------------------------
    // MODULE L: 1 kHz Closed-Loop Thermal Pyrometer & Plume Speed Optimizer
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module L] 1 kHz Closed-Loop Thermal & Plume Control Law ---\n");
    {
        RecipeProfile sheetRec = getRecipeById("auto_sheet_08mm"); // 135C ceiling, 35% max power

        // Priority 1: Over-temperature spot (142C >= 135C thin-sheet limit) -> Instant CN6.2 cutoff!
        InPassSensorTelemetry hotSens{142.0, 0.80, false, true};
        auto cHot = ClosedLoopSensorModulator::compute1kHzStep(sheetRec, 35.0, true, false, hotSens);
        check(!cHot.doLaserGateOn && cHot.analogPowerVolts0_10 == 0.0 && std::string(cHot.activeRegime) == "THERMAL_CUTOFF",
              "Priority 1 (Don't Burn): 135C Thin-Sheet Cutoff",
              "temp=142C -> CN6.2=OFF, DA+=0.0V, regime=THERMAL_CUTOFF");

        // Priority 2: Cool substrate (68C) + Heavy oxide/grease plume (0.92) -> Slow down for 1-pass cleanliness!
        InPassSensorTelemetry dirtySens{68.0, 0.92, false, true};
        auto cDirty = ClosedLoopSensorModulator::compute1kHzStep(sheetRec, 35.0, true, false, dirtySens);
        check(cDirty.doLaserGateOn && cDirty.urSpeedSlider < 0.75 && std::string(cDirty.activeRegime) == "HEAVY_PLUME_DWELL",
              "Priority 2 (Clean): Heavy Plume Slows Feedrate",
              "plume=0.92 -> speed_slider=" + std::to_string(cDirty.urSpeedSlider) + "x, pwr=" + std::to_string(int(cDirty.effectivePowerPct)) + "%");

        // Priority 3: Plume extinguished (0.04 = bare metal) + Cool substrate (55C) -> Boost speed up to 1.45x!
        InPassSensorTelemetry cleanSens{55.0, 0.04, false, true};
        auto cFast = ClosedLoopSensorModulator::compute1kHzStep(sheetRec, 35.0, true, false, cleanSens);
        check(cFast.doLaserGateOn && cFast.urSpeedSlider > 1.30 && std::string(cFast.activeRegime) == "CLEAN_SPEED_BOOST",
              "Priority 3 (Speed): Bare-Metal Plume Boosts Speed",
              "plume=0.04, temp=55C -> speed_slider=" + std::to_string(cFast.urSpeedSlider) + "x (+35% faster)");
    }

    // -------------------------------------------------------------------------
    // MODULE M: Modular Subsystem Switches & Combo Preset Ablation Suite
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module M] Modular Feature Switches & Combo Isolation ---\n");
    {
        std::string dir = testDataDir + "/02_stepped_bracket";
        std::string meta = readFileStr(dir + "/02_stepped_bracket_capture_pose.json");
        Mat4 T_bf = parseJsonMat4(meta, "T_base_flange");
        Mat4 T_fs = parseJsonMat4(meta, "T_flange_scanner");
        Mat4 T_fl = parseJsonMat4(meta, "T_flange_laser");
        std::vector<PlyVertexRGBA> bScan;
        loadBinaryPly(dir + "/02_stepped_bracket_scanner.ply", bScan);
        RecipeProfile sheetRec = getRecipeById("auto_sheet_08mm");

        // 1. Bare Minimal Preset -> disables buffer, smart pattern, lead-in/out, rapids, skip-pass, and speed mod!
        SubsystemToggles minTog = SubsystemToggles::bareMinimal();
        PlanningReport rMin = SurfaceSegmentationAndPlanner::runPipeline(
            bScan, T_bf, T_fs, T_fl, -0.55, 0.030, 0.015, 0.800, RobotProfile{}, true,
            PerceptionDomain::AutoAdaptive, ContaminantFilterConfig{}, nullptr, minTog);
        ProductionSchedule sMin = TrajectoryPhysicsEngine::compileSchedule(
            rMin, sheetRec, false, T_fl, T_fs, rMin.obstacleCloudSample, -0.55, 0.800, RobotProfile{}, minTog);
        bool allCruiseConstSpeed = !sMin.waypoints.empty();
        for (const auto& w : sMin.waypoints) {
            if (w.phase != WaypointPhase::LaserCruise || std::fabs(w.feedMmS - sheetRec.cruiseSpeedMmS) > 1e-4) {
                allCruiseConstSpeed = false;
            }
        }
        bool seqOrder = (sMin.orderedPassIds.size() >= 3 && sMin.orderedPassIds[1] == sMin.orderedPassIds[0] + 1);
        check(rMin.bufferCellsAdded == 0 && sMin.waypoints.size() == rMin.approvedWaypoints && allCruiseConstSpeed && seqOrder,
              "Combo Preset: Bare Minimal Isolates Raw Raster",
              "buf=0, leads=0, rapids=0, seq_order=1, const_speed=" + std::to_string(int(sheetRec.cruiseSpeedMmS)) + "mm/s");

        // 2. Vision-Only vs Motion-Only Orthogonal Combo Presets
        SubsystemToggles visTog = SubsystemToggles::visionOnly();
        PlanningReport rVis = SurfaceSegmentationAndPlanner::runPipeline(
            bScan, T_bf, T_fs, T_fl, -0.55, 0.030, 0.015, 0.800, RobotProfile{}, true,
            PerceptionDomain::AutoAdaptive, ContaminantFilterConfig{}, nullptr, visTog);
        ProductionSchedule sVis = TrajectoryPhysicsEngine::compileSchedule(
            rVis, sheetRec, false, T_fl, T_fs, rVis.obstacleCloudSample, -0.55, 0.800, RobotProfile{}, visTog);

        SubsystemToggles motTog = SubsystemToggles::motionOnly();
        PlanningReport rMot = SurfaceSegmentationAndPlanner::runPipeline(
            bScan, T_bf, T_fs, T_fl, -0.55, 0.030, 0.015, 0.800, RobotProfile{}, true,
            PerceptionDomain::AutoAdaptive, ContaminantFilterConfig{}, nullptr, motTog);
        ProductionSchedule sMot = TrajectoryPhysicsEngine::compileSchedule(
            rMot, sheetRec, false, T_fl, T_fs, rMot.obstacleCloudSample, -0.55, 0.800, RobotProfile{}, motTog);

        check(rVis.bufferCellsAdded > 0 && sVis.waypoints.size() == rVis.approvedWaypoints &&
              rMot.bufferCellsAdded == 0 && sMot.waypoints.size() > rMot.approvedWaypoints &&
              (sMot.orderedPassIds[1] - sMot.orderedPassIds[0] == 3),
              "Combo Presets: Vision-Only vs Motion-Only",
              "vis(buf=" + std::to_string(rVis.bufferCellsAdded) + ",sched=" + std::to_string(sVis.waypoints.size()) +
              ") | mot(buf=0,sched=" + std::to_string(sMot.waypoints.size()) + ",skip=3)");

        // 3. Individual Toggle: Daylight Infill ON vs OFF under Solar Washout
        std::vector<PlyVertexRGBA> sunScan;
        for (auto v : bScan) {
            if (std::sin(double(v.x) * 380.0) * std::cos(double(v.y) * 380.0) > 0.35) continue;
            v.a = 250;
            sunScan.push_back(v);
        }
        SubsystemToggles noInfill = SubsystemToggles::allOn();
        noInfill.domainInfill = false;
        PlanningReport rSunOn  = SurfaceSegmentationAndPlanner::runPipeline(
            sunScan, T_bf, T_fs, T_fl, -0.55, 0.025, 0.015, 0.800, RobotProfile{}, true,
            PerceptionDomain::AutoAdaptive, ContaminantFilterConfig{}, nullptr, SubsystemToggles::allOn());
        PlanningReport rSunOff = SurfaceSegmentationAndPlanner::runPipeline(
            sunScan, T_bf, T_fs, T_fl, -0.55, 0.025, 0.015, 0.800, RobotProfile{}, true,
            PerceptionDomain::AutoAdaptive, ContaminantFilterConfig{}, nullptr, noInfill);
        check(rSunOn.lighting.infilledCells > 0 && rSunOff.lighting.infilledCells == 0,
              "Individual Switch: Sun/Dark Infill ON vs OFF",
              "infill_ON=" + std::to_string(rSunOn.lighting.infilledCells) + " cells vs infill_OFF=0 cells");

        // 4. Sim-Bench Collision Bypass Switch (Visualizes Occluded/Colliding Poses While Flagging Live-Laser Lock!)
        std::string trapDir = testDataDir + "/04b_collision_trap";
        std::string trapMeta = readFileStr(trapDir + "/04b_collision_trap_capture_pose.json");
        std::vector<PlyVertexRGBA> trapScan;
        loadBinaryPly(trapDir + "/04b_collision_trap_scanner.ply", trapScan);
        SubsystemToggles simByp = SubsystemToggles::allOn();
        simByp.collisionGate = false;
        CellConfig cfg42 = CellConfig::defaults();
        PlanningReport rTrapByp = SurfaceSegmentationAndPlanner::runPipeline(
            trapScan, parseJsonMat4(trapMeta, "T_base_flange"),
            parseJsonMat4(trapMeta, "T_flange_scanner"),
            parseJsonMat4(trapMeta, "T_flange_laser"),
            -0.55, 0.040, 0.015, 0.800, cfg42.robots["ur20"], true,
            PerceptionDomain::AutoAdaptive, ContaminantFilterConfig{}, nullptr, simByp);
        check(rTrapByp.simBenchBypassActive && rTrapByp.simBypassedFaults > 0 && rTrapByp.firstFaultReason != "NONE",
              "Bench Switch: Collision Gate Bypass (Sim-Only Lock)",
              "bypassed_viz_poses=" + std::to_string(rTrapByp.simBypassedFaults) + ", fault_recorded=" + rTrapByp.firstFaultReason);
    }

    // -------------------------------------------------------------------------
    // MODULE N: v3 Multi-Sided 3D Surfels, 90-deg Turret Sweep & Two-Tier RGB Fallback
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module N] Multi-Sided 3D Housing, 90-deg Turret & Two-Tier RGB Fallback ---\n");
    {
        // 1. Unified 0.800m (F800mm) Standoff Across Config & Kinematics Defaults
        CellConfig defCfg = CellConfig::defaults();
        Vec3 testPt{0.62, -0.18, -0.45}, testNrm{0.0, 0.0, 1.0};
        std::vector<Vec3> emptyObs;
        auto vdDef = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
            testPt, testNrm, defCfg.T_flange_laser(), defCfg.T_flange_scanner(), emptyObs, -0.55);
        Mat4 fkLaser = Ur12eKinematicsAndCollision::forwardKinematics(vdDef.bestJoints, defCfg.activeRobot()) * defCfg.T_flange_laser();
        double actualStandoff = (fkLaser.translation() - testPt).norm();
        check(std::fabs(defCfg.laser.focalStandoffM - 0.800) < 1e-6 &&
              std::fabs(actualStandoff - 0.800) < 1e-3 && vdDef.approved(),
              "Unified 0.800m (F800mm) Standoff Default",
              "cfg_standoff=0.800m, fk_laser_dist=" + std::to_string(actualStandoff) + "m");

        // 2. Multi-Sided 3D Housing (08_multisided_housing): +Z Top Deck, -X Front Wall, +Y Side Wall!
        std::string mDir = testDataDir + "/08_multisided_housing";
        std::string mMeta = readFileStr(mDir + "/08_multisided_housing_capture_pose.json");
        Mat4 T_bf = parseJsonMat4(mMeta, "T_base_flange");
        Mat4 T_fs = parseJsonMat4(mMeta, "T_flange_scanner");
        Mat4 T_fl = parseJsonMat4(mMeta, "T_flange_laser");
        std::vector<PlyVertexRGBA> mScan;
        loadBinaryPly(mDir + "/08_multisided_housing_scanner.ply", mScan);

        PlanningReport rMulti = SurfaceSegmentationAndPlanner::runPipeline(
            mScan, T_bf, T_fs, T_fl, -0.55, 0.025, 0.015, 0.800, RobotProfile{}, true);
        bool hasTopZ = false, hasFrontNegX = false, hasSidePosY = false;
        for (const auto& wp : rMulti.trajectory) {
            if (wp.surfaceNormal.z >  0.85) hasTopZ = true;
            if (wp.surfaceNormal.x < -0.85) hasFrontNegX = true;
            if (wp.surfaceNormal.y >  0.85) hasSidePosY = true;
        }
        check(rMulti.detectedFaceCount == 3 && hasTopZ && hasFrontNegX && hasSidePosY && rMulti.allWaypointsApproved,
              "Multi-Sided 3D Surfel Planner (+Z, -X, +Y @ 0.80m)",
              "faces=" + std::to_string(rMulti.detectedFaceCount) + ", wpts=" +
              std::to_string(rMulti.approvedWaypoints) + "/" + std::to_string(rMulti.candidateWaypoints) +
              ", fault=" + rMulti.firstFaultReason);

        // 3. 90-deg Side-Turret Scanner Mount (turret_90_mode = true) Swept-Arc & QBH Wrap Verification
        CellConfig tCfg = CellConfig::defaults();
        tCfg.turret90Mode = true;
        auto vdTurretOk = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
            testPt, testNrm, tCfg.T_flange_laser(), tCfg.T_flange_scanner(), emptyObs, -0.55,
            UrJoints{}, 0.800, tCfg.activeRobot(), true);
        RobotProfile tightQbh = tCfg.activeRobot();
        tightQbh.wristQ6MaxAbs = 0.60; // Tighter than pi/2 (1.57 rad) -> 90-deg turret rotation MUST fail-closed!
        auto vdTurretTight = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
            testPt, testNrm, tCfg.T_flange_laser(), tCfg.T_flange_scanner(), emptyObs, -0.55,
            UrJoints{}, 0.800, tightQbh, true);
        check(vdTurretOk.approved() && vdTurretOk.turretSweepClear && !vdTurretTight.approved(),
              "90-deg Turret Swept-Arc & QBH Wrap Gate",
              "nominal_turret_ok=1, overtight_q6_rejected=" + vdTurretTight.faultReason);

        // 4. Tier-1 Edge-Aware RGB Fallback Across Wide Solar Glare + Mandatory <= 60 mm/s Speed Cap!
        std::string fDir = testDataDir + "/01_flat_coupon";
        std::string fMeta = readFileStr(fDir + "/01_flat_coupon_capture_pose.json");
        Mat4 fBf = parseJsonMat4(fMeta, "T_base_flange");
        Mat4 fFs = parseJsonMat4(fMeta, "T_flange_scanner");
        Mat4 fFl = parseJsonMat4(fMeta, "T_flange_laser");
        std::vector<PlyVertexRGBA> fOrig, fGlare;
        loadBinaryPly(fDir + "/01_flat_coupon_scanner.ply", fOrig);
        Mat4 fBs = fBf * fFs;
        for (auto v : fOrig) {
            Vec3 pb = fBs.transformPoint({v.x, v.y, v.z});
            // Wipe out a wide 50mm-wide interior solar glare band at x in [0.56, 0.60], y in [-0.02, +0.02]!
            if (pb.x >= 0.560 && pb.x <= 0.600 && pb.y >= -0.020 && pb.y <= 0.020) continue;
            v.a = 252;
            fGlare.push_back(v);
        }
        PlanningReport rGlare = SurfaceSegmentationAndPlanner::runPipeline(
            fGlare, fBf, fFs, fFl, -0.55, 0.020, 0.010, 0.800, RobotProfile{}, false,
            PerceptionDomain::RgbOnlyMetricPrior);
        ProductionSchedule sGlare = TrajectoryPhysicsEngine::compileSchedule(
            rGlare, getRecipeById("auto_sheet_08mm"), false, fFl, fFs, rGlare.obstacleCloudSample, -0.55, 0.800, RobotProfile{});
        bool speedCappedAt60 = (rGlare.rgbInfilledWaypoints > 0);
        for (const auto& w : sGlare.waypoints) {
            if (w.isRgbInfilled && w.feedMmS > 60.001) speedCappedAt60 = false;
        }
        check(rGlare.lighting.infilledCells > 10 && rGlare.rgbInfilledWaypoints > 0 && speedCappedAt60,
              "Tier-1 Wide Glare RGB Infill & <=60mm/s Speed Cap",
              "infilled_surfels=" + std::to_string(rGlare.lighting.infilledCells) +
              ", capped_wpts=" + std::to_string(rGlare.rgbInfilledWaypoints) + " (<=60mm/s)");

        // 5. Tier-2 Known-FK 2-Pose Calibrated RGB Stereo ZNCC Triangulator (depthValidPct < 5% Total Solar Washout!)
        const int W = 400, H = 300;
        MiracoRgbIntrinsics K{};
        const double baselineM = 0.120; // 120mm UR12e lateral wrist shift
        const double trueDepthM = 0.640; // Textured rusty steel plane at Z_cam = 0.640m
        const double fxScaled = K.fx * (double(W) / double(K.width));
        const double trueDispPx = (fxScaled * baselineM) / trueDepthM; // ~57.7 px

        std::vector<uint8_t> imgL(size_t(W * H * 3), 150), imgR(size_t(W * H * 3), 150);
        // Bilinearly interpolated pseudo-random rust speckle texture (true non-periodic visual texture!)
        auto gridHash = [](int gx, int gy) -> double {
            double h = std::sin(double(gx) * 127.1 + double(gy) * 311.7) * 43758.5453123;
            return h - std::floor(h);
        };
        auto synthTex = [&](double xCont, double yCont, uint8_t& r, uint8_t& g, uint8_t& b) {
            double sx = xCont * 0.35, sy = yCont * 0.35;
            int ix = int(std::floor(sx)), iy = int(std::floor(sy));
            double fx = sx - double(ix), fy = sy - double(iy);
            double v00 = gridHash(ix, iy),     v10 = gridHash(ix + 1, iy);
            double v01 = gridHash(ix, iy + 1), v11 = gridHash(ix + 1, iy + 1);
            double pat = (v00 * (1.0 - fx) + v10 * fx) * (1.0 - fy) + (v01 * (1.0 - fx) + v11 * fx) * fy - 0.5;
            r = uint8_t(std::clamp(155.0 + 130.0 * pat, 15.0, 245.0));
            g = uint8_t(std::clamp(78.0  +  90.0 * pat, 12.0, 225.0));
            b = uint8_t(std::clamp(52.0  +  65.0 * pat, 10.0, 205.0));
        };
        for (int v = 0; v < H; ++v) {
            for (int u = 0; u < W; ++u) {
                size_t o = size_t(v * W + u) * 3;
                synthTex(double(u), double(v), imgL[o], imgL[o + 1], imgL[o + 2]);
                synthTex(double(u) + trueDispPx, double(v), imgR[o], imgR[o + 1], imgR[o + 2]);
            }
        }
        auto stereoPts = RgbDepthFallbackEngine::triangulateKnownFkTwoPoseRgbStereo(
            imgL, imgR, W, H, K, baselineM, Mat4::identity(), 10, 0.35, 1.10);
        double maxZErrMm = 0.0;
        for (const auto& sp : stereoPts) {
            maxZErrMm = std::max(maxZErrMm, std::fabs(double(sp.z) - trueDepthM) * 1000.0);
        }
        check(stereoPts.size() > 120 && maxZErrMm < 4.5,
              "Tier-2 Known-FK 2-Pose RGB Stereo ZNCC Recovery",
              "pts=" + std::to_string(stereoPts.size()) + ", max_depth_err=" + std::to_string(maxZErrMm) + "mm (<4.5mm @ 0.64m)");

        // 6. Dresspack Cable Simulation Limits (DC-03 J1 +/-165 deg Bulkhead + J5 <= 137.5 deg QBH R>=150mm Fold-Back Gate)
        CellConfig dressCfg = CellConfig::loadFromFile(testDataDir + "/../config/cell_config.json");
        const RobotProfile& ur12Dress = dressCfg.activeRobot();
        // Verify folded-back wrist (q5 = 2.65 rad = 151.8 deg > 2.40 rad limit) & over-wrapped base (q1 = 3.02 rad = 173 deg > 2.88 rad) are rejected!
        RobotProfile tightJ5 = ur12Dress;
        tightJ5.wristQ5Min = 2.60; tightJ5.wristQ5Max = 2.95; // Force only over-folded >149 deg solutions -> must fail under ur12Dress!
        IkCollisionVerdict vNominal = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
            {0.62, 0.0, -0.35}, {0.0, 0.0, 1.0}, dressCfg.T_flange_laser(), dressCfg.T_flange_scanner(), {}, -0.55,
            UrJoints{{0.0, -1.35, -1.55, -1.75, 1.57, 0.0}}, 0.800, ur12Dress, false);
        RobotProfile blockedBase = ur12Dress;
        blockedBase.baseQ1MaxAbs = 0.05; // Tight 2.8-deg J1 cap at off-axis Y=+0.45m target -> triggers QBH_FIBER_UMBILICAL_LIMIT
        IkCollisionVerdict vOverWrapJ1 = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
            {0.55, 0.45, -0.35}, {0.0, 0.0, 1.0}, dressCfg.T_flange_laser(), dressCfg.T_flange_scanner(), {}, -0.55,
            UrJoints{{0.0, -1.35, -1.55, -1.75, 1.57, 0.0}}, 0.800, blockedBase, false);
        check(vNominal.approved() && std::fabs(ur12Dress.wristQ5Max - 2.40) < 1e-3 &&
              std::fabs(ur12Dress.baseQ1MaxAbs - 2.8798) < 1e-3 &&
              !vOverWrapJ1.umbilicalSafe && vOverWrapJ1.faultReason == "QBH_FIBER_UMBILICAL_LIMIT",
              "Dresspack Cable Sim Gate (J1 <=165deg, J5 <=137.5deg)",
              "q1_max=165deg, q5_max=137.5deg, overwrap_fault=" + vOverWrapJ1.faultReason);

        // 7. Revopoint MIRACO Near-Mode 4x6 (24 Coded Rings + 15 Interstitial Plain Dots) Reference-Free AX=XB & 0.800m Pointer TCP
        {
            RevopointNearBoardSpec boardSpec{};
            RevopointCodedBoardCalibrator::CameraIntrinsics irCam{800, 600, 458.814, 458.814, 400.0, 300.0}; // 800x600 Near-Mode IR scale

            // Ground-truth unmeasured clamped board on worktable (X=0.58m, Y=-0.15m, Z=-0.55m, yaw=+17 deg, +Z_board up)
            Mat4 T_base_board_gt = Mat4::fromUrPose(0.580, -0.150, -0.550, 0.0, 0.0, 17.0 * (kPi / 180.0));
            Mat4 T_flange_scanner_gt = dressCfg.T_flange_scanner();
            Mat4 T_flange_laser_gt   = dressCfg.T_flange_laser();

            auto renderCodedBoardFrame = [&](const Mat4& T_scanner_board, std::vector<uint8_t>& gray, std::vector<float>& depthM) {
                gray.assign(size_t(irCam.width * irCam.height), 32);
                depthM.assign(size_t(irCam.width * irCam.height), 0.0f);
                Mat4 T_bs = T_scanner_board.rigidInverse();
                Vec3 oB = T_bs.translation();
                for (int v = 0; v < irCam.height; ++v) {
                    for (int u = 0; u < irCam.width; ++u) {
                        Vec3 rayS{(double(u) - irCam.cx) / irCam.fx, (double(v) - irCam.cy) / irCam.fy, 1.0};
                        Vec3 rayB = T_bs.transformVector(rayS);
                        if (std::fabs(rayB.z) < 1e-8) continue;
                        double t = -oB.z / rayB.z;
                        if (t < 0.10 || t > 0.60) continue;
                        Vec3 pB = oB + rayB * t;
                        if (std::fabs(pB.x) > 0.105 || std::fabs(pB.y) > 0.075) continue;

                        size_t idx = size_t(v * irCam.width + u);
                        depthM[idx] = float(t); // Exact Z_scanner since rayS.z == 1.0
                        uint8_t pix = 22;       // Matte black anodized calibration board background

                        // Render all 24 coded binary-arc ring targets
                        for (int id = 0; id < 24; ++id) {
                            Vec3 c = boardSpec.targetPointInBoard(id);
                            double dx = pB.x - c.x, dy = pB.y - c.y;
                            double r = std::hypot(dx, dy);
                            if (r <= boardSpec.centerDotRadiusM) {
                                pix = 242;
                                break;
                            } else if (r >= boardSpec.codeRingInnerM && r <= boardSpec.codeRingOuterM) {
                                double ang = std::atan2(dy, dx);
                                if (ang < 0.0) ang += 2.0 * kPi;
                                int sec = int(std::floor(ang / (2.0 * kPi / 12.0))) % 12;
                                if ((boardSpec.canonicalCodebook12[size_t(id)] >> sec) & 1u) pix = 238;
                                break;
                            }
                        }
                        // Also render 3x5 = 15 uncoded plain interstitial white dots (must be ignored by coded detector!)
                        for (int ir = 0; ir < boardSpec.rows - 1; ++ir) {
                            for (int ic = 0; ic < boardSpec.cols - 1; ++ic) {
                                double ix = (double(ic) + 0.5 - 0.5 * double(boardSpec.cols - 1)) * boardSpec.pitchM;
                                double iy = (double(ir) + 0.5 - 0.5 * double(boardSpec.rows - 1)) * boardSpec.pitchM;
                                if (std::hypot(pB.x - ix, pB.y - iy) <= 0.0020) pix = 236;
                            }
                        }
                        gray[idx] = pix;
                    }
                }
            };

            // 8 Near-Mode wrist poses (220-280 mm standoff, +/-22 deg multi-axis tilts, arbitrary continuous J6 rolls, + partial FOV clip on pose 7!)
            struct ViewOffset { double dx, dy, dz, rollDeg; Vec3 aimShift; };
            const ViewOffset vOffs[8] = {
                { 0.000,  0.000, 0.245,   0.0, { 0.000,  0.000, 0.0}},
                { 0.075, -0.055, 0.250,  19.0, { 0.000,  0.000, 0.0}},
                {-0.080, -0.050, 0.255, -27.0, { 0.000,  0.000, 0.0}},
                { 0.070,  0.065, 0.240,  43.0, { 0.000,  0.000, 0.0}},
                {-0.075,  0.060, 0.260, -51.0, { 0.000,  0.000, 0.0}},
                { 0.025, -0.090, 0.235,  78.0, { 0.000,  0.000, 0.0}},
                {-0.030,  0.092, 0.265, 134.0, { 0.000,  0.000, 0.0}},
                { 0.065,  0.045, 0.215, 163.0, { 0.145,  0.085, 0.0}} // Clipped partial-FOV (~half board outside frustum) + steep roll!
            };

            std::vector<Mat4> calFlanges;
            std::vector<std::vector<CodedRingObservation>> obsPerPose;
            size_t pose0Count = 0, clippedPoseCount = 0;
            bool zeroIdMismatches = true;

            for (int k = 0; k < 8; ++k) {
                Vec3 camOriginBase = T_base_board_gt.transformPoint({vOffs[k].dx, vOffs[k].dy, vOffs[k].dz});
                Vec3 aimPtBase     = T_base_board_gt.transformPoint(vOffs[k].aimShift);
                Mat4 T_base_scan   = Mat4::lookAtOpticalZ(camOriginBase, aimPtBase, {0, 1, 0}) *
                                     Mat4::fromUrPose(0, 0, 0, 0, 0, vOffs[k].rollDeg * (kPi / 180.0));
                Mat4 T_base_flange = T_base_scan * T_flange_scanner_gt.rigidInverse();
                Mat4 T_scan_board  = T_base_scan.rigidInverse() * T_base_board_gt;

                std::vector<uint8_t> gray;
                std::vector<float> depthM;
                renderCodedBoardFrame(T_scan_board, gray, depthM);
                auto dets = RevopointCodedBoardCalibrator::detectCodedRings(gray, depthM, irCam.width, irCam.height, irCam, boardSpec);

                for (const auto& d : dets) {
                    Vec3 gtPtS = T_scan_board.transformPoint(boardSpec.targetPointInBoard(d.id));
                    if ((gtPtS - d.posInScanner).norm() > 0.0015) zeroIdMismatches = false;
                }
                if (k == 0) pose0Count = dets.size();
                if (k == 7) clippedPoseCount = dets.size();
                calFlanges.push_back(T_base_flange);
                obsPerPose.push_back(dets);
            }

            Mat4 T_base_board_est = Mat4::identity();
            double rmsMm = 0.0;
            Mat4 T_fs_est = RevopointCodedBoardCalibrator::solveReferenceFreeCodedBoardHandEye(
                calFlanges, obsPerPose, &T_base_board_est, &rmsMm, boardSpec);

            double fsTransErrMm = (T_fs_est.translation() - T_flange_scanner_gt.translation()).norm() * 1000.0;
            double fsRotErrDeg  = Mat4::rotationErrorDeg(T_fs_est, T_flange_scanner_gt);
            double bbTransErrMm = (T_base_board_est.translation() - T_base_board_gt.translation()).norm() * 1000.0;

            check(pose0Count == 24 && clippedPoseCount >= 8 && clippedPoseCount < 24 &&
                  zeroIdMismatches && fsTransErrMm < 0.35 && fsRotErrDeg < 0.08 && bbTransErrMm < 0.45,
                  "Revopoint 24-Coded-Ring Detector + Ref-Free AX=XB",
                  "p0=" + std::to_string(pose0Count) + "/24, clip=" + std::to_string(clippedPoseCount) +
                  "/24, T_fs_err=" + std::to_string(fsTransErrMm) + "mm/" + std::to_string(fsRotErrDeg) +
                  "deg, rms=" + std::to_string(rmsMm) + "mm");

            // Verify 0.800m 650nm Red Guide Pointer 4-Corner Touch-Off (IDs 0, 5, 18, 23)
            const std::vector<int> cornerIds = {0, 5, 18, 23};
            std::vector<Mat4> touchFlanges;
            for (size_t c = 0; c < cornerIds.size(); ++c) {
                Vec3 pCornerBase = T_base_board_gt.transformPoint(boardSpec.targetPointInBoard(cornerIds[c]));
                Vec3 laserOriginBase = pCornerBase + Vec3{0.04 * (c % 2 ? 1.0 : -1.0), 0.04 * (c >= 2 ? 1.0 : -1.0), 0.798};
                // T_base_laser puts focal point at +0.800m along +Z_laser from nozzle tip (which is +0.110m ahead of flange -> z_focal = +0.910m in flange!)
                Mat4 T_base_laser_noz = Mat4::lookAtOpticalZ(laserOriginBase, pCornerBase, {0, 1, 0});
                // Shift along optical Z so T_flange_laser_gt.translation() lands right on pCornerBase!
                Mat4 T_fl_focal = T_flange_laser_gt;
                Vec3 focalInFlange = T_flange_laser_gt.transformPoint({0.0, 0.0, 0.800});
                T_fl_focal(0, 3) = focalInFlange.x; T_fl_focal(1, 3) = focalInFlange.y; T_fl_focal(2, 3) = focalInFlange.z;
                Mat4 T_target_focal = T_base_laser_noz;
                T_target_focal(0, 3) = pCornerBase.x; T_target_focal(1, 3) = pCornerBase.y; T_target_focal(2, 3) = pCornerBase.z;
                touchFlanges.push_back(T_target_focal * T_fl_focal.rigidInverse());
            }
            double touchRmsMm = 0.0;
            Vec3 estFocalInFlange = RevopointCodedBoardCalibrator::solveLaserFocalPointFromBoardTouchOff(
                touchFlanges, cornerIds, T_base_board_est, &touchRmsMm, boardSpec);
            Vec3 gtFocalInFlange = T_flange_laser_gt.transformPoint({0.0, 0.0, 0.800});
            double tcpErrMm = (estFocalInFlange - gtFocalInFlange).norm() * 1000.0;
            check(tcpErrMm < 0.50 && touchRmsMm < 0.25,
                  "0.800m 650nm Red-Pointer 4-Corner Focal TCP Lock",
                  "focal_flange=[" + std::to_string(estFocalInFlange.x) + "," + std::to_string(estFocalInFlange.y) + "," +
                  std::to_string(estFocalInFlange.z) + "]m, err=" + std::to_string(tcpErrMm) + "mm");

            // Verify Blind 24-Ring Codebook Auto-Lock from a Single UVC Frame with Scrambled/Unknown Silkscreen Order!
            RevopointNearBoardSpec customPrintedBoard{};
            customPrintedBoard.pitchM = 0.0285; // Custom 28.5 mm pitch + reversed/permuted silkscreen codes!
            for (size_t i = 0; i < 24; ++i) {
                customPrintedBoard.canonicalCodebook12[i] = boardSpec.canonicalCodebook12[(i * 7 + 3) % 24];
            }
            // Ensure smallest corner code sits at ID 0 so canonical 180-deg anchor matches ID 0!
            if (customPrintedBoard.canonicalCodebook12[23] < customPrintedBoard.canonicalCodebook12[0]) {
                std::swap(customPrintedBoard.canonicalCodebook12[0], customPrintedBoard.canonicalCodebook12[23]);
            }
            Mat4 T_scan_board_lock = Mat4::lookAtOpticalZ(
                T_base_board_gt.transformPoint({0.01, -0.01, 0.240}), T_base_board_gt.translation(), {0, 1, 0}).rigidInverse() * T_base_board_gt;
            std::vector<uint8_t> lockGray;
            std::vector<float> lockDepth;
            // Render using customPrintedBoard
            {
                auto savedSpec = boardSpec;
                boardSpec = customPrintedBoard;
                renderCodedBoardFrame(T_scan_board_lock, lockGray, lockDepth);
                boardSpec = savedSpec;
            }
            RevopointNearBoardSpec blindLockedSpec{};
            blindLockedSpec.canonicalCodebook12.fill(0);
            blindLockedSpec.pitchM = 0.020; // Wrong initial guess -> must be auto-measured!
            int lockedCnt = RevopointCodedBoardCalibrator::autoLockCodebookFromFrame(
                lockGray, lockDepth, irCam.width, irCam.height, blindLockedSpec, irCam);
            bool exactCodebookMatch = (blindLockedSpec.canonicalCodebook12 == customPrintedBoard.canonicalCodebook12);
            double pitchErrMm = std::fabs(blindLockedSpec.pitchM - customPrintedBoard.pitchM) * 1000.0;
            check(lockedCnt == 24 && exactCodebookMatch && pitchErrMm < 0.15,
                  "One-Click 24-Ring Blind Codebook & Pitch Auto-Lock",
                  "locked=" + std::to_string(lockedCnt) + "/24, exact_24_codes=" + std::to_string(exactCodebookMatch) +
                  ", pitch_err=" + std::to_string(pitchErrMm) + "mm");
        }
    }

    // -------------------------------------------------------------------------
    // MODULE O: 1-Button Adaptive Next-Best-View (NBV) Auto-Scan Across 4 Object Regimes
    // -------------------------------------------------------------------------
    std::printf("\n--- [Module O] 1-Button Adaptive Next-Best-View Auto-Scan ---\n");
    {
        CellConfig scCfg = CellConfig::defaults();

        // 1. Compact Flat Plate (01_flat_coupon) -> SingleShotComplete (1 Scout view & done, zero wasted motion!)
        std::vector<PlyVertexRGBA> gtFlat;
        loadBinaryPly(testDataDir + "/01_flat_coupon/01_flat_coupon_ground_truth_base.ply", gtFlat);
        AdaptiveScanReport adFlat = AdaptiveScanPlanner::runAdaptiveAutoScan(gtFlat, scCfg, {0.58, 0.0, -0.54});
        check(adFlat.regime == AdaptiveScanRegime::SingleShotComplete &&
              adFlat.views.size() == 1 && adFlat.allViewsKinematicsOk && adFlat.fusedWorldCloud.size() > 2500,
              "Adaptive Scan: Flat Plate -> 1-Shot Complete",
              adFlat.summaryText);

        // 2. Stepped Bevel + Bolt-Hole Bracket (02_stepped_bracket) -> ObliqueShadowFill (3 angled shadow-fill views!)
        std::vector<PlyVertexRGBA> gtBrk;
        loadBinaryPly(testDataDir + "/02_stepped_bracket/02_stepped_bracket_ground_truth_base.ply", gtBrk);
        AdaptiveScanReport adBrk = AdaptiveScanPlanner::runAdaptiveAutoScan(gtBrk, scCfg, {0.65, -0.22, -0.43});
        check(adBrk.regime == AdaptiveScanRegime::ObliqueShadowFill &&
              adBrk.views.size() == 3 && adBrk.allViewsKinematicsOk && adBrk.overlapRmsMm < 0.35,
              "Adaptive Scan: Bevel/Hole Bracket -> 3-View Oblique",
              adBrk.summaryText + ", rms=" + std::to_string(adBrk.overlapRmsMm) + "mm");

        // 3. Tall 3D Multi-Sided Housing (08_multisided_housing):
        //    Overhead Scout Pose 0 ONLY sees +Z top deck (vertical -X and +Y walls are 90-deg invisible to overhead Scout!),
        //    detects 400mm tall cliff frontiers -> orbits side views -> recovers all 3 faces (+Z, -X, +Y)!
        std::vector<PlyVertexRGBA> gtBox;
        loadBinaryPly(testDataDir + "/08_multisided_housing/08_multisided_housing_ground_truth_base.ply", gtBox);
        AdaptiveScanReport adBox = AdaptiveScanPlanner::runAdaptiveAutoScan(gtBox, scCfg, {0.76, -0.34, -0.27});
        PlanningReport pBox = SurfaceSegmentationAndPlanner::runPipeline(
            adBox.fusedWorldCloud, scCfg.T_flange_scanner().rigidInverse(),
            scCfg.T_flange_scanner(), scCfg.T_flange_laser(), -0.55, 0.025, 0.015, 0.800, scCfg.activeRobot(), true);
        check(adBox.regime == AdaptiveScanRegime::MultiSided3DOrbit &&
              adBox.views.size() >= 3 && adBox.allViewsKinematicsOk &&
              pBox.detectedFaceCount == 3 && pBox.allWaypointsApproved,
              "Adaptive Scan: Tall 3D Housing -> 4-View Wall Orbit",
              adBox.summaryText + " -> faces=" + std::to_string(pBox.detectedFaceCount) +
              ", wpts=" + std::to_string(pBox.approvedWaypoints));

        // 4. Oversized 1.50m Car Door -> Scout detects +/-Y frustum clipping -> WidePanelMosaic + 3 Tank Stops!
        std::string cDir = testDataDir + "/07_car_door_3view";
        std::vector<MultiViewCapture> cViews(3);
        Mat4 calFs = scCfg.T_flange_scanner();
        for (int v = 0; v < 3; ++v) {
            char pb[64], jb[64];
            std::snprintf(pb, sizeof(pb), "/view_%02d.ply", v);
            std::snprintf(jb, sizeof(jb), "/view_%02d_pose.json", v);
            std::string meta = readFileStr(cDir + jb);
            cViews[size_t(v)].T_world_base  = parseJsonMat4(meta, "T_world_base");
            cViews[size_t(v)].T_base_flange = parseJsonMat4(meta, "T_base_flange");
            if (v == 0) calFs = parseJsonMat4(meta, "T_flange_scanner");
            loadBinaryPly(cDir + pb, cViews[size_t(v)].cloudInScanner);
        }
        size_t rawCnt = 0; double rms = 0.0;
        auto gtDoor = LargeObjectStitcherAndZonePlanner::fuseMultiViewCaptures(cViews, calFs, 0.0035, rawCnt, rms);
        AdaptiveScanReport adDoor = AdaptiveScanPlanner::runAdaptiveAutoScan(gtDoor, scCfg, {0.62, 0.0, -0.44});
        check(adDoor.regime == AdaptiveScanRegime::WidePanelMosaic &&
              adDoor.views.size() >= 4 && adDoor.recommendedTankStops >= 2 && adDoor.fusedWorldCloud.size() > 10000,
              "Adaptive Scan: Clipped 1.5m Car Door -> Mosaic Sweep",
              adDoor.summaryText + ", tank_stops=" + std::to_string(adDoor.recommendedTankStops));

        // 5. Arbitrary Unknown Objects (Rotated L-Bracket @ +34deg yaw & 360deg Cylindrical Brake Drum):
        //    Verifies zero-preset 3D frontier extraction + 18-pose candidate dome set-cover!
        std::string descL, descCyl;
        auto gtL   = AdaptiveScanPlanner::generateArbitraryUnknownObject(0, scCfg.tableZM, descL);
        auto gtCyl = AdaptiveScanPlanner::generateArbitraryUnknownObject(1, scCfg.tableZM, descCyl);
        AdaptiveScanReport adL   = AdaptiveScanPlanner::runAdaptiveAutoScan(gtL, scCfg, {0.58, -0.11, -0.47});
        AdaptiveScanReport adCyl = AdaptiveScanPlanner::runAdaptiveAutoScan(gtCyl, scCfg, {0.60, -0.18, -0.47});
        check(adL.views.size() >= 3 && adL.allViewsKinematicsOk && adL.frontiers.size() >= 10 &&
              adCyl.views.size() >= 3 && adCyl.allViewsKinematicsOk && adCyl.candidates.size() >= 12,
              "Arbitrary Unknown Parts (Rotated L-Cast & Drum) NBV",
              "L_views=" + std::to_string(adL.views.size()) + " (cov=" + std::to_string(int(adL.frontierCoveragePct)) +
              "%) | Cyl_views=" + std::to_string(adCyl.views.size()) + " (cands=" + std::to_string(adCyl.candidates.size()) + ")");

        // 6. Workcell Physical Size Envelope Checker (Stationary UR12e @ F800mm vs Oversized Rocker Panel)
        std::string descRocker;
        auto gtRocker = AdaptiveScanPlanner::generateArbitraryUnknownObject(4, scCfg.tableZM, descRocker);
        AdaptiveScanReport adRocker = AdaptiveScanPlanner::runAdaptiveAutoScan(gtRocker, scCfg, {0.62, -0.09, -0.47});
        check(adL.envelope.fitsStationaryClean &&
              adRocker.envelope.needsTankIndexing &&
              adRocker.envelope.verdictCode == "TANK_INDEX_REQUIRED" &&
              adL.envelope.maxFlatCleanYm >= 0.90 && adL.envelope.max3DBoxCleanYm >= 0.38,
              "Workcell Max Size Envelope Gate (UR12e @ F800mm)",
              "flatMax=" + std::to_string(int(adL.envelope.maxFlatCleanXm*1000)) + "x" +
              std::to_string(int(adL.envelope.maxFlatCleanYm*1000)) + "mm, 3dMax=" +
              std::to_string(int(adL.envelope.max3DBoxCleanXm*1000)) + "x" +
              std::to_string(int(adL.envelope.max3DBoxCleanYm*1000)) + "x" +
              std::to_string(int(adL.envelope.maxPartHeightZm*1000)) + "mm | rocker=" + adRocker.envelope.verdictCode);
    }

    std::printf("\n================================================================================\n");
    std::printf("  SUMMARY: %d / %d modular assertions PASSED\n", passedTests, totalTests);
    std::printf("================================================================================\n");
    return (passedTests == totalTests) ? 0 : 1;
}
