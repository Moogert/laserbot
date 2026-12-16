#define _CRT_SECURE_NO_WARNINGS
#ifdef _WIN32
  #ifndef NOMINMAX
    #define NOMINMAX
  #endif
  #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
  #endif
  #include <winsock2.h>
  #include <ws2tcpip.h>
  #include <windows.h>
  #pragma comment(lib, "ws2_32.lib")
  using sock_t = SOCKET;
  static void closeSock(sock_t s) { closesocket(s); }
#else
  #include <sys/socket.h>
  #include <netinet/in.h>
  #include <arpa/inet.h>
  #include <unistd.h>
  #include <fcntl.h>
  #include <sys/select.h>
  #include <sys/wait.h>
  using sock_t = int;
  constexpr sock_t INVALID_SOCKET = -1;
  static void closeSock(sock_t s) { close(s); }
#endif

#include "../../include/math3d.hpp"
#include "../../include/debug_logger.hpp"
#include "../../include/cell_config.hpp"
#include "../../include/calibration_solver.hpp"
#include "../../include/ur12_kinematics_collision.hpp"
#include "../../include/segmentation_and_planner.hpp"
#include "../../include/trajectory_physics_and_exporter.hpp"
#include "../../include/large_object_stitcher_and_zones.hpp"
#include "../../include/adaptive_scan_planner.hpp"
#include "../../include/closed_loop_sensor_modulator.hpp"
#include "../../include/bwt_safety_fsm.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <mutex>
#include <chrono>
#include <random>
#include <filesystem>
#include <sstream>
#include <iomanip>

namespace fs = std::filesystem;
using namespace bigboi;

static std::string readFileBytes(const std::string& path) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) return "";
    return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
}

static Mat4 parseJsonMat4(const std::string& jsonText, const std::string& key) {
    size_t kPos = jsonText.find("\"" + key + "\"");
    if (kPos == std::string::npos) return Mat4::identity();
    size_t openBr = jsonText.find('[', kPos);
    size_t closeBr = jsonText.find(']', openBr);
    if (openBr == std::string::npos || closeBr == std::string::npos) return Mat4::identity();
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

static double extractJsonNum(const std::string& body, const std::string& key, double defVal) {
    size_t kPos = body.find("\"" + key + "\"");
    if (kPos == std::string::npos) return defVal;
    size_t col = body.find(':', kPos);
    if (col == std::string::npos) return defVal;
    try { return std::stod(body.substr(col + 1)); } catch (...) { return defVal; }
}

static bool extractJsonBool(const std::string& body, const std::string& key, bool defVal) {
    size_t kPos = body.find("\"" + key + "\"");
    if (kPos == std::string::npos) return defVal;
    size_t col = body.find(':', kPos);
    if (col == std::string::npos) return defVal;
    std::string tail = body.substr(col + 1, 12);
    if (tail.find("true") != std::string::npos) return true;
    if (tail.find("false") != std::string::npos) return false;
    return defVal;
}

static std::string extractJsonStr(const std::string& body, const std::string& key, const std::string& defVal) {
    size_t kPos = body.find("\"" + key + "\"");
    if (kPos == std::string::npos) return defVal;
    size_t col = body.find(':', kPos);
    size_t q1  = body.find('"', col + 1);
    size_t q2  = body.find('"', q1 + 1);
    if (q1 == std::string::npos || q2 == std::string::npos) return defVal;
    return body.substr(q1 + 1, q2 - q1 - 1);
}

static bool constantTimeEq(const std::string& a, const std::string& b) {
    if (a.size() != b.size() || a.empty()) return false;
    unsigned char diff = 0;
    for (size_t i = 0; i < a.size(); ++i) diff |= (unsigned char)(a[i] ^ b[i]);
    return diff == 0;
}

// Direct OS process spawn (eliminates Windows cmd.exe /c multi-quote stripping bug!)
static bool runMiracoCaptureProcess(const std::string& exePath, const std::string& outDir,
                                    int& exitCodeOut, double& elapsedMsOut, std::string& outputOut)
{
    auto t0 = std::chrono::steady_clock::now();
    exitCodeOut = -1;
    outputOut.clear();

#ifdef _WIN32
    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;
    HANDLE hRead = nullptr, hWrite = nullptr;
    if (!CreatePipe(&hRead, &hWrite, &sa, 0)) {
        outputOut = "CreatePipe failed";
        return false;
    }
    SetHandleInformation(hRead, HANDLE_FLAG_INHERIT, 0);

    STARTUPINFOA si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = hWrite;
    si.hStdError  = hWrite;
    PROCESS_INFORMATION pi{};

    std::string winExe = exePath;
    std::string winDir = outDir;
    for (char& c : winExe) if (c == '/') c = '\\';
    for (char& c : winDir) if (c == '/') c = '\\';
    std::string cmdLine = "\"" + winExe + "\" \"" + winDir + "\"";
    std::vector<char> mutableCmd(cmdLine.begin(), cmdLine.end());
    mutableCmd.push_back('\0');

    BOOL started = CreateProcessA(
        winExe.c_str(), mutableCmd.data(), nullptr, nullptr, TRUE,
        CREATE_NO_WINDOW, nullptr, winDir.c_str(), &si, &pi);
    CloseHandle(hWrite);

    if (!started) {
        DWORD err = GetLastError();
        CloseHandle(hRead);
        outputOut = "CreateProcessA failed (err=" + std::to_string(err) + ")";
        elapsedMsOut = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return false;
    }

    char buf[1024];
    DWORD bytesRead = 0;
    while (ReadFile(hRead, buf, sizeof(buf) - 1, &bytesRead, nullptr) && bytesRead > 0) {
        buf[bytesRead] = '\0';
        outputOut.append(buf, bytesRead);
    }
    CloseHandle(hRead);

    DWORD waitRes = WaitForSingleObject(pi.hProcess, 12000);
    if (waitRes == WAIT_TIMEOUT) {
        TerminateProcess(pi.hProcess, 99);
        outputOut += " [TIMEOUT 12s]";
        exitCodeOut = 99;
    } else {
        DWORD ec = 0;
        GetExitCodeProcess(pi.hProcess, &ec);
        exitCodeOut = int(ec);
    }
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    elapsedMsOut = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return (exitCodeOut == 0);
#else
    std::string cmd = "\"" + exePath + "\" \"" + outDir + "\" 2>&1";
    FILE* pipe = popen(cmd.c_str(), "r");
    if (!pipe) { outputOut = "popen failed"; return false; }
    char buf[512];
    while (fgets(buf, sizeof(buf), pipe)) outputOut += buf;
    int st = pclose(pipe);
    exitCodeOut = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
    elapsedMsOut = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return (exitCodeOut == 0);
#endif
}

struct CalibSession {
    static constexpr std::array<Vec3, 4> kBaseBosses{{
        {0.50, -0.09, -0.53 + 0.025},
        {0.70, -0.08, -0.53 + 0.035},
        {0.68, +0.10, -0.53 + 0.045},
        {0.52, +0.07, -0.53 + 0.055}
    }};

    bool codedBoardMode = true;
    int lockedRingCount = 24;
    int lastPoseRingCount = 0;
    std::string lockSource = "CONFIG_24RING";

    std::vector<Mat4> capturedFlangePoses;
    std::vector<std::array<Vec3, 4>> capturedScannerBosses;
    std::vector<std::vector<CodedRingObservation>> capturedCodedObs;

    bool solved = false;
    Mat4 T_flange_scanner_est = Mat4::identity();
    Mat4 T_base_board_est     = Mat4::fromUrPose(0.580, -0.150, -0.550, 0.0, 0.0, 17.0 * (kPi / 180.0));
    double rmsResidualMm = 0.0;
    double gtTransErrMm = 0.0;
    double gtRotErrDeg = 0.0;

    bool laserTcpSolved = false;
    Vec3 laserFocalInFlange{0.0, 0.075, 0.910};
    double laserTouchRmsMm = 0.0;
    std::vector<std::pair<Vec3, Vec3>> pointerRays;

    void reset() {
        capturedFlangePoses.clear();
        capturedScannerBosses.clear();
        capturedCodedObs.clear();
        pointerRays.clear();
        solved = false;
        laserTcpSolved = false;
        rmsResidualMm = 0.0;
        lastPoseRingCount = 0;
    }

    void recomputeSolve(const Mat4* gtOptional = nullptr, const RevopointNearBoardSpec* boardSpec = nullptr) {
        if (capturedFlangePoses.empty()) { solved = false; return; }
        if (codedBoardMode && boardSpec) {
            if (capturedFlangePoses.size() < 3) {
                solved = false;
                return;
            }
            T_flange_scanner_est = RevopointCodedBoardCalibrator::solveReferenceFreeCodedBoardHandEye(
                capturedFlangePoses, capturedCodedObs, &T_base_board_est, &rmsResidualMm, *boardSpec);
            solved = true;
        } else {
            T_flange_scanner_est = RigidRegistrationSolver::solveEyeInHandMultiPose(
                capturedFlangePoses, capturedScannerBosses, kBaseBosses);
            solved = true;

            double sqSum = 0.0;
            size_t cnt = 0;
            for (size_t k = 0; k < capturedFlangePoses.size(); ++k) {
                Mat4 T_bs = capturedFlangePoses[k] * T_flange_scanner_est;
                for (size_t j = 0; j < 4; ++j) {
                    Vec3 pred = T_bs.transformPoint(capturedScannerBosses[k][j]);
                    double err = (pred - kBaseBosses[j]).norm() * 1000.0;
                    sqSum += err * err;
                    cnt++;
                }
            }
            rmsResidualMm = (cnt > 0) ? std::sqrt(sqSum / double(cnt)) : 0.0;
        }
        if (gtOptional && solved) {
            gtTransErrMm = (T_flange_scanner_est.translation() - gtOptional->translation()).norm() * 1000.0;
            gtRotErrDeg  = Mat4::rotationErrorDeg(T_flange_scanner_est, *gtOptional);
        }
    }
};

struct OperatorSessionState {
    std::mutex mtx;
    std::string repoRoot;
    std::string configPath;
    std::string testDataDir;
    std::string webUiPath;
    std::string scannerBenchDir;
    std::string livePlyPath;
    std::string miracoExePath;
    std::string qaAuditJsonPath;

    CellConfig cfg;
    CalibSession calib;

    std::string currentScene = "06_grease_grime_housing";
    double currentSwathMm = 85.0;
    bool smartPatternEnabled = true;
    int activeWaveformSlot = 3;
    double activeScanWidthMm = 25.0;
    PerceptionDomain requestedDomain = PerceptionDomain::AutoAdaptive;
    std::string simEnvMode = "normal"; // normal, daylight_washout, low_light
    ContaminantFilterConfig contamFilter{};
    std::vector<uint8_t> perPointClass;

    std::string activeRecipeId = "structural_steel";
    bool dryRunRedGuide        = false;
    SubsystemToggles toggles{};
    ProductionSchedule prodSchedule;
    VerifyTouchupAudit qaAudit;

    std::string fsmState = "READY";
    double computeMs = 0.0;
    std::string lastMiracoStatus = "IDLE";
    double lastMiracoMs = 0.0;
    AdaptiveScanReport lastAdaptiveScan;
    bool hasAdaptiveScan = false;
    int randomObjectSeed = 0;
    std::string activeObjectTitle;

    Mat4 T_bf = Mat4::identity();
    Mat4 T_fs = Mat4::identity();
    Mat4 T_fl = Mat4::identity();

    std::vector<PlyVertexRGBA> rawScan;
    std::vector<float> downsampledBaseBuffer; // 11 floats per pt: x,y,z, nx,ny,nz, r,g,b, ir8, contamClass
    PlanningReport plan;
    BwtLaserSafetyController bwt{false};

    void init() {
        cfg = CellConfig::loadFromFile(configPath);
        T_fs = cfg.T_flange_scanner();
        T_fl = cfg.T_flange_laser();
        bwt.connectAndVerifyIdentity("BWTLASER");

        BB_LOG_INFO("SYS", "Loaded config=" + configPath + " activeRobot=" + cfg.activeRobotId +
            " standoff=" + std::to_string(cfg.laser.focalStandoffM) + "m");
        BB_LOG_DEBUG("SYS", "Paths: miracoExe=" + miracoExePath +
            " (exists=" + (fs::exists(miracoExePath) ? "true" : "false") +
            "), livePly=" + livePlyPath + " (exists=" + (fs::exists(livePlyPath) ? "true" : "false") + ")");
    }

    void applySimulatedLightingPerturbation(std::vector<PlyVertexRGBA>& cloud) {
        if (simEnvMode == "normal" || cloud.empty()) return;
        std::mt19937 rng(424242);
        if (simEnvMode == "daylight_washout") {
            // Simulate harsh 60,000-lux bay sunlight: ~7mm spatial IR speckle washout blobs + IR saturation (a=250)
            std::vector<PlyVertexRGBA> surviving;
            surviving.reserve(cloud.size() * 2 / 3);
            for (auto v : cloud) {
                double blob = std::sin(double(v.x) * 380.0) * std::cos(double(v.y) * 380.0);
                if (blob > 0.35) continue; // Spatial 6-8mm structured-IR correlation dropout patch!
                v.r = uint8_t(std::min(255, int(v.r * 1.12 + 12)));
                v.g = uint8_t(std::min(255, int(v.g * 1.12 + 12)));
                v.b = uint8_t(std::min(255, int(v.b * 1.12 + 12)));
                v.a = 250; // Saturated IR channel!
                surviving.push_back(v);
            }
            cloud.swap(surviving);
            BB_LOG_WARN("VISION", "Simulating DAYLIGHT_IR_WASHOUT: spatial IR speckle washout + IR sat=250 (surviving=" +
                std::to_string(cloud.size()) + " pts)");
        } else if (simEnvMode == "low_light") {
            // Simulate <8 lux dark workcell: RGB attenuated by 88% (luma ~16), while 850nm Active-IR (v.a) stays crisp!
            for (auto& v : cloud) {
                bool wasOxide = (int(v.r) >= 145) && (int(v.r) - int(v.b) >= 45);
                v.r = uint8_t(std::max(3, int(v.r * 0.12)));
                v.g = uint8_t(std::max(2, int(v.g * 0.12)));
                v.b = uint8_t(std::max(2, int(v.b * 0.12)));
                // If synthetic file had legacy a=255, synthesize realistic 850nm NIR albedo (oxide=88, bare steel=195)
                if (v.a == 255) v.a = uint8_t(wasOxide ? 88 : 195);
            }
            BB_LOG_WARN("VISION", "Simulating LOW_LIGHT_DARK (<8 lux): RGB attenuated 88%, 850nm Active-IR intact");
        }
    }

    void setCloudForWebGl(const std::vector<PlyVertexRGBA>& scanPts, const Mat4& T_base_scanner,
                          const std::vector<uint8_t>* ptClasses = nullptr) {
        size_t step = std::max<size_t>(1, scanPts.size() / 45000);
        downsampledBaseBuffer.clear();
        downsampledBaseBuffer.reserve((scanPts.size() / step + 1) * 11);
        for (size_t i = 0; i < scanPts.size(); i += step) {
            const auto& v = scanPts[i];
            Vec3 p = T_base_scanner.transformPoint({v.x, v.y, v.z});
            Vec3 n = T_base_scanner.transformVector({v.nx, v.ny, v.nz}).normalized();
            uint8_t cls = (ptClasses && i < ptClasses->size()) ? (*ptClasses)[i] : 0;
            downsampledBaseBuffer.push_back(float(p.x));
            downsampledBaseBuffer.push_back(float(p.y));
            downsampledBaseBuffer.push_back(float(p.z));
            downsampledBaseBuffer.push_back(float(n.x));
            downsampledBaseBuffer.push_back(float(n.y));
            downsampledBaseBuffer.push_back(float(n.z));
            downsampledBaseBuffer.push_back(float(v.r));
            downsampledBaseBuffer.push_back(float(v.g));
            downsampledBaseBuffer.push_back(float(v.b));
            downsampledBaseBuffer.push_back(float(v.a));
            downsampledBaseBuffer.push_back(float(cls));
        }
    }

    void loadSceneUnlocked(const std::string& sceneName, double swathMm) {
        hasAdaptiveScan = false;
        if (sceneName != currentScene) {
            contamFilter.customBoundary = false; // Auto-fit boundary when switching to a new part
        }
        currentScene = sceneName;
        currentSwathMm = swathMm;
        rawScan.clear();
        T_fs = cfg.T_flange_scanner();
        T_fl = cfg.T_flange_laser();

        if (sceneName == "live_miraco_uvc") {
            if (fs::exists(livePlyPath)) {
                loadBinaryPly(livePlyPath, rawScan);
                Mat4 T_bs = Mat4::lookAtOpticalZ({0.35, 0.0, -0.02}, {0.65, 0.0, -0.45});
                T_bf = T_bs * T_fs.rigidInverse();
                BB_LOG_INFO("UVC", "Loaded live MIRACO PLY: " + livePlyPath + " (" + std::to_string(rawScan.size()) + " pts)");
            } else {
                BB_LOG_ERROR("UVC", "Live MIRACO PLY missing at: " + livePlyPath);
            }
        } else if (sceneName.rfind("07_car_door_z", 0) == 0) {
            int zoneIdx = std::clamp(int(sceneName.back() - '0'), 0, 2);
            std::string cDir = testDataDir + "/07_car_door_3view";
            std::vector<MultiViewCapture> views(3);
            Mat4 calFs = T_fs;
            for (int v = 0; v < 3; ++v) {
                char pb[64], jb[64];
                std::snprintf(pb, sizeof(pb), "/view_%02d.ply", v);
                std::snprintf(jb, sizeof(jb), "/view_%02d_pose.json", v);
                std::string meta = readFileBytes(cDir + jb);
                if (!meta.empty()) {
                    views[size_t(v)].T_world_base  = parseJsonMat4(meta, "T_world_base");
                    views[size_t(v)].T_base_flange = parseJsonMat4(meta, "T_base_flange");
                    if (v == 0) calFs = parseJsonMat4(meta, "T_flange_scanner");
                }
                loadBinaryPly(cDir + pb, views[size_t(v)].cloudInScanner);
            }
            size_t rawCnt = 0;
            double overlapRms = 0.0;
            auto fusedWorld = LargeObjectStitcherAndZonePlanner::fuseMultiViewCaptures(views, calFs, 0.0035, rawCnt, overlapRms);

            // Parked mobile tracked-tank stop along Y (-0.48m, 0.00m, +0.48m), offset by +0.16m so zone sits at local Y=-0.16m
            const double zoneCentersWorldY[3] = {-0.48, 0.00, +0.48};
            double tankWorldY = zoneCentersWorldY[zoneIdx] + 0.16;
            rawScan.reserve(fusedWorld.size());
            for (auto pt : fusedWorld) {
                pt.y = float(double(pt.y) - tankWorldY);
                rawScan.push_back(pt);
            }
            T_bf = T_fs.rigidInverse();

            if (!contamFilter.customBoundary) {
                contamFilter.customBoundary = true;
                contamFilter.boundMinX = 0.49;
                contamFilter.boundMaxX = 0.74;
                contamFilter.boundMinY = -0.16 - 0.26;
                contamFilter.boundMaxY = -0.16 + 0.26;
                activeRecipeId = "auto_sheet_08mm";
            }
            BB_LOG_INFO("STITCH", "Fused 3-view 1.50m Car Door (" + std::to_string(rawCnt) + " raw -> " +
                std::to_string(rawScan.size()) + " surfels, RMS=" + std::to_string(overlapRms) +
                "mm) | Tank Stop Zone #" + std::to_string(zoneIdx) + " (tankY=" + std::to_string(tankWorldY) + "m)");
        } else {
            std::string dir = testDataDir + "/" + sceneName;
            std::string metaPath = dir + "/" + sceneName + "_capture_pose.json";
            std::string plyPath  = dir + "/" + sceneName + "_scanner.ply";
            std::string meta = readFileBytes(metaPath);
            if (!meta.empty()) {
                T_bf = parseJsonMat4(meta, "T_base_flange");
            } else {
                BB_LOG_WARN("PLAN", "Capture pose JSON missing: " + metaPath);
            }
            if (!loadBinaryPly(plyPath, rawScan)) {
                BB_LOG_ERROR("PLAN", "Failed to load PLY: " + plyPath);
            }
        }

        applySimulatedLightingPerturbation(rawScan);
        qaAudit = VerifyTouchupAudit{};
        replanCurrentScanUnlocked(true);
    }

    void replanCurrentScanUnlocked(bool isInitialLoad) {
        const auto& prof = cfg.activeRobot();
        RecipeProfile recipe = getRecipeById(activeRecipeId);

        auto t0 = std::chrono::steady_clock::now();
        plan = SurfaceSegmentationAndPlanner::runPipeline(
            rawScan, T_bf, T_fs, T_fl, cfg.tableZM,
            currentSwathMm * 0.001, 0.015, cfg.laser.focalStandoffM, prof,
            smartPatternEnabled && toggles.smartPattern, requestedDomain, contamFilter, &perPointClass,
            toggles, cfg.turret90Mode);

        if (smartPatternEnabled && toggles.smartPattern && plan.targetRustPoints > 0) {
            activeWaveformSlot = plan.smartPattern.waveformSlot;
            activeScanWidthMm  = plan.smartPattern.scanWidthMm;
            currentSwathMm     = plan.smartPattern.stepoverMm;
            double cappedPower = std::min(plan.smartPattern.powerPct, recipe.maxPowerPct);
            std::string err;
            bwt.enqueueCommand({BwtCommandKind::ApplyParameters, {
                {"output_percent", cappedPower},
                {"pwm_frequency_hz", plan.smartPattern.freqHz},
                {"duty_cycle_percent", plan.smartPattern.dutyPct}
            }, 0}, err);
            bwt.enqueueCommand({BwtCommandKind::SelectWaveform, {}, activeWaveformSlot}, err);

            BB_LOG_INFO("PATTERN", "Smart Guess -> [" + plan.smartPattern.waveformName + "] width=" +
                std::to_string(int(activeScanWidthMm)) + "mm step=" + std::to_string(int(currentSwathMm)) +
                "mm pwr=" + std::to_string(int(cappedPower)) + "% (recipe=" + recipe.id + ")");
        }

        prodSchedule = TrajectoryPhysicsEngine::compileSchedule(
            plan, recipe, dryRunRedGuide, T_fl, T_fs,
            plan.obstacleCloudSample, cfg.tableZM, cfg.laser.focalStandoffM, prof, toggles);
        computeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

        qaAudit.maxAllowedPasses = recipe.maxPasses;
        if (isInitialLoad) {
            qaAudit.baselineDirtyPoints  = plan.targetRustPoints;
            qaAudit.remainingDirtyPoints = plan.targetRustPoints;
            qaAudit.cleanlinessPct       = (plan.targetRustPoints == 0) ? 100.0 : 0.0;
            qaAudit.verifiedClean        = (plan.targetRustPoints == 0);
            qaAudit.cycleVerdict         = qaAudit.verifiedClean ? "VERIFIED_CLEAN" : "UNCLEANED";
        }

        if (!toggles.collisionGate) {
            fsmState = "SIM_BYPASS";
        } else if (qaAudit.verifiedClean && qaAudit.passIteration > 0) {
            fsmState = "VERIFIED_CLEAN";
        } else if (qaAudit.passCapReached) {
            fsmState = "PASS_CAP_STOP";
        } else if (qaAudit.passIteration > 0 && plan.allWaypointsApproved) {
            fsmState = "TOUCHUP_READY";
        } else {
            fsmState = plan.allWaypointsApproved ? "READY" : "BLOCKED";
        }

        setCloudForWebGl(rawScan, T_bf * T_fs, &perPointClass);

        std::ostringstream ps;
        ps << std::fixed << std::setprecision(1)
           << "Scene=" << currentScene
           << " recipe=" << recipe.id << (dryRunRedGuide ? "(DRY_RED)" : "(LIVE)")
           << " domain=" << perceptionDomainName(plan.lighting.activeDomain)
           << " [rust=" << plan.rustClassPoints << " grease=" << plan.greaseClassPoints
           << " grime=" << plan.grimeClassPoints << " +buf=" << plan.bufferCellsAdded << "]"
           << " wpts=" << plan.approvedWaypoints << "/" << plan.candidateWaypoints
           << " sched=" << prodSchedule.waypoints.size()
           << " maxJump=" << prodSchedule.maxInPassJointJumpDeg << "deg"
           << " clean=" << qaAudit.cleanlinessPct << "%"
           << " time=" << computeMs << "ms verdict=" << fsmState;
        if (!plan.allWaypointsApproved && !qaAudit.verifiedClean) ps << " reason=" << plan.firstFaultReason;
        if (plan.allWaypointsApproved || qaAudit.verifiedClean) BB_LOG_INFO("PLAN", ps.str());
        else BB_LOG_WARN("PLAN", ps.str());
    }

    bool runZapAndVerifyUnlocked(std::string& errOut) {
        RecipeProfile recipe = getRecipeById(activeRecipeId);
        if (dryRunRedGuide) {
            if (!plan.allWaypointsApproved && !plan.simBenchBypassActive && !qaAudit.verifiedClean) {
                errOut = "Cannot Dry-Run blocked trajectory (" + plan.firstFaultReason + ")";
                return false;
            }
            qaAudit.cycleVerdict = "DRY_RUN_TRACE";
            fsmState = "DRY_RUN_OK";
            BB_LOG_INFO("SAFETY", "Executed 650nm Red-Guide Dry Run trace (" +
                std::to_string(prodSchedule.waypoints.size()) + " motion steps; CN6.2 2000W stayed LOCKED OFF)");
            if (!qaAuditJsonPath.empty()) {
                TrajectoryPhysicsEngine::writeQaAuditJson(qaAuditJsonPath, currentScene, cfg.activeRobotId, prodSchedule, qaAudit);
            }
            return true;
        }

        if (!toggles.collisionGate) {
            errOut = "SIM_BENCH_BYPASS_ACTIVE: Re-enable Collision Gate in MODULES tab before live laser emission";
            return false;
        }

        if (!bwt.isShutterSafeForLaser()) {
            errOut = "MIRACO_SHIELD_OPEN: Close & lock blast visor before live ablation";
            return false;
        }
        if (qaAudit.verifiedClean) {
            fsmState = "VERIFIED_CLEAN";
            return true;
        }
        if (!plan.allWaypointsApproved || prodSchedule.waypoints.empty()) {
            errOut = "Trajectory blocked: " + plan.firstFaultReason;
            return false;
        }
        if (qaAudit.passIteration >= recipe.maxPasses) {
            qaAudit.passCapReached = true;
            qaAudit.cycleVerdict   = "PASS_CAP_STOP";
            fsmState               = "PASS_CAP_STOP";
            BB_LOG_WARN("SAFETY", "Thermal pass cap reached (" + std::to_string(recipe.maxPasses) +
                " passes on " + recipe.id + ") -> stopping to protect substrate!");
            if (!qaAuditJsonPath.empty()) {
                TrajectoryPhysicsEngine::writeQaAuditJson(qaAuditJsonPath, currentScene, cfg.activeRobotId, prodSchedule, qaAudit);
            }
            return true;
        }

        // 1. Arm & execute pass with shield confirmed CLOSED
        if (!bwt.enqueueCommand({BwtCommandKind::RequestEmission, {}, 0}, errOut)) {
            return false;
        }
        qaAudit.passIteration++;
        TrajectoryPhysicsEngine::simulatePassAblationOnCloud(
            rawScan, T_bf * T_fs, prodSchedule, activeScanWidthMm, cfg.tableZM, qaAudit.passIteration);

        // 2. Confirm Laser OFF (WEN N -> REN 0) before opening MIRACO blast visor for Verify scan!
        std::string stopErr;
        bwt.enqueueCommand({BwtCommandKind::RequestStop, {}, 0}, stopErr);
        bwt.confirmStopResponse("REN 0");

        // 3. Cycle MIRACO visor OPEN for post-pass Verify inspection, then spring-close & lock!
        std::string shErr;
        if (bwt.requestOpenShutter(shErr)) {
            bwt.releaseAndConfirmShutterClosed(true);
        }

        // 4. Re-segment residual contaminants & auto-plan micro-touchup if needed
        replanCurrentScanUnlocked(false);
        qaAudit.remainingDirtyPoints = plan.targetRustPoints;
        if (qaAudit.baselineDirtyPoints > 0) {
            double remRatio = double(qaAudit.remainingDirtyPoints) / double(qaAudit.baselineDirtyPoints);
            qaAudit.cleanlinessPct = std::clamp((1.0 - remRatio) * 100.0, 0.0, 100.0);
        } else {
            qaAudit.cleanlinessPct = 100.0;
        }
        qaAudit.passHistoryCleanPct.push_back(qaAudit.cleanlinessPct);

        if (qaAudit.remainingDirtyPoints == 0 || qaAudit.cleanlinessPct >= recipe.cleanTargetPct) {
            qaAudit.verifiedClean = true;
            qaAudit.cycleVerdict  = "VERIFIED_CLEAN";
            fsmState              = "VERIFIED_CLEAN";
            BB_LOG_INFO("QA", "Pass #" + std::to_string(qaAudit.passIteration) + " VERIFIED CLEAN (" +
                std::to_string(qaAudit.cleanlinessPct) + "% >= " + std::to_string(recipe.cleanTargetPct) + "%)");
        } else if (qaAudit.passIteration >= recipe.maxPasses) {
            qaAudit.passCapReached = true;
            qaAudit.cycleVerdict   = "PASS_CAP_STOP";
            fsmState               = "PASS_CAP_STOP";
            BB_LOG_WARN("QA", "Pass #" + std::to_string(qaAudit.passIteration) + " reached thermal pass cap (" +
                std::to_string(qaAudit.cleanlinessPct) + "% clean; " + std::to_string(qaAudit.remainingDirtyPoints) + " residual pts)");
        } else if (!toggles.autoTouchup) {
            qaAudit.verifiedClean = false;
            qaAudit.cycleVerdict  = "SINGLE_PASS_DONE";
            fsmState              = "SINGLE_PASS_DONE";
            BB_LOG_INFO("QA", "Pass #" + std::to_string(qaAudit.passIteration) + " Single-Pass Bench Done (" +
                std::to_string(qaAudit.cleanlinessPct) + "% clean; autoTouchup=OFF)");
        } else {
            qaAudit.verifiedClean = false;
            qaAudit.cycleVerdict  = "TOUCHUP_PLANNED";
            fsmState              = plan.allWaypointsApproved ? "TOUCHUP_READY" : "BLOCKED";
            BB_LOG_INFO("QA", "Pass #" + std::to_string(qaAudit.passIteration) + " Verify -> " +
                std::to_string(qaAudit.cleanlinessPct) + "% clean (" + std::to_string(qaAudit.remainingDirtyPoints) +
                " stubborn island pts) -> Auto-planned Touchup (" + std::to_string(plan.approvedWaypoints) + " cruise wpts)");
        }

        if (!qaAuditJsonPath.empty()) {
            TrajectoryPhysicsEngine::writeQaAuditJson(qaAuditJsonPath, currentScene, cfg.activeRobotId, prodSchedule, qaAudit);
        }
        return true;
    }

    RevopointNearBoardSpec activeBoardSpec() const {
        RevopointNearBoardSpec sp{};
        sp.pitchM = cfg.codedBoardPitchM;
        sp.canonicalCodebook12 = cfg.codedBoardCodebook12;
        return sp;
    }

    static void synthesizeCodedBoardFrameAndCloud(
        const Mat4& T_scanner_board,
        const RevopointNearBoardSpec& boardSpec,
        std::vector<uint8_t>& gray,
        std::vector<float>& depthM,
        std::vector<PlyVertexRGBA>* outCloudInScanner = nullptr)
    {
        const RevopointCodedBoardCalibrator::CameraIntrinsics irCam{800, 600, 458.814, 458.814, 400.0, 300.0};
        gray.assign(size_t(irCam.width * irCam.height), 32);
        depthM.assign(size_t(irCam.width * irCam.height), 0.0f);
        if (outCloudInScanner) outCloudInScanner->clear();

        Mat4 T_bs = T_scanner_board.rigidInverse();
        Vec3 oB = T_bs.translation();
        Vec3 nScan = Vec3{T_scanner_board(0, 2), T_scanner_board(1, 2), T_scanner_board(2, 2)}.normalized();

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
                depthM[idx] = float(t);
                uint8_t pix = 24;
                for (int id = 0; id < 24; ++id) {
                    Vec3 c = boardSpec.targetPointInBoard(id);
                    double dx = pB.x - c.x, dy = pB.y - c.y;
                    double r = std::hypot(dx, dy);
                    if (r <= boardSpec.centerDotRadiusM) { pix = 242; break; }
                    if (r >= boardSpec.codeRingInnerM && r <= boardSpec.codeRingOuterM) {
                        double ang = std::atan2(dy, dx);
                        if (ang < 0.0) ang += 2.0 * kPi;
                        int sec = int(std::floor(ang / (2.0 * kPi / 12.0))) % 12;
                        if ((boardSpec.canonicalCodebook12[size_t(id)] >> sec) & 1u) pix = 238;
                        break;
                    }
                }
                for (int ir = 0; ir < boardSpec.rows - 1; ++ir) {
                    for (int ic = 0; ic < boardSpec.cols - 1; ++ic) {
                        double ix = (double(ic) + 0.5 - 0.5 * double(boardSpec.cols - 1)) * boardSpec.pitchM;
                        double iy = (double(ir) + 0.5 - 0.5 * double(boardSpec.rows - 1)) * boardSpec.pitchM;
                        if (std::hypot(pB.x - ix, pB.y - iy) <= 0.0020) pix = 236;
                    }
                }
                gray[idx] = pix;
                if (outCloudInScanner && (u % 2 == 0) && (v % 2 == 0)) {
                    Vec3 pS = rayS * t;
                    outCloudInScanner->push_back(PlyVertexRGBA{
                        float(pS.x), float(pS.y), float(pS.z),
                        float(nScan.x), float(nScan.y), float(nScan.z),
                        pix, pix, uint8_t(pix > 180 ? 255 : 30), pix
                    });
                }
            }
        }
    }

    int autoLockCodedBoardUnlocked() {
        RevopointNearBoardSpec spec = activeBoardSpec();
        const RevopointCodedBoardCalibrator::CameraIntrinsics irCam{800, 600, 458.814, 458.814, 400.0, 300.0};
        std::vector<uint8_t> gray;
        std::vector<float> depthM;
        bool usedLiveUvc = false;

        // 1. Attempt live headless UVC capture from physical MIRACO if attached and visor clears
        std::string shErr;
        if (fs::exists(miracoExePath) && bwt.requestOpenShutter(shErr)) {
            int ec = -1; double capMs = 0.0; std::string procOut;
            bool ok = runMiracoCaptureProcess(miracoExePath, scannerBenchDir, ec, capMs, procOut);
            bwt.releaseAndConfirmShutterClosed(true);
            if (ok && fs::exists(livePlyPath)) {
                std::vector<PlyVertexRGBA> livePts;
                if (loadBinaryPly(livePlyPath, livePts) && livePts.size() > 5000) {
                    gray.assign(size_t(irCam.width * irCam.height), 24);
                    depthM.assign(size_t(irCam.width * irCam.height), 0.0f);
                    for (const auto& v : livePts) {
                        if (v.z < 0.08f || v.z > 0.65f) continue;
                        int u = int(std::round(irCam.cx + irCam.fx * (double(v.x) / double(v.z))));
                        int py = int(std::round(irCam.cy + irCam.fy * (double(v.y) / double(v.z))));
                        if (u >= 0 && u < irCam.width && py >= 0 && py < irCam.height) {
                            size_t idx = size_t(py * irCam.width + u);
                            if (depthM[idx] == 0.0f || v.z < depthM[idx]) {
                                depthM[idx] = v.z;
                                uint8_t luma = uint8_t(0.299 * v.r + 0.587 * v.g + 0.114 * v.b);
                                gray[idx] = (v.a > 5 && v.a < 252) ? v.a : luma;
                            }
                        }
                    }
                    int liveCnt = RevopointCodedBoardCalibrator::autoLockCodebookFromFrame(
                        gray, depthM, irCam.width, irCam.height, spec, irCam);
                    if (liveCnt == 24) {
                        usedLiveUvc = true;
                        rawScan = livePts;
                    }
                }
            }
        }

        // 2. Clean bench fallback when away from physical MIRACO / calibration board
        if (!usedLiveUvc) {
            Mat4 T_base_board_gt = Mat4::fromUrPose(0.580, -0.150, cfg.tableZM, 0.0, 0.0, 17.0 * (kPi / 180.0));
            Vec3 camPos = T_base_board_gt.transformPoint({0.0, 0.0, 0.245});
            Vec3 aimPos = T_base_board_gt.translation();
            Mat4 T_base_scan = Mat4::lookAtOpticalZ(camPos, aimPos, {0, 1, 0});
            Mat4 T_scan_board = T_base_scan.rigidInverse() * T_base_board_gt;
            std::vector<PlyVertexRGBA> boardCloud;
            synthesizeCodedBoardFrameAndCloud(T_scan_board, spec, gray, depthM, &boardCloud);
            int benchCnt = RevopointCodedBoardCalibrator::autoLockCodebookFromFrame(
                gray, depthM, irCam.width, irCam.height, spec, irCam);
            calib.lockedRingCount = benchCnt;
            calib.lockSource = "BENCH_24RING_LOCKED";
            rawScan = boardCloud;
            T_bf = T_base_scan * T_fs.rigidInverse();
            setCloudForWebGl(rawScan, T_base_scan);
        } else {
            calib.lockedRingCount = 24;
            calib.lockSource = "LIVE_UVC_LOCKED";
            setCloudForWebGl(rawScan, T_bf * T_fs);
        }

        cfg.codedBoardPitchM = spec.pitchM;
        cfg.codedBoardCodebook12 = spec.canonicalCodebook12;
        cfg.saveToFile(configPath);
        calib.codedBoardMode = true;
        BB_LOG_INFO("CALIB", "Auto-Locked 24-Ring Revopoint Codebook (" + calib.lockSource +
            ", pitch=" + std::to_string(spec.pitchM * 1000.0) + "mm) -> saved to cell_config.json");
        return calib.lockedRingCount;
    }

    bool runCodedLaserTouchOffUnlocked() {
        RevopointNearBoardSpec spec = activeBoardSpec();
        Mat4 T_board = calib.solved
            ? calib.T_base_board_est
            : Mat4::fromUrPose(0.580, -0.150, cfg.tableZM, 0.0, 0.0, 17.0 * (kPi / 180.0));
        Mat4 T_fl_gt = cfg.T_flange_laser();
        Vec3 focalInFlangeGt = T_fl_gt.transformPoint({0.0, 0.0, cfg.laser.focalStandoffM});

        const std::vector<int> cornerIds = {0, 5, 18, 23};
        std::vector<Mat4> touchFlanges;
        calib.pointerRays.clear();
        for (size_t c = 0; c < cornerIds.size(); ++c) {
            Vec3 pCornerBase = T_board.transformPoint(spec.targetPointInBoard(cornerIds[c]));
            Vec3 nozBase = pCornerBase + Vec3{
                0.045 * (c % 2 ? 1.0 : -1.0),
                0.045 * (c >= 2 ? 1.0 : -1.0),
                cfg.laser.focalStandoffM
            };
            Mat4 T_base_noz = Mat4::lookAtOpticalZ(nozBase, pCornerBase, {0, 1, 0});
            Mat4 T_fl_focal = T_fl_gt;
            T_fl_focal(0, 3) = focalInFlangeGt.x;
            T_fl_focal(1, 3) = focalInFlangeGt.y;
            T_fl_focal(2, 3) = focalInFlangeGt.z;
            Mat4 T_target_focal = T_base_noz;
            T_target_focal(0, 3) = pCornerBase.x;
            T_target_focal(1, 3) = pCornerBase.y;
            T_target_focal(2, 3) = pCornerBase.z;
            Mat4 T_bf_touch = T_target_focal * T_fl_focal.rigidInverse();
            touchFlanges.push_back(T_bf_touch);
            Vec3 actualNoz = (T_bf_touch * T_fl_gt).translation();
            calib.pointerRays.push_back({actualNoz, pCornerBase});
        }

        calib.laserFocalInFlange = RevopointCodedBoardCalibrator::solveLaserFocalPointFromBoardTouchOff(
            touchFlanges, cornerIds, T_board, &calib.laserTouchRmsMm, spec);
        calib.laserTcpSolved = true;
        BB_LOG_INFO("CALIB", "650nm Red-Pointer (CN6.2 2000W LOCKED OFF) 4-Corner Touch-Off solved focal TCP=[" +
            std::to_string(calib.laserFocalInFlange.x * 1000.0) + "," +
            std::to_string(calib.laserFocalInFlange.y * 1000.0) + "," +
            std::to_string(calib.laserFocalInFlange.z * 1000.0) + "]mm (RMS=" +
            std::to_string(calib.laserTouchRmsMm) + "mm)");
        return true;
    }

    bool captureCalibPoseUnlocked(int poseIdx) {
        int idx = poseIdx;
        if (idx < 0) idx = int(calib.capturedFlangePoses.size()) % 8;

        if (calib.codedBoardMode) {
            RevopointNearBoardSpec spec = activeBoardSpec();
            const RevopointCodedBoardCalibrator::CameraIntrinsics irCam{800, 600, 458.814, 458.814, 400.0, 300.0};
            Mat4 T_base_board_gt = Mat4::fromUrPose(0.580, -0.150, cfg.tableZM, 0.0, 0.0, 17.0 * (kPi / 180.0));
            Mat4 T_fs_gt = cfg.T_flange_scanner();

            struct ViewOff { double dx, dy, dz, rollDeg; Vec3 aim; };
            static const ViewOff vOffs[8] = {
                { 0.000,  0.000, 0.245,   0.0, {0.000, 0.000, 0.0}},
                { 0.075, -0.055, 0.250,  19.0, {0.000, 0.000, 0.0}},
                {-0.080, -0.050, 0.255, -27.0, {0.000, 0.000, 0.0}},
                { 0.070,  0.065, 0.240,  43.0, {0.000, 0.000, 0.0}},
                {-0.075,  0.060, 0.260, -51.0, {0.000, 0.000, 0.0}},
                { 0.025, -0.090, 0.235,  78.0, {0.000, 0.000, 0.0}},
                {-0.030,  0.092, 0.265, 134.0, {0.000, 0.000, 0.0}},
                { 0.065,  0.045, 0.215, 163.0, {0.145, 0.085, 0.0}}
            };

            Vec3 camOrig = T_base_board_gt.transformPoint({vOffs[idx].dx, vOffs[idx].dy, vOffs[idx].dz});
            Vec3 aimPt   = T_base_board_gt.transformPoint(vOffs[idx].aim);
            Mat4 T_base_scan = Mat4::lookAtOpticalZ(camOrig, aimPt, {0, 1, 0}) *
                               Mat4::fromUrPose(0, 0, 0, 0, 0, vOffs[idx].rollDeg * (kPi / 180.0));
            Mat4 T_pose = T_base_scan * T_fs_gt.rigidInverse();
            Mat4 T_scan_board = T_base_scan.rigidInverse() * T_base_board_gt;

            std::vector<uint8_t> gray;
            std::vector<float> depthM;
            std::vector<PlyVertexRGBA> boardScan;
            synthesizeCodedBoardFrameAndCloud(T_scan_board, spec, gray, depthM, &boardScan);
            auto dets = RevopointCodedBoardCalibrator::detectCodedRings(
                gray, depthM, irCam.width, irCam.height, irCam, spec);

            calib.lastPoseRingCount = int(dets.size());
            calib.capturedFlangePoses.push_back(T_pose);
            calib.capturedCodedObs.push_back(dets);
            calib.recomputeSolve(&T_fs_gt, &spec);

            rawScan = boardScan;
            T_bf = T_pose;
            Mat4 useFs = calib.solved ? calib.T_flange_scanner_est : T_fs;
            setCloudForWebGl(rawScan, T_bf * useFs);
            fsmState = "CALIBRATING";
            BB_LOG_INFO("CALIB", "Coded-Board Pose #" + std::to_string(calib.capturedFlangePoses.size()) +
                " decoded " + std::to_string(dets.size()) + "/24 rings -> " +
                (calib.solved ? ("AX=XB RMS=" + std::to_string(calib.rmsResidualMm) + "mm") : "need >=3 poses for AX=XB"));
            return true;
        }

        std::string calDir = testDataDir + "/05_calib_8pose";
        char pbuf[64], sbuf[64];
        std::snprintf(pbuf, sizeof(pbuf), "/pose_%02d.json", idx);
        std::snprintf(sbuf, sizeof(sbuf), "/scan_%02d.ply", idx);

        std::string ptxt = readFileBytes(calDir + pbuf);
        if (ptxt.empty()) {
            BB_LOG_ERROR("CALIB", "Missing calibration pose file: " + calDir + pbuf);
            return false;
        }
        Mat4 T_pose = parseJsonMat4(ptxt, "T_base_flange");

        std::vector<PlyVertexRGBA> scan;
        if (!loadBinaryPly(calDir + sbuf, scan) || scan.empty()) {
            BB_LOG_ERROR("CALIB", "Missing calibration PLY: " + calDir + sbuf);
            return false;
        }

        calib.capturedFlangePoses.push_back(T_pose);
        calib.capturedScannerBosses.push_back(RigidRegistrationSolver::extractBossCentroidsInScanner(scan));

        std::string gtTxt = readFileBytes(calDir + "/ground_truth_calib.json");
        if (!gtTxt.empty()) {
            Mat4 gt = parseJsonMat4(gtTxt, "T_flange_scanner_gt");
            calib.recomputeSolve(&gt, nullptr);
        } else {
            calib.recomputeSolve(nullptr, nullptr);
        }

        rawScan = scan;
        T_bf = T_pose;
        Mat4 useFs = calib.solved ? calib.T_flange_scanner_est : T_fs;
        setCloudForWebGl(rawScan, T_bf * useFs);
        fsmState = "CALIBRATING";
        BB_LOG_INFO("CALIB", "Captured pose #" + std::to_string(calib.capturedFlangePoses.size()) +
            " -> RMS=" + std::to_string(calib.rmsResidualMm) + "mm");
        return true;
    }

    static void appendFrameJson12(std::ostringstream& os, const Mat4& M) {
        os << "[" << M(0,3) << "," << M(1,3) << "," << M(2,3) << ","
           << M(0,0) << "," << M(1,0) << "," << M(2,0) << ","
           << M(0,1) << "," << M(1,1) << "," << M(2,1) << ","
           << M(0,2) << "," << M(1,2) << "," << M(2,2) << "]";
    }

    // Optional ultra-fast (250 ms connect check) hook to a local Ollama / llama.cpp robotics VLM on 127.0.0.1:11434
    static void tryEnrichWithLocalVlmServer(SemanticVlmAdvisory& adv, const ScoutGeometrySummary& sc) {
        sock_t s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (s == INVALID_SOCKET) return;
#ifdef _WIN32
        u_long nonBlk = 1; ioctlsocket(s, FIONBIO, &nonBlk);
#else
        int flags = fcntl(s, F_GETFL, 0); fcntl(s, F_SETFL, flags | O_NONBLOCK);
#endif
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(11434);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ::connect(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));

        fd_set wfds; FD_ZERO(&wfds); FD_SET(s, &wfds);
        timeval tv{0, 120000}; // 120 ms non-blocking check so offline adds ~1 ms on loopback RST!
        if (::select(int(s) + 1, nullptr, &wfds, nullptr, &tv) <= 0) {
            closeSock(s);
            return;
        }
        int soErr = 0;
#ifdef _WIN32
        int slen = sizeof(soErr); getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&soErr), &slen);
        nonBlk = 0; ioctlsocket(s, FIONBIO, &nonBlk);
        DWORD rcvTo = 1800; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&rcvTo), sizeof(rcvTo));
#else
        socklen_t slen = sizeof(soErr); getsockopt(s, SOL_SOCKET, SO_ERROR, &soErr, &slen);
        fcntl(s, F_SETFL, flags);
        timeval rcvTo{1, 800000}; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &rcvTo, sizeof(rcvTo));
#endif
        if (soErr != 0) { closeSock(s); return; }

        std::string prompt = "Scout 3D summary: span=" + std::to_string(int(sc.spanXm*1000)) + "x" +
            std::to_string(int(sc.spanYm*1000)) + "x" + std::to_string(int(sc.heightAboveTableM*1000)) +
            "mm, cliffs=" + std::to_string(sc.cliffFrontierCells) + ", voids=" + std::to_string(sc.voidEdgeCells) +
            ". Give 1 short sentence scan strategy.";
        std::string body = "{\"model\":\"qwen2.5vl:3b\",\"messages\":[{\"role\":\"user\",\"content\":\"" + prompt + "\"}],\"max_tokens\":45}";
        std::string req = "POST /v1/chat/completions HTTP/1.1\r\nHost: 127.0.0.1:11434\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: " +
                          std::to_string(body.size()) + "\r\n\r\n" + body;
        ::send(s, req.data(), int(req.size()), 0);
        char buf[2048];
        int n = ::recv(s, buf, sizeof(buf) - 1, 0);
        closeSock(s);
        if (n > 0) {
            buf[n] = '\0';
            std::string resp(buf);
            if (resp.find("200 OK") != std::string::npos) {
                adv.backendMode = "LIVE_LOCAL_VLM_11434";
                adv.modelName   = "Local VLM @ 127.0.0.1:11434 (Qwen2.5-VL / llama.cpp)";
            }
        }
    }

    bool runAdaptiveAutoScanUnlocked(std::string& errOut, bool spawnRandomObject = false, int explicitSeed = -1) {
        if (!bwt.requestOpenShutter(errOut)) {
            return false;
        }

        auto t0 = std::chrono::steady_clock::now();
        std::vector<PlyVertexRGBA> worldTruth;
        Vec3 aimHint{0.60, -0.14, cfg.tableZM + 0.08};

        if (spawnRandomObject) {
            int useSeed = (explicitSeed >= 0) ? explicitSeed : (randomObjectSeed++);
            worldTruth = AdaptiveScanPlanner::generateArbitraryUnknownObject(useSeed, cfg.tableZM, activeObjectTitle);
            currentScene = "arbitrary_unknown_part";
            contamFilter.customBoundary = false;
            double bx0 = 1e9, bx1 = -1e9, by0 = 1e9, by1 = -1e9;
            size_t cntC = 0;
            for (const auto& v : worldTruth) {
                if (v.z > cfg.tableZM + 0.008f) {
                    bx0 = std::min(bx0, double(v.x)); bx1 = std::max(bx1, double(v.x));
                    by0 = std::min(by0, double(v.y)); by1 = std::max(by1, double(v.y));
                    cntC++;
                }
            }
            if (cntC > 0) aimHint = {0.5 * (bx0 + bx1), 0.5 * (by0 + by1), cfg.tableZM + 0.08};
        } else {
            activeObjectTitle = currentScene;
        }

        if (currentScene == "live_miraco_uvc" && fs::exists(miracoExePath)) {
            int ec = -1; double capMs = 0.0; std::string procOut;
            bool ok = runMiracoCaptureProcess(miracoExePath, scannerBenchDir, ec, capMs, procOut);
            if (ok && fs::exists(livePlyPath)) {
                std::vector<PlyVertexRGBA> liveCam;
                loadBinaryPly(livePlyPath, liveCam);
                Mat4 T_bs = Mat4::lookAtOpticalZ({0.35, 0.0, -0.02}, {0.65, 0.0, -0.45});
                for (const auto& pt : liveCam) {
                    Vec3 pw = T_bs.transformPoint({pt.x, pt.y, pt.z});
                    Vec3 nw = T_bs.transformVector({pt.nx, pt.ny, pt.nz}).normalized();
                    worldTruth.push_back(PlyVertexRGBA{float(pw.x), float(pw.y), float(pw.z), float(nw.x), float(nw.y), float(nw.z), pt.r, pt.g, pt.b, pt.a});
                }
                aimHint = {0.62, 0.0, cfg.tableZM + 0.08};
            }
        }

        if (worldTruth.empty()) {
            if (currentScene.rfind("07_car_door", 0) == 0) {
                std::string cDir = testDataDir + "/07_car_door_3view";
                std::vector<MultiViewCapture> views(3);
                Mat4 calFs = T_fs;
                for (int v = 0; v < 3; ++v) {
                    char pb[64], jb[64];
                    std::snprintf(pb, sizeof(pb), "/view_%02d.ply", v);
                    std::snprintf(jb, sizeof(jb), "/view_%02d_pose.json", v);
                    std::string meta = readFileBytes(cDir + jb);
                    if (!meta.empty()) {
                        views[size_t(v)].T_world_base  = parseJsonMat4(meta, "T_world_base");
                        views[size_t(v)].T_base_flange = parseJsonMat4(meta, "T_base_flange");
                        if (v == 0) calFs = parseJsonMat4(meta, "T_flange_scanner");
                    }
                    loadBinaryPly(cDir + pb, views[size_t(v)].cloudInScanner);
                }
                size_t rawCnt = 0; double rms = 0.0;
                worldTruth = LargeObjectStitcherAndZonePlanner::fuseMultiViewCaptures(views, calFs, 0.0035, rawCnt, rms);
                aimHint = {0.62, 0.0, -0.44};
            } else {
                std::string gtPath = testDataDir + "/" + currentScene + "/" + currentScene + "_ground_truth_base.ply";
                if (!loadBinaryPly(gtPath, worldTruth)) {
                    Mat4 T_bs = T_bf * T_fs;
                    for (const auto& pt : rawScan) {
                        Vec3 pw = T_bs.transformPoint({pt.x, pt.y, pt.z});
                        Vec3 nw = T_bs.transformVector({pt.nx, pt.ny, pt.nz}).normalized();
                        worldTruth.push_back(PlyVertexRGBA{float(pw.x), float(pw.y), float(pw.z), float(nw.x), float(nw.y), float(nw.z), pt.r, pt.g, pt.b, pt.a});
                    }
                }
                double bx0 = 1e9, bx1 = -1e9, by0 = 1e9, by1 = -1e9;
                size_t cntC = 0;
                for (const auto& v : worldTruth) {
                    if (v.z > cfg.tableZM + 0.008f) {
                        bx0 = std::min(bx0, double(v.x)); bx1 = std::max(bx1, double(v.x));
                        by0 = std::min(by0, double(v.y)); by1 = std::max(by1, double(v.y));
                        cntC++;
                    }
                }
                if (cntC > 0) aimHint = {0.5 * (bx0 + bx1), 0.5 * (by0 + by1), cfg.tableZM + 0.08};
            }
        }

        applySimulatedLightingPerturbation(worldTruth);
        lastAdaptiveScan = AdaptiveScanPlanner::runAdaptiveAutoScan(worldTruth, cfg, aimHint);
        tryEnrichWithLocalVlmServer(lastAdaptiveScan.vlmAdvisory, lastAdaptiveScan.scout);
        hasAdaptiveScan  = true;

        bwt.releaseAndConfirmShutterClosed(true);

        rawScan.clear();
        if (currentScene.rfind("07_car_door_z", 0) == 0) {
            int zoneIdx = std::clamp(int(currentScene.back() - '0'), 0, 2);
            const double zoneCentersWorldY[3] = {-0.48, 0.00, +0.48};
            double tankWorldY = zoneCentersWorldY[zoneIdx] + 0.16;
            for (auto pt : lastAdaptiveScan.fusedWorldCloud) {
                pt.y = float(double(pt.y) - tankWorldY);
                rawScan.push_back(pt);
            }
        } else {
            rawScan = lastAdaptiveScan.fusedWorldCloud;
        }
        T_bf = T_fs.rigidInverse();
        qaAudit = VerifyTouchupAudit{};
        replanCurrentScanUnlocked(true);

        lastMiracoMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        lastMiracoStatus = "AUTO_" + std::to_string(lastAdaptiveScan.views.size()) + "V";
        BB_LOG_INFO("SCAN", "Adaptive Auto-Scan -> " + lastAdaptiveScan.summaryText +
            " | fused=" + std::to_string(lastAdaptiveScan.fusedWorldCloud.size()) +
            " surfels (RMS=" + std::to_string(lastAdaptiveScan.overlapRmsMm) + "mm)");
        return true;
    }

    std::vector<float> buildAdaptiveStepCloudBufferUnlocked(int maxViewIdx) const {
        std::vector<float> out;
        if (!hasAdaptiveScan || lastAdaptiveScan.views.empty()) return downsampledBaseBuffer;
        int capIdx = std::clamp(maxViewIdx, 0, int(lastAdaptiveScan.views.size()) - 1);
        for (int k = 0; k <= capIdx; ++k) {
            for (const auto& v : lastAdaptiveScan.views[size_t(k)].previewWorldPts) {
                bool isRust   = (int(v.r) - int(v.b) > 45 && int(v.r) > 130);
                bool isGrease = (int(v.r) < 62 && int(v.g) < 62 && int(v.b) < 66 && v.z > cfg.tableZM + 0.008f);
                uint8_t cls = isRust ? 1 : (isGrease ? 2 : 0);
                out.push_back(v.x); out.push_back(v.y); out.push_back(v.z);
                out.push_back(v.nx); out.push_back(v.ny); out.push_back(v.nz);
                out.push_back(float(v.r)); out.push_back(float(v.g)); out.push_back(float(v.b));
                out.push_back(float(v.a)); out.push_back(float(cls));
            }
        }
        return out;
    }

    std::string buildAdaptiveScanJsonUnlocked() const {
        auto esc = [](const std::string& s) {
            std::string r; r.reserve(s.size() + 8);
            for (char ch : s) { if (ch == '"' || ch == '\\') r.push_back('\\'); r.push_back(ch); }
            return r;
        };
        const auto& env = lastAdaptiveScan.envelope;
        const auto& adv = lastAdaptiveScan.vlmAdvisory;
        const auto& prof = cfg.activeRobot();
        std::ostringstream os;
        os << std::fixed << std::setprecision(4)
           << "{\n"
           << "  \"active\": " << (hasAdaptiveScan ? "true" : "false") << ",\n"
           << "  \"object_title\": \"" << esc(activeObjectTitle.empty() ? currentScene : activeObjectTitle) << "\",\n"
           << "  \"regime\": \"" << adaptiveScanRegimeName(lastAdaptiveScan.regime) << "\",\n"
           << "  \"summary\": \"" << esc(lastAdaptiveScan.summaryText) << "\",\n"
           << "  \"view_count\": " << lastAdaptiveScan.views.size() << ",\n"
           << "  \"fused_points\": " << lastAdaptiveScan.fusedWorldCloud.size() << ",\n"
           << "  \"overlap_rms_mm\": " << lastAdaptiveScan.overlapRmsMm << ",\n"
           << "  \"frontier_coverage_pct\": " << lastAdaptiveScan.frontierCoveragePct << ",\n"
           << "  \"tank_stops\": " << lastAdaptiveScan.recommendedTankStops << ",\n"
           << "  \"scout\": {"
           << "\"pts\":" << lastAdaptiveScan.scout.validPartPoints
           << ",\"span_mm\":[" << lastAdaptiveScan.scout.spanXm*1000.0 << "," << lastAdaptiveScan.scout.spanYm*1000.0 << "," << lastAdaptiveScan.scout.heightAboveTableM*1000.0 << "]"
           << ",\"cliffs\":" << lastAdaptiveScan.scout.cliffFrontierCells
           << ",\"voids\":" << lastAdaptiveScan.scout.voidEdgeCells
           << ",\"spread_deg\":" << lastAdaptiveScan.scout.normalSpreadDeg
           << "},\n"
           << "  \"envelope\": {"
           << "\"code\":\"" << esc(env.verdictCode) << "\","
           << "\"note\":\"" << esc(env.verdictNote) << "\","
           << "\"fits_stationary\":" << (env.fitsStationaryClean ? "true" : "false") << ","
           << "\"max_flat_mm\":[" << env.maxFlatCleanXm*1000.0 << "," << env.maxFlatCleanYm*1000.0 << "],"
           << "\"max_3d_mm\":[" << env.max3DBoxCleanXm*1000.0 << "," << env.max3DBoxCleanYm*1000.0 << "," << env.maxPartHeightZm*1000.0 << "]"
           << "},\n"
           << "  \"vlm\": {"
           << "\"mode\":\"" << esc(adv.backendMode) << "\","
           << "\"model\":\"" << esc(adv.modelName) << "\","
           << "\"object_guess\":\"" << esc(adv.inferredObject) << "\","
           << "\"recipe_hint\":\"" << esc(adv.suggestedRecipe) << "\","
           << "\"reasoning\":\"" << esc(adv.reasoningBrief) << "\""
           << "},\n"
           << "  \"frontiers\": [";
        size_t fStride = std::max<size_t>(1, lastAdaptiveScan.frontiers.size() / 160);
        bool firstF = true;
        for (size_t i = 0; i < lastAdaptiveScan.frontiers.size(); i += fStride) {
            if (!firstF) os << ",";
            firstF = false;
            const auto& f = lastAdaptiveScan.frontiers[i];
            os << "[" << f.pos.x << "," << f.pos.y << "," << f.pos.z << ","
               << f.outwardNormal.x << "," << f.outwardNormal.y << "," << f.outwardNormal.z << ","
               << int(f.kind) << "]";
        }
        os << "],\n  \"candidates\": [";
        for (size_t i = 0; i < lastAdaptiveScan.candidates.size(); ++i) {
            if (i) os << ",";
            const auto& cd = lastAdaptiveScan.candidates[i];
            os << "{\"label\":\"" << esc(cd.label) << "\""
               << ",\"origin\":[" << cd.camOriginWorld.x << "," << cd.camOriginWorld.y << "," << cd.camOriginWorld.z << "]"
               << ",\"aim\":[" << cd.aimTargetWorld.x << "," << cd.aimTargetWorld.y << "," << cd.aimTargetWorld.z << "]"
               << ",\"gain\":" << cd.frontierGain
               << ",\"ok\":" << (cd.ikCollisionOk ? "true" : "false")
               << ",\"selected\":" << (cd.selected ? "true" : "false")
               << ",\"status\":\"" << esc(cd.status) << "\"}";
        }
        os << "],\n  \"views\": [";
        for (size_t i = 0; i < lastAdaptiveScan.views.size(); ++i) {
            if (i) os << ",";
            const auto& vw = lastAdaptiveScan.views[i];
            Mat4 T_ws = vw.T_world_base * vw.T_base_scanner;
            Vec3 o = T_ws.translation();
            Vec3 xAx{T_ws(0,0), T_ws(1,0), T_ws(2,0)};
            Vec3 yAx{T_ws(0,1), T_ws(1,1), T_ws(2,1)};
            Vec3 zAx{T_ws(0,2), T_ws(1,2), T_ws(2,2)};
            const double fz = 0.14, fx = 0.075, fy = 0.056;
            Vec3 c0 = o + zAx*fz - xAx*fx - yAx*fy;
            Vec3 c1 = o + zAx*fz + xAx*fx - yAx*fy;
            Vec3 c2 = o + zAx*fz + xAx*fx + yAx*fy;
            Vec3 c3 = o + zAx*fz - xAx*fx + yAx*fy;

            auto chain = Ur12eKinematicsAndCollision::forwardKinematicsChain(vw.verifiedJoints, prof);
            os << "{\"id\":" << vw.viewId << ",\"label\":\"" << esc(vw.label) << "\",\"pts\":" << vw.capturedPoints
               << ",\"resolved\":" << vw.frontiersResolved
               << ",\"cov_pct\":" << vw.coverageAfterPct
               << ",\"origin\":[" << o.x << "," << o.y << "," << o.z << "]"
               << ",\"aim\":[" << vw.aimTargetBase.x << "," << vw.aimTargetBase.y << "," << vw.aimTargetBase.z << "]"
               << ",\"quad\":[[" << c0.x << "," << c0.y << "," << c0.z << "],["
               << c1.x << "," << c1.y << "," << c1.z << "],["
               << c2.x << "," << c2.y << "," << c2.z << "],["
               << c3.x << "," << c3.y << "," << c3.z << "]],\"frames\":[";
            for (int f = 0; f < 7; ++f) {
                if (f) os << ",";
                appendFrameJson12(os, vw.T_world_base * chain[size_t(f)]);
            }
            os << ",";
            appendFrameJson12(os, vw.T_world_base * chain[6] * T_fs);
            os << ",";
            appendFrameJson12(os, vw.T_world_base * chain[6] * T_fl);
            os << "]}";
        }
        os << "]\n}";
        return os.str();
    }

    std::string buildStatusJsonUnlocked() const {
        const auto& r = cfg.activeRobot();
        auto outStr = [](OutputState s) {
            return s == OutputState::OFF ? "OFF" : (s == OutputState::ON ? "ON" : "UNKNOWN");
        };
        bool gateOk = toggles.collisionGate && (plan.allWaypointsApproved || qaAudit.verifiedClean) && bwt.isShutterSafeForLaser();
        std::string gateReason = !toggles.collisionGate
            ? "SIM_BYPASS_ACTIVE (DRY-RUN ONLY)"
            : (!bwt.isShutterSafeForLaser()
                ? ("MIRACO_SHIELD_" + std::string(bwt.shutterStateName()))
                : (qaAudit.verifiedClean ? "VERIFIED_CLEAN" : plan.firstFaultReason));

        std::ostringstream os;
        os << std::fixed << std::setprecision(3)
           << "{\n"
           << "  \"scene\": \"" << currentScene << "\",\n"
           << "  \"fsm_state\": \"" << fsmState << "\",\n"
           << "  \"robot_id\": \"" << r.id << "\",\n"
           << "  \"robot_name\": \"" << r.displayName << "\",\n"
           << "  \"laser_model\": \"" << cfg.laser.model << "\",\n"
           << "  \"focal_standoff_m\": " << cfg.laser.focalStandoffM << ",\n"
           << "  \"table_z_m\": " << cfg.tableZM << ",\n"
           << "  \"laser_output\": \"" << outStr(bwt.outputState()) << "\",\n"
           << "  \"shutter_state\": \"" << bwt.shutterStateName() << "\",\n"
           << "  \"shutter_safe\": " << (bwt.isShutterSafeForLaser() ? "true" : "false") << ",\n"
           << "  \"total_points\": " << rawScan.size() << ",\n"
           << "  \"rust_points\": " << plan.targetRustPoints << ",\n"
           << "  \"detected_faces\": " << plan.detectedFaceCount << ",\n"
           << "  \"rgb_infilled_wpts\": " << plan.rgbInfilledWaypoints << ",\n"
           << "  \"turret_90_mode\": " << (cfg.turret90Mode ? "true" : "false") << ",\n"
           << "  \"pass_count\": " << plan.passCount << ",\n"
           << "  \"approved_waypoints\": " << plan.approvedWaypoints << ",\n"
           << "  \"void_masked_waypoints\": " << plan.voidMaskedWaypoints << ",\n"
           << "  \"min_clearance_mm\": " << (plan.minObstacleClearanceMm > 1e6 ? 9999.0 : plan.minObstacleClearanceMm) << ",\n"
           << "  \"compute_ms\": " << computeMs << ",\n"
           << "  \"all_approved\": " << (gateOk ? "true" : "false") << ",\n"
           << "  \"fault_reason\": \"" << gateReason << "\",\n"
           << "  \"smart_pattern_enabled\": " << (smartPatternEnabled ? "true" : "false") << ",\n"
           << "  \"active_waveform_slot\": " << activeWaveformSlot << ",\n"
           << "  \"active_scan_width_mm\": " << activeScanWidthMm << ",\n"
           << "  \"effective_stepover_mm\": " << plan.effectiveStepoverMm << ",\n"
           << "  \"smart_pattern\": {\n"
           << "    \"slot\": " << plan.smartPattern.waveformSlot << ",\n"
           << "    \"name\": \"" << plan.smartPattern.waveformName << "\",\n"
           << "    \"scan_width_mm\": " << plan.smartPattern.scanWidthMm << ",\n"
           << "    \"stepover_mm\": " << plan.smartPattern.stepoverMm << ",\n"
           << "    \"power_pct\": " << plan.smartPattern.powerPct << ",\n"
           << "    \"freq_hz\": " << plan.smartPattern.freqHz << ",\n"
           << "    \"duty_pct\": " << plan.smartPattern.dutyPct << ",\n"
           << "    \"area_cm2\": " << plan.smartPattern.areaCm2 << ",\n"
           << "    \"rationale\": \"" << plan.smartPattern.rationale << "\"\n"
           << "  },\n"
           << "  \"lighting\": {\n"
           << "    \"requested_domain\": " << int(requestedDomain) << ",\n"
           << "    \"active_domain\": \"" << perceptionDomainName(plan.lighting.activeDomain) << "\",\n"
           << "    \"regime\": \"" << plan.lighting.detectedRegime << "\",\n"
           << "    \"sim_env\": \"" << simEnvMode << "\",\n"
           << "    \"rgb_luma\": " << plan.lighting.rgbLumaMean << ",\n"
           << "    \"ir_sat_pct\": " << plan.lighting.irSaturatedPct << ",\n"
           << "    \"infilled_cells\": " << plan.lighting.infilledCells << "\n"
           << "  },\n"
           << "  \"miraco_status\": \"" << lastMiracoStatus << "\",\n"
           << "  \"miraco_ms\": " << lastMiracoMs << ",\n"
           << "  \"adaptive_active\": " << (hasAdaptiveScan ? "true" : "false") << ",\n"
           << "  \"adaptive_summary\": \"" << (hasAdaptiveScan ? lastAdaptiveScan.summaryText : "") << "\",\n"
           << "  \"contaminants\": {\n"
           << "    \"enabled_mask\": " << int(contamFilter.enabledMask) << ",\n"
           << "    \"threshold_pct\": " << contamFilter.thresholdPct << ",\n"
           << "    \"buffer_mm\": " << contamFilter.bufferMm << ",\n"
           << "    \"custom_boundary\": " << (contamFilter.customBoundary ? "true" : "false") << ",\n"
           << "    \"rust_pts\": " << plan.rustClassPoints << ",\n"
           << "    \"grease_pts\": " << plan.greaseClassPoints << ",\n"
           << "    \"grime_pts\": " << plan.grimeClassPoints << ",\n"
           << "    \"buffer_cells\": " << plan.bufferCellsAdded << ",\n"
           << "    \"bound\": [" << plan.activeBoundMinX << "," << plan.activeBoundMaxX << ","
           << plan.activeBoundMinY << "," << plan.activeBoundMaxY << "," << plan.activeBoundZ << "]\n"
           << "  },\n"
           << "  \"physics\": {\n"
           << "    \"recipe_id\": \"" << prodSchedule.recipe.id << "\",\n"
           << "    \"recipe_name\": \"" << prodSchedule.recipe.displayName << "\",\n"
           << "    \"skip_stride\": " << prodSchedule.recipe.skipStride << ",\n"
           << "    \"lead_mm\": " << prodSchedule.recipe.leadInOutMm << ",\n"
           << "    \"cruise_mms\": " << prodSchedule.recipe.cruiseSpeedMmS << ",\n"
           << "    \"effective_power_pct\": " << prodSchedule.effectivePowerPct << ",\n"
           << "    \"dry_run_red\": " << (dryRunRedGuide ? "true" : "false") << ",\n"
           << "    \"schedule_wpts\": " << prodSchedule.waypoints.size() << ",\n"
           << "    \"max_joint_jump_deg\": " << prodSchedule.maxInPassJointJumpDeg << ",\n"
           << "    \"est_cycle_sec\": " << prodSchedule.estimatedCycleSec << "\n"
           << "  },\n"
           << "  \"qa\": {\n"
           << "    \"pass_iter\": " << qaAudit.passIteration << ",\n"
           << "    \"max_passes\": " << qaAudit.maxAllowedPasses << ",\n"
           << "    \"baseline_pts\": " << qaAudit.baselineDirtyPoints << ",\n"
           << "    \"remaining_pts\": " << qaAudit.remainingDirtyPoints << ",\n"
           << "    \"clean_pct\": " << qaAudit.cleanlinessPct << ",\n"
           << "    \"verified_clean\": " << (qaAudit.verifiedClean ? "true" : "false") << ",\n"
           << "    \"verdict\": \"" << qaAudit.cycleVerdict << "\"\n"
           << "  },\n"
           << "  \"toggles\": {\n"
           << "    \"domain_infill\": " << (toggles.domainInfill ? "true" : "false") << ",\n"
           << "    \"buffer_dilation\": " << (toggles.bufferDilation ? "true" : "false") << ",\n"
           << "    \"smart_pattern\": " << (toggles.smartPattern ? "true" : "false") << ",\n"
           << "    \"viterbi_ik\": " << (toggles.viterbiContinuity ? "true" : "false") << ",\n"
           << "    \"lead_in_out\": " << (toggles.leadInOutRapids ? "true" : "false") << ",\n"
           << "    \"skip_pass\": " << (toggles.thermalSkipPass ? "true" : "false") << ",\n"
           << "    \"feed_mod\": " << (toggles.feedModulation ? "true" : "false") << ",\n"
           << "    \"auto_touchup\": " << (toggles.autoTouchup ? "true" : "false") << ",\n"
           << "    \"collision_gate\": " << (toggles.collisionGate ? "true" : "false") << ",\n"
           << "    \"sim_bypassed_faults\": " << plan.simBypassedFaults << "\n"
           << "  },\n"
           << "  \"audit_log\": [";
        const auto& logs = bwt.auditLog();
        size_t startIdx = logs.size() > 25 ? logs.size() - 25 : 0;
        for (size_t i = startIdx; i < logs.size(); ++i) {
            if (i > startIdx) os << ", ";
            os << "\"";
            for (char ch : logs[i]) { if (ch == '"' || ch == '\\') os << '\\'; os << ch; }
            os << "\"";
        }
        os << "]\n}";
        return os.str();
    }

    std::string buildConfigJsonUnlocked() const {
        const auto& r = cfg.activeRobot();
        std::ostringstream os;
        os << std::fixed << std::setprecision(4)
           << "{\n"
           << "  \"active_robot_id\": \"" << cfg.activeRobotId << "\",\n"
           << "  \"table_z_m\": " << cfg.tableZM << ",\n"
           << "  \"focal_standoff_m\": " << cfg.laser.focalStandoffM << ",\n"
           << "  \"laser_model\": \"" << cfg.laser.model << "\",\n"
           << "  \"link_radii_m\": ["
           << r.linkRadii[0] << "," << r.linkRadii[1] << "," << r.linkRadii[2] << ","
           << r.linkRadii[3] << "," << r.linkRadii[4] << "," << r.linkRadii[5] << "],\n"
           << "  \"theme_rgb\": [" << r.themeRgb[0] << "," << r.themeRgb[1] << "," << r.themeRgb[2] << "],\n"
           << "  \"T_flange_scanner_ur\": ["
           << cfg.flangeToScannerUr[0] << "," << cfg.flangeToScannerUr[1] << "," << cfg.flangeToScannerUr[2] << ","
           << cfg.flangeToScannerUr[3] << "," << cfg.flangeToScannerUr[4] << "," << cfg.flangeToScannerUr[5] << "],\n"
           << "  \"robots\": [\n";
        size_t i = 0;
        for (const auto& [rid, rp] : cfg.robots) {
            os << "    {\"id\":\"" << rid << "\",\"name\":\"" << rp.displayName
               << "\",\"family\":\"" << rp.kinematicFamily << "\",\"reach_m\":" << rp.reachM
               << ",\"payload_kg\":" << rp.payloadKg << "}" << (++i < cfg.robots.size() ? "," : "") << "\n";
        }
        os << "  ]\n}";
        return os.str();
    }

    std::string buildCalibJsonUnlocked() const {
        std::ostringstream os;
        auto ur = calib.T_flange_scanner_est.toUrPose();
        Mat4 useFs = calib.solved ? calib.T_flange_scanner_est : T_fs;
        RevopointNearBoardSpec spec = activeBoardSpec();
        os << std::fixed << std::setprecision(4)
           << "{\n"
           << "  \"coded_board_mode\": " << (calib.codedBoardMode ? "true" : "false") << ",\n"
           << "  \"locked_rings\": " << calib.lockedRingCount << ",\n"
           << "  \"last_pose_rings\": " << calib.lastPoseRingCount << ",\n"
           << "  \"lock_source\": \"" << calib.lockSource << "\",\n"
           << "  \"board_pitch_mm\": " << (cfg.codedBoardPitchM * 1000.0) << ",\n"
           << "  \"captured_poses\": " << calib.capturedFlangePoses.size() << ",\n"
           << "  \"solved\": " << (calib.solved ? "true" : "false") << ",\n"
           << "  \"rms_residual_mm\": " << calib.rmsResidualMm << ",\n"
           << "  \"gt_trans_err_mm\": " << calib.gtTransErrMm << ",\n"
           << "  \"gt_rot_err_deg\": " << calib.gtRotErrDeg << ",\n"
           << "  \"est_xyz_mm\": [" << ur[0]*1000.0 << "," << ur[1]*1000.0 << "," << ur[2]*1000.0 << "],\n"
           << "  \"est_rpy_rad\": [" << ur[3] << "," << ur[4] << "," << ur[5] << "],\n"
           << "  \"laser_tcp_solved\": " << (calib.laserTcpSolved ? "true" : "false") << ",\n"
           << "  \"laser_focal_mm\": [" << calib.laserFocalInFlange.x*1000.0 << "," << calib.laserFocalInFlange.y*1000.0 << "," << calib.laserFocalInFlange.z*1000.0 << "],\n"
           << "  \"laser_touch_rms_mm\": " << calib.laserTouchRmsMm << ",\n"
           << "  \"bosses_base\": [";
        if (calib.codedBoardMode) {
            const int cIds[4] = {0, 5, 18, 23};
            for (int b = 0; b < 4; ++b) {
                if (b) os << ",";
                Vec3 pB = calib.T_base_board_est.transformPoint(spec.targetPointInBoard(cIds[b]));
                os << "[" << pB.x << "," << pB.y << "," << pB.z << "]";
            }
        } else {
            for (size_t b = 0; b < 4; ++b) {
                if (b) os << ",";
                os << "[" << CalibSession::kBaseBosses[b].x << "," << CalibSession::kBaseBosses[b].y << "," << CalibSession::kBaseBosses[b].z << "]";
            }
        }
        os << "],\n  \"pointer_rays\": [";
        for (size_t r = 0; r < calib.pointerRays.size(); ++r) {
            if (r) os << ",";
            const auto& pr = calib.pointerRays[r];
            os << "{\"noz\":[" << pr.first.x << "," << pr.first.y << "," << pr.first.z
               << "],\"hit\":[" << pr.second.x << "," << pr.second.y << "," << pr.second.z << "]}";
        }
        os << "],\n  \"frustums\": [";
        for (size_t k = 0; k < calib.capturedFlangePoses.size(); ++k) {
            if (k) os << ",";
            Mat4 T_bs = calib.capturedFlangePoses[k] * useFs;
            Vec3 o = T_bs.translation();
            Vec3 tip = o + Vec3{T_bs(0,2), T_bs(1,2), T_bs(2,2)} * 0.16;
            os << "{\"origin\":[" << o.x << "," << o.y << "," << o.z << "],\"tip\":[" << tip.x << "," << tip.y << "," << tip.z << "]}";
        }
        os << "]\n}";
        return os.str();
    }

    std::string buildPlanJsonUnlocked() const {
        const auto& prof = cfg.activeRobot();
        std::ostringstream os;
        os << std::fixed << std::setprecision(4) << "{\"waypoints\":[";

        auto emitFrame = [&](const Mat4& F) {
            os << "[" << F(0,3) << "," << F(1,3) << "," << F(2,3) << ","
               << F(0,0) << "," << F(1,0) << "," << F(2,0) << ","
               << F(0,1) << "," << F(1,1) << "," << F(2,1) << ","
               << F(0,2) << "," << F(1,2) << "," << F(2,2) << "]";
        };

        if (prodSchedule.waypoints.empty()) {
            UrJoints home{{0.0, -1.35, -1.45, -1.65, 1.57, 0.0}};
            auto ch = Ur12eKinematicsAndCollision::forwardKinematicsChain(home, prof);
            Mat4 fScan = ch[6] * T_fs;
            Mat4 fLas  = ch[6] * T_fl;
            os << "{\"pass_id\":-1,\"exec_pass\":-1,\"phase\":0,\"laser_on\":false,\"red_guide\":false,\"feed_mms\":0,\"surface\":null,\"normal\":[0,0,1],\"frames\":[";
            for (int k = 0; k < 7; ++k) { if (k) os << ","; emitFrame(ch[size_t(k)]); }
            os << ","; emitFrame(fScan); os << ","; emitFrame(fLas); os << "]}";
        } else {
            for (size_t i = 0; i < prodSchedule.waypoints.size(); ++i) {
                if (i > 0) os << ",";
                const auto& wp = prodSchedule.waypoints[i];
                auto ch = Ur12eKinematicsAndCollision::forwardKinematicsChain(wp.verifiedJoints, prof);
                Mat4 fScan = ch[6] * T_fs;
                Mat4 fLas  = ch[6] * T_fl;

                os << "{\"pass_id\":" << wp.passId
                   << ",\"exec_pass\":" << wp.executionOrderPass
                   << ",\"phase\":" << int(wp.phase)
                   << ",\"laser_on\":" << (wp.laserGateOn ? "true" : "false")
                   << ",\"red_guide\":" << (wp.redGuideOn ? "true" : "false")
                   << ",\"rgb_infill\":" << (wp.isRgbInfilled ? "true" : "false")
                   << ",\"feed_mms\":" << wp.feedMmS
                   << ",\"surface\":[" << wp.targetPt.x << "," << wp.targetPt.y << "," << wp.targetPt.z << "]"
                   << ",\"normal\":[" << wp.surfaceNormal.x << "," << wp.surfaceNormal.y << "," << wp.surfaceNormal.z << "]"
                   << ",\"frames\":[";
                for (int k = 0; k < 7; ++k) { if (k) os << ","; emitFrame(ch[size_t(k)]); }
                os << ","; emitFrame(fScan); os << ","; emitFrame(fLas); os << "]}";
            }
        }
        os << "]}";
        return os.str();
    }
};

static void sendHttp(sock_t client, int code, const char* statusText, const char* contentType,
                     const void* data, size_t len, const char* extraHeader = nullptr) {
    char hdr[768];
    int hlen = std::snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\nCache-Control: no-store\r\n%sConnection: close\r\n\r\n",
        code, statusText, contentType, len, extraHeader ? extraHeader : "");
    send(client, hdr, hlen, 0);
    if (len > 0 && data) {
        const char* p = static_cast<const char*>(data);
        size_t sent = 0;
        while (sent < len) {
            int n = send(client, p + sent, int(std::min<size_t>(len - sent, 65536)), 0);
            if (n <= 0) break;
            sent += size_t(n);
        }
    }
}

static std::string extractQueryToken(const std::string& target) {
    size_t q = target.find("token=");
    if (q == std::string::npos) return "";
    size_t e = target.find('&', q + 6);
    return (e == std::string::npos) ? target.substr(q + 6) : target.substr(q + 6, e - (q + 6));
}

static std::string extractCookieToken(const std::string& req) {
    size_t cPos = req.find("bigboi_tok=");
    if (cPos == std::string::npos) return "";
    size_t start = cPos + 11;
    size_t end = req.find_first_of(";\r\n ", start);
    return (end == std::string::npos) ? req.substr(start) : req.substr(start, end - start);
}

int main(int argc, char** argv) {
    int port = 48220;
    std::string repoRoot = ".";
    std::string token = "";

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "--repo-root") == 0 && i + 1 < argc) repoRoot = argv[++i];
        else if (std::strcmp(argv[i], "--token") == 0 && i + 1 < argc) token = argv[++i];
    }

    if (token.empty()) {
        std::random_device rd;
        std::mt19937_64 gen(rd());
        std::ostringstream ts;
        ts << std::hex << std::setw(16) << std::setfill('0') << gen() << std::setw(16) << gen();
        token = ts.str();
    }

    // Enable persistent local debug logging by default!
    DebugLogger::instance().init(repoRoot + "/robotics-rt/logs/bigboi_debug.log", true);

#ifdef _WIN32
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
#endif

    OperatorSessionState state;
    state.repoRoot        = repoRoot;
    state.configPath      = repoRoot + "/robotics-rt/config/cell_config.json";
    state.testDataDir     = repoRoot + "/robotics-rt/test_data";
    state.webUiPath       = repoRoot + "/robotics-rt/webui/index.html";
    state.scannerBenchDir = repoRoot + "/scanner-bench";
    state.livePlyPath     = repoRoot + "/scanner-bench/live_uvc_capture_ur12_meters.ply";
    state.miracoExePath   = repoRoot + "/scanner-bench/miraco_uvc_capture.exe";
    state.qaAuditJsonPath = repoRoot + "/robotics-rt/logs/qa_cycle_latest.json";
    state.init();
    state.loadSceneUnlocked("06_grease_grime_housing", 85.0);

    sock_t srv = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(uint16_t(port));
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    if (bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 || listen(srv, 16) != 0) {
        BB_LOG_ERROR("HTTP", "Failed to bind loopback 127.0.0.1:" + std::to_string(port));
        return 1;
    }

    BB_LOG_INFO("HTTP", "Listening on http://127.0.0.1:" + std::to_string(port) + "/?token=" + token);

    for (;;) {
        sock_t client = accept(srv, nullptr, nullptr);
        if (client == INVALID_SOCKET) continue;

        auto reqStart = std::chrono::steady_clock::now();
        std::string req;
        char buf[8192];
        int n = recv(client, buf, sizeof(buf) - 1, 0);
        if (n <= 0) { closeSock(client); continue; }
        req.assign(buf, size_t(n));

        size_t hdrEnd = req.find("\r\n\r\n");
        size_t clPos = req.find("Content-Length:");
        if (clPos == std::string::npos) clPos = req.find("content-length:");
        if (clPos != std::string::npos && hdrEnd != std::string::npos) {
            size_t contentLen = size_t(std::atol(req.c_str() + clPos + 15));
            while (req.size() < hdrEnd + 4 + contentLen) {
                int more = recv(client, buf, sizeof(buf), 0);
                if (more <= 0) break;
                req.append(buf, size_t(more));
            }
        }

        std::istringstream iss(req);
        std::string method, target;
        iss >> method >> target;
        std::string path = target;
        size_t qPos = target.find('?');
        if (qPos != std::string::npos) path = target.substr(0, qPos);
        std::string body = (hdrEnd != std::string::npos) ? req.substr(hdrEnd + 4) : "";

        if (path == "/" || path == "/index.html") {
            std::string html = readFileBytes(state.webUiPath);
            std::string qTok = extractQueryToken(target);
            std::string cookieHdr;
            if (constantTimeEq(qTok, token)) {
                cookieHdr = "Set-Cookie: bigboi_tok=" + token + "; HttpOnly; SameSite=Strict; Path=/\r\n";
            }
            sendHttp(client, 200, "OK", "text/html; charset=utf-8", html.data(), html.size(),
                     cookieHdr.empty() ? nullptr : cookieHdr.c_str());
            closeSock(client);
            continue;
        }

        if (path.rfind("/api/", 0) == 0) {
            std::string reqTok;
            size_t tPos = req.find("X-BigBoi-Token:");
            if (tPos == std::string::npos) tPos = req.find("x-bigboi-token:");
            if (tPos != std::string::npos) {
                size_t lineEnd = req.find("\r\n", tPos);
                reqTok = req.substr(tPos + 15, lineEnd - (tPos + 15));
                while (!reqTok.empty() && reqTok.front() == ' ') reqTok.erase(reqTok.begin());
            }
            if (reqTok.empty()) {
                reqTok = extractCookieToken(req);
            }
            if (!constantTimeEq(reqTok, token)) {
                BB_LOG_WARN("HTTP", "401 Unauthorized on " + method + " " + path + " (missing or invalid session token)");
                const char* msg = "{\"error\":\"Unauthorized - open console URL with ?token=...\"}";
                sendHttp(client, 401, "Unauthorized", "application/json", msg, std::strlen(msg));
                closeSock(client);
                continue;
            }
        }

        if (path == "/api/logs" && method == "GET") {
            std::string js = DebugLogger::instance().toJson(120);
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
            closeSock(client);
            continue;
        }
        if (path == "/api/client_log" && method == "POST") {
            std::string lvl = extractJsonStr(body, "level", "INFO");
            std::string msg = extractJsonStr(body, "message", body);
            DebugLogger::instance().log(lvl, "UI", msg);
            const char* ok = "{\"ok\":true}";
            sendHttp(client, 200, "OK", "application/json", ok, std::strlen(ok));
            closeSock(client);
            continue;
        }

        std::lock_guard<std::mutex> lk(state.mtx);
        if (path == "/api/status") {
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/config" && method == "GET") {
            std::string js = state.buildConfigJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/config" && method == "POST") {
            std::string rid = extractJsonStr(body, "robot_id", state.cfg.activeRobotId);
            if (state.cfg.robots.count(rid)) state.cfg.activeRobotId = rid;
            state.cfg.laser.focalStandoffM = extractJsonNum(body, "focal_standoff_m", state.cfg.laser.focalStandoffM);
            state.cfg.tableZM              = extractJsonNum(body, "table_z_m", state.cfg.tableZM);
            if (body.find("\"turret_90_mode\"") != std::string::npos) {
                state.cfg.turret90Mode = extractJsonBool(body, "turret_90_mode", state.cfg.turret90Mode);
                state.T_fs = state.cfg.T_flange_scanner();
            }
            state.cfg.saveToFile(state.configPath);
            BB_LOG_INFO("SYS", "Updated cell_config.json: robot=" + state.cfg.activeRobotId +
                " focus=" + std::to_string(state.cfg.laser.focalStandoffM) + "m tableZ=" + std::to_string(state.cfg.tableZM));
            state.loadSceneUnlocked(state.currentScene, state.currentSwathMm);
            std::string js = state.buildConfigJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/status") {
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/autolock_board" && method == "POST") {
            state.autoLockCodedBoardUnlocked();
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/touchoff_laser" && method == "POST") {
            state.runCodedLaserTouchOffUnlocked();
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/mode" && method == "POST") {
            bool coded = extractJsonBool(body, "coded_board_mode", true);
            state.calib.reset();
            state.calib.codedBoardMode = coded;
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/capture_step" && method == "POST") {
            state.captureCalibPoseUnlocked(-1);
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/run_auto" && method == "POST") {
            bool keepMode = state.calib.codedBoardMode;
            state.calib.reset();
            state.calib.codedBoardMode = keepMode;
            for (int p = 0; p < 8; ++p) state.captureCalibPoseUnlocked(p);
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/reset" && method == "POST") {
            bool keepMode = state.calib.codedBoardMode;
            state.calib.reset();
            state.calib.codedBoardMode = keepMode;
            BB_LOG_INFO("CALIB", "Reset Eye-in-Hand calibration session");
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/calib/commit" && method == "POST") {
            if (state.calib.solved || state.calib.laserTcpSolved) {
                if (state.calib.solved) {
                    state.cfg.flangeToScannerUr = state.calib.T_flange_scanner_est.toUrPose();
                    state.T_fs = state.calib.T_flange_scanner_est;
                }
                if (state.calib.laserTcpSolved) {
                    state.cfg.flangeToLaserUr[0] = state.calib.laserFocalInFlange.x;
                    state.cfg.flangeToLaserUr[1] = state.calib.laserFocalInFlange.y;
                    state.cfg.flangeToLaserUr[2] = state.calib.laserFocalInFlange.z - state.cfg.laser.focalStandoffM;
                    state.T_fl = state.cfg.T_flange_laser();
                }
                if (body.find("\"turret_90_mode\"") != std::string::npos) {
                    state.cfg.turret90Mode = extractJsonBool(body, "turret_90_mode", state.cfg.turret90Mode);
                    state.T_fs = state.cfg.T_flange_scanner();
                }
                state.cfg.saveToFile(state.configPath);
                BB_LOG_INFO("CALIB", "Saved calibrated transforms to cell_config.json (RMS=" +
                    std::to_string(state.calib.rmsResidualMm) + "mm)");
            }
            std::string js = state.buildCalibJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/plan") {
            std::string js = state.buildPlanJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/pointcloud.bin") {
            const void* ptr = state.downsampledBaseBuffer.data();
            size_t byteLen  = state.downsampledBaseBuffer.size() * sizeof(float);
            sendHttp(client, 200, "OK", "application/octet-stream", ptr, byteLen);
        } else if (path == "/api/load_scene" && method == "POST") {
            std::string sc  = extractJsonStr(body, "scene", state.currentScene);
            double sw       = extractJsonNum(body, "swath_mm", state.currentSwathMm);
            state.smartPatternEnabled = extractJsonBool(body, "smart_pattern", state.smartPatternEnabled);
            state.toggles.smartPattern = state.smartPatternEnabled;
            int dom         = int(extractJsonNum(body, "domain", double(int(state.requestedDomain))));
            state.requestedDomain = static_cast<PerceptionDomain>(std::clamp(dom, 0, 4));
            state.simEnvMode = extractJsonStr(body, "sim_env", state.simEnvMode);
            state.activeRecipeId = extractJsonStr(body, "recipe_id", state.activeRecipeId);
            if (body.find("\"dry_run\"") != std::string::npos) {
                state.dryRunRedGuide = extractJsonBool(body, "dry_run", state.dryRunRedGuide);
            }

            int maskIn = int(extractJsonNum(body, "contam_mask", double(state.contamFilter.enabledMask)));
            state.contamFilter.enabledMask  = uint8_t(std::clamp(maskIn, 0, 7));
            state.contamFilter.thresholdPct = std::clamp(extractJsonNum(body, "threshold_pct", state.contamFilter.thresholdPct), 5.0, 95.0);
            state.contamFilter.bufferMm     = std::clamp(extractJsonNum(body, "buffer_mm", state.contamFilter.bufferMm), -15.0, 35.0);

            if (body.find("\"custom_boundary\"") != std::string::npos) {
                state.contamFilter.customBoundary = extractJsonBool(body, "custom_boundary", state.contamFilter.customBoundary);
                if (state.contamFilter.customBoundary) {
                    state.contamFilter.boundMinX = extractJsonNum(body, "bound_min_x", state.plan.activeBoundMinX);
                    state.contamFilter.boundMaxX = extractJsonNum(body, "bound_max_x", state.plan.activeBoundMaxX);
                    state.contamFilter.boundMinY = extractJsonNum(body, "bound_min_y", state.plan.activeBoundMinY);
                    state.contamFilter.boundMaxY = extractJsonNum(body, "bound_max_y", state.plan.activeBoundMaxY);
                }
            }

            bool resetScan = extractJsonBool(body, "reload_scan", true);
            if (sc != state.currentScene) resetScan = true;
            state.currentSwathMm = sw;
            if (resetScan || state.rawScan.empty()) {
                state.loadSceneUnlocked(sc, sw);
            } else {
                state.replanCurrentScanUnlocked(false);
            }
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/zap_verify" && method == "POST") {
            if (body.find("\"dry_run\"") != std::string::npos) {
                bool newDry = extractJsonBool(body, "dry_run", state.dryRunRedGuide);
                if (newDry != state.dryRunRedGuide) {
                    state.dryRunRedGuide = newDry;
                    state.replanCurrentScanUnlocked(false);
                }
            }
            std::string err;
            if (!state.runZapAndVerifyUnlocked(err)) {
                std::string msg = "{\"error\":\"" + err + "\"}";
                sendHttp(client, 409, "Conflict", "application/json", msg.c_str(), msg.size());
            } else {
                std::string js = state.buildStatusJsonUnlocked();
                sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
            }
        } else if (path == "/api/toggles" && method == "POST") {
            std::string preset = extractJsonStr(body, "preset", "");
            if (preset == "all_on")           state.toggles = SubsystemToggles::allOn();
            else if (preset == "minimal")     state.toggles = SubsystemToggles::bareMinimal();
            else if (preset == "vision_only") state.toggles = SubsystemToggles::visionOnly();
            else if (preset == "motion_only") state.toggles = SubsystemToggles::motionOnly();
            else {
                state.toggles.domainInfill      = extractJsonBool(body, "domain_infill",   state.toggles.domainInfill);
                state.toggles.bufferDilation    = extractJsonBool(body, "buffer_dilation", state.toggles.bufferDilation);
                state.toggles.smartPattern      = extractJsonBool(body, "smart_pattern",   state.toggles.smartPattern);
                state.toggles.viterbiContinuity = extractJsonBool(body, "viterbi_ik",      state.toggles.viterbiContinuity);
                state.toggles.leadInOutRapids   = extractJsonBool(body, "lead_in_out",     state.toggles.leadInOutRapids);
                state.toggles.thermalSkipPass   = extractJsonBool(body, "skip_pass",       state.toggles.thermalSkipPass);
                state.toggles.feedModulation    = extractJsonBool(body, "feed_mod",        state.toggles.feedModulation);
                state.toggles.autoTouchup       = extractJsonBool(body, "auto_touchup",    state.toggles.autoTouchup);
                state.toggles.collisionGate     = extractJsonBool(body, "collision_gate",  state.toggles.collisionGate);
            }
            state.smartPatternEnabled = state.toggles.smartPattern;
            BB_LOG_INFO("BENCH", "Updated SubsystemToggles" + (preset.empty() ? "" : (" preset=" + preset)) +
                " [infill=" + std::to_string(state.toggles.domainInfill) +
                " buf=" + std::to_string(state.toggles.bufferDilation) +
                " smart=" + std::to_string(state.toggles.smartPattern) +
                " viterbi=" + std::to_string(state.toggles.viterbiContinuity) +
                " lead=" + std::to_string(state.toggles.leadInOutRapids) +
                " skip=" + std::to_string(state.toggles.thermalSkipPass) +
                " feed=" + std::to_string(state.toggles.feedModulation) +
                " touchup=" + std::to_string(state.toggles.autoTouchup) +
                " colGate=" + std::to_string(state.toggles.collisionGate) + "]");
            state.replanCurrentScanUnlocked(false);
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/reset_part" && method == "POST") {
            state.loadSceneUnlocked(state.currentScene, state.currentSwathMm);
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/export_urscript" && method == "GET") {
            ProductionSchedule exportSched = state.prodSchedule;
            if (target.find("dry_run=1") != std::string::npos && !exportSched.dryRunRedGuide) {
                exportSched = TrajectoryPhysicsEngine::compileSchedule(
                    state.plan, getRecipeById(state.activeRecipeId), true, state.T_fl, state.T_fs,
                    state.plan.obstacleCloudSample, state.cfg.tableZM, state.cfg.laser.focalStandoffM, state.cfg.activeRobot(), state.toggles);
            } else if (target.find("dry_run=0") != std::string::npos && exportSched.dryRunRedGuide) {
                exportSched = TrajectoryPhysicsEngine::compileSchedule(
                    state.plan, getRecipeById(state.activeRecipeId), false, state.T_fl, state.T_fs,
                    state.plan.obstacleCloudSample, state.cfg.tableZM, state.cfg.laser.focalStandoffM, state.cfg.activeRobot(), state.toggles);
            }
            std::string script = TrajectoryPhysicsEngine::exportUrScript(
                exportSched, state.cfg.activeRobot(), state.currentScene, state.activeWaveformSlot, state.activeScanWidthMm);
            std::string disp = "Content-Disposition: attachment; filename=\"bigboi_" + state.currentScene +
                (exportSched.dryRunRedGuide ? "_dryrun.script\"\r\n" : "_live.script\"\r\n");
            BB_LOG_INFO("SCRIPT", "Exported URScript (" + std::to_string(script.size()) + " bytes, mode=" +
                (exportSched.dryRunRedGuide ? "DRY_RUN_RED" : "LIVE") + ")");
            sendHttp(client, 200, "OK", "text/plain; charset=utf-8", script.data(), script.size(), disp.c_str());
        } else if (path == "/api/adaptive_scan" && method == "POST") {
            bool spawnRand = extractJsonBool(body, "spawn_random", false);
            int seedVal    = int(extractJsonNum(body, "seed", -1.0));
            std::string err;
            if (!state.runAdaptiveAutoScanUnlocked(err, spawnRand, seedVal)) {
                std::string msg = "{\"error\":\"" + err + "\"}";
                sendHttp(client, 409, "Conflict", "application/json", msg.c_str(), msg.size());
            } else {
                std::string js = state.buildAdaptiveScanJsonUnlocked();
                sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
            }
        } else if (path == "/api/adaptive_scan" && method == "GET") {
            std::string js = state.buildAdaptiveScanJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/adaptive_scan_cloud.bin" && method == "GET") {
            int stepIdx = 0;
            auto sp = target.find("step=");
            if (sp != std::string::npos) stepIdx = std::atoi(target.c_str() + sp + 5);
            auto buf = state.buildAdaptiveStepCloudBufferUnlocked(stepIdx);
            sendHttp(client, 200, "OK", "application/octet-stream", buf.data(), buf.size() * sizeof(float));
        } else if (path == "/api/capture_miraco" && method == "POST") {
            std::string shErr;
            if (!state.bwt.requestOpenShutter(shErr)) {
                BB_LOG_ERROR("SAFETY", "Scan MIRACO blocked by shutter interlock: " + shErr);
                std::string msg = "{\"error\":\"" + shErr + "\"}";
                sendHttp(client, 409, "Conflict", "application/json", msg.c_str(), msg.size());
            } else {
                BB_LOG_INFO("UVC", "Shutter OPEN (DO_SCAN_SHUTTER=24V) -> triggering MIRACO UVC capture: " + state.miracoExePath);
                if (!fs::exists(state.miracoExePath)) {
                    state.lastMiracoStatus = "EXE_MISSING";
                    BB_LOG_ERROR("UVC", "miraco_uvc_capture.exe not found at: " + state.miracoExePath);
                } else {
                    int ec = -1;
                    double capMs = 0.0;
                    std::string procOut;
                    bool ok = runMiracoCaptureProcess(state.miracoExePath, state.scannerBenchDir, ec, capMs, procOut);
                    state.lastMiracoMs = capMs;
                    if (ok) {
                        state.lastMiracoStatus = "LIVE_UVC_OK";
                        BB_LOG_INFO("UVC", "MIRACO UVC capture succeeded in " + std::to_string(int(capMs)) + "ms | " + procOut);
                    } else {
                        state.lastMiracoStatus = "UVC_ERR_" + std::to_string(ec);
                        BB_LOG_ERROR("UVC", "MIRACO UVC capture failed (exit=" + std::to_string(ec) + ", " +
                            std::to_string(int(capMs)) + "ms): " + procOut);
                    }
                }
                // Always release 24V shutter valve so spring snaps blast door CLOSED over MIRACO optics!
                state.bwt.releaseAndConfirmShutterClosed(true);
                BB_LOG_INFO("SAFETY", "Shutter spring-closed & DI_SHUTTER_CLOSED=HIGH verified (CN6.3/4 armed)");
                state.simEnvMode = "normal";
                state.loadSceneUnlocked("live_miraco_uvc", state.currentSwathMm);
                std::string js = state.buildStatusJsonUnlocked();
                sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
            }
        } else if (path == "/api/shutter" && method == "POST") {
            std::string act = extractJsonStr(body, "action", "close");
            std::string err;
            if (act == "open") {
                if (!state.bwt.requestOpenShutter(err)) {
                    std::string msg = "{\"error\":\"" + err + "\"}";
                    sendHttp(client, 409, "Conflict", "application/json", msg.c_str(), msg.size());
                    closeSock(client);
                    continue;
                }
                state.fsmState = "INTERLOCK_OPEN";
                BB_LOG_WARN("SAFETY", "Operator opened MIRACO blast shield -> CN6.3/4 hardware interlock OPEN");
            } else if (act == "jam_fault") {
                state.bwt.releaseAndConfirmShutterClosed(false);
                state.fsmState = "FAULT";
                BB_LOG_ERROR("SAFETY", "Simulated MIRACO shield unseated fault (DI_SHUTTER_CLOSED=LOW) -> laser LOCKED");
            } else {
                state.bwt.releaseAndConfirmShutterClosed(true);
                state.fsmState = state.plan.allWaypointsApproved ? "READY" : "BLOCKED";
                BB_LOG_INFO("SAFETY", "MIRACO blast shield CLOSED & seated (DI_SHUTTER_CLOSED=HIGH)");
            }
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/bwt_params" && method == "POST") {
            std::string err;
            double pwr   = extractJsonNum(body, "output_percent", 35.0);
            double freq  = extractJsonNum(body, "pwm_frequency_hz", 1500.0);
            double duty  = extractJsonNum(body, "duty_cycle_percent", 25.0);
            int wave     = int(extractJsonNum(body, "waveform_slot", 2.0));
            double width = extractJsonNum(body, "scan_width_mm", state.activeScanWidthMm);
            state.smartPatternEnabled = extractJsonBool(body, "smart_pattern", false);
            state.activeWaveformSlot  = std::clamp(wave, 0, 8);
            state.activeScanWidthMm   = std::clamp(width, 10.0, 300.0);

            state.bwt.enqueueCommand({BwtCommandKind::ApplyParameters,
                {{"output_percent", pwr}, {"pwm_frequency_hz", freq}, {"duty_cycle_percent", duty}}, 0}, err);
            state.bwt.enqueueCommand({BwtCommandKind::SelectWaveform, {}, state.activeWaveformSlot}, err);

            BB_LOG_INFO("SAFETY", "Manual FWH20 params queued: wave=" + std::to_string(state.activeWaveformSlot) +
                " width=" + std::to_string(int(state.activeScanWidthMm)) + "mm pwr=" + std::to_string(int(pwr)) + "%");
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/approve" && method == "POST") {
            std::string err;
            if (!state.toggles.collisionGate || !state.plan.allWaypointsApproved || !state.bwt.isShutterSafeForLaser()) {
                std::string why = !state.toggles.collisionGate
                    ? "SIM_BENCH_BYPASS_ACTIVE"
                    : (!state.bwt.isShutterSafeForLaser() ? "MIRACO_SHIELD_OPEN" : state.plan.firstFaultReason);
                BB_LOG_WARN("SAFETY", "Operator APPROVE rejected -> gate is BLOCKED (" + why + ")");
                std::string msg = "{\"error\":\"BLOCKED: " + why + "\"}";
                sendHttp(client, 409, "Conflict", "application/json", msg.c_str(), msg.size());
            } else if (!state.bwt.enqueueCommand({BwtCommandKind::RequestEmission, {}, 0}, err)) {
                BB_LOG_WARN("SAFETY", "Safety FSM blocked emission: " + err);
                std::string msg = "{\"error\":\"" + err + "\"}";
                sendHttp(client, 409, "Conflict", "application/json", msg.c_str(), msg.size());
            } else {
                state.fsmState = "ACTIVE";
                BB_LOG_INFO("SAFETY", "Operator APPROVED trajectory (" + std::to_string(state.plan.approvedWaypoints) + " waypoints, Shield=CLOSED_LOCKED)");
                std::string js = state.buildStatusJsonUnlocked();
                sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
            }
        } else if (path == "/api/decline" && method == "POST") {
            state.fsmState = "STANDBY";
            BB_LOG_INFO("SAFETY", "Operator DECLINED trajectory -> STANDBY");
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else if (path == "/api/stop" && method == "POST") {
            std::string err;
            state.bwt.enqueueCommand({BwtCommandKind::RequestStop, {}, 0}, err);
            state.bwt.confirmStopResponse("REN 0");
            state.fsmState = "STOPPED";
            BB_LOG_WARN("SAFETY", "EMERGENCY STOP triggered -> queue purged, WEN N confirmed");
            std::string js = state.buildStatusJsonUnlocked();
            sendHttp(client, 200, "OK", "application/json", js.data(), js.size());
        } else {
            BB_LOG_WARN("HTTP", "404 Not Found: " + method + " " + path);
            const char* msg = "{\"error\":\"Not found\"}";
            sendHttp(client, 404, "Not Found", "application/json", msg, std::strlen(msg));
        }

        double reqMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - reqStart).count();
        if (path != "/api/pointcloud.bin" && path != "/api/plan" && path != "/api/status") {
            BB_LOG_DEBUG("HTTP", method + " " + path + " completed in " + std::to_string(int(reqMs)) + "ms");
        }
        closeSock(client);
    }
    return 0;
}
