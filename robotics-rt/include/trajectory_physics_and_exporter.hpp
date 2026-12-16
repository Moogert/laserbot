#pragma once
#include "math3d.hpp"
#include "ur12_kinematics_collision.hpp"
#include "segmentation_and_planner.hpp"
#include <vector>
#include <string>
#include <array>
#include <cmath>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <chrono>
#include <ctime>

namespace bigboi {

enum class WaypointPhase : int {
    AirRapid    = 0, // +45mm normal retract between passes (CN6.2 Laser Gate = OFF)
    LeadIn      = 1, // -15..18mm tangent ramp to cruise speed BEFORE laser gate turns ON
    LaserCruise = 2, // Constant-velocity window over target surface (CN6.2 = ON in Live, OFF in Dry-Run)
    LeadOut     = 3  // +15..18mm tangent ramp AFTER laser gate turns OFF before decelerating
};

inline const char* waypointPhaseName(WaypointPhase p) {
    switch (p) {
        case WaypointPhase::AirRapid:    return "AIR_RAPID";
        case WaypointPhase::LeadIn:      return "LEAD_IN";
        case WaypointPhase::LaserCruise: return "LASER_CRUISE";
        case WaypointPhase::LeadOut:     return "LEAD_OUT";
        default:                         return "AIR_RAPID";
    }
}

struct RecipeProfile {
    std::string id          = "structural_steel";
    std::string displayName = "Structural Steel (>3mm)";
    int skipStride          = 1;     // 1 = sequential, 3 = thermal interleaved skip-pass (0,3,6,1,4...)
    double leadInOutMm      = 15.0;  // Pre-gate acceleration / post-gate deceleration distance
    double retractMm        = 45.0;  // Inter-pass normal air-rapid lift
    double cruiseSpeedMmS   = 85.0;  // Nominal TCP cruise speed over contaminant
    double rapidSpeedMmS    = 260.0; // Retracted air-rapid speed
    double maxPowerPct      = 85.0;  // Hard thermal safety ceiling for substrate
    int maxPasses           = 3;     // Closed-loop Verify-Touchup pass limit
    double cleanTargetPct   = 98.5;  // Required removal % for VERIFIED_CLEAN QA pass
};

inline std::vector<RecipeProfile> getBuiltinRecipes() {
    return {
        RecipeProfile{
            "structural_steel", "Structural Steel (>3mm)",
            1, 15.0, 45.0, 85.0, 260.0, 85.0, 3, 98.5
        },
        RecipeProfile{
            "auto_sheet_08mm", "Auto Sheet (0.8mm Thin)",
            3, 18.0, 45.0, 145.0, 280.0, 35.0, 2, 98.0
        },
        RecipeProfile{
            "cast_degrease", "Cast Housing (Degrease)",
            2, 15.0, 45.0, 115.0, 260.0, 55.0, 3, 98.5
        }
    };
}

inline RecipeProfile getRecipeById(const std::string& id) {
    for (const auto& r : getBuiltinRecipes()) {
        if (r.id == id) return r;
    }
    return getBuiltinRecipes().front();
}

struct ProductionWaypoint {
    Vec3 targetPt;         // TCP focal target in robot base frame (includes normal retract on AirRapid)
    Vec3 surfaceNormal;    // Outward surface normal
    int passId             = 0;
    int executionOrderPass = 0; // Index after thermal skip-pass interleaving
    WaypointPhase phase    = WaypointPhase::LaserCruise;
    bool laserGateOn       = false; // Hardware CN6.Pin2 (strictly false on AirRapid, LeadIn, LeadOut, and DryRun!)
    bool redGuideOn        = false; // Hardware CN2.Pin8 (650nm red pointer)
    bool isRgbInfilled     = false; // True when surfel was reconstructed via Tier-1/Tier-2 RGB fallback (caps speed <= 60mm/s!)
    double feedMmS         = 85.0;  // Modulated TCP linear speed
    double severity        = 0.5;   // Local contaminant density [0..1]
    UrJoints verifiedJoints{};
    std::vector<UrJoints> candidateBranches;
};

struct ProductionSchedule {
    RecipeProfile recipe;
    bool dryRunRedGuide             = false;
    double effectivePowerPct        = 35.0;
    double maxInPassJointJumpDeg    = 0.0;
    double maxTotalJointJumpDeg     = 0.0;
    double estimatedCycleSec        = 0.0;
    bool viterbiContinuityOk        = true;
    std::vector<int> orderedPassIds;
    std::vector<ProductionWaypoint> waypoints;
};

struct VerifyTouchupAudit {
    int passIteration          = 0;
    int maxAllowedPasses       = 3;
    size_t baselineDirtyPoints = 0;
    size_t remainingDirtyPoints= 0;
    double cleanlinessPct      = 0.0;
    bool verifiedClean         = false;
    bool passCapReached        = false;
    std::string cycleVerdict   = "UNCLEANED"; // UNCLEANED, TOUCHUP_PLANNED, VERIFIED_CLEAN, PASS_CAP_STOP, DRY_RUN_TRACE
    std::vector<double> passHistoryCleanPct;
};

class TrajectoryPhysicsEngine {
public:
    // Interleaved thermal skip-pass sequence: e.g. N=7, stride=3 -> [0, 3, 6, 1, 4, 2, 5]
    static std::vector<int> buildThermalSkipPassOrder(int totalPasses, int stride) {
        std::vector<int> order;
        if (totalPasses <= 0) return order;
        int s = std::max(1, stride);
        order.reserve(size_t(totalPasses));
        for (int offset = 0; offset < s; ++offset) {
            for (int p = offset; p < totalPasses; p += s) {
                order.push_back(p);
            }
        }
        return order;
    }

    // Evaluate non-emitting off-surface waypoint (AirRapid, LeadIn, LeadOut) with automatic normal-lift fallback
    // so lead-ins near pocket walls never clip obstacles!
    static bool solveNonEmittingBranches(
        const Vec3& desiredPt,
        const Vec3& surfNormal,
        double extraStandoffM,
        const Mat4& T_flange_laser,
        const Mat4& T_flange_scanner,
        const std::vector<Vec3>& obstacleCloud,
        double tableZ,
        double baseStandoffM,
        const RobotProfile& prof,
        Vec3& resolvedPtOut,
        std::vector<UrJoints>& branchesOut)
    {
        // Try pure tangent point first, then gentle normal-lifted fallbacks if a nearby pocket wall is close
        const double liftsM[3] = {0.0, 0.018, 0.035};
        for (double lift : liftsM) {
            Vec3 testSurfPt = desiredPt + surfNormal * lift;
            // Use verifyPoseAndClearance with empty beam check (since laserGateOn == false!) by checking collisionFree
            IkCollisionVerdict vd = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
                testSurfPt, surfNormal, T_flange_laser, T_flange_scanner,
                obstacleCloud, tableZ, UrJoints{{0.0, -1.57, -1.57, -1.57, 1.57, 0.0}},
                baseStandoffM + extraStandoffM, prof);

            if (vd.ikReachable && vd.umbilicalSafe && vd.collisionFree) {
                // Re-collect collision-free branches even if beam line-of-sight touched an edge while laser is OFF
                if (!vd.safeBranches.empty()) {
                    branchesOut = vd.safeBranches;
                } else {
                    branchesOut = {vd.bestJoints};
                }
                resolvedPtOut = testSurfPt + surfNormal * extraStandoffM;
                return true;
            }
        }
        return false;
    }

    // Global Viterbi Dynamic Programming across IK branches to eliminate 180-deg wrist flips & umbilical whip
    static void solveViterbiJointContinuity(ProductionSchedule& sched) {
        auto& wps = sched.waypoints;
        if (wps.empty()) return;

        const size_t N = wps.size();
        constexpr double kJointWeights[6] = {1.0, 1.0, 1.0, 1.8, 2.2, 2.6}; // Heavy penalty on wrist/QBH umbilical J4-J6!
        const UrJoints homeSeed{{0.0, -1.45, -1.50, -1.60, 1.57, 0.0}};

        std::vector<std::vector<double>> dpCost(N);
        std::vector<std::vector<int>> dpPrev(N);

        for (size_t k = 0; k < N; ++k) {
            if (wps[k].candidateBranches.empty()) {
                wps[k].candidateBranches.push_back(wps[k].verifiedJoints);
            }
            const size_t Bk = wps[k].candidateBranches.size();
            dpCost[k].assign(Bk, 1e18);
            dpPrev[k].assign(Bk, 0);

            if (k == 0) {
                for (size_t b = 0; b < Bk; ++b) {
                    double c = 0.0;
                    for (int j = 0; j < 6; ++j) {
                        double dq = Ur12eKinematicsAndCollision::wrapPi(
                            wps[0].candidateBranches[b].q[size_t(j)] - homeSeed.q[size_t(j)]);
                        c += 0.15 * kJointWeights[j] * dq * dq;
                    }
                    dpCost[0][b] = c;
                }
                continue;
            }

            const size_t Bprev = wps[k - 1].candidateBranches.size();
            const bool inContinuousPass =
                (wps[k].executionOrderPass == wps[k - 1].executionOrderPass) &&
                (wps[k].phase != WaypointPhase::AirRapid) &&
                (wps[k - 1].phase != WaypointPhase::AirRapid);

            for (size_t b = 0; b < Bk; ++b) {
                for (size_t a = 0; a < Bprev; ++a) {
                    double stepCost = 0.0;
                    double maxJump = 0.0;
                    for (int j = 0; j < 6; ++j) {
                        // J1 (j=0) and J6 (j=5) have physical umbilical stops inside +/-pi -> never wrap across +/-180 deg!
                        double rawDiff = wps[k].candidateBranches[b].q[size_t(j)] - wps[k - 1].candidateBranches[a].q[size_t(j)];
                        double dq = (j == 0 || j == 5) ? rawDiff : Ur12eKinematicsAndCollision::wrapPi(rawDiff);
                        double adq = std::fabs(dq);
                        if (adq > maxJump) maxJump = adq;
                        stepCost += kJointWeights[j] * dq * dq;
                    }
                    // Forbid mid-pass IK branch flips (> 45 deg single-step jump) whenever a continuous branch exists!
                    if (inContinuousPass && maxJump > 0.78) {
                        stepCost += 2500.0;
                    }
                    double cand = dpCost[k - 1][a] + stepCost;
                    if (cand < dpCost[k][b]) {
                        dpCost[k][b] = cand;
                        dpPrev[k][b] = int(a);
                    }
                }
            }
        }

        // Backtrack globally optimal branch indices
        int bestLast = 0;
        double bestVal = 1e18;
        for (size_t b = 0; b < dpCost[N - 1].size(); ++b) {
            if (dpCost[N - 1][b] < bestVal) {
                bestVal = dpCost[N - 1][b];
                bestLast = int(b);
            }
        }

        std::vector<int> chosen(N, 0);
        chosen[N - 1] = bestLast;
        for (size_t k = N - 1; k > 0; --k) {
            chosen[k - 1] = dpPrev[k][size_t(chosen[k])];
        }

        for (size_t k = 0; k < N; ++k) {
            wps[k].verifiedJoints = wps[k].candidateBranches[size_t(chosen[k])];
        }
        computeScheduleKinematicsMetrics(sched, true);
    }

    static void computeScheduleKinematicsMetrics(ProductionSchedule& sched, bool unwrapContinuous) {
        auto& wps = sched.waypoints;
        const size_t N = wps.size();
        sched.maxInPassJointJumpDeg = 0.0;
        sched.maxTotalJointJumpDeg  = 0.0;
        sched.estimatedCycleSec     = 0.0;
        if (N <= 1) {
            sched.viterbiContinuityOk = true;
            return;
        }

        for (size_t k = 1; k < N; ++k) {
            const bool inPass =
                (wps[k].executionOrderPass == wps[k - 1].executionOrderPass) &&
                (wps[k].phase != WaypointPhase::AirRapid) &&
                (wps[k - 1].phase != WaypointPhase::AirRapid);

            double stepMaxRad = 0.0;
            for (int j = 0; j < 6; ++j) {
                double rawDiff = wps[k].verifiedJoints.q[size_t(j)] - wps[k - 1].verifiedJoints.q[size_t(j)];
                double dq = (j == 0 || j == 5) ? rawDiff : Ur12eKinematicsAndCollision::wrapPi(rawDiff);
                if (unwrapContinuous && j >= 1 && j <= 4) {
                    double unwrapped = wps[k - 1].verifiedJoints.q[size_t(j)] + dq;
                    if (std::fabs(unwrapped) < 6.15) {
                        wps[k].verifiedJoints.q[size_t(j)] = unwrapped;
                    }
                }
                stepMaxRad = std::max(stepMaxRad, std::fabs(dq));
            }
            double jumpDeg = stepMaxRad * 180.0 / kPi;
            sched.maxTotalJointJumpDeg = std::max(sched.maxTotalJointJumpDeg, jumpDeg);
            if (inPass) {
                sched.maxInPassJointJumpDeg = std::max(sched.maxInPassJointJumpDeg, jumpDeg);
            }

            double segLenM = (wps[k].targetPt - wps[k - 1].targetPt).norm();
            double speedMS = std::max(0.010, wps[k].feedMmS * 0.001);
            sched.estimatedCycleSec += segLenM / speedMS;
        }
        sched.viterbiContinuityOk = (sched.maxInPassJointJumpDeg <= 48.0);
    }

    static ProductionSchedule compileSchedule(
        const PlanningReport& plan,
        const RecipeProfile& recipe,
        bool dryRunRedGuide,
        const Mat4& T_flange_laser,
        const Mat4& T_flange_scanner,
        const std::vector<Vec3>& obstacleCloud,
        double tableZ,
        double standoffM,
        const RobotProfile& prof,
        const SubsystemToggles& toggles = SubsystemToggles{})
    {
        ProductionSchedule sched;
        sched.recipe = recipe;
        sched.dryRunRedGuide = dryRunRedGuide;
        sched.effectivePowerPct = toggles.smartPattern
            ? std::min(plan.smartPattern.powerPct, recipe.maxPowerPct)
            : recipe.maxPowerPct;

        if ((!plan.allWaypointsApproved && !plan.simBenchBypassActive) || plan.trajectory.empty()) {
            return sched;
        }

        // Group approved surface cruise waypoints by original raster passId
        int maxPassId = -1;
        for (const auto& wp : plan.trajectory) maxPassId = std::max(maxPassId, wp.passId);
        int numPasses = std::max(0, maxPassId + 1);
        std::vector<std::vector<LaserWaypoint>> rawPasses(static_cast<size_t>(numPasses));
        for (const auto& wp : plan.trajectory) {
            if (wp.passId >= 0 && wp.passId < numPasses) {
                rawPasses[size_t(wp.passId)].push_back(wp);
            }
        }

        // Apply thermal skip-pass interleaving (or sequential stride=1 when toggles.thermalSkipPass == false)
        int effectiveStride = toggles.thermalSkipPass ? recipe.skipStride : 1;
        std::vector<int> rawOrder = buildThermalSkipPassOrder(numPasses, effectiveStride);
        for (int pid : rawOrder) {
            if (!rawPasses[size_t(pid)].empty()) sched.orderedPassIds.push_back(pid);
        }

        const double leadM    = recipe.leadInOutMm * 0.001;
        const double retractM = recipe.retractMm * 0.001;
        Vec3 prevPassExitPt{0, 0, 0};
        bool hasPrevExit = false;

        for (size_t ordIdx = 0; ordIdx < sched.orderedPassIds.size(); ++ordIdx) {
            int pid = sched.orderedPassIds[ordIdx];
            auto passPts = rawPasses[size_t(pid)];
            if (passPts.empty()) continue;

            // Serpentine nearest-end flip to minimize non-cutting rapid travel after skip-pass reordering!
            if (hasPrevExit && passPts.size() > 1) {
                double dFront = (passPts.front().surfacePt - prevPassExitPt).norm();
                double dBack  = (passPts.back().surfacePt  - prevPassExitPt).norm();
                if (dBack + 0.005 < dFront) {
                    std::reverse(passPts.begin(), passPts.end());
                }
            }

            const auto& firstWp = passPts.front();
            const auto& lastWp  = passPts.back();
            Vec3 nFirst = firstWp.surfaceNormal.normalized();
            Vec3 nLast  = lastWp.surfaceNormal.normalized();

            Vec3 tStart{0.0, 1.0, 0.0};
            if (passPts.size() >= 2) {
                Vec3 d = passPts[1].surfacePt - passPts[0].surfacePt;
                if (d.norm() > 1e-5) tStart = d.normalized();
            }
            // Project tangent strictly onto local tangent plane so lead-in never digs into surface
            tStart = (tStart - nFirst * tStart.dot(nFirst));
            if (tStart.norm() < 1e-5) tStart = Vec3{0.0, 1.0, 0.0};
            else tStart = tStart.normalized();

            Vec3 tEnd = tStart;
            if (passPts.size() >= 2) {
                Vec3 d = passPts.back().surfacePt - passPts[passPts.size() - 2].surfacePt;
                d = d - nLast * d.dot(nLast);
                if (d.norm() > 1e-5) tEnd = d.normalized();
            }

            // 1. AIR_RAPID + 2. LEAD_IN (enabled when toggles.leadInOutRapids == true)
            Vec3 desiredLeadInSurf = firstWp.surfacePt - tStart * leadM;
            if (toggles.leadInOutRapids) {
                Vec3 rapidInPt = firstWp.surfacePt + nFirst * retractM;
                std::vector<UrJoints> rapidInBranches;
                if (!solveNonEmittingBranches(desiredLeadInSurf, nFirst, retractM, T_flange_laser, T_flange_scanner,
                                              obstacleCloud, tableZ, standoffM, prof, rapidInPt, rapidInBranches)) {
                    rapidInBranches = firstWp.safeBranches.empty()
                        ? std::vector<UrJoints>{firstWp.verifiedJoints}
                        : firstWp.safeBranches;
                    rapidInPt = firstWp.surfacePt + nFirst * retractM;
                }
                sched.waypoints.push_back(ProductionWaypoint{
                    rapidInPt, nFirst, pid, int(ordIdx), WaypointPhase::AirRapid,
                    false, dryRunRedGuide, false, recipe.rapidSpeedMmS, 0.0,
                    firstWp.verifiedJoints, rapidInBranches
                });

                Vec3 leadInPt = desiredLeadInSurf;
                std::vector<UrJoints> leadInBranches;
                if (solveNonEmittingBranches(desiredLeadInSurf, nFirst, 0.0, T_flange_laser, T_flange_scanner,
                                             obstacleCloud, tableZ, standoffM, prof, leadInPt, leadInBranches)) {
                    sched.waypoints.push_back(ProductionWaypoint{
                        leadInPt, nFirst, pid, int(ordIdx), WaypointPhase::LeadIn,
                        false, dryRunRedGuide, false, recipe.cruiseSpeedMmS, 0.0,
                        leadInBranches.front(), leadInBranches
                    });
                }
            }

            // 3. LASER_CRUISE constant-velocity window (Laser Gate ON in Live mode, OFF in Red-Guide Dry Run!)
            for (const auto& cwp : passPts) {
                double sev = std::clamp(cwp.contaminantSeverity, 0.0, 1.0);
                double speedScale = toggles.feedModulation ? (1.15 - 0.33 * sev) : 1.0;
                double cruiseFeed = std::clamp(recipe.cruiseSpeedMmS * speedScale, 25.0, 250.0);
                // Enforce mandatory <= 60 mm/s cruise speed cap over RGB-fallback reconstructed surfels!
                if (cwp.isRgbInfilled) {
                    cruiseFeed = std::min(cruiseFeed, RgbDepthFallbackEngine::kMaxRgbInfillCruiseMmS);
                }
                std::vector<UrJoints> br = cwp.safeBranches.empty()
                    ? std::vector<UrJoints>{cwp.verifiedJoints}
                    : cwp.safeBranches;
                sched.waypoints.push_back(ProductionWaypoint{
                    cwp.surfacePt, cwp.surfaceNormal.normalized(), pid, int(ordIdx), WaypointPhase::LaserCruise,
                    !dryRunRedGuide, dryRunRedGuide, cwp.isRgbInfilled, cruiseFeed, sev,
                    cwp.verifiedJoints, br
                });
            }

            // 4. LEAD_OUT + 5. AIR_RAPID (enabled when toggles.leadInOutRapids == true)
            if (toggles.leadInOutRapids) {
                Vec3 desiredLeadOutSurf = lastWp.surfacePt + tEnd * leadM;
                Vec3 leadOutPt = desiredLeadOutSurf;
                std::vector<UrJoints> leadOutBranches;
                if (solveNonEmittingBranches(desiredLeadOutSurf, nLast, 0.0, T_flange_laser, T_flange_scanner,
                                             obstacleCloud, tableZ, standoffM, prof, leadOutPt, leadOutBranches)) {
                    sched.waypoints.push_back(ProductionWaypoint{
                        leadOutPt, nLast, pid, int(ordIdx), WaypointPhase::LeadOut,
                        false, dryRunRedGuide, false, recipe.cruiseSpeedMmS, 0.0,
                        leadOutBranches.front(), leadOutBranches
                    });
                }

                Vec3 rapidOutPt = lastWp.surfacePt + nLast * retractM;
                std::vector<UrJoints> rapidOutBranches;
                if (!solveNonEmittingBranches(desiredLeadOutSurf, nLast, retractM, T_flange_laser, T_flange_scanner,
                                              obstacleCloud, tableZ, standoffM, prof, rapidOutPt, rapidOutBranches)) {
                    rapidOutBranches = lastWp.safeBranches.empty()
                        ? std::vector<UrJoints>{lastWp.verifiedJoints}
                        : lastWp.safeBranches;
                    rapidOutPt = lastWp.surfacePt + nLast * retractM;
                }
                sched.waypoints.push_back(ProductionWaypoint{
                    rapidOutPt, nLast, pid, int(ordIdx), WaypointPhase::AirRapid,
                    false, dryRunRedGuide, false, recipe.rapidSpeedMmS, 0.0,
                    lastWp.verifiedJoints, rapidOutBranches
                });
            }

            prevPassExitPt = lastWp.surfacePt;
            hasPrevExit = true;
        }

        // Run Viterbi DP across all waypoints (or evaluate stateless per-waypoint IK if toggled OFF for A/B comparison!)
        if (toggles.viterbiContinuity) {
            solveViterbiJointContinuity(sched);
        } else {
            computeScheduleKinematicsMetrics(sched, false);
        }
        return sched;
    }

    // Export deterministic Universal Robots URScript (.script) with RelFar CN6/CN8 hardware interlocks
    static std::string exportUrScript(
        const ProductionSchedule& sched,
        const RobotProfile& prof,
        const std::string& sceneName,
        int waveformSlot,
        double scanWidthMm)
    {
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(5);
        ss << "# ============================================================================\n";
        ss << "# BIG-BOI-LASER PRODUCTION URSCRIPT (Deterministic Scan -> Plan -> Zap)\n";
        ss << "# Scene        : " << sceneName << "\n";
        ss << "# Robot Unit   : " << prof.displayName << " (" << prof.id << ")\n";
        ss << "# Recipe       : " << sched.recipe.displayName << " (stride=" << sched.recipe.skipStride
           << ", lead=" << sched.recipe.leadInOutMm << "mm)\n";
        ss << "# Mode         : " << (sched.dryRunRedGuide ? "DRY_RUN_RED_POINTER (2000W LOCKED OFF)" : "LIVE_ABLATION") << "\n";
        ss << "# Galvo Head   : Waveform=" << waveformSlot << " Width=" << std::setprecision(1) << scanWidthMm
           << "mm PowerCap=" << sched.effectivePowerPct << "%\n";
        ss << "# Viterbi IK   : MaxInPassJump=" << sched.maxInPassJointJumpDeg << " deg | EstCycle=" << sched.estimatedCycleSec << " s\n";
        ss << "# IO Mapping   : DO[0]=CN6.2_LASER_START, DO[1]=SCAN_SHUTTER_OPEN, DO[2]=CN2.8_RED_GUIDE\n";
        ss << "#                DI[0]=CN6.3_SHUTTER_CLOSED, DI[1]=CN8_LASER_READY\n";
        ss << "# ============================================================================\n\n";
        ss << std::setprecision(5);

        ss << "def bigboi_laser_job():\n";
        ss << "  # Fail-closed startup interlock reset\n";
        ss << "  set_standard_digital_out(0, False) # CN6.2 2000W Laser Gate OFF\n";
        ss << "  set_standard_digital_out(1, False) # 0V = Spring-close MIRACO blast visor\n";
        ss << "  sleep(0.15)\n";
        ss << "  if not get_standard_digital_in(0):\n";
        ss << "    popup(\"INTERLOCK FAULT: MIRACO Blast Shield NOT confirmed CLOSED (DI[0]=LOW)\", title=\"Safety Stop\", error=True, blocking=True)\n";
        ss << "    halt\n";
        ss << "  end\n";

        if (sched.dryRunRedGuide) {
            ss << "  set_standard_digital_out(2, True)  # Enable 650nm Red Guide Pointer for Dry-Run trace\n";
        } else {
            ss << "  if not get_standard_digital_in(1):\n";
            ss << "    popup(\"INTERLOCK FAULT: RelFar CN8 Alarm Active (DI[1]=LOW)\", title=\"Laser Fault\", error=True, blocking=True)\n";
            ss << "    halt\n";
            ss << "  end\n";
            ss << "  set_standard_digital_out(2, False)\n";
        }
        ss << "\n";

        bool currentGateState = false;
        int currentExecPass   = -1;

        for (size_t i = 0; i < sched.waypoints.size(); ++i) {
            const auto& wp = sched.waypoints[i];
            if (wp.executionOrderPass != currentExecPass) {
                if (currentGateState) {
                    ss << "  set_standard_digital_out(0, False)\n";
                    currentGateState = false;
                }
                currentExecPass = wp.executionOrderPass;
                ss << "  # --- Pass #" << currentExecPass << " (Raster ID " << wp.passId << ") ---\n";
            }

            // Strictly enforce CN6.2 OFF during Dry-Run and all non-cruise phases
            bool wantGate = (!sched.dryRunRedGuide) && (wp.phase == WaypointPhase::LaserCruise) && wp.laserGateOn;
            if (wantGate != currentGateState) {
                if (wantGate) {
                    ss << "  if not get_standard_digital_in(0):\n";
                    ss << "    set_standard_digital_out(0, False)\n";
                    ss << "    halt\n";
                    ss << "  end\n";
                    ss << "  set_standard_digital_out(0, True)  # CN6.2 Laser Gate ON (at cruise speed)\n";
                } else {
                    ss << "  set_standard_digital_out(0, False) # CN6.2 Laser Gate OFF (before decel)\n";
                }
                currentGateState = wantGate;
            }

            double vMps = std::clamp(wp.feedMmS * 0.001, 0.015, 0.500);
            if (wp.phase == WaypointPhase::AirRapid) {
                const auto& q = wp.verifiedJoints.q;
                ss << "  movej([" << q[0] << ", " << q[1] << ", " << q[2] << ", "
                   << q[3] << ", " << q[4] << ", " << q[5]
                   << "], a=1.20, v=0.85) # AIR_RAPID\n";
            } else {
                Mat4 T_bf = Ur12eKinematicsAndCollision::forwardKinematics(wp.verifiedJoints, prof);
                auto urp  = T_bf.toUrPose();
                double blendR = (wp.phase == WaypointPhase::LaserCruise) ? 0.003 : 0.001;
                ss << "  movel(p[" << urp[0] << ", " << urp[1] << ", " << urp[2] << ", "
                   << urp[3] << ", " << urp[4] << ", " << urp[5]
                   << "], a=1.60, v=" << std::setprecision(4) << vMps << std::setprecision(5)
                   << ", r=" << std::setprecision(3) << blendR << std::setprecision(5)
                   << ") # " << waypointPhaseName(wp.phase) << "\n";
            }
        }

        ss << "\n  # Guaranteed fail-closed shutdown + 220ms downdraft fume-purge delay before visor open\n";
        ss << "  set_standard_digital_out(0, False)\n";
        ss << "  set_standard_digital_out(2, False)\n";
        ss << "  sleep(0.22)\n";
        ss << "end\n";
        return ss.str();
    }

    // Closed-Loop Zap -> Re-Scan Verify -> Micro-Touchup Physics Simulator & QA Audit Writer
    static void simulatePassAblationOnCloud(
        std::vector<PlyVertexRGBA>& rawScan,
        const Mat4& T_base_scanner,
        const ProductionSchedule& sched,
        double scanWidthMm,
        double tableZ,
        int passIteration)
    {
        if (sched.dryRunRedGuide || sched.waypoints.empty() || rawScan.empty()) return;

        // Collect all active LASER_CRUISE segments
        struct CruiseSeg { Vec3 a; Vec3 b; Vec3 nrm; };
        std::vector<CruiseSeg> segs;
        for (size_t i = 0; i < sched.waypoints.size(); ++i) {
            const auto& w = sched.waypoints[i];
            if (w.phase != WaypointPhase::LaserCruise || !w.laserGateOn) continue;
            if (i > 0 && sched.waypoints[i - 1].phase == WaypointPhase::LaserCruise &&
                sched.waypoints[i - 1].executionOrderPass == w.executionOrderPass) {
                segs.push_back({sched.waypoints[i - 1].targetPt, w.targetPt, w.surfaceNormal});
            } else {
                segs.push_back({w.targetPt, w.targetPt, w.surfaceNormal});
            }
        }
        if (segs.empty()) return;

        // Effective ablation footprint radius (galvo half-width + thermal plume fringe)
        const double swathRadiusM = std::max(0.014, (scanWidthMm * 0.001) * 0.56);
        const double swathR2      = swathRadiusM * swathRadiusM;

        #pragma omp parallel for schedule(static)
        for (long long idx = 0; idx < (long long)rawScan.size(); ++idx) {
            auto& v = rawScan[size_t(idx)];
            Vec3 p = T_base_scanner.transformPoint({v.x, v.y, v.z});
            if (p.z <= tableZ + 0.006) continue;
            Vec3 n = T_base_scanner.transformVector({v.nx, v.ny, v.nz}).normalized();

            bool hitByBeam = false;
            for (const auto& s : segs) {
                if (n.dot(s.nrm) < 0.72) continue;
                Vec3 ab = s.b - s.a;
                double len2 = ab.dot(ab);
                double d2 = 0.0;
                if (len2 < 1e-10) {
                    Vec3 dp = p - s.a;
                    d2 = dp.dot(dp);
                } else {
                    double t = std::clamp((p - s.a).dot(ab) / len2, 0.0, 1.0);
                    Vec3 proj = s.a + ab * t;
                    Vec3 dp = p - proj;
                    d2 = dp.dot(dp);
                }
                if (d2 <= swathR2) {
                    hitByBeam = true;
                    break;
                }
            }
            if (!hitByBeam) continue;

            // Physical fluence model:
            // Pass 1 strips ~91% of rust/grease/grime cleanly to bright steel, while localized thick baked-on
            // oxide/grease pockets (~8-9% of area) thin down to a residual stain requiring Touchup Pass 2!
            double pocketWave = std::sin(p.x * 78.0 + 0.4) * std::cos(p.y * 78.0 - 0.3);
            double luma = 0.299 * v.r + 0.587 * v.g + 0.114 * v.b;
            bool heavyPocket = (passIteration == 1) && (pocketWave > 0.62) &&
                               ((v.r > 150 && (int(v.r) - int(v.b)) > 90) || luma < 45.0);

            if (heavyPocket) {
                // Partially ablated stubborn island -> triggers compact Touchup Pass 2 on Verify!
                if (luma < 45.0) {
                    v.r = 48; v.g = 42; v.b = 28; v.a = 48; // Residual baked grease spot
                } else {
                    v.r = 152; v.g = 74; v.b = 48; v.a = 102; // Residual deep oxide pit
                }
            } else {
                // Clean bare machined steel substrate!
                v.r = 184; v.g = 188; v.b = 192; v.a = 198;
            }
        }
    }

    static void writeQaAuditJson(
        const std::string& outPath,
        const std::string& sceneName,
        const std::string& robotId,
        const ProductionSchedule& sched,
        const VerifyTouchupAudit& qa)
    {
        std::ofstream ofs(outPath, std::ios::binary | std::ios::trunc);
        if (!ofs) return;
        auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        char tbuf[64]{};
#ifdef _WIN32
        std::tm tmBuf{};
        localtime_s(&tmBuf, &now);
        std::strftime(tbuf, sizeof(tbuf), "%Y-%m-%dT%H:%M:%S", &tmBuf);
#else
        std::tm tmBuf{};
        localtime_r(&now, &tmBuf);
        std::strftime(tbuf, sizeof(tbuf), "%Y-%m-%dT%H:%M:%S", &tmBuf);
#endif
        ofs << std::fixed << std::setprecision(2)
            << "{\n"
            << "  \"timestamp\": \"" << tbuf << "\",\n"
            << "  \"scene\": \"" << sceneName << "\",\n"
            << "  \"robot_id\": \"" << robotId << "\",\n"
            << "  \"recipe_id\": \"" << sched.recipe.id << "\",\n"
            << "  \"execution_mode\": \"" << (sched.dryRunRedGuide ? "dry_run_red" : "live") << "\",\n"
            << "  \"pass_iteration\": " << qa.passIteration << ",\n"
            << "  \"max_allowed_passes\": " << qa.maxAllowedPasses << ",\n"
            << "  \"baseline_dirty_points\": " << qa.baselineDirtyPoints << ",\n"
            << "  \"remaining_dirty_points\": " << qa.remainingDirtyPoints << ",\n"
            << "  \"cleanliness_pct\": " << qa.cleanlinessPct << ",\n"
            << "  \"verified_clean\": " << (qa.verifiedClean ? "true" : "false") << ",\n"
            << "  \"verdict\": \"" << qa.cycleVerdict << "\",\n"
            << "  \"max_in_pass_joint_jump_deg\": " << sched.maxInPassJointJumpDeg << ",\n"
            << "  \"estimated_cycle_sec\": " << sched.estimatedCycleSec << "\n"
            << "}\n";
    }
};

} // namespace bigboi
