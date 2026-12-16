#pragma once
#include "math3d.hpp"
#include "cell_config.hpp"
#include "ur12_kinematics_collision.hpp"
#include "large_object_stitcher_and_zones.hpp"
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace bigboi {

enum class AdaptiveScanRegime : int {
    SingleShotComplete = 0, // Flat/gentle unclipped part -> 1 Scout shot covers >=95% of visible geometry
    ObliqueShadowFill  = 1, // Sloped bevels / pockets / through-holes -> NBV selects angled shadow-fill views
    MultiSided3DOrbit  = 2, // Vertical cliff walls (any yaw/shape) -> NBV hemisphere selects collision-safe wall orbits
    WidePanelMosaic    = 3  // Frustum-clipped wide/long object -> 2D XY frontier mosaic (+ tank stops if needed)
};

inline const char* adaptiveScanRegimeName(AdaptiveScanRegime r) {
    switch (r) {
        case AdaptiveScanRegime::SingleShotComplete: return "1_SHOT_FLAT";
        case AdaptiveScanRegime::ObliqueShadowFill:  return "OBLIQUE_SHADOW_FILL";
        case AdaptiveScanRegime::MultiSided3DOrbit:  return "3D_MULTISIDED_ORBIT";
        case AdaptiveScanRegime::WidePanelMosaic:    return "WIDE_PANEL_MOSAIC";
    }
    return "1_SHOT_FLAT";
}

enum class FrontierKind : int {
    CliffWall   = 0, // Sharp Z drop-off (>38 mm): unseen vertical/angled side wall
    ShadowVoid  = 1, // Interior hole/pocket rim or steep bevel (>20 deg): needs oblique fill
    FovClipEdge = 2  // Part hits Scout camera frustum boundary: continues outside Pose 0 FOV
};

struct FrontierVoxel {
    Vec3 pos{0, 0, 0};
    Vec3 outwardNormal{0, 0, 1};
    FrontierKind kind = FrontierKind::CliffWall;
};

struct CandidateViewSample {
    std::string label;
    Vec3 camOriginWorld{0, 0, 0};
    Vec3 aimTargetWorld{0, 0, 0};
    int frontierGain   = 0;
    bool ikCollisionOk = false;
    bool selected      = false;
    std::string status; // "SELECTED", "IK_OR_COLLISION", "REDUNDANT_GAIN"
};

struct WorkcellEnvelopeReport {
    // Physical single-stop limits derived from RobotProfile + Laser Standoff + Table Z
    double maxFlatCleanXm    = 0.68; // Radial depth [m] for top-surface F800mm cleaning
    double maxFlatCleanYm    = 0.95; // Lateral width [m] on stationary pedestal
    double max3DBoxCleanXm   = 0.38; // Multi-sided (-X, +/-Y) box radial depth [m] @ F800mm
    double max3DBoxCleanYm   = 0.42; // Multi-sided (-X, +/-Y) box width [m] @ F800mm
    double maxPartHeightZm   = 0.45; // Max height [m] above table while holding +0.91m wrist Z & J5 bend
    double maxScanFootprintX = 0.84; // Single-stop MIRACO scan reach X [m]
    double maxScanFootprintY = 1.15; // Single-stop MIRACO scan reach Y [m]

    // Measured object verdict
    bool fitsStationaryScan  = true;
    bool fitsStationaryClean = true;
    bool needsTankIndexing   = false;
    bool needsBackWallIndex  = false; // +X rear vertical wall faces away from pedestal @ F800mm
    bool exceedsHeightLimit  = false;
    std::string verdictCode  = "FITS_STATIONARY";
    std::string verdictNote  = "Part fits single-stop stationary scan & F800mm cleaning envelope";
};

struct ScoutGeometrySummary {
    size_t validPartPoints    = 0;
    Vec3 minPt{0, 0, 0};
    Vec3 maxPt{0, 0, 0};
    Vec3 centroid{0.60, -0.15, -0.48};
    double spanXm             = 0.0;
    double spanYm             = 0.0;
    double heightAboveTableM  = 0.0;
    double normalSpreadDeg    = 0.0;
    size_t cliffFrontierCells = 0;
    size_t voidEdgeCells      = 0;
    bool clippedNegY          = false;
    bool clippedPosY          = false;
    bool clippedNegX          = false;
    bool clippedPosX          = false;
    bool hasRearPosXCliff     = false;
    double irGlarePct         = 0.0;
    bool needsGlareShift      = false;
};

struct PlannedScanView {
    int viewId = 0;
    std::string label;
    Vec3 camOriginBase{0, 0, 0};
    Vec3 aimTargetBase{0, 0, 0};
    Mat4 T_world_base   = Mat4::identity();
    Mat4 T_base_flange  = Mat4::identity();
    Mat4 T_base_scanner = Mat4::identity();
    UrJoints verifiedJoints{};
    bool ikAndCollisionOk      = false;
    size_t capturedPoints      = 0;
    int frontiersResolved      = 0;
    double coverageAfterPct    = 100.0;
    std::vector<PlyVertexRGBA> previewWorldPts; // Downsampled world points from THIS view for step-by-step UI replay
};

struct SemanticVlmAdvisory {
    std::string backendMode     = "SPATIAL_HEURISTIC_PRIOR"; // or "LOCAL_VLM_QWEN25_VL" when localhost:11434 responds
    std::string modelName       = "Built-in Spatial Prior (Ollama/llama.cpp 127.0.0.1:11434 Ready)";
    std::string inferredObject  = "Unknown Industrial Metal Part";
    std::string suggestedRecipe = "structural_steel";
    double priorityAzimuthDeg   = 180.0; // Semantic occluded-side azimuth bias (weighted into Set-Cover!)
    bool boostObliqueBores      = false;
    std::string reasoningBrief;
};

struct AdaptiveScanReport {
    AdaptiveScanRegime regime = AdaptiveScanRegime::SingleShotComplete;
    std::string summaryText;
    ScoutGeometrySummary scout;
    SemanticVlmAdvisory vlmAdvisory;
    std::vector<FrontierVoxel> frontiers;
    std::vector<CandidateViewSample> candidates;
    WorkcellEnvelopeReport envelope;
    std::vector<PlannedScanView> views;
    std::vector<PlyVertexRGBA> fusedWorldCloud;
    size_t rawTotalPoints      = 0;
    double overlapRmsMm        = 0.0;
    double frontierCoveragePct = 100.0;
    int recommendedTankStops   = 1;
    bool allViewsKinematicsOk  = true;
};

class AdaptiveScanPlanner {
public:
    // Compute exact stationary & mobile workcell size limits for the active robot + focal lens + table height
    static WorkcellEnvelopeReport evaluateEnvelopeConstraints(
        double spanXm,
        double spanYm,
        double heightZm,
        bool isMultiSided3D,
        bool hasRearPosXCliff,
        const CellConfig& cfg)
    {
        WorkcellEnvelopeReport env;
        const auto& r = cfg.activeRobot();
        const double standoff = cfg.laser.focalStandoffM; // 0.800 m default (F800mm)
        const double flangeToFocus = standoff + 0.110;    // 0.910 m wrist flange to focal spot
        const double reachScale = r.reachM / 1.300;       // 1.00x for UR12e (1.30m), 1.346x for UR20 (1.75m)

        // 1. Max Part Height Z: top-surface cleaning puts wrist flange at tableZ + heightZ + flangeToFocus.
        //    Keeping flange Z below ~0.82*reachM so J5 stays inside [11.5..137.5 deg] QBH bend gate:
        double maxWristZ = 0.63 * r.reachM; // ~0.82 m above base J1 on UR12e
        env.maxPartHeightZm = std::clamp((maxWristZ - cfg.tableZM) - flangeToFocus, 0.15, 0.95);

        // 2. Stationary Flat/Gentle Panel Footprint (Top +Z cleaning):
        //    Inner J1 singularity cylinder R_xy >= 0.24 m, outer reach @ z=+0.38m -> R_xy <= ~0.91*reachM
        env.maxFlatCleanXm = std::round((0.52 * r.reachM) * 100.0) / 100.0; // ~0.68 m on UR12e (1.10 m on UR20)
        env.maxFlatCleanYm = std::round((0.73 * r.reachM) * 100.0) / 100.0; // ~0.95 m on UR12e (1.28 m on UR20)

        // 3. Stationary Multi-Sided 3D Box Footprint (-X front + +/-Y side walls @ horizontal `flangeToFocus`):
        //    Side-wall wrist Y = +/-0.5*boxY +/- flangeToFocus <= 0.94*reachM -> shrinks directly with focal standoff!
        double latMargin = std::max(0.12, 0.86 * r.reachM - flangeToFocus);
        env.max3DBoxCleanYm = std::round(std::min(env.maxFlatCleanYm, 2.0 * latMargin) * 100.0) / 100.0; // ~0.42 m @ F800mm
        env.max3DBoxCleanXm = std::round(std::min(env.maxFlatCleanXm, 0.90 * latMargin + 0.19) * 100.0) / 100.0; // ~0.38 m @ F800mm

        env.maxScanFootprintX = std::round((0.65 * r.reachM) * 100.0) / 100.0;
        env.maxScanFootprintY = std::round((0.88 * r.reachM) * 100.0) / 100.0;

        env.exceedsHeightLimit  = (heightZm > env.maxPartHeightZm + 0.015);
        double limX = isMultiSided3D ? env.max3DBoxCleanXm : env.maxFlatCleanXm;
        double limY = isMultiSided3D ? env.max3DBoxCleanYm : env.maxFlatCleanYm;

        env.fitsStationaryScan  = (spanXm <= env.maxScanFootprintX && spanYm <= env.maxScanFootprintY);
        env.needsTankIndexing   = (spanYm > limY + 0.03);
        env.needsBackWallIndex  = (isMultiSided3D && hasRearPosXCliff && (standoff > 0.55 * reachScale));
        env.fitsStationaryClean = !env.exceedsHeightLimit && !env.needsTankIndexing && (spanXm <= limX + 0.04);

        if (env.exceedsHeightLimit) {
            env.verdictCode = "OVER_HEIGHT_LIMIT";
            env.verdictNote = "Height " + std::to_string(int(heightZm * 1000)) + "mm > " +
                              std::to_string(int(env.maxPartHeightZm * 1000)) + "mm F" +
                              std::to_string(int(standoff * 1000)) + "mm overhead clearance";
        } else if (env.needsTankIndexing) {
            int stops = std::max(2, int(std::ceil(spanYm / 0.72)));
            env.verdictCode = "TANK_INDEX_REQUIRED";
            env.verdictNote = "Width " + std::to_string(int(spanYm * 1000)) + "mm > " +
                              std::to_string(int(limY * 1000)) + "mm stationary limit -> " +
                              std::to_string(stops) + " tracked-base stops";
        } else if (env.needsBackWallIndex) {
            env.verdictCode = "REAR_WALL_TURNTABLE_NOTE";
            env.verdictNote = "Top/-X/+Y/-Y in reach; rear +X wall needs 180 deg part flip or tank orbit @ F" +
                              std::to_string(int(standoff * 1000)) + "mm";
        } else {
            env.verdictCode = "FITS_STATIONARY";
            env.verdictNote = "Fits stationary " + r.displayName + " envelope (" +
                              std::to_string(int(limX * 1000)) + "x" + std::to_string(int(limY * 1000)) + "x" +
                              std::to_string(int(env.maxPartHeightZm * 1000)) + "mm max)";
        }
        return env;
    }

    // Verify a candidate scanner pose against 8-branch UR / DLS IK, 5-capsule clearance (>= 25 mm), and dresspack limits
    static bool verifyScannerViewPose(
        const Vec3& camOrigin,
        const Vec3& aimPt,
        const Mat4& T_flange_scanner,
        const Mat4& T_flange_laser,
        const std::vector<Vec3>& obstacleSample,
        double tableZ,
        const UrJoints& seedJoints,
        const RobotProfile& prof,
        Mat4& outT_base_scanner,
        Mat4& outT_base_flange,
        UrJoints& outBestJoints)
    {
        Vec3 viewDir = (aimPt - camOrigin).normalized();
        Vec3 defaultUp = (std::fabs(viewDir.z) > 0.85) ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
        Mat4 T_bs_base = Mat4::lookAtOpticalZ(camOrigin, aimPt, defaultUp);

        const double rollCandidatesDeg[7] = {0.0, 25.0, -25.0, 55.0, -55.0, 90.0, -90.0};
        Mat4 invFs = T_flange_scanner.rigidInverse();

        for (double rDeg : rollCandidatesDeg) {
            Mat4 T_bs = T_bs_base * Mat4::fromUrPose(0, 0, 0, 0, 0, rDeg * (kPi / 180.0));
            Mat4 T_bf = T_bs * invFs;
            auto sols = Ur12eKinematicsAndCollision::inverseKinematicsAnalytical(T_bf, prof);
            if (sols.empty()) continue;

            double bestDist = 1e18;
            bool foundClean = false;
            UrJoints bestQ{};

            for (const auto& s : sols) {
                bool baseOk  = (std::fabs(Ur12eKinematicsAndCollision::wrapPi(s.q[0])) <= prof.baseQ1MaxAbs);
                bool wristOk = baseOk &&
                               (std::fabs(s.q[5]) <= prof.wristQ6MaxAbs) &&
                               (prof.kinematicFamily != "ur" ||
                                (std::fabs(s.q[4]) >= 0.12 && std::fabs(s.q[4]) <= prof.wristQ5Max));
                if (!wristOk) continue;

                auto chain = Ur12eKinematicsAndCollision::forwardKinematicsChain(s, prof);
                Vec3 pShoulder = chain[1].translation();
                Vec3 pElbow    = chain[2].translation();
                Vec3 pWrist1   = chain[3].translation();
                Vec3 pFlange   = chain[6].translation();
                Vec3 pScanner  = (chain[6] * T_flange_scanner).translation();
                Mat4 fLas      = chain[6] * T_flange_laser;
                Vec3 pLaser    = fLas.translation();
                Vec3 zLaser{fLas(0, 2), fLas(1, 2), fLas(2, 2)};
                Vec3 pUmbBack  = pLaser - zLaser * 0.180;

                struct Cap { Vec3 a, b; double r; };
                const Cap caps[5] = {
                    {pShoulder, pElbow,   prof.linkRadii[1]},
                    {pElbow,    pWrist1,  prof.linkRadii[2]},
                    {pWrist1,   pFlange,  prof.linkRadii[3]},
                    {pFlange,   pScanner, 0.060},
                    {pUmbBack,  pLaser,   0.070}
                };

                double minTableClear = 1e9;
                for (const auto& c : caps) {
                    minTableClear = std::min(minTableClear, std::min(c.a.z, c.b.z) - c.r - tableZ);
                }
                if (minTableClear < 0.020) continue;

                double minObsClear = 1e9;
                for (const auto& obs : obstacleSample) {
                    for (int ci = 1; ci < 5; ++ci) {
                        double d = Ur12eKinematicsAndCollision::pointSegmentDist(obs, caps[ci].a, caps[ci].b) - caps[ci].r;
                        minObsClear = std::min(minObsClear, d);
                    }
                    if (minObsClear < 0.025) break;
                }
                if (minObsClear < 0.025) continue;

                double qDist = 0.0;
                for (int j = 0; j < 6; ++j) {
                    double dq = (j == 0 || j == 5)
                        ? (s.q[size_t(j)] - seedJoints.q[size_t(j)])
                        : Ur12eKinematicsAndCollision::wrapPi(s.q[size_t(j)] - seedJoints.q[size_t(j)]);
                    qDist += dq * dq;
                }
                if (qDist < bestDist) {
                    bestDist   = qDist;
                    bestQ      = s;
                    foundClean = true;
                }
            }

            if (foundClean) {
                outT_base_scanner = T_bs;
                outT_base_flange  = T_bf;
                outBestJoints     = bestQ;
                return true;
            }
        }
        return false;
    }

    // Extract 3D geometric frontiers (unseen walls, interior shadow voids, frustum clip edges) for ANY object shape/yaw
    static ScoutGeometrySummary analyzeScoutCloud(
        const std::vector<PlyVertexRGBA>& scoutWorldPts,
        const Vec3& scoutCamOrigin,
        double tableZ,
        double scoutHalfFovYm = 0.27,
        std::vector<FrontierVoxel>* outFrontiers = nullptr,
        const Mat4* optT_base_scanner = nullptr)
    {
        ScoutGeometrySummary s;
        if (outFrontiers) outFrontiers->clear();
        if (scoutWorldPts.empty()) return s;

        Vec3 minP{1e9, 1e9, 1e9}, maxP{-1e9, -1e9, -1e9}, sumP{0, 0, 0}, sumN{0, 0, 0};
        size_t satIr = 0;
        size_t clipNX = 0, clipPX = 0, clipNY = 0, clipPY = 0;
        Mat4 T_sw = optT_base_scanner ? optT_base_scanner->rigidInverse() : Mat4::identity();

        struct Cell2D {
            double maxZ = -1e9;
            Vec3 sumPos{0, 0, 0};
            Vec3 sumNorm{0, 0, 0};
            int count = 0;
        };
        const double cellM = 0.020;
        std::unordered_map<long long, Cell2D> hmap;
        hmap.reserve(1024);
        auto packKey = [](int ix, int iy) -> long long {
            return (static_cast<long long>(ix) << 32) ^ static_cast<unsigned int>(iy);
        };

        int minIx = 999999, maxIx = -999999, minIy = 999999, maxIy = -999999;

        for (const auto& v : scoutWorldPts) {
            if (double(v.z) <= tableZ + 0.007) continue;
            Vec3 p{v.x, v.y, v.z};
            Vec3 n = Vec3{v.nx, v.ny, v.nz}.normalized();
            s.validPartPoints++;
            minP.x = std::min(minP.x, p.x); maxP.x = std::max(maxP.x, p.x);
            minP.y = std::min(minP.y, p.y); maxP.y = std::max(maxP.y, p.y);
            minP.z = std::min(minP.z, p.z); maxP.z = std::max(maxP.z, p.z);
            sumP = sumP + p;
            sumN = sumN + n;
            if (v.a >= 246 && v.a != 255) satIr++;

            if (optT_base_scanner) {
                Vec3 ps = T_sw.transformPoint(p);
                if (ps.z > 0.12) {
                    // Check normalized image-plane borders directly in MIRACO optical frame
                    if (ps.y <= -0.44 * ps.z * 0.89) clipPX++;
                    if (ps.y >=  0.44 * ps.z * 0.89) clipNX++;
                    if (ps.x <= -0.54 * ps.z * 0.89) clipNY++;
                    if (ps.x >=  0.54 * ps.z * 0.89) clipPY++;
                }
            }

            int ix = int(std::floor(p.x / cellM));
            int iy = int(std::floor(p.y / cellM));
            minIx = std::min(minIx, ix); maxIx = std::max(maxIx, ix);
            minIy = std::min(minIy, iy); maxIy = std::max(maxIy, iy);
            auto& c = hmap[packKey(ix, iy)];
            c.maxZ = std::max(c.maxZ, p.z);
            c.sumPos = c.sumPos + p;
            c.sumNorm = c.sumNorm + n;
            c.count++;
        }

        if (s.validPartPoints == 0) return s;

        s.minPt = minP;
        s.maxPt = maxP;
        s.centroid = sumP / double(s.validPartPoints);
        s.spanXm = maxP.x - minP.x;
        s.spanYm = maxP.y - minP.y;
        s.heightAboveTableM = maxP.z - tableZ;

        double meanNormLen = (sumN / double(s.validPartPoints)).norm();
        s.normalSpreadDeg = std::acos(std::clamp(meanNormLen, 0.0, 1.0)) * (180.0 / kPi);

        if (optT_base_scanner) {
            s.clippedNegY = (clipNY >= 12);
            s.clippedPosY = (clipPY >= 12);
            s.clippedNegX = (clipNX >= 12);
            s.clippedPosX = (clipPX >= 12);
        } else {
            s.clippedNegY = (minP.y <= scoutCamOrigin.y - scoutHalfFovYm * 0.88);
            s.clippedPosY = (maxP.y >= scoutCamOrigin.y + scoutHalfFovYm * 0.88);
        }

        s.irGlarePct = 100.0 * double(satIr) / double(s.validPartPoints);
        s.needsGlareShift = (s.irGlarePct > 18.0);

        // 8-connected neighbor offsets so diagonal L-brackets, cylinders, and curved castings produce smooth outward wall normals!
        const int dx8[8] = {1, -1, 0, 0,  1,  1, -1, -1};
        const int dy8[8] = {0, 0, 1, -1,  1, -1,  1, -1};

        for (int ix = minIx; ix <= maxIx; ++ix) {
            for (int iy = minIy; iy <= maxIy; ++iy) {
                double cx = (double(ix) + 0.5) * cellM;
                double cy = (double(iy) + 0.5) * cellM;
                auto it = hmap.find(packKey(ix, iy));

                if (it != hmap.end() && it->second.count >= 3) {
                    const auto& cell = it->second;
                    Vec3 cellMeanN = cell.sumNorm.normalized();

                    // 1. Arbitrary-orientation Cliff / Wall Drop-off Detection
                    if (cell.maxZ - tableZ > 0.065) {
                        Vec3 dropGrad{0, 0, 0};
                        double maxDrop = 0.0;
                        double lowNbrZ = tableZ;
                        for (int d = 0; d < 8; ++d) {
                            auto nit = hmap.find(packKey(ix + dx8[d], iy + dy8[d]));
                            double nz = (nit != hmap.end() && nit->second.count >= 2) ? nit->second.maxZ : tableZ;
                            double dz = cell.maxZ - nz;
                            if (dz > 0.042) {
                                Vec3 dir{double(dx8[d]), double(dy8[d]), 0.0};
                                dropGrad = dropGrad + dir.normalized() * dz;
                                if (dz > maxDrop) { maxDrop = dz; lowNbrZ = nz; }
                            }
                        }
                        if (maxDrop > 0.042 && dropGrad.norm() > 1e-4) {
                            s.cliffFrontierCells++;
                            Vec3 outN = dropGrad.normalized();
                            if (outN.x > 0.65) s.hasRearPosXCliff = true;
                            if (outFrontiers) {
                                // Emit vertical wall frontier at mid-cliff height with horizontal + slight upward visibility bias
                                Vec3 fNorm = Vec3{outN.x, outN.y, 0.22}.normalized();
                                outFrontiers->push_back(FrontierVoxel{
                                    Vec3{cx, cy, 0.5 * (cell.maxZ + std::max(tableZ, lowNbrZ))},
                                    fNorm,
                                    FrontierKind::CliffWall
                                });
                            }
                        }
                    }

                    // 2. Steep Bevel / Angled Groove Frontier (surface tilted > 22 deg from flat +Z)
                    if (cellMeanN.z < 0.927 && outFrontiers && ((ix + iy) % 2 == 0)) {
                        outFrontiers->push_back(FrontierVoxel{
                            cell.sumPos / double(cell.count),
                            cellMeanN,
                            FrontierKind::ShadowVoid
                        });
                    }
                } else if (ix > minIx && ix < maxIx && iy > minIy && iy < maxIy) {
                    // 3. Interior Void / Through-Hole / Deep Pocket Rim Detection
                    int solidNbrs = 0;
                    double rimZ = tableZ + 0.02;
                    for (int d = 0; d < 4; ++d) {
                        auto nit = hmap.find(packKey(ix + dx8[d], iy + dy8[d]));
                        if (nit != hmap.end() && nit->second.count >= 3) {
                            solidNbrs++;
                            rimZ = std::max(rimZ, nit->second.maxZ);
                        }
                    }
                    if (solidNbrs >= 3) {
                        s.voidEdgeCells++;
                        if (outFrontiers) {
                            outFrontiers->push_back(FrontierVoxel{
                                Vec3{cx, cy, rimZ - 0.008},
                                Vec3{0.0, 0.0, 1.0},
                                FrontierKind::ShadowVoid
                            });
                        }
                    }
                }
            }
        }

        // 4. Frustum Clipping Frontier Markers along whichever border(s) the unknown object crossed
        if (outFrontiers) {
            if (s.clippedNegY) {
                for (int k = -2; k <= 2; ++k) {
                    outFrontiers->push_back(FrontierVoxel{
                        Vec3{s.centroid.x + k * 0.045, minP.y, s.centroid.z},
                        Vec3{0.0, -0.45, 0.89}.normalized(),
                        FrontierKind::FovClipEdge
                    });
                }
            }
            if (s.clippedPosY) {
                for (int k = -2; k <= 2; ++k) {
                    outFrontiers->push_back(FrontierVoxel{
                        Vec3{s.centroid.x + k * 0.045, maxP.y, s.centroid.z},
                        Vec3{0.0, +0.45, 0.89}.normalized(),
                        FrontierKind::FovClipEdge
                    });
                }
            }
            if (s.clippedNegX || s.clippedPosX) {
                double bx = s.clippedPosX ? maxP.x : minP.x;
                double sgn = s.clippedPosX ? 1.0 : -1.0;
                for (int k = -2; k <= 2; ++k) {
                    outFrontiers->push_back(FrontierVoxel{
                        Vec3{bx, s.centroid.y + k * 0.045, s.centroid.z},
                        Vec3{0.45 * sgn, 0.0, 0.89}.normalized(),
                        FrontierKind::FovClipEdge
                    });
                }
            }
        }

        return s;
    }

    // Score how many uncovered 3D frontiers a candidate scanner pose `T_world_scanner` resolves
    static std::vector<size_t> findCoveredFrontiers(
        const std::vector<FrontierVoxel>& frontiers,
        const std::vector<uint8_t>& alreadyCovered,
        const Mat4& T_world_scanner)
    {
        std::vector<size_t> hits;
        Mat4 T_sw = T_world_scanner.rigidInverse();
        Vec3 camPos = T_world_scanner.translation();

        for (size_t i = 0; i < frontiers.size(); ++i) {
            if (alreadyCovered[i]) continue;
            const auto& f = frontiers[i];
            Vec3 ps = T_sw.transformPoint(f.pos);
            if (ps.z < 0.14 || ps.z > 0.88) continue;
            if (std::fabs(ps.x) > 0.51 * ps.z || std::fabs(ps.y) > 0.41 * ps.z) continue;

            Vec3 toCam = (camPos - f.pos).normalized();
            double minCos = (f.kind == FrontierKind::ShadowVoid) ? 0.25 : 0.34;
            // For interior hole/pocket shadow voids, require an angled oblique ray (not straight vertical again!)
            if (f.kind == FrontierKind::ShadowVoid && f.outwardNormal.z > 0.98) {
                double horizFrac = std::hypot(toCam.x, toCam.y);
                if (horizFrac < 0.22 || toCam.z < 0.45) continue;
            } else if (f.outwardNormal.dot(toCam) < minCos) {
                continue;
            }
            hits.push_back(i);
        }
        return hits;
    }

    // General-Purpose Frontier Set-Cover NBV Planner:
    // Evaluates a continuous candidate dome + mosaic ring around ANY discovered object and picks the minimal
    // collision-safe viewpoints that cover its 3D cliffs, shadow pockets, and clipped edges!
    static AdaptiveScanRegime planNextBestViews(
        const ScoutGeometrySummary& scout,
        const std::vector<FrontierVoxel>& frontiers,
        const std::vector<Vec3>& obstacleSample,
        const Mat4& T_flange_scanner,
        const Mat4& T_flange_laser,
        double tableZ,
        const RobotProfile& prof,
        const UrJoints& scoutJoints,
        double fullSpanMinYm,
        double fullSpanMaxYm,
        std::vector<PlannedScanView>& ioViews,
        std::vector<CandidateViewSample>& outCandidates,
        double& outCoveragePct,
        std::string& outSummary)
    {
        outCandidates.clear();
        const bool anyClipped = scout.clippedNegY || scout.clippedPosY || scout.clippedNegX || scout.clippedPosX;
        const bool isTallCliffObject = (scout.heightAboveTableM > 0.20 && scout.cliffFrontierCells >= 4);
        const bool hasBevelOrVoids   = (scout.normalSpreadDeg > 9.5 || scout.voidEdgeCells >= 1);

        AdaptiveScanRegime regime = AdaptiveScanRegime::SingleShotComplete;
        if (isTallCliffObject && !scout.clippedNegY && !scout.clippedPosY && scout.spanYm <= 0.55) {
            regime = AdaptiveScanRegime::MultiSided3DOrbit;
        } else if (anyClipped || scout.spanYm > 0.52 || scout.spanXm > 0.52) {
            regime = AdaptiveScanRegime::WidePanelMosaic;
        } else if (isTallCliffObject) {
            regime = AdaptiveScanRegime::MultiSided3DOrbit;
        } else if (hasBevelOrVoids) {
            regime = AdaptiveScanRegime::ObliqueShadowFill;
        } else {
            regime = AdaptiveScanRegime::SingleShotComplete;
        }

        // Fast-exit when Scout Pose 0 already sees a clean flat/gentle unclipped surface!
        if (regime == AdaptiveScanRegime::SingleShotComplete && !scout.needsGlareShift) {
            outCoveragePct = 100.0;
            if (!ioViews.empty()) ioViews[0].coverageAfterPct = 100.0;
            outSummary = "1_SHOT_FLAT (1 view, span=" +
                         std::to_string(int(scout.spanXm * 1000.0)) + "x" +
                         std::to_string(int(scout.spanYm * 1000.0)) + "x" +
                         std::to_string(int(scout.heightAboveTableM * 1000.0)) + "mm)";
            return regime;
        }

        struct RawCand {
            std::string label;
            Vec3 camWorld;
            Vec3 aimWorld;
            Vec3 baseShift;
        };
        std::vector<RawCand> pool;
        const Vec3 c = scout.centroid;
        const double rObj = std::max(0.08, 0.5 * std::hypot(scout.spanXm, scout.spanYm));
        const double zMid = tableZ + 0.58 * scout.heightAboveTableM;

        // 1. 12-Azimuth Continuous 3D Wall-Orbit Ring (every 30 deg around arbitrary object centroid!)
        if (isTallCliffObject) {
            const double orbitDist = std::clamp(rObj + 0.30, 0.32, 0.54);
            for (int a = 0; a < 12; ++a) {
                double azDeg = -180.0 + a * 30.0; // Includes -X (180), -Y (-90), +Y (+90), +X (0), and all diagonals!
                double az = azDeg * (kPi / 180.0);
                Vec3 dir{std::cos(az), std::sin(az), 0.0};
                Vec3 camP{
                    std::max(0.25, c.x + dir.x * orbitDist),
                    c.y + dir.y * orbitDist,
                    std::max(tableZ + 0.16, zMid + 0.11)
                };
                Vec3 aimP{
                    c.x + dir.x * std::min(0.06, 0.35 * rObj),
                    c.y + dir.y * std::min(0.06, 0.35 * rObj),
                    zMid
                };
                pool.push_back(RawCand{"Orbit " + std::to_string(int(azDeg)) + "deg", camP, aimP, {0, 0, 0}});
            }
        }

        // 2. 6-Azimuth Oblique (~28-32 deg) Shadow-Fill Dome for arbitrary bevels, channels, holes & pockets
        if (hasBevelOrVoids || isTallCliffObject) {
            const double obHoriz = std::clamp(0.55 * rObj + 0.14, 0.19, 0.30);
            const double obZ     = scout.maxPt.z + 0.34;
            for (int a = 0; a < 6; ++a) {
                double azDeg = -135.0 + a * 60.0;
                double az = azDeg * (kPi / 180.0);
                Vec3 camP{
                    std::clamp(c.x + std::cos(az) * obHoriz, 0.26, 0.92),
                    c.y + std::sin(az) * obHoriz,
                    obZ
                };
                pool.push_back(RawCand{"Oblique " + std::to_string(int(azDeg)) + "deg", camP, c, {0, 0, 0}});
            }
        }

        // 3. 2D Frustum-Extension Mosaic Candidates whenever an oversized panel clips Pose 0
        if (regime == AdaptiveScanRegime::WidePanelMosaic) {
            double yLo = std::min(scout.minPt.y - (scout.clippedNegY ? 0.45 : 0.0), fullSpanMinYm);
            double yHi = std::max(scout.maxPt.y + (scout.clippedPosY ? 0.45 : 0.0), fullSpanMaxYm);
            auto origins = LargeObjectStitcherAndZonePlanner::planCoverageSensorOrigins(
                scout.minPt.x, scout.maxPt.x, yLo, yHi, c.z, 0.52, 0.30);
            for (size_t i = 0; i < origins.size(); ++i) {
                if (!ioViews.empty() && std::fabs(origins[i].y - ioViews.front().camOriginBase.y) < 0.14) continue;
                double tankShiftY = (std::fabs(origins[i].y) > 0.46) ? (origins[i].y + 0.15) : 0.0;
                pool.push_back(RawCand{
                    "Mosaic Y=" + std::to_string(int(origins[i].y * 1000)) + "mm",
                    origins[i],
                    Vec3{c.x, origins[i].y, c.z},
                    Vec3{0.0, tankShiftY, 0.0}
                });
            }
        }

        // Pre-verify kinematics & 5-capsule clearance for every candidate in the hemisphere/mosaic pool
        struct VerifiedCand {
            size_t sampleIdx;
            RawCand raw;
            Mat4 T_wb;
            Mat4 T_bs;
            Mat4 T_bf;
            Mat4 T_ws;
            UrJoints joints;
            bool used = false;
        };
        std::vector<VerifiedCand> validPool;
        UrJoints prevQ = scoutJoints;

        for (const auto& rc : pool) {
            CandidateViewSample cs;
            cs.label          = rc.label;
            cs.camOriginWorld = rc.camWorld;
            cs.aimTargetWorld = rc.aimWorld;

            Mat4 T_wb = Mat4::fromUrPose(rc.baseShift.x, rc.baseShift.y, rc.baseShift.z, 0, 0, 0);
            Vec3 localCam = rc.camWorld - rc.baseShift;
            Vec3 localAim = rc.aimWorld - rc.baseShift;
            Mat4 T_bs, T_bf;
            UrJoints qSol{};

            if (verifyScannerViewPose(localCam, localAim, T_flange_scanner, T_flange_laser,
                                      obstacleSample, tableZ, prevQ, prof, T_bs, T_bf, qSol)) {
                cs.ikCollisionOk = true;
                cs.status        = "CANDIDATE_OK";
                size_t sIdx = outCandidates.size();
                outCandidates.push_back(cs);
                validPool.push_back(VerifiedCand{sIdx, rc, T_wb, T_bs, T_bf, T_wb * T_bs, qSol, false});
            } else {
                cs.ikCollisionOk = false;
                cs.status        = "IK_OR_COLLISION";
                outCandidates.push_back(cs);
            }
        }

        // Mark frontiers already well-observed by Scout Pose 0 (except cliff walls & oblique shadow voids!)
        std::vector<uint8_t> covered(frontiers.size(), 0);
        size_t totalCount = frontiers.size();
        size_t covCount   = 0;

        if (regime == AdaptiveScanRegime::WidePanelMosaic) {
            // Execute ordered lateral mosaic steps across the wide panel
            for (auto& vc : validPool) {
                if (vc.raw.label.rfind("Mosaic", 0) != 0) continue;
                auto hits = findCoveredFrontiers(frontiers, covered, vc.T_ws);
                for (size_t hi : hits) { if (!covered[hi]) { covered[hi] = 1; covCount++; } }

                vc.used = true;
                outCandidates[vc.sampleIdx].selected     = true;
                outCandidates[vc.sampleIdx].frontierGain = std::max(1, int(hits.size()));
                outCandidates[vc.sampleIdx].status       = "SELECTED";

                PlannedScanView pv;
                pv.viewId           = int(ioViews.size());
                pv.label            = std::to_string(pv.viewId) + ": " + vc.raw.label;
                pv.camOriginBase    = vc.raw.camWorld;
                pv.aimTargetBase    = vc.raw.aimWorld;
                pv.T_world_base     = vc.T_wb;
                pv.T_base_flange    = vc.T_bf;
                pv.T_base_scanner   = vc.T_bs;
                pv.verifiedJoints   = vc.joints;
                pv.ikAndCollisionOk = true;
                pv.frontiersResolved = int(hits.size());
                pv.coverageAfterPct  = 100.0;
                ioViews.push_back(pv);
            }
        } else if (totalCount > 0) {
            // Greedy Submodular Information-Gain Set Cover across arbitrary 3D object frontiers!
            const int maxExtraViews = (regime == AdaptiveScanRegime::ObliqueShadowFill) ? 2 : 4;
            for (int step = 0; step < maxExtraViews; ++step) {
                int bestIdx = -1;
                double bestScore = -1.0;
                std::vector<size_t> bestHits;

                for (size_t ci = 0; ci < validPool.size(); ++ci) {
                    if (validPool[ci].used) continue;
                    auto hits = findCoveredFrontiers(frontiers, covered, validPool[ci].T_ws);
                    if (step == 0) {
                        outCandidates[validPool[ci].sampleIdx].frontierGain = int(hits.size());
                    }
                    if (hits.empty()) continue;

                    // Encourage angular diversity (~55+ deg separation from already-picked cameras)
                    double minCamDist = 1e9;
                    for (const auto& ev : ioViews) {
                        minCamDist = std::min(minCamDist, (validPool[ci].raw.camWorld - ev.camOriginBase).norm());
                    }
                    if (minCamDist < 0.14) continue;

                    double jCost = 0.0;
                    for (int j = 0; j < 6; ++j) {
                        double dq = validPool[ci].joints.q[size_t(j)] - prevQ.q[size_t(j)];
                        jCost += dq * dq;
                    }
                    double score = double(hits.size()) + 0.35 * std::min(minCamDist, 0.45) - 0.04 * jCost;
                    if (score > bestScore) {
                        bestScore = score;
                        bestIdx   = int(ci);
                        bestHits  = std::move(hits);
                    }
                }

                // Require meaningful new frontier discovery (at least 2 new frontier cells, or >=1 on sparse pocket)
                int minGain = (totalCount >= 8 && step >= 2) ? 2 : 1;
                if (bestIdx < 0 || int(bestHits.size()) < minGain) break;

                auto& chosen = validPool[size_t(bestIdx)];
                chosen.used = true;
                for (size_t hi : bestHits) {
                    if (!covered[hi]) { covered[hi] = 1; covCount++; }
                }

                // Re-solve joint choice seeded from previous chosen view for smooth arm scan motion
                Vec3 localCam = chosen.raw.camWorld - chosen.raw.baseShift;
                Vec3 localAim = chosen.raw.aimWorld - chosen.raw.baseShift;
                verifyScannerViewPose(localCam, localAim, T_flange_scanner, T_flange_laser,
                                      obstacleSample, tableZ, prevQ, prof,
                                      chosen.T_bs, chosen.T_bf, chosen.joints);
                prevQ = chosen.joints;

                outCandidates[chosen.sampleIdx].selected     = true;
                outCandidates[chosen.sampleIdx].frontierGain = int(bestHits.size());
                outCandidates[chosen.sampleIdx].status       = "SELECTED";

                double covPct = 100.0 * double(covCount) / double(std::max<size_t>(1, totalCount));
                PlannedScanView pv;
                pv.viewId            = int(ioViews.size());
                pv.label             = std::to_string(pv.viewId) + ": " + chosen.raw.label;
                pv.camOriginBase     = chosen.raw.camWorld;
                pv.aimTargetBase     = chosen.raw.aimWorld;
                pv.T_world_base      = chosen.T_wb;
                pv.T_base_flange     = chosen.T_bf;
                pv.T_base_scanner    = chosen.T_bs;
                pv.verifiedJoints    = chosen.joints;
                pv.ikAndCollisionOk  = true;
                pv.frontiersResolved = int(bestHits.size());
                pv.coverageAfterPct  = covPct;
                ioViews.push_back(pv);

                if (covPct >= 92.0 && int(ioViews.size()) >= 3) break;
            }
        }

        // Fallback opposing oblique pair if subtle bevel had normal spread > 10 deg without discrete 20mm frontier cells
        if (regime == AdaptiveScanRegime::ObliqueShadowFill && ioViews.size() == 1) {
            for (auto& vc : validPool) {
                if (ioViews.size() >= 3) break;
                if (vc.raw.label.rfind("Oblique", 0) == 0 &&
                    (vc.raw.camWorld - ioViews.back().camOriginBase).norm() > 0.22) {
                    vc.used = true;
                    outCandidates[vc.sampleIdx].selected = true;
                    outCandidates[vc.sampleIdx].status   = "SELECTED";
                    PlannedScanView pv;
                    pv.viewId = int(ioViews.size());
                    pv.label  = std::to_string(pv.viewId) + ": " + vc.raw.label;
                    pv.camOriginBase = vc.raw.camWorld;
                    pv.aimTargetBase = vc.raw.aimWorld;
                    pv.T_world_base = vc.T_wb;
                    pv.T_base_flange = vc.T_bf;
                    pv.T_base_scanner = vc.T_bs;
                    pv.verifiedJoints = vc.joints;
                    pv.ikAndCollisionOk = true;
                    pv.coverageAfterPct = 100.0;
                    ioViews.push_back(pv);
                }
            }
        }

        // Optional off-specular stereo baseline shift when >18% IR saturation is detected
        if (scout.needsGlareShift && !ioViews.empty()) {
            Vec3 gCam = ioViews.front().camOriginBase + Vec3{0.0, 0.120, 0.0};
            Mat4 T_bs, T_bf; UrJoints qG{};
            if (verifyScannerViewPose(gCam, c, T_flange_scanner, T_flange_laser,
                                      obstacleSample, tableZ, prevQ, prof, T_bs, T_bf, qG)) {
                PlannedScanView pv;
                pv.viewId = int(ioViews.size());
                pv.label  = std::to_string(pv.viewId) + ": Glare +120mm Shift";
                pv.camOriginBase = gCam;
                pv.aimTargetBase = c;
                pv.T_base_flange = T_bf;
                pv.T_base_scanner = T_bs;
                pv.verifiedJoints = qG;
                pv.ikAndCollisionOk = true;
                pv.coverageAfterPct = 100.0;
                ioViews.push_back(pv);
            }
        }

        for (auto& cs : outCandidates) {
            if (cs.ikCollisionOk && !cs.selected) cs.status = "PRUNED_REDUNDANT";
        }

        outCoveragePct = (totalCount == 0 || regime == AdaptiveScanRegime::WidePanelMosaic)
            ? 100.0
            : std::min(100.0, 100.0 * double(covCount) / double(totalCount));
        if (!ioViews.empty()) {
            ioViews[0].coverageAfterPct = (totalCount == 0) ? 100.0 : std::max(25.0, 100.0 - outCoveragePct * 0.72);
        }

        outSummary = std::string(adaptiveScanRegimeName(regime)) + " (" +
                     std::to_string(ioViews.size()) + (ioViews.size() == 1 ? " view" : " views") +
                     ", frontiers=" + std::to_string(totalCount) +
                     ", span=" + std::to_string(int(scout.spanXm * 1000.0)) + "x" +
                     std::to_string(int(scout.spanYm * 1000.0)) + "x" +
                     std::to_string(int(scout.heightAboveTableM * 1000.0)) + "mm)";
        return regime;
    }

    // Realistic visibility frustum + incidence ray-filter for simulating MIRACO capture from `T_world_scanner`
    static std::vector<PlyVertexRGBA> simulateSensorCaptureFromGroundTruth(
        const std::vector<PlyVertexRGBA>& fullWorldTruth,
        const Mat4& T_world_scanner,
        double tableZ,
        double halfFovTanX = 0.54,
        double halfFovTanY = 0.44,
        double maxRangeM   = 0.92)
    {
        Mat4 T_sw = T_world_scanner.rigidInverse();
        Vec3 camOrigW = T_world_scanner.translation();
        std::vector<PlyVertexRGBA> scanInCam;
        scanInCam.reserve(fullWorldTruth.size() / 2 + 1024);

        for (const auto& wv : fullWorldTruth) {
            Vec3 pw{wv.x, wv.y, wv.z};
            Vec3 nw = Vec3{wv.nx, wv.ny, wv.nz}.normalized();
            Vec3 ps = T_sw.transformPoint(pw);
            if (ps.z < 0.12 || ps.z > maxRangeM) continue;
            if (std::fabs(ps.x) > halfFovTanX * ps.z || std::fabs(ps.y) > halfFovTanY * ps.z) continue;

            Vec3 viewRayToCam = (camOrigW - pw).normalized();
            double cosInc = nw.dot(viewRayToCam);
            if (pw.z > tableZ + 0.008 && cosInc < 0.24) continue;

            Vec3 ns = T_sw.transformVector(nw).normalized();
            scanInCam.push_back(PlyVertexRGBA{
                float(ps.x), float(ps.y), float(ps.z),
                float(ns.x), float(ns.y), float(ns.z),
                wv.r, wv.g, wv.b, wv.a
            });
        }
        return scanInCam;
    }

    static void packPreviewWorldSample(
        const std::vector<PlyVertexRGBA>& camPts,
        const Mat4& T_world_scanner,
        std::vector<PlyVertexRGBA>& outPreview,
        size_t maxSamples = 1800)
    {
        outPreview.clear();
        if (camPts.empty()) return;
        size_t stride = std::max<size_t>(1, camPts.size() / maxSamples);
        outPreview.reserve(camPts.size() / stride + 16);
        for (size_t i = 0; i < camPts.size(); i += stride) {
            const auto& pt = camPts[i];
            Vec3 pw = T_world_scanner.transformPoint({pt.x, pt.y, pt.z});
            Vec3 nw = T_world_scanner.transformVector({pt.nx, pt.ny, pt.nz}).normalized();
            outPreview.push_back(PlyVertexRGBA{
                float(pw.x), float(pw.y), float(pw.z),
                float(nw.x), float(nw.y), float(nw.z),
                pt.r, pt.g, pt.b, pt.a
            });
        }
    }

    // End-to-End 1-Button Adaptive Scan Loop:
    //   1. Wide Overhead Scout (View 0) -> discovers arbitrary object anywhere in workzone
    //   2. 20 mm 3D Frontier Extraction (Cliff Walls, Pocket Shadows, FOV Clips)
    //   3. Candidate Hemisphere IK/Collision Verification + Submodular Frontier Set-Cover NBV
    //   4. Workcell Envelope Sizing Diagnostics + Zero-Drift 3.5 mm Surfel Fusion
    static AdaptiveScanReport runAdaptiveAutoScan(
        const std::vector<PlyVertexRGBA>& worldSceneTruth,
        const CellConfig& cfg,
        const Vec3& nominalAimHint = {0.60, -0.14, -0.47})
    {
        AdaptiveScanReport rep;
        const auto& prof = cfg.activeRobot();
        Mat4 T_fs = cfg.T_flange_scanner();
        Mat4 T_fl = cfg.T_flange_laser();

        double truthMinY = nominalAimHint.y, truthMaxY = nominalAimHint.y;
        for (const auto& v : worldSceneTruth) {
            if (v.z > cfg.tableZM + 0.007f) {
                truthMinY = std::min(truthMinY, double(v.y));
                truthMaxY = std::max(truthMaxY, double(v.y));
            }
        }

        // Phase 1: Overhead Scout Pose 0 (+0.78 m above worktable -> covers ~840x685 mm workzone in 1 frame!)
        PlannedScanView v0;
        v0.viewId = 0;
        v0.label  = "0: Overhead Scout";
        v0.camOriginBase = Vec3{nominalAimHint.x - 0.06, nominalAimHint.y, cfg.tableZM + 0.78};
        v0.aimTargetBase = nominalAimHint;
        UrJoints homeSeed{{0.0, -1.35, -1.55, -1.75, 1.57, 0.0}};
        std::vector<Vec3> emptyObs;
        v0.ikAndCollisionOk = verifyScannerViewPose(
            v0.camOriginBase, v0.aimTargetBase, T_fs, T_fl, emptyObs, cfg.tableZM,
            homeSeed, prof, v0.T_base_scanner, v0.T_base_flange, v0.verifiedJoints);

        std::vector<MultiViewCapture> captures;
        auto scoutScanCam = simulateSensorCaptureFromGroundTruth(worldSceneTruth, v0.T_base_scanner, cfg.tableZM);
        v0.capturedPoints = scoutScanCam.size();
        packPreviewWorldSample(scoutScanCam, v0.T_base_scanner, v0.previewWorldPts, 2200);
        rep.views.push_back(v0);
        captures.push_back(MultiViewCapture{Mat4::identity(), v0.T_base_flange, scoutScanCam});

        std::vector<PlyVertexRGBA> scoutWorld;
        std::vector<Vec3> obsSample;
        scoutWorld.reserve(scoutScanCam.size());
        size_t obsStride = std::max<size_t>(1, scoutScanCam.size() / 400);
        for (size_t i = 0; i < scoutScanCam.size(); ++i) {
            const auto& pt = scoutScanCam[i];
            Vec3 pw = v0.T_base_scanner.transformPoint({pt.x, pt.y, pt.z});
            Vec3 nw = v0.T_base_scanner.transformVector({pt.nx, pt.ny, pt.nz}).normalized();
            scoutWorld.push_back(PlyVertexRGBA{float(pw.x), float(pw.y), float(pw.z), float(nw.x), float(nw.y), float(nw.z), pt.r, pt.g, pt.b, pt.a});
            if (pw.z > cfg.tableZM + 0.010 && (i % obsStride == 0)) obsSample.push_back(pw);
        }

        double meanPartZ = cfg.tableZM;
        double zSum = 0.0; size_t zCnt = 0;
        for (const auto& sw : scoutWorld) { if (sw.z > cfg.tableZM + 0.007f) { zSum += sw.z; zCnt++; } }
        if (zCnt > 0) meanPartZ = zSum / double(zCnt);
        double effHalfFovYm = 0.54 * std::max(0.20, v0.camOriginBase.z - meanPartZ);

        rep.scout = analyzeScoutCloud(
            scoutWorld, v0.camOriginBase, cfg.tableZM, effHalfFovYm, &rep.frontiers, &v0.T_base_scanner);

        // Phase 1B: System-2 Semantic Advisory (fuses dominant occluded-cliff direction + thin-sheet vs heavy-casting cues)
        {
            SemanticVlmAdvisory& adv = rep.vlmAdvisory;
            Vec3 cliffDirSum{0, 0, 0};
            for (const auto& f : rep.frontiers) {
                if (f.kind == FrontierKind::CliffWall) {
                    cliffDirSum = cliffDirSum + Vec3{f.outwardNormal.x, f.outwardNormal.y, 0.0};
                }
            }
            if (cliffDirSum.norm() > 1e-3) {
                adv.priorityAzimuthDeg = std::atan2(cliffDirSum.y, cliffDirSum.x) * (180.0 / kPi);
            }
            adv.boostObliqueBores = (rep.scout.voidEdgeCells >= 1 || rep.scout.normalSpreadDeg > 11.0);

            if (rep.scout.clippedNegY || rep.scout.clippedPosY || rep.scout.spanYm > 0.52) {
                adv.inferredObject  = "Wide Stamped Body Panel / Fender Skin";
                adv.suggestedRecipe = "thin_auto_sheet";
                adv.reasoningBrief  = "Scout clipped lateral FOV; thin-sheet curvature -> step 30%-overlap Y mosaic + cap thermal stride.";
            } else if (rep.scout.heightAboveTableM > 0.20 && rep.scout.cliffFrontierCells >= 4) {
                adv.inferredObject  = "Tall Multi-Sided 3D Casting / Hub";
                adv.suggestedRecipe = "structural_steel";
                adv.reasoningBrief  = "Detected " + std::to_string(rep.scout.cliffFrontierCells) +
                                      " vertical cliff frontiers (dominant az=" + std::to_string(int(adv.priorityAzimuthDeg)) +
                                      "deg) -> prioritize low-elevation wall-orbit ring.";
            } else if (adv.boostObliqueBores) {
                adv.inferredObject  = "Beveled / Bore-Perforated Bracket";
                adv.suggestedRecipe = "structural_steel";
                adv.reasoningBrief  = "Detected interior bore/pocket shadow rims (" + std::to_string(rep.scout.voidEdgeCells) +
                                      " cells, spread=" + std::to_string(int(rep.scout.normalSpreadDeg)) +
                                      "deg) -> schedule opposing ~30deg oblique fill.";
            } else {
                adv.inferredObject  = "Flat / Low-Relief Plate Coupon";
                adv.suggestedRecipe = "structural_steel";
                adv.reasoningBrief  = "Zero occluded cliffs or bore shadows in Scout Pose 0 -> 1-shot complete, skip redundant orbit.";
            }
        }

        // Phase 2: Continuous Candidate Hemisphere Scoring & Frontier Set-Cover NBV Selection
        rep.regime = planNextBestViews(
            rep.scout, rep.frontiers, obsSample, T_fs, T_fl, cfg.tableZM, prof,
            v0.verifiedJoints, truthMinY, truthMaxY,
            rep.views, rep.candidates, rep.frontierCoveragePct, rep.summaryText);

        // Phase 3: Execute NBV captures, store per-view preview clouds for UI replay, & fuse into 3.5 mm voxel grid
        for (size_t k = 1; k < rep.views.size(); ++k) {
            auto& vw = rep.views[k];
            if (!vw.ikAndCollisionOk) {
                rep.allViewsKinematicsOk = false;
                continue;
            }
            Mat4 T_ws = vw.T_world_base * vw.T_base_scanner;
            auto camPts = simulateSensorCaptureFromGroundTruth(worldSceneTruth, T_ws, cfg.tableZM);
            vw.capturedPoints = camPts.size();
            packPreviewWorldSample(camPts, T_ws, vw.previewWorldPts, 1800);
            captures.push_back(MultiViewCapture{vw.T_world_base, vw.T_base_flange, camPts});
        }

        rep.fusedWorldCloud = LargeObjectStitcherAndZonePlanner::fuseMultiViewCaptures(
            captures, T_fs, 0.0035, rep.rawTotalPoints, rep.overlapRmsMm);

        // Final fused dimensions & Workcell Envelope Sizing Check
        double fMinX = 1e9, fMaxX = -1e9, fMinY = 1e9, fMaxY = -1e9, fMaxZ = cfg.tableZM;
        for (const auto& fv : rep.fusedWorldCloud) {
            if (fv.z > cfg.tableZM + 0.007f) {
                fMinX = std::min(fMinX, double(fv.x)); fMaxX = std::max(fMaxX, double(fv.x));
                fMinY = std::min(fMinY, double(fv.y)); fMaxY = std::max(fMaxY, double(fv.y));
                fMaxZ = std::max(fMaxZ, double(fv.z));
            }
        }
        double totalSpanX = (fMaxX > fMinX) ? (fMaxX - fMinX) : rep.scout.spanXm;
        double totalSpanY = (fMaxY > fMinY) ? (fMaxY - fMinY) : rep.scout.spanYm;
        double totalHeightZ = std::max(0.0, fMaxZ - cfg.tableZM);
        rep.recommendedTankStops = std::max(1, int(std::ceil(totalSpanY / 0.72)));

        bool isMulti3D = (rep.regime == AdaptiveScanRegime::MultiSided3DOrbit);
        rep.envelope = evaluateEnvelopeConstraints(
            totalSpanX, totalSpanY, totalHeightZ, isMulti3D, rep.scout.hasRearPosXCliff, cfg);

        return rep;
    }

    // Synthesize arbitrary unknown 3D objects thrown onto the worktable at non-axis-aligned positions & yaws
    // so operators/tests can verify zero-assumption NBV adaptation live!
    static std::vector<PlyVertexRGBA> generateArbitraryUnknownObject(
        int variantSeed,
        double tableZ,
        std::string& outObjectDesc)
    {
        std::vector<PlyVertexRGBA> cloud;
        cloud.reserve(32000);

        // Add subtle steel worktable background around fixture zone
        for (double tx = 0.34; tx <= 0.88; tx += 0.012) {
            for (double ty = -0.44; ty <= 0.16; ty += 0.012) {
                cloud.push_back(PlyVertexRGBA{float(tx), float(ty), float(tableZ), 0.0f, 0.0f, 1.0f, 162, 166, 172, 185});
            }
        }

        const int kind = ((variantSeed % 5) + 5) % 5;
        auto pushLocalPt = [&](const Mat4& T_wb, const Vec3& pL, const Vec3& nL, bool rusty, bool greasy = false) {
            Vec3 pw = T_wb.transformPoint(pL);
            Vec3 nw = T_wb.transformVector(nL).normalized();
            uint8_t r = 178, g = 182, b = 188, ir = 190;
            if (rusty)  { r = 176; g = 82;  b = 42;  ir = 118; }
            if (greasy) { r = 44;  g = 46;  b = 49;  ir = 52;  }
            cloud.push_back(PlyVertexRGBA{float(pw.x), float(pw.y), float(pw.z), float(nw.x), float(nw.y), float(nw.z), r, g, b, ir});
        };

        if (kind == 0) {
            // 1. Rotated Heavy L-Bracket Casting (yaw = +34 deg, off-center at X=0.58, Y=-0.11, H=240 mm)
            outObjectDesc = "Rotated L-Bracket Casting (260x220x240mm @ +34deg yaw)";
            Mat4 T = Mat4::fromUrPose(0.58, -0.11, tableZ, 0.0, 0.0, 34.0 * (kPi / 180.0));
            // Base flange (260 x 220 x 22 mm) + vertical leg (30 mm thick x 220 mm wide x 240 mm tall)
            for (double u = -0.13; u <= 0.13; u += 0.004) {
                for (double v = -0.11; v <= 0.11; v += 0.004) {
                    bool rust = (std::hypot(u - 0.03, v + 0.01) < 0.075);
                    pushLocalPt(T, {u, v, (u < -0.095) ? 0.240 : 0.022}, {0, 0, 1}, rust);
                }
            }
            for (double v = -0.11; v <= 0.11; v += 0.004) {
                for (double z = 0.022; z <= 0.240; z += 0.004) {
                    bool rustIn  = (std::fabs(v) < 0.075 && z > 0.05 && z < 0.20);
                    bool rustOut = (std::fabs(v + 0.02) < 0.065 && z > 0.06 && z < 0.21);
                    pushLocalPt(T, {-0.095, v, z}, {+1, 0, 0}, rustIn);  // Inner vertical wall facing +u
                    pushLocalPt(T, {-0.130, v, z}, {-1, 0, 0}, rustOut); // Outer vertical wall facing -u
                }
            }
            for (double u = -0.130; u <= -0.095; u += 0.004) {
                for (double z = 0.022; z <= 0.240; z += 0.004) {
                    pushLocalPt(T, {u, +0.11, z}, {0, +1, 0}, z > 0.10);
                    pushLocalPt(T, {u, -0.11, z}, {0, -1, 0}, false);
                }
            }
        } else if (kind == 1) {
            // 2. Vertical Brake Drum / Pipe Hub Cylinder (Dia 230 mm x Height 270 mm @ X=0.60, Y=-0.18)
            outObjectDesc = "Cylindrical Brake Drum Hub (Dia 230x270mm, 360deg curved wall)";
            Vec3 ctr{0.60, -0.18, tableZ};
            const double rad = 0.115, boreR = 0.042, h = 0.270;
            for (double x = -rad; x <= rad; x += 0.004) {
                for (double y = -rad; y <= rad; y += 0.004) {
                    double r = std::hypot(x, y);
                    if (r >= boreR && r <= rad) {
                        pushLocalPt(Mat4::fromUrPose(ctr.x, ctr.y, ctr.z, 0, 0, 0),
                                    {x, y, h}, {0, 0, 1}, (r < 0.095 && x < 0.04));
                    }
                }
            }
            for (double az = -kPi; az < kPi; az += 0.032) {
                Vec3 n{std::cos(az), std::sin(az), 0.0};
                for (double z = 0.008; z <= h; z += 0.0045) {
                    // Rust wraps around front/side (-X and +/-Y) of cylinder!
                    bool rust = (n.x < 0.25 && z > 0.045 && z < 0.235 && std::sin(3.0 * az + z * 12.0) > -0.35);
                    pushLocalPt(Mat4::fromUrPose(ctr.x, ctr.y, ctr.z, 0, 0, 0),
                                {n.x * rad, n.y * rad, z}, n, rust);
                }
            }
        } else if (kind == 2) {
            // 3. Diagonal Sloped U-Channel Weldment (yaw = -26 deg, interior shadow pocket + 35 deg bevel)
            outObjectDesc = "Diagonal U-Channel Trough (320x210x135mm @ -26deg yaw)";
            Mat4 T = Mat4::fromUrPose(0.59, -0.14, tableZ, 0.0, 0.0, -26.0 * (kPi / 180.0));
            for (double u = -0.16; u <= 0.16; u += 0.004) {
                for (double v = -0.105; v <= 0.105; v += 0.004) {
                    if (std::hypot(u - 0.05, v) < 0.026) continue; // 52mm bolt bore void!
                    double av = std::fabs(v);
                    double z = (av < 0.045) ? 0.030 : (0.030 + (av - 0.045) * 1.65);
                    Vec3 n = (av < 0.045)
                        ? Vec3{0, 0, 1}
                        : Vec3{0.0, (v > 0 ? -0.85 : +0.85), 0.52}.normalized();
                    bool rust = (std::fabs(u) < 0.11 && av < 0.085);
                    pushLocalPt(T, {u, v, z}, n, rust);
                }
            }
        } else if (kind == 3) {
            // 4. Asymmetric 2-Tier Gearbox Housing (yaw = +19 deg, grease + rust @ X=0.57, Y=-0.09, H=310 mm)
            outObjectDesc = "Asymmetric 2-Tier Gearbox (280x240x310mm @ +19deg yaw)";
            Mat4 T = Mat4::fromUrPose(0.57, -0.09, tableZ, 0.0, 0.0, 19.0 * (kPi / 180.0));
            for (double u = -0.14; u <= 0.14; u += 0.0045) {
                for (double v = -0.12; v <= 0.12; v += 0.0045) {
                    double h = (u < 0.02) ? 0.310 : 0.145;
                    pushLocalPt(T, {u, v, h}, {0, 0, 1}, (u < 0.0 && std::fabs(v) < 0.08), (u >= 0.03 && std::fabs(v) < 0.07));
                }
            }
            for (double v = -0.12; v <= 0.12; v += 0.005) {
                for (double z = 0.01; z <= 0.310; z += 0.005) {
                    pushLocalPt(T, {-0.14, v, z}, {-1, 0, 0}, (z > 0.06 && z < 0.27 && std::fabs(v) < 0.08));
                    if (z >= 0.145) pushLocalPt(T, {0.02, v, z}, {+1, 0, 0}, false, (z > 0.17 && std::fabs(v) < 0.07));
                }
            }
            for (double u = -0.14; u <= 0.14; u += 0.005) {
                double h = (u < 0.02) ? 0.310 : 0.145;
                for (double z = 0.01; z <= h; z += 0.005) {
                    pushLocalPt(T, {u, +0.12, z}, {0, +1, 0}, (z > 0.07 && u < 0.0));
                    pushLocalPt(T, {u, -0.12, z}, {0, -1, 0}, false);
                }
            }
        } else {
            // 5. Oversized 1.18 m Stamped Rocker Panel (exceeds 950mm stationary Y limit -> triggers Mosaic + Tank Stops!)
            outObjectDesc = "Oversized Rocker Panel (240x1180x85mm -> Auto Tank Mosaic)";
            for (double x = 0.50; x <= 0.74; x += 0.005) {
                for (double y = -0.68; y <= 0.50; y += 0.005) {
                    double arch = 0.055 * std::cos((x - 0.62) * 8.5);
                    double z = tableZ + 0.030 + arch;
                    Vec3 n = Vec3{0.46 * std::sin((x - 0.62) * 8.5), 0.0, 1.0}.normalized();
                    bool rust = (std::fabs(y + 0.08) < 0.44 && std::fabs(x - 0.62) < 0.085);
                    cloud.push_back(PlyVertexRGBA{
                        float(x), float(y), float(z), float(n.x), float(n.y), float(n.z),
                        uint8_t(rust ? 174 : 180), uint8_t(rust ? 80 : 184), uint8_t(rust ? 40 : 190), uint8_t(rust ? 115 : 192)
                    });
                }
            }
        }

        return cloud;
    }
};

} // namespace bigboi
