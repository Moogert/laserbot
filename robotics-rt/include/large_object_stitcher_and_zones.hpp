#pragma once
#include "math3d.hpp"
#include "segmentation_and_planner.hpp"
#include "trajectory_physics_and_exporter.hpp"
#include <vector>
#include <unordered_map>
#include <cmath>
#include <algorithm>
#include <string>

namespace bigboi {

// One robot/scanner capture pose in World Frame (supports both fixed arm multi-pose & mobile tracked tank stops!)
struct MultiViewCapture {
    Mat4 T_world_base   = Mat4::identity(); // Tracked mobile tank pose in shop World Frame (identity if stationary)
    Mat4 T_base_flange  = Mat4::identity(); // Robot arm FK at capture instant
    std::vector<PlyVertexRGBA> cloudInScanner;
};

// Mobile Tracked Tank ("Stop-and-Clean") Work Zone Partition
struct MobileWorkZone {
    int zoneId               = 0;
    Vec3 tankBaseWorldPos{0, 0, 0}; // Optimal parked tracked-base origin in World Frame (outriggers locked)
    double worldMinY         = 0.0;
    double worldMaxY         = 0.0;
    size_t zonePointCount    = 0;
    size_t overlapFeatherPts = 0;
    PlanningReport localPlan;       // Planned strictly in this tank stop's local Robot Base Frame!
    ProductionSchedule localSchedule;
};

struct LargeObjectWorkflowReport {
    size_t rawInputPoints       = 0;
    size_t fusedVoxelPoints     = 0;
    double spanWorldXm          = 0.0;
    double spanWorldYm          = 0.0;
    double registrationRmsMm    = 0.0;
    int requiredTankStops       = 0;
    bool allZonesApproved       = false;
    std::vector<PlyVertexRGBA> fusedWorldCloud; // Unified 3mm-voxel surfel cloud in World Frame
    std::vector<MobileWorkZone> zones;
};

class LargeObjectStitcherAndZonePlanner {
public:
    struct VoxelKey3D {
        int ix, iy, iz;
        bool operator==(const VoxelKey3D& o) const {
            return ix == o.ix && iy == o.iy && iz == o.iz;
        }
    };

    struct VoxelHash3D {
        size_t operator()(const VoxelKey3D& k) const {
            size_t h1 = size_t(uint32_t(k.ix)) * 73856093u;
            size_t h2 = size_t(uint32_t(k.iy)) * 19349663u;
            size_t h3 = size_t(uint32_t(k.iz)) * 83492791u;
            return h1 ^ h2 ^ h3;
        }
    };

    struct SurfelAccum {
        Vec3 sumPos{0, 0, 0};
        Vec3 sumNorm{0, 0, 0};
        double sumR = 0.0, sumG = 0.0, sumB = 0.0, sumIr = 0.0;
        double sumWeight = 0.0;
        // Track multi-view overlap residuals (distance from first view observation to subsequent views)
        Vec3 firstViewPos{0, 0, 0};
        int firstViewIdx = -1;
        double overlapSqErrSum = 0.0;
        size_t overlapSamples  = 0;
    };

    // 1. Deterministic Robot-FK + Mobile-Pose Metric Surfel/TSDF Voxel Fusion
    //    Bypasses handheld visual-SLAM drift on featureless car doors/hoods by anchoring each MIRACO UVC patch
    //    via T_world_scanner = T_world_base * T_base_flange(q) * T_flange_scanner!
    static std::vector<PlyVertexRGBA> fuseMultiViewCaptures(
        const std::vector<MultiViewCapture>& views,
        const Mat4& T_flange_scanner,
        double voxelSizeM,
        size_t& rawTotalOut,
        double& overlapRmsMmOut)
    {
        rawTotalOut = 0;
        overlapRmsMmOut = 0.0;
        if (views.empty()) return {};

        const double invVox = 1.0 / std::max(0.001, voxelSizeM);
        std::unordered_map<VoxelKey3D, SurfelAccum, VoxelHash3D> grid;
        grid.reserve(65536);

        for (size_t vIdx = 0; vIdx < views.size(); ++vIdx) {
            const auto& vw = views[vIdx];
            rawTotalOut += vw.cloudInScanner.size();
            Mat4 T_world_scanner = vw.T_world_base * vw.T_base_flange * T_flange_scanner;
            Vec3 camOrigin = T_world_scanner.translation();

            for (const auto& pt : vw.cloudInScanner) {
                Vec3 pw = T_world_scanner.transformPoint({pt.x, pt.y, pt.z});
                Vec3 nw = T_world_scanner.transformVector({pt.nx, pt.ny, pt.nz}).normalized();

                // Incidence-angle confidence weight: favor orthogonal central MIRACO rays over grazing fringe rays
                Vec3 viewRay = (camOrigin - pw).normalized();
                double cosInc = std::clamp(nw.dot(viewRay), 0.15, 1.0);
                double w = cosInc * cosInc;

                VoxelKey3D vk{
                    int(std::floor(pw.x * invVox)),
                    int(std::floor(pw.y * invVox)),
                    int(std::floor(pw.z * invVox))
                };
                auto& acc = grid[vk];
                if (acc.firstViewIdx < 0) {
                    acc.firstViewIdx = int(vIdx);
                    acc.firstViewPos = pw;
                } else if (acc.firstViewIdx != int(vIdx)) {
                    // Measure cross-view normal-projected surface alignment error (plane-to-plane residual)
                    Vec3 meanN = (acc.sumWeight > 1e-6) ? acc.sumNorm.normalized() : nw;
                    double planeErrMm = std::fabs((pw - acc.firstViewPos).dot(meanN)) * 1000.0;
                    acc.overlapSqErrSum += planeErrMm * planeErrMm;
                    acc.overlapSamples++;
                }

                acc.sumPos  = acc.sumPos + pw * w;
                acc.sumNorm = acc.sumNorm + nw * w;
                acc.sumR   += double(pt.r) * w;
                acc.sumG   += double(pt.g) * w;
                acc.sumB   += double(pt.b) * w;
                acc.sumIr  += double(pt.a) * w;
                acc.sumWeight += w;
            }
        }

        double totalSqErr = 0.0;
        size_t totalOverlap = 0;
        std::vector<PlyVertexRGBA> fused;
        fused.reserve(grid.size());

        for (const auto& [vk, acc] : grid) {
            if (acc.sumWeight <= 1e-9) continue;
            totalSqErr   += acc.overlapSqErrSum;
            totalOverlap += acc.overlapSamples;

            Vec3 p = acc.sumPos / acc.sumWeight;
            Vec3 n = acc.sumNorm.normalized();
            fused.push_back(PlyVertexRGBA{
                float(p.x), float(p.y), float(p.z),
                float(n.x), float(n.y), float(n.z),
                uint8_t(std::clamp(int(std::round(acc.sumR / acc.sumWeight)), 0, 255)),
                uint8_t(std::clamp(int(std::round(acc.sumG / acc.sumWeight)), 0, 255)),
                uint8_t(std::clamp(int(std::round(acc.sumB / acc.sumWeight)), 0, 255)),
                uint8_t(std::clamp(int(std::round(acc.sumIr / acc.sumWeight)), 0, 255))
            });
        }

        overlapRmsMmOut = (totalOverlap > 0) ? std::sqrt(totalSqErr / double(totalOverlap)) : 0.0;
        return fused;
    }

    // 2. View-Frustum Coverage Planner for Large Objects (e.g. 2.0m x 0.9m Car Door / Hood)
    //    Computes optimal capture viewpoints along Y at nominal MIRACO Far-Mode standoff (0.62m) with 30% FOV overlap
    static std::vector<Vec3> planCoverageSensorOrigins(
        double worldMinX, double worldMaxX,
        double worldMinY, double worldMaxY,
        double targetSurfaceZ,
        double miracoFovYm = 0.52,
        double overlapRatio = 0.30)
    {
        std::vector<Vec3> origins;
        double stepY = std::max(0.15, miracoFovYm * (1.0 - std::clamp(overlapRatio, 0.05, 0.75)));
        double centerX = 0.5 * (worldMinX + worldMaxX);
        double spanY = std::max(0.01, worldMaxY - worldMinY);
        int count = std::max(1, int(std::ceil(spanY / stepY)));
        for (int i = 0; i < count; ++i) {
            double y = (count == 1)
                ? 0.5 * (worldMinY + worldMaxY)
                : (worldMinY + 0.5 * miracoFovYm * 0.65 + double(i) * ((spanY - miracoFovYm * 0.65) / double(count - 1)));
            // Offset back in -X and +Z for clean 35-deg oblique/overhead structured-light incidence
            origins.push_back(Vec3{centerX - 0.32, y, targetSurfaceZ + 0.48});
        }
        return origins;
    }

    // 3. Partition Stitched Large Object Into Reachable Tracked-Tank "Stop-and-Clean" Zones + Seam Feathering
    static LargeObjectWorkflowReport stitchAndPlanMobileZones(
        const std::vector<MultiViewCapture>& captures,
        const Mat4& T_flange_scanner,
        const Mat4& T_flange_laser,
        double tableZ,
        double standoffM,
        const RobotProfile& prof,
        const RecipeProfile& recipe,
        double zoneReachSpanYm = 0.68, // Conservative sweet-spot lateral span per parked UR12e tank stop
        double featherOverlapM = 0.025)// 25mm feathered overlap across tank-zone boundary so no rust line remains!
    {
        LargeObjectWorkflowReport out;
        out.fusedWorldCloud = fuseMultiViewCaptures(
            captures, T_flange_scanner, 0.0035, out.rawInputPoints, out.registrationRmsMm);
        out.fusedVoxelPoints = out.fusedWorldCloud.size();
        if (out.fusedWorldCloud.empty()) return out;

        double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
        for (const auto& v : out.fusedWorldCloud) {
            if (v.z <= tableZ + 0.006f) continue;
            minX = std::min(minX, double(v.x)); maxX = std::max(maxX, double(v.x));
            minY = std::min(minY, double(v.y)); maxY = std::max(maxY, double(v.y));
        }
        out.spanWorldXm = std::max(0.0, maxX - minX);
        out.spanWorldYm = std::max(0.0, maxY - minY);

        int numZones = std::max(1, int(std::ceil(out.spanWorldYm / std::max(0.25, zoneReachSpanYm))));
        out.requiredTankStops = numZones;
        double sliceY = out.spanWorldYm / double(numZones);

        out.allZonesApproved = true;
        for (int z = 0; z < numZones; ++z) {
            MobileWorkZone mz;
            mz.zoneId    = z;
            mz.worldMinY = minY + double(z) * sliceY - (z > 0 ? featherOverlapM * 0.5 : 0.02);
            mz.worldMaxY = minY + double(z + 1) * sliceY + (z + 1 < numZones ? featherOverlapM * 0.5 : 0.02);

            // Park the tracked tank base laterally so the zone center sits at local robot Y = -0.16m
            // (clears UR12e J1 overhead wrist cylinder while keeping entire 680mm slice in sweet-spot reach!)
            double zoneCenterY = 0.5 * (mz.worldMinY + mz.worldMaxY);
            mz.tankBaseWorldPos = Vec3{0.0, zoneCenterY - (-0.16), 0.0};

            // Transform zone point-cloud slice into this parked tank stop's Local Robot Base Frame
            // (with T_base_flange = Identity and T_flange_scanner = Identity so runPipeline operates directly on base coords)
            std::vector<PlyVertexRGBA> localSlice;
            localSlice.reserve(out.fusedWorldCloud.size() / size_t(numZones) + 2048);

            for (const auto& wv : out.fusedWorldCloud) {
                if (wv.y < mz.worldMinY - 0.12 || wv.y > mz.worldMaxY + 0.12) continue;
                PlyVertexRGBA lv = wv;
                lv.x = float(double(wv.x) - mz.tankBaseWorldPos.x);
                lv.y = float(double(wv.y) - mz.tankBaseWorldPos.y);
                lv.z = float(double(wv.z) - mz.tankBaseWorldPos.z);
                localSlice.push_back(lv);
                if (wv.y >= mz.worldMinY && wv.y <= mz.worldMaxY) {
                    mz.zonePointCount++;
                    if ((z > 0 && wv.y <= minY + double(z) * sliceY + featherOverlapM * 0.5) ||
                        (z + 1 < numZones && wv.y >= minY + double(z + 1) * sliceY - featherOverlapM * 0.5)) {
                        mz.overlapFeatherPts++;
                    }
                }
            }

            ContaminantFilterConfig zFilt{};
            zFilt.customBoundary = true;
            zFilt.boundMinX = (minX - 0.03) - mz.tankBaseWorldPos.x;
            zFilt.boundMaxX = (maxX + 0.03) - mz.tankBaseWorldPos.x;
            zFilt.boundMinY = mz.worldMinY - mz.tankBaseWorldPos.y;
            zFilt.boundMaxY = mz.worldMaxY - mz.tankBaseWorldPos.y;

            mz.localPlan = SurfaceSegmentationAndPlanner::runPipeline(
                localSlice, Mat4::identity(), Mat4::identity(), T_flange_laser,
                tableZ, 0.045, 0.018, standoffM, prof, true, PerceptionDomain::AutoAdaptive, zFilt);

            mz.localSchedule = TrajectoryPhysicsEngine::compileSchedule(
                mz.localPlan, recipe, false, T_flange_laser, T_flange_scanner,
                mz.localPlan.obstacleCloudSample, tableZ, standoffM, prof);

            if (!mz.localPlan.allWaypointsApproved || !mz.localSchedule.viterbiContinuityOk) {
                out.allZonesApproved = false;
            }
            out.zones.push_back(std::move(mz));
        }

        return out;
    }
};

} // namespace bigboi
