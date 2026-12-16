#pragma once
#include "math3d.hpp"
#include "ur12_kinematics_collision.hpp"
#include "rgb_depth_fallback.hpp"
#include <vector>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <cmath>
#include <algorithm>
#include <cstdio>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace bigboi {

enum class PerceptionDomain : int {
    AutoAdaptive         = 0,
    ActiveIrRgbd         = 1,
    MixedSparseDepthRgb  = 2,
    RgbOnlyMetricPrior   = 3,
    LowLightActiveIr     = 4
};

inline const char* perceptionDomainName(PerceptionDomain d) {
    switch (d) {
        case PerceptionDomain::AutoAdaptive:        return "AUTO_ADAPTIVE";
        case PerceptionDomain::ActiveIrRgbd:        return "ACTIVE_IR_RGBD";
        case PerceptionDomain::MixedSparseDepthRgb: return "MIXED_SPARSE_Z_RGB";
        case PerceptionDomain::RgbOnlyMetricPrior:  return "RGB_METRIC_PRIOR";
        case PerceptionDomain::LowLightActiveIr:    return "LOW_LIGHT_ACTIVE_IR";
        default:                                    return "ACTIVE_IR_RGBD";
    }
}

// Contaminant bitmask flags & per-point classification codes
enum ContaminantMask : uint8_t {
    CONTAM_NONE   = 0,
    CONTAM_RUST   = 1 << 0, // Reddish-brown iron oxide / mill scale
    CONTAM_GREASE = 1 << 1, // Dark hydrocarbon / oil / amber-black grease film (strong 850nm IR absorption + low luma)
    CONTAM_GRIME  = 1 << 2, // Matte shop dirt / soot / tan-gray surface grime
    CONTAM_BUFFER = 1 << 3, // Surface-constrained overscan buffer halo around detected contaminant
    CONTAM_ALL    = CONTAM_RUST | CONTAM_GREASE | CONTAM_GRIME
};

struct ContaminantFilterConfig {
    uint8_t enabledMask   = CONTAM_ALL; // Bitmask of CONTAM_RUST | CONTAM_GREASE | CONTAM_GRIME
    double thresholdPct   = 45.0;       // Initial default 45% (user adjustable 10..90%)
    double bufferMm       = 8.0;        // Surface-constrained boundary buffer in mm (-15..+35mm; never enters holes!)
    bool customBoundary   = false;      // False = auto-fit tight moddable boundary around detected region + margin
    double boundMinX      = -10.0;
    double boundMaxX      = +10.0;
    double boundMinY      = -10.0;
    double boundMaxY      = +10.0;
    double autoMarginMm   = 12.0;       // Default moddable boundary margin around auto-detected contaminant bbox
};

struct SmartPatternRecommendation {
    int waveformSlot = 2;
    std::string waveformName = "2: Circle";
    double scanWidthMm = 60.0;
    double stepoverMm  = 50.0;
    double powerPct    = 40.0;
    double freqHz      = 1800.0;
    double dutyPct     = 30.0;
    double areaCm2     = 0.0;
    double spanMajorMm = 0.0;
    double spanMinorMm = 0.0;
    double aspectRatio = 1.0;
    double normalSpreadDeg = 0.0;
    double voidRatio   = 0.0;
    std::string rationale = "Default Circle";
};

struct AmbientLightingDiagnostics {
    double rgbLumaMean   = 120.0;
    double rgbDarkPct    = 0.0;
    double irMean        = 140.0;
    double irSaturatedPct= 0.0;
    size_t infilledCells = 0;
    std::string detectedRegime = "NOMINAL";
    PerceptionDomain activeDomain = PerceptionDomain::ActiveIrRgbd;
};

struct LaserWaypoint {
    Vec3 surfacePt;
    Vec3 surfaceNormal;
    int passId = 0;
    UrJoints verifiedJoints{};
    double contaminantSeverity = 0.6;
    std::vector<UrJoints> safeBranches;
    bool isRgbInfilled = false;
};

struct PlanningReport {
    size_t totalBasePoints = 0;
    size_t tablePointsRemoved = 0;
    size_t obstaclePoints = 0;
    size_t targetRustPoints = 0;   // Total target contaminant points inside boundary
    size_t rustClassPoints  = 0;
    size_t greaseClassPoints= 0;
    size_t grimeClassPoints = 0;
    size_t bufferCellsAdded = 0;
    int detectedFaceCount   = 0;   // Number of distinct 3D surface faces (+Z, -Z, +X, -X, +Y, -Y) with active passes
    int passCount = 0;
    size_t candidateWaypoints = 0;
    size_t voidMaskedWaypoints = 0;
    size_t approvedWaypoints = 0;
    size_t rgbInfilledWaypoints = 0;
    size_t simBypassedFaults = 0;  // Count of collision/occlusion faults visualized when collisionGate == false
    bool simBenchBypassActive = false;
    bool allWaypointsApproved = false;
    std::string firstFaultReason = "NONE";
    double minObstacleClearanceMm = 1e9;
    double minTableClearanceMm = 1e9;
    double effectiveStepoverMm = 85.0;
    // Active 3D/2D Moddable Boundary Box in Robot Base Frame (meters)
    double activeBoundMinX = 0.45;
    double activeBoundMaxX = 0.75;
    double activeBoundMinY = -0.20;
    double activeBoundMaxY = 0.20;
    double activeBoundZ    = -0.45;
    SmartPatternRecommendation smartPattern;
    AmbientLightingDiagnostics lighting;
    std::vector<LaserWaypoint> trajectory;
    std::vector<Vec3> obstacleCloudSample;
};

class SurfaceSegmentationAndPlanner {
public:
    // 3D Multi-Sided Surfel Chart Key: separates +Z top/bevels (0), -Z overhangs (1), +X (2), -X (3), +Y (4), -Y (5) walls!
    struct GridKey {
        int face = 0;
        int ix   = 0;
        int iy   = 0;
        bool operator==(const GridKey& o) const { return face == o.face && ix == o.ix && iy == o.iy; }
    };
    struct GridHash {
        size_t operator()(const GridKey& k) const {
            size_t h = (size_t(uint32_t(k.ix)) << 32) ^ size_t(uint32_t(k.iy));
            return h ^ (size_t(uint32_t(k.face)) * 2654435761ULL);
        }
    };

    static inline GridKey makeSurfelKey(const Vec3& p, const Vec3& n, double cellM,
                                        double* uOut = nullptr, double* vOut = nullptr)
    {
        int face = 0;
        double u = p.x, v = p.y;
        if (n.z >= 0.45) {
            face = 0; u = p.x; v = p.y;
        } else if (n.z <= -0.45) {
            face = 1; u = p.x; v = -p.y;
        } else if (std::fabs(n.x) >= std::fabs(n.y)) {
            if (n.x >= 0.0) { face = 2; u =  p.y; v = p.z; }
            else            { face = 3; u = -p.y; v = p.z; }
        } else {
            if (n.y >= 0.0) { face = 4; u = -p.x; v = p.z; }
            else            { face = 5; u =  p.x; v = p.z; }
        }
        if (uOut) *uOut = u;
        if (vOut) *vOut = v;
        return GridKey{face, int(std::floor(u / cellM)), int(std::floor(v / cellM))};
    }

    struct CellData {
        Vec3 sumPos{0, 0, 0};
        Vec3 sumNorm{0, 0, 0};
        double sumR = 0.0, sumG = 0.0, sumB = 0.0;
        int targetCount = 0;     // Core contaminant hits
        int rustHits    = 0;
        int greaseHits  = 0;
        int grimeHits   = 0;
        int totalCount  = 0;     // All solid non-table surface points in this 5mm surfel (proves solid metal support!)
        bool isBuffer   = false; // Added by surface-constrained buffer dilation
        bool synthesizedFromSparse = false;
    };

    static const char* relfarWaveformTitle(int slot) {
        switch (slot) {
            case 0: return "0: Line-H";
            case 1: return "1: Line-V";
            case 2: return "2: Circle";
            case 3: return "3: Fill-Disc";
            case 4: return "4: Rect-Hatch";
            case 5: return "5: Circ-Hatch";
            case 6: return "6: Sine-Wave";
            case 7: return "7: Radial-Star";
            case 8: return "8: Spiral-Star";
            default: return "2: Circle";
        }
    }

    // Score an individual point [0..100] for Rust, Grease/Oil, and Dirt/Grime relative to clean substrate luma (~175)
    static inline uint8_t classifyContaminantPoint(
        uint8_t r8, uint8_t g8, uint8_t b8, uint8_t ir8,
        double cleanRefLuma, PerceptionDomain domain, double lumaGain,
        uint8_t enabledMask, double thresholdPct, double* bestScoreOut = nullptr)
    {
        double r = double(r8), g = double(g8), b = double(b8);
        if (domain == PerceptionDomain::LowLightActiveIr) {
            r = std::min(255.0, r * lumaGain);
            g = std::min(255.0, g * lumaGain);
            b = std::min(255.0, b * lumaGain);
        }
        double luma = 0.299 * r + 0.587 * g + 0.114 * b;
        double refLuma = (domain == PerceptionDomain::LowLightActiveIr) ? 175.0 : std::clamp(cleanRefLuma, 135.0, 210.0);

        // 1. RUST / OXIDATION SCORE (0..100): Red-orange ferric chroma excess + 850nm oxide absorption
        double redExcess = (r - 0.5 * (g + b));
        double rustScore = 0.0;
        if (r >= 95.0 && (r - b) >= 22.0 && (r - g) >= 16.0) {
            rustScore = std::clamp((redExcess - 12.0) * 1.35, 0.0, 100.0);
        }
        if (domain == PerceptionDomain::LowLightActiveIr && ir8 >= 65 && ir8 <= 125) {
            rustScore = std::max(rustScore, 72.0);
        }

        // 2. GREASE / HEAVY OIL / CARBON FILM SCORE (0..100):
        // Very low diffuse luma (dark carbon/hydrocarbon slick, luma < 62) OR dark amber-brown oil sheen,
        // plus strong 850nm NIR absorption (ir8 in 18..68 when available)
        double greaseScore = 0.0;
        if (luma < 64.0) {
            // Dark grease / black molybdenum / oil sludge contrast against bright steel
            greaseScore = std::clamp((72.0 - luma) * 1.55, 0.0, 100.0);
            // Warm amber oil film bonus
            if (r > b + 10.0 && g >= b) greaseScore = std::min(100.0, greaseScore + 12.0);
        }
        if (domain == PerceptionDomain::LowLightActiveIr && ir8 >= 15 && ir8 < 65) {
            greaseScore = std::max(greaseScore, 80.0);
        }

        // 3. DIRT / SHOP GRIME / MILL DUST SCORE (0..100):
        // Mid-dark matte dulling (luma 62..126, significantly darker than clean steel refLuma ~175,
        // without pure ferric orange redness; e.g. muddy tan, olive-gray dust, weld soot)
        double grimeScore = 0.0;
        double lumaDrop = refLuma - luma;
        if (luma >= 58.0 && luma <= 132.0 && lumaDrop >= 36.0 && rustScore < 55.0) {
            double mudTint = std::max(0.0, (r - b) * 0.45); // earthy/tan grime boost
            grimeScore = std::clamp((lumaDrop - 24.0) * 1.15 + mudTint, 0.0, 96.0);
        }

        // Pick dominant enabled contaminant class exceeding user threshold
        uint8_t bestClass = CONTAM_NONE;
        double bestScore  = 0.0;

        if ((enabledMask & CONTAM_RUST) && rustScore >= thresholdPct && rustScore >= bestScore) {
            bestScore = rustScore;
            bestClass = CONTAM_RUST;
        }
        if ((enabledMask & CONTAM_GREASE) && greaseScore >= thresholdPct && greaseScore >= bestScore) {
            bestScore = greaseScore;
            bestClass = CONTAM_GREASE;
        }
        if ((enabledMask & CONTAM_GRIME) && grimeScore >= thresholdPct && grimeScore >= bestScore) {
            bestScore = grimeScore;
            bestClass = CONTAM_GRIME;
        }

        if (bestScoreOut) *bestScoreOut = bestScore;
        return bestClass;
    }

    static SmartPatternRecommendation computeSmartPattern(
        const std::unordered_map<GridKey, CellData, GridHash>& surfaceGrid,
        double minTx, double maxTx, double minTy, double maxTy, double cellM,
        size_t rustPts, size_t greasePts, size_t grimePts)
    {
        SmartPatternRecommendation rec;
        if (surfaceGrid.empty()) return rec;

        double cx = 0.0, cy = 0.0;
        size_t activeCells = 0;
        Vec3 normSum{0, 0, 0};
        for (const auto& [k, c] : surfaceGrid) {
            if (c.targetCount <= 0 && !c.isBuffer) continue;
            if (c.totalCount <= 0) continue;
            Vec3 p = c.sumPos / double(c.totalCount);
            cx += p.x; cy += p.y;
            normSum = normSum + c.sumNorm.normalized();
            activeCells++;
        }
        if (activeCells == 0) return rec;
        cx /= double(activeCells);
        cy /= double(activeCells);
        Vec3 meanNorm = normSum.normalized();

        double cxx = 0.0, cyy = 0.0, cxy = 0.0;
        std::vector<double> angDevs;
        angDevs.reserve(activeCells);
        for (const auto& [k, c] : surfaceGrid) {
            if ((c.targetCount <= 0 && !c.isBuffer) || c.totalCount <= 0) continue;
            Vec3 p = c.sumPos / double(c.totalCount);
            double dx = p.x - cx, dy = p.y - cy;
            cxx += dx * dx; cyy += dy * dy; cxy += dx * dy;
            double d = std::clamp(c.sumNorm.normalized().dot(meanNorm), -1.0, 1.0);
            angDevs.push_back(std::acos(d) * 180.0 / kPi);
        }
        cxx /= double(activeCells); cyy /= double(activeCells); cxy /= double(activeCells);
        double tr = cxx + cyy;
        double det = cxx * cyy - cxy * cxy;
        double disc = std::sqrt(std::max(0.0, 0.25 * tr * tr - det));
        double eig1 = std::max(1e-8, 0.5 * tr + disc);
        double eig2 = std::max(1e-8, 0.5 * tr - disc);

        rec.spanMajorMm = std::max(10.0, 3.464 * std::sqrt(eig1) * 1000.0);
        rec.spanMinorMm = std::max(8.0,  3.464 * std::sqrt(eig2) * 1000.0);
        rec.aspectRatio = rec.spanMajorMm / std::max(8.0, rec.spanMinorMm);

        double cosTilt = std::max(0.35, std::fabs(meanNorm.z));
        rec.areaCm2 = (double(activeCells) * (cellM * 100.0) * (cellM * 100.0)) / cosTilt;

        std::sort(angDevs.begin(), angDevs.end());
        rec.normalSpreadDeg = angDevs[size_t(0.90 * double(angDevs.size() - 1))];

        int bboxX = std::max(1, int(std::round((maxTx - minTx) / cellM)) + 1);
        int bboxY = std::max(1, int(std::round((maxTy - minTy) / cellM)) + 1);
        double fillFrac = double(activeCells) / double(std::max(1, bboxX * bboxY));
        rec.voidRatio = std::clamp(1.0 - fillFrac, 0.0, 1.0);

        bool greaseDominant = (greasePts > rustPts && greasePts >= grimePts && greasePts > 50);

        if (rec.spanMinorMm < 42.0 || rec.aspectRatio > 2.75) {
            rec.waveformSlot = 6; // 6: Sine-Wave
            rec.scanWidthMm  = std::clamp(std::round(rec.spanMinorMm * 0.90), 18.0, 45.0);
            rec.stepoverMm   = std::clamp(std::round(rec.scanWidthMm * 0.75), 15.0, 35.0);
            rec.powerPct     = greaseDominant ? 32.0 : 40.0;
            rec.freqHz       = greaseDominant ? 3200.0 : 2000.0;
            rec.dutyPct      = greaseDominant ? 20.0 : 30.0;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "Narrow Strip (%.0fx%.0fmm, AR %.1f) -> Sine-Wave",
                rec.spanMajorMm, rec.spanMinorMm, rec.aspectRatio);
            rec.rationale = buf;
        } else if (greaseDominant && rec.normalSpreadDeg <= 18.0) {
            // Grease / oil film: Spiral-Star high-freq low-duty sweep vaporizes hydrocarbons evenly without flare-up!
            rec.waveformSlot = 8; // 8: Spiral-Star
            rec.scanWidthMm  = std::clamp(std::round(rec.spanMinorMm * 0.70), 30.0, 55.0);
            rec.stepoverMm   = std::clamp(std::round(rec.scanWidthMm * 0.78), 22.0, 42.0);
            rec.powerPct     = 34.0;
            rec.freqHz       = 3500.0; // High kHz pulse freq prevents oil flash/soot re-deposition
            rec.dutyPct      = 22.0;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "Grease/Oil Film (%.0f cm2) -> High-Freq Spiral", rec.areaCm2);
            rec.rationale = buf;
        } else if (rec.normalSpreadDeg > 18.0 || (rec.voidRatio > 0.16 && rec.areaCm2 < 250.0)) {
            rec.waveformSlot = 3; // 3: Fill-Disc
            rec.scanWidthMm  = 25.0;
            rec.stepoverMm   = 20.0;
            rec.powerPct     = 38.0;
            rec.freqHz       = 2500.0;
            rec.dutyPct      = 25.0;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "Bevel/Holes (%.0f deg spread, %.0f%% void) -> Fill-Disc",
                rec.normalSpreadDeg, rec.voidRatio * 100.0);
            rec.rationale = buf;
        } else if (rec.normalSpreadDeg >= 6.5 && rec.areaCm2 >= 120.0) {
            rec.waveformSlot = 5; // 5: Circ-Hatch
            rec.scanWidthMm  = 45.0;
            rec.stepoverMm   = 35.0;
            rec.powerPct     = 45.0;
            rec.freqHz       = 1800.0;
            rec.dutyPct      = 35.0;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "Curved Shell (%.0f cm2, %.1f deg) -> Circ-Hatch",
                rec.areaCm2, rec.normalSpreadDeg);
            rec.rationale = buf;
        } else if (rec.areaCm2 < 32.0) {
            rec.waveformSlot = 7; // 7: Radial-Star
            rec.scanWidthMm  = 26.0;
            rec.stepoverMm   = 20.0;
            rec.powerPct     = 48.0;
            rec.freqHz       = 2200.0;
            rec.dutyPct      = 35.0;
            rec.rationale    = "Localized Spot (<32 cm2) -> Radial-Star";
        } else {
            rec.waveformSlot = 4; // 4: Rect-Hatch
            rec.scanWidthMm  = std::clamp(std::round(rec.spanMinorMm * 0.85), 50.0, 95.0);
            rec.stepoverMm   = std::clamp(std::round(rec.scanWidthMm * 0.85), 45.0, 85.0);
            rec.powerPct     = 55.0;
            rec.freqHz       = 1500.0;
            rec.dutyPct      = 40.0;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "Flat Plate (%.0f cm2, %.1f deg) -> Rect-Hatch",
                rec.areaCm2, rec.normalSpreadDeg);
            rec.rationale = buf;
        }

        rec.waveformName = relfarWaveformTitle(rec.waveformSlot);
        return rec;
    }

    static PlanningReport runPipeline(
        const std::vector<PlyVertexRGBA>& scannerCloud,
        const Mat4& T_base_flange,
        const Mat4& T_flange_scanner,
        const Mat4& T_flange_laser,
        double tableZ = -0.55,
        double swathWidthM = 0.085,
        double alongStepM  = 0.015,
        double standoffM   = 0.800,
        const RobotProfile& prof = RobotProfile{},
        bool useSmartPattern = false,
        PerceptionDomain requestedDomain = PerceptionDomain::AutoAdaptive,
        const ContaminantFilterConfig& filter = ContaminantFilterConfig{},
        std::vector<uint8_t>* perPointClassOut = nullptr,
        const SubsystemToggles& toggles = SubsystemToggles{},
        bool turret90Mode = false)
    {
        PlanningReport rep;
        rep.simBenchBypassActive = !toggles.collisionGate;
        rep.totalBasePoints = scannerCloud.size();
        if (perPointClassOut) perPointClassOut->assign(scannerCloud.size(), CONTAM_NONE);
        if (scannerCloud.empty()) {
            rep.firstFaultReason = "EMPTY_POINT_CLOUD";
            return rep;
        }
        Mat4 T_base_scanner = T_base_flange * T_flange_scanner;

        std::vector<Vec3> basePos(scannerCloud.size());
        std::vector<Vec3> baseNorm(scannerCloud.size());

        // 1. Parallel Base-Frame Transform + Clean-Substrate Reference Luma Estimation
        double sumLuma = 0.0, sumIr = 0.0;
        long long darkCnt = 0, irSatCnt = 0;

        #pragma omp parallel for schedule(static) reduction(+:sumLuma,sumIr,darkCnt,irSatCnt)
        for (long long i = 0; i < (long long)scannerCloud.size(); ++i) {
            const auto& v = scannerCloud[size_t(i)];
            basePos[size_t(i)]  = T_base_scanner.transformPoint({v.x, v.y, v.z});
            baseNorm[size_t(i)] = T_base_scanner.transformVector({v.nx, v.ny, v.nz}).normalized();

            double luma = 0.299 * v.r + 0.587 * v.g + 0.114 * v.b;
            sumLuma += luma;
            sumIr   += double(v.a);
            if (luma < 32.0) darkCnt++;
            if (v.a >= 245 && v.a < 255) irSatCnt++;
        }

        const double invN = 1.0 / double(scannerCloud.size());
        rep.lighting.rgbLumaMean    = sumLuma * invN;
        rep.lighting.rgbDarkPct     = 100.0 * double(darkCnt) * invN;
        rep.lighting.irMean         = sumIr * invN;
        rep.lighting.irSaturatedPct = 100.0 * double(irSatCnt) * invN;

        PerceptionDomain activeDom = requestedDomain;
        if (activeDom == PerceptionDomain::AutoAdaptive) {
            if (rep.lighting.rgbLumaMean < 35.0 || rep.lighting.rgbDarkPct > 65.0) {
                activeDom = PerceptionDomain::LowLightActiveIr;
                rep.lighting.detectedRegime = "LOW_LIGHT_DARK";
            } else if (rep.lighting.irSaturatedPct > 12.0) {
                activeDom = PerceptionDomain::MixedSparseDepthRgb;
                rep.lighting.detectedRegime = "DAYLIGHT_IR_WASHOUT";
            } else {
                activeDom = PerceptionDomain::ActiveIrRgbd;
                rep.lighting.detectedRegime = "NOMINAL";
            }
        } else {
            rep.lighting.detectedRegime = perceptionDomainName(activeDom);
        }
        rep.lighting.activeDomain = activeDom;

        const double lumaGain = (toggles.domainInfill && activeDom == PerceptionDomain::LowLightActiveIr)
            ? std::clamp(135.0 / std::max(8.0, rep.lighting.rgbLumaMean), 1.5, 9.0)
            : 1.0;

        // Estimate clean bare-metal substrate brightness (80th percentile luma of non-table part points)
        std::vector<double> lumaSamples;
        lumaSamples.reserve(2048);
        size_t sampleStride = std::max<size_t>(1, scannerCloud.size() / 2048);
        for (size_t i = 0; i < scannerCloud.size(); i += sampleStride) {
            if (basePos[i].z <= tableZ + 0.006) continue;
            const auto& v = scannerCloud[i];
            lumaSamples.push_back(0.299 * v.r + 0.587 * v.g + 0.114 * v.b);
        }
        double cleanRefLuma = 178.0;
        if (!lumaSamples.empty()) {
            std::sort(lumaSamples.begin(), lumaSamples.end());
            cleanRefLuma = lumaSamples[size_t(0.80 * double(lumaSamples.size() - 1))];
        }

        // 2. First Pass: Classify Rust / Grease / Grime across ALL solid part cells & compute auto-boundary if needed
        constexpr double kCellM = 0.005;
        std::unordered_map<GridKey, CellData, GridHash> surfaceGrid;
        std::vector<Vec3> obstacleCloud;
        obstacleCloud.reserve(4000);

        double rawMinX = 1e9, rawMaxX = -1e9, rawMinY = 1e9, rawMaxY = -1e9;
        double sumTargetZ = 0.0;
        size_t rawHitCount = 0;
        size_t nonTableIdx = 0;

        std::vector<uint8_t> rawPointClass(scannerCloud.size(), CONTAM_NONE);

        for (size_t i = 0; i < scannerCloud.size(); ++i) {
            const Vec3& p = basePos[i];
            const Vec3& n = baseNorm[i];
            const auto& v = scannerCloud[i];

            if (p.z <= tableZ + 0.006) {
                rep.tablePointsRemoved++;
                continue;
            }

            // Record every solid part surfel in 3D multi-sided surfaceGrid (top decks, bevels, and vertical walls separated!)
            GridKey gk = makeSurfelKey(p, n, kCellM);
            auto& cell = surfaceGrid[gk];
            cell.sumPos  = cell.sumPos + p;
            cell.sumNorm = cell.sumNorm + n;
            cell.sumR   += double(v.r);
            cell.sumG   += double(v.g);
            cell.sumB   += double(v.b);
            cell.totalCount++;

            uint8_t cls = classifyContaminantPoint(
                v.r, v.g, v.b, v.a, cleanRefLuma, activeDom, lumaGain,
                filter.enabledMask, filter.thresholdPct);
            rawPointClass[i] = cls;

            if (cls != CONTAM_NONE) {
                rawMinX = std::min(rawMinX, p.x); rawMaxX = std::max(rawMaxX, p.x);
                rawMinY = std::min(rawMinY, p.y); rawMaxY = std::max(rawMaxY, p.y);
                sumTargetZ += p.z;
                rawHitCount++;
            } else {
                rep.obstaclePoints++;
                if ((nonTableIdx++ % 12) == 0) {
                    obstacleCloud.push_back(p);
                }
            }
        }

        // Determine active Moddable ROI Boundary Box (auto-fitted around detected contaminants + margin, or user-modified!)
        double marginM = std::max(0.0, filter.autoMarginMm * 0.001) + std::max(0.0, filter.bufferMm * 0.001);
        if (filter.customBoundary) {
            rep.activeBoundMinX = std::min(filter.boundMinX, filter.boundMaxX);
            rep.activeBoundMaxX = std::max(filter.boundMinX, filter.boundMaxX);
            rep.activeBoundMinY = std::min(filter.boundMinY, filter.boundMaxY);
            rep.activeBoundMaxY = std::max(filter.boundMinY, filter.boundMaxY);
        } else if (rawHitCount > 0) {
            rep.activeBoundMinX = rawMinX - marginM;
            rep.activeBoundMaxX = rawMaxX + marginM;
            rep.activeBoundMinY = rawMinY - marginM;
            rep.activeBoundMaxY = rawMaxY + marginM;
        } else {
            rep.activeBoundMinX = 0.45; rep.activeBoundMaxX = 0.80;
            rep.activeBoundMinY = -0.25; rep.activeBoundMaxY = 0.25;
        }
        rep.activeBoundZ = (rawHitCount > 0) ? (sumTargetZ / double(rawHitCount)) : (tableZ + 0.08);

        // Apply Moddable Boundary Gate to points & populate per-face chart bounds & per-surfel contaminant counts
        double minTx = 1e9, maxTx = -1e9, minTy = 1e9, maxTy = -1e9;
        std::array<double, 6> faceMinU, faceMaxU, faceMinV, faceMaxV;
        std::array<bool, 6> faceActive{};
        faceMinU.fill(1e9); faceMaxU.fill(-1e9);
        faceMinV.fill(1e9); faceMaxV.fill(-1e9);

        for (size_t i = 0; i < scannerCloud.size(); ++i) {
            uint8_t cls = rawPointClass[i];
            if (cls == CONTAM_NONE) continue;
            const Vec3& p = basePos[i];
            const Vec3& n = baseNorm[i];
            bool insideBox = (p.x >= rep.activeBoundMinX && p.x <= rep.activeBoundMaxX &&
                              p.y >= rep.activeBoundMinY && p.y <= rep.activeBoundMaxY);
            if (!insideBox) {
                rawPointClass[i] = CONTAM_NONE;
                continue;
            }
            rep.targetRustPoints++;
            if (cls == CONTAM_RUST)   rep.rustClassPoints++;
            if (cls == CONTAM_GREASE) rep.greaseClassPoints++;
            if (cls == CONTAM_GRIME)  rep.grimeClassPoints++;

            minTx = std::min(minTx, p.x); maxTx = std::max(maxTx, p.x);
            minTy = std::min(minTy, p.y); maxTy = std::max(maxTy, p.y);

            double cu = 0.0, cv = 0.0;
            GridKey gk = makeSurfelKey(p, n, kCellM, &cu, &cv);
            faceActive[size_t(gk.face)] = true;
            faceMinU[size_t(gk.face)] = std::min(faceMinU[size_t(gk.face)], cu);
            faceMaxU[size_t(gk.face)] = std::max(faceMaxU[size_t(gk.face)], cu);
            faceMinV[size_t(gk.face)] = std::min(faceMinV[size_t(gk.face)], cv);
            faceMaxV[size_t(gk.face)] = std::max(faceMaxV[size_t(gk.face)], cv);

            auto& cell = surfaceGrid[gk];
            cell.targetCount++;
            if (cls == CONTAM_RUST)   cell.rustHits++;
            if (cls == CONTAM_GREASE) cell.greaseHits++;
            if (cls == CONTAM_GRIME)  cell.grimeHits++;
        }

        if (rep.targetRustPoints == 0) {
            rep.firstFaultReason = "NO_TARGET_SURFACE_DETECTED";
            return rep;
        }

        // 2b. Two-Tier Field Daylight / Solar-Washout Sparse-Z + Edge-Aware RGB Completion (per 3D face)
        if (toggles.domainInfill &&
            (activeDom == PerceptionDomain::MixedSparseDepthRgb || activeDom == PerceptionDomain::RgbOnlyMetricPrior)) {
            std::vector<std::pair<GridKey, CellData>> infilled;

            for (int f = 0; f < 6; ++f) {
                if (!faceActive[size_t(f)]) continue;
                int iuMin = int(std::floor(faceMinU[size_t(f)] / kCellM));
                int iuMax = int(std::floor(faceMaxU[size_t(f)] / kCellM));
                int ivMin = int(std::floor(faceMinV[size_t(f)] / kCellM));
                int ivMax = int(std::floor(faceMaxV[size_t(f)] / kCellM));

                // Tier 1a: Immediate structured-IR speckle dropout bridge (preserves >=25mm bolt holes)
                for (int ix = iuMin + 1; ix <= iuMax - 1; ++ix) {
                    for (int iy = ivMin + 1; iy <= ivMax - 1; ++iy) {
                        GridKey gk{f, ix, iy};
                        auto curIt = surfaceGrid.find(gk);
                        if (curIt != surfaceGrid.end() && curIt->second.targetCount > 0) continue;

                        auto hasTarget = [&](int x, int y) {
                            auto it = surfaceGrid.find({f, x, y});
                            return it != surfaceGrid.end() && it->second.targetCount > 0 && !it->second.synthesizedFromSparse;
                        };
                        if (!((hasTarget(ix - 1, iy) && hasTarget(ix + 1, iy)) ||
                              (hasTarget(ix, iy - 1) && hasTarget(ix, iy + 1)))) continue;

                        Vec3 wPos{0, 0, 0}, wNorm{0, 0, 0};
                        int nbrs = 0;
                        for (int dx = -1; dx <= 1; ++dx) {
                            for (int dy = -1; dy <= 1; ++dy) {
                                if (dx == 0 && dy == 0) continue;
                                auto nit = surfaceGrid.find({f, ix + dx, iy + dy});
                                if (nit != surfaceGrid.end() && nit->second.targetCount > 0 && !nit->second.synthesizedFromSparse) {
                                    wPos  = wPos + (nit->second.sumPos / double(nit->second.totalCount));
                                    wNorm = wNorm + nit->second.sumNorm.normalized();
                                    nbrs++;
                                }
                            }
                        }
                        if (nbrs >= 4) {
                            CellData syn;
                            Vec3 meanP = wPos / double(nbrs);
                            Vec3 nrm = wNorm.normalized();
                            double cellCu = (double(ix) + 0.5) * kCellM;
                            double cellCv = (double(iy) + 0.5) * kCellM;
                            if (f == 0 && std::fabs(nrm.z) > 0.25) {
                                double dz = -(nrm.x * (cellCu - meanP.x) + nrm.y * (cellCv - meanP.y)) / nrm.z;
                                syn.sumPos = Vec3{cellCu, cellCv, meanP.z + dz};
                            } else {
                                syn.sumPos = meanP;
                            }
                            syn.sumNorm = nrm;
                            syn.targetCount = 1;
                            syn.totalCount = 1;
                            syn.synthesizedFromSparse = true;
                            infilled.push_back({gk, syn});
                        }
                    }
                }
                for (const auto& kv : infilled) surfaceGrid[kv.first] = kv.second;

                // Tier 1b: Wide Glare-Spot Edge-Aware Joint-Bilateral RGB-Guided Completion (up to 60mm radius in RgbOnlyMetricPrior!)
                if (activeDom == PerceptionDomain::RgbOnlyMetricPrior) {
                    std::vector<RgbGuidedAnchor> anchors;
                    std::vector<RgbGuidedQuery> queries;
                    for (int ix = iuMin; ix <= iuMax; ++ix) {
                        for (int iy = ivMin; iy <= ivMax; ++iy) {
                            auto it = surfaceGrid.find({f, ix, iy});
                            if (it != surfaceGrid.end() && it->second.targetCount > 0 && !it->second.synthesizedFromSparse) {
                                const auto& c = it->second;
                                double inv = 1.0 / double(std::max(1, c.totalCount));
                                anchors.push_back(RgbGuidedAnchor{
                                    ix, iy, c.sumPos * inv, c.sumNorm.normalized(),
                                    {c.sumR * inv, c.sumG * inv, c.sumB * inv}
                                });
                            } else if (it == surfaceGrid.end()) {
                                queries.push_back(RgbGuidedQuery{
                                    ix, iy, (double(ix) + 0.5) * kCellM, (double(iy) + 0.5) * kCellM,
                                    false, {160.0, 70.0, 45.0}
                                });
                            }
                        }
                    }
                    auto recs = RgbDepthFallbackEngine::reconstructEdgeAwareSparseZRgb(anchors, queries, kCellM, 0.060, 32.0);
                    for (const auto& rc : recs) {
                        CellData syn;
                        syn.sumPos  = rc.reconstructedPos;
                        syn.sumNorm = rc.reconstructedNormal;
                        syn.targetCount = 1;
                        syn.totalCount  = 1;
                        syn.synthesizedFromSparse = true;
                        surfaceGrid[{f, rc.iu, rc.iv}] = syn;
                        infilled.push_back({{f, rc.iu, rc.iv}, syn});
                    }
                }
            }
            rep.lighting.infilledCells = infilled.size();
        }

        // 2c. Surface-Constrained Buffer Dilation / Erosion (`filter.bufferMm`, coplanar dot >= 0.85 within each 3D face!):
        int bufCells = toggles.bufferDilation ? int(std::round(filter.bufferMm / (kCellM * 1000.0))) : 0;
        if (bufCells > 0) {
            std::vector<GridKey> seedKeys;
            seedKeys.reserve(surfaceGrid.size());
            for (const auto& [gk, c] : surfaceGrid) {
                if (c.targetCount > 0) seedKeys.push_back(gk);
            }
            double rMax2 = (filter.bufferMm * 0.001) * (filter.bufferMm * 0.001) + 1e-6;
            for (const auto& sk : seedKeys) {
                for (int dx = -bufCells; dx <= bufCells; ++dx) {
                    for (int dy = -bufCells; dy <= bufCells; ++dy) {
                        if (dx == 0 && dy == 0) continue;
                        double dist2 = double(dx * dx + dy * dy) * (kCellM * kCellM);
                        if (dist2 > rMax2) continue;
                        GridKey nk{sk.face, sk.ix + dx, sk.iy + dy};
                        auto it = surfaceGrid.find(nk);
                        if (it != surfaceGrid.end() && it->second.totalCount > 0 && it->second.targetCount == 0 && !it->second.isBuffer) {
                            const auto& seedCell = surfaceGrid[sk];
                            if (it->second.sumNorm.normalized().dot(seedCell.sumNorm.normalized()) < 0.85) continue;
                            Vec3 cp = it->second.sumPos / double(it->second.totalCount);
                            if (cp.x >= rep.activeBoundMinX && cp.x <= rep.activeBoundMaxX &&
                                cp.y >= rep.activeBoundMinY && cp.y <= rep.activeBoundMaxY) {
                                it->second.isBuffer = true;
                                rep.bufferCellsAdded++;
                                minTx = std::min(minTx, cp.x); maxTx = std::max(maxTx, cp.x);
                                minTy = std::min(minTy, cp.y); maxTy = std::max(maxTy, cp.y);
                                double bu = 0.0, bv = 0.0;
                                makeSurfelKey(cp, it->second.sumNorm.normalized(), kCellM, &bu, &bv);
                                faceMinU[size_t(sk.face)] = std::min(faceMinU[size_t(sk.face)], bu);
                                faceMaxU[size_t(sk.face)] = std::max(faceMaxU[size_t(sk.face)], bu);
                                faceMinV[size_t(sk.face)] = std::min(faceMinV[size_t(sk.face)], bv);
                                faceMaxV[size_t(sk.face)] = std::max(faceMaxV[size_t(sk.face)], bv);
                            }
                        }
                    }
                }
            }
        } else if (bufCells < 0) {
            int ero = -bufCells;
            std::vector<GridKey> toClear;
            for (const auto& [gk, c] : surfaceGrid) {
                if (c.targetCount <= 0) continue;
                bool nearEdge = false;
                for (int dx = -ero; dx <= ero && !nearEdge; ++dx) {
                    for (int dy = -ero; dy <= ero; ++dy) {
                        auto it = surfaceGrid.find({gk.face, gk.ix + dx, gk.iy + dy});
                        if (it == surfaceGrid.end() || it->second.targetCount <= 0) { nearEdge = true; break; }
                    }
                }
                if (nearEdge) toClear.push_back(gk);
            }
            for (const auto& gk : toClear) surfaceGrid[gk].targetCount = 0;
        }

        // Populate optional per-point output mask (including CONTAM_BUFFER halo for 3D visualization!)
        if (perPointClassOut) {
            for (size_t i = 0; i < scannerCloud.size(); ++i) {
                if (basePos[i].z <= tableZ + 0.006) continue;
                if (rawPointClass[i] != CONTAM_NONE) {
                    (*perPointClassOut)[i] = rawPointClass[i];
                } else {
                    GridKey gk = makeSurfelKey(basePos[i], baseNorm[i], kCellM);
                    auto it = surfaceGrid.find(gk);
                    if (it != surfaceGrid.end() && it->second.isBuffer) {
                        (*perPointClassOut)[i] = CONTAM_BUFFER;
                    }
                }
            }
        }

        // 3. Smart Guess Pattern Recommendation (incorporates grease vs rust physics!)
        rep.smartPattern = computeSmartPattern(
            surfaceGrid, minTx, maxTx, minTy, maxTy, kCellM,
            rep.rustClassPoints, rep.greaseClassPoints, rep.grimeClassPoints);

        bool applySmart = useSmartPattern && toggles.smartPattern;
        double requestedStepM = applySmart ? (rep.smartPattern.stepoverMm * 0.001) : swathWidthM;
        bool hasCreaseOrVoid = toggles.smartPattern && (rep.smartPattern.normalSpreadDeg > 20.0 || rep.smartPattern.voidRatio > 0.15);
        double effectiveStepoverM = hasCreaseOrVoid ? std::min(requestedStepM, 0.020) : requestedStepM;
        rep.effectiveStepoverMm = effectiveStepoverM * 1000.0;

        // 4. Generate Multi-Sided 3D Tangent Raster Passes across all active surface faces (+Z, -Z, +X, -X, +Y, -Y)
        std::vector<LaserWaypoint> candidates;
        int passIdx = 0;
        for (int f = 0; f < 6; ++f) {
            if (!faceActive[size_t(f)]) continue;
            rep.detectedFaceCount++;
            double uMin = faceMinU[size_t(f)], uMax = faceMaxU[size_t(f)];
            double vMin = faceMinV[size_t(f)], vMax = faceMaxV[size_t(f)];

            bool forwardV = true;
            for (double u = uMin + 0.005; u <= uMax + 0.002; u += effectiveStepoverM) {
                double uc = std::min(u, uMax - 0.002);
                std::vector<double> vSamples;
                for (double v = vMin; v <= vMax + 1e-6; v += alongStepM) {
                    vSamples.push_back(v);
                }
                if (!forwardV) std::reverse(vSamples.begin(), vSamples.end());
                forwardV = !forwardV;

                bool passHasPoints = false;
                for (double v : vSamples) {
                    rep.candidateWaypoints++;
                    GridKey gk{f, int(std::floor(uc / kCellM)), int(std::floor(v / kCellM))};
                    auto it = surfaceGrid.find(gk);
                    if (it == surfaceGrid.end() || (it->second.targetCount == 0 && !it->second.isBuffer)) {
                        rep.voidMaskedWaypoints++;
                        continue;
                    }
                    Vec3 avgPos  = it->second.sumPos / double(std::max(1, it->second.totalCount));
                    Vec3 avgNorm = it->second.sumNorm.normalized();
                    double sev = (it->second.isBuffer && it->second.targetCount == 0)
                        ? 0.20
                        : std::clamp(double(it->second.targetCount) / double(std::max(1, it->second.totalCount)), 0.35, 1.0);
                    bool rgbInfilled = it->second.synthesizedFromSparse;
                    if (rgbInfilled) rep.rgbInfilledWaypoints++;
                    candidates.push_back({avgPos, avgNorm, passIdx, {}, sev, {}, rgbInfilled});
                    passHasPoints = true;
                }
                if (passHasPoints) passIdx++;
            }
        }
        rep.passCount = passIdx;

        // 5. Parallel Kinematics, Umbilical Limits, Capsule Collision, Beam-Occlusion & Optional 90-deg Turret Sweep Gate
        std::vector<IkCollisionVerdict> verdicts(candidates.size());
        #pragma omp parallel for schedule(dynamic)
        for (long long i = 0; i < (long long)candidates.size(); ++i) {
            verdicts[size_t(i)] = Ur12eKinematicsAndCollision::verifyPoseAndClearance(
                candidates[size_t(i)].surfacePt,
                candidates[size_t(i)].surfaceNormal,
                T_flange_laser,
                T_flange_scanner,
                obstacleCloud,
                tableZ,
                UrJoints{{0.0, -1.57, -1.57, -1.57, 1.57, 0.0}},
                standoffM,
                prof,
                turret90Mode);
        }

        rep.allWaypointsApproved = !candidates.empty();
        for (size_t i = 0; i < candidates.size(); ++i) {
            const auto& vd = verdicts[i];
            if (vd.ikReachable && vd.umbilicalSafe) {
                rep.minTableClearanceMm = std::min(rep.minTableClearanceMm, vd.minTableClearanceM * 1000.0);
                rep.minObstacleClearanceMm = std::min(rep.minObstacleClearanceMm, vd.minObstacleClearanceM * 1000.0);
            }
            if (vd.approved()) {
                candidates[i].verifiedJoints = vd.bestJoints;
                candidates[i].safeBranches   = vd.safeBranches;
                rep.trajectory.push_back(candidates[i]);
                rep.approvedWaypoints++;
            } else if (!toggles.collisionGate && vd.ikReachable) {
                // Bench Sim Bypass: allow 3D visual inspection of colliding/occluded poses while flagging fault!
                candidates[i].verifiedJoints = vd.bestJoints;
                candidates[i].safeBranches   = {vd.bestJoints};
                rep.trajectory.push_back(candidates[i]);
                rep.approvedWaypoints++;
                rep.simBypassedFaults++;
                if (rep.firstFaultReason == "NONE") rep.firstFaultReason = vd.faultReason;
            } else {
                rep.allWaypointsApproved = false;
                if (rep.firstFaultReason == "NONE") {
                    rep.firstFaultReason = vd.faultReason;
                }
            }
        }
        rep.obstacleCloudSample = obstacleCloud;

        return rep;
    }
};

} // namespace bigboi
