#include "../include/math3d.hpp"
#include <cstdio>
#include <random>
#include <filesystem>
#include <iomanip>

namespace fs = std::filesystem;
using namespace bigboi;

// Standardized Cell Calibration Constants
// UR12e Base at (0,0,0) on 0.55m pedestal -> Worktable at z = -0.55m
static constexpr double kTableZ = -0.55;

static Mat4 defaultFlangeToScanner() {
    // Realistic wrist bracket offset: +65mm X, -85mm Y, +42mm Z, slight pitch/roll
    return Mat4::fromUrPose(0.065, -0.085, 0.042, 0.1396, -0.2182, 0.0524);
}

static Mat4 defaultFlangeToLaser() {
    // RelFar FWH20-DC30A-V4-T laser aperture mounted on UR12e flange (+0mm X, +75mm Y, +110mm Z)
    // Laser optical axis +Z points straight along tool +Z, unified F800mm focal plane at +0.800m
    return Mat4::fromUrPose(0.000, 0.075, 0.110, 0.0, 0.0, 0.0);
}

static void writeMat4Json(std::ostream& os, const Mat4& T) {
    os << "[";
    for (int i = 0; i < 16; ++i) {
        if (i > 0) os << ", ";
        os << std::fixed << std::setprecision(7) << T.m[size_t(i)];
    }
    os << "]";
}

static void exportSceneBundle(
    const std::string& outDir,
    const std::string& prefix,
    const std::vector<PlyVertexRGBA>& baseClean,
    const Mat4& T_base_flange,
    const Mat4& T_flange_scanner,
    const Mat4& T_flange_laser,
    double noiseSigmaM,
    uint64_t seed,
    const std::string& expectedVerdict,
    double targetAreaCm2,
    const std::string& extraNotes,
    const std::vector<bool>* occlusionMask = nullptr)
{
    fs::create_directories(outDir);
    Mat4 T_base_scanner = T_base_flange * T_flange_scanner;
    Mat4 T_scanner_base = T_base_scanner.rigidInverse();

    std::mt19937_64 rng(seed);
    std::normal_distribution<double> gauss(0.0, noiseSigmaM);

    std::vector<PlyVertexRGBA> scannerCloud;
    scannerCloud.reserve(baseClean.size());

    for (size_t i = 0; i < baseClean.size(); ++i) {
        if (occlusionMask && !(*occlusionMask)[i]) continue;
        const auto& v = baseClean[i];
        Vec3 pBase{v.x, v.y, v.z};
        Vec3 nBase{v.nx, v.ny, v.nz};
        double jitter = gauss(rng);
        Vec3 pNoisy = pBase + nBase * jitter;

        Vec3 pScan = T_scanner_base.transformPoint(pNoisy);
        Vec3 nScan = T_scanner_base.transformVector(nBase).normalized();
        scannerCloud.push_back({
            float(pScan.x), float(pScan.y), float(pScan.z),
            float(nScan.x), float(nScan.y), float(nScan.z),
            v.r, v.g, v.b, 255
        });
    }

    std::string gtPath = (fs::path(outDir) / (prefix + "_ground_truth_base.ply")).string();
    std::string scPath = (fs::path(outDir) / (prefix + "_scanner.ply")).string();
    std::string jsPath = (fs::path(outDir) / (prefix + "_capture_pose.json")).string();

    saveBinaryPly(gtPath, baseClean);
    saveBinaryPly(scPath, scannerCloud);

    auto urPose = T_base_flange.toUrPose();
    std::ofstream js(jsPath);
    js << "{\n"
       << "  \"scene\": \"" << prefix << "\",\n"
       << "  \"z_table_m\": " << kTableZ << ",\n"
       << "  \"ur12_flange_pose_rtde\": ["
       << urPose[0] << ", " << urPose[1] << ", " << urPose[2] << ", "
       << urPose[3] << ", " << urPose[4] << ", " << urPose[5] << "],\n"
       << "  \"T_base_flange\": "; writeMat4Json(js, T_base_flange); js << ",\n"
       << "  \"T_flange_scanner\": "; writeMat4Json(js, T_flange_scanner); js << ",\n"
       << "  \"T_flange_laser\": "; writeMat4Json(js, T_flange_laser); js << ",\n"
       << "  \"target_area_cm2\": " << std::fixed << std::setprecision(2) << targetAreaCm2 << ",\n"
       << "  \"expected_verdict\": \"" << expectedVerdict << "\",\n"
       << "  \"notes\": \"" << extraNotes << "\"\n"
       << "}\n";

    std::printf("[GEN] %-22s -> GT=%7zu pts | Scanner=%7zu pts | Expect=%s\n",
        prefix.c_str(), baseClean.size(), scannerCloud.size(), expectedVerdict.c_str());
}

// Helper: sample flat worktable around part footprint
static void addWorktable(std::vector<PlyVertexRGBA>& pts, double halfSpan, double pitch,
                         double holeMinX = 1e9, double holeMaxX = -1e9,
                         double holeMinY = 1e9, double holeMaxY = -1e9) {
    for (double x = 0.25; x <= 0.25 + 2.0 * halfSpan; x += pitch) {
        for (double y = -halfSpan; y <= halfSpan; y += pitch) {
            if (x >= holeMinX && x <= holeMaxX && y >= holeMinY && y <= holeMaxY) continue;
            pts.push_back({float(x), float(y), float(kTableZ), 0.f, 0.f, 1.f, 120, 125, 130, 255});
        }
    }
}

// 1. Flat Coupon (300mm x 200mm on z=-0.55m table, 100mm x 80mm central rust patch)
static void genFlatCoupon(const std::string& rootDir, uint64_t seed) {
    std::vector<PlyVertexRGBA> pts;
    const double pitch = 0.0015; // 1.5mm pitch for fast high-density benchmark
    addWorktable(pts, 0.45, 0.004, 0.48, 0.68, -0.15, 0.15);

    size_t rustCount = 0;
    for (double x = 0.48; x <= 0.68; x += pitch) {
        for (double y = -0.15; y <= 0.15; y += pitch) {
            bool isRust = (std::fabs(x - 0.58) <= 0.04 && std::fabs(y) <= 0.05);
            if (isRust) rustCount++;
            uint8_t r = isRust ? 165 : 180;
            uint8_t g = isRust ?  65 : 185;
            uint8_t b = isRust ?  40 : 190;
            pts.push_back({float(x), float(y), float(kTableZ + 0.010), 0.f, 0.f, 1.f, r, g, b, 255});
        }
    }
    double areaCm2 = double(rustCount) * (pitch * 100.0) * (pitch * 100.0);
    Mat4 T_bs = Mat4::lookAtOpticalZ({0.35, 0.0, -0.08}, {0.58, 0.0, kTableZ + 0.01});
    Mat4 T_bf = T_bs * defaultFlangeToScanner().rigidInverse();
    exportSceneBundle(rootDir + "/01_flat_coupon", "01_flat_coupon", pts,
        T_bf, defaultFlangeToScanner(), defaultFlangeToLaser(), 0.00008, seed,
        "PASS", areaCm2, "Single-pass BWT sweep / single-tile sanity check");
}

// 2. Stepped Industrial Bracket (400mm x 300mm x 150mm, 45-deg bevel, two 25mm radius through-holes)
// Fixtured at x in [0.50, 0.80]m, y centered at -0.22m (lateral Y offset clears UR12e d4=174mm J1 cylinder at ALL focal lengths!)
static void genSteppedBracket(const std::string& rootDir, uint64_t seed) {
    std::vector<PlyVertexRGBA> pts;
    const double pitch = 0.0015;
    // Keep table visible inside the two through-holes!
    for (double x = 0.25; x <= 1.05; x += 0.004) {
        for (double y = -0.55; y <= 0.35; y += 0.004) {
            bool underPart = (x >= 0.50 && x <= 0.80 && y >= -0.42 && y <= -0.02);
            double dHole1 = std::hypot(x - 0.68, y - (-0.29));
            double dHole2 = std::hypot(x - 0.68, y - (-0.15));
            if (underPart && dHole1 > 0.025 && dHole2 > 0.025) continue;
            pts.push_back({float(x), float(y), float(kTableZ), 0.f, 0.f, 1.f, 120, 125, 130, 185});
        }
    }

    size_t rustCountDeck = 0, rustCountBevel = 0;
    // Top horizontal deck: x in [0.60, 0.80], y in [-0.42, -0.02], z = -0.40m
    for (double x = 0.60; x <= 0.80; x += pitch) {
        for (double y = -0.42; y <= -0.02; y += pitch) {
            double dHole1 = std::hypot(x - 0.68, y - (-0.29));
            double dHole2 = std::hypot(x - 0.68, y - (-0.15));
            if (dHole1 <= 0.025 || dHole2 <= 0.025) continue; // 25mm radius void through-holes!

            // Oxidation patch spans x in [0.60, 0.70], y in [-0.33, -0.23] (wraps right around Hole 1 at (0.68, -0.29)!)
            bool isRust = (x >= 0.60 && x <= 0.70 && y >= -0.33 && y <= -0.23);
            if (isRust) rustCountDeck++;
            pts.push_back({
                float(x), float(y), float(-0.40),
                0.f, 0.f, 1.f,
                uint8_t(isRust ? 165 : 180), uint8_t(isRust ? 65 : 185), uint8_t(isRust ? 40 : 190),
                uint8_t(isRust ? 88 : 195)
            });
        }
    }

    // 45-degree chamfered bevel: x in [0.50, 0.60], z rises from -0.50m to -0.40m, normal=(-0.7071, 0, +0.7071)
    const float invSqrt2 = 0.70710678f;
    for (double s = 0.0; s <= 0.10 * std::sqrt(2.0); s += pitch) {
        double x = 0.50 + s * invSqrt2;
        double z = -0.50 + s * invSqrt2;
        for (double y = -0.42; y <= -0.02; y += pitch) {
            bool isRust = (x >= 0.56 && y >= -0.33 && y <= -0.23);
            if (isRust) rustCountBevel++;
            pts.push_back({
                float(x), float(y), float(z),
                -invSqrt2, 0.f, invSqrt2,
                uint8_t(isRust ? 165 : 180), uint8_t(isRust ? 65 : 185), uint8_t(isRust ? 40 : 190),
                uint8_t(isRust ? 88 : 195)
            });
        }
    }

    // Vertical front step wall: x = 0.50, z in [-0.55, -0.50]
    for (double z = -0.55; z <= -0.50; z += pitch) {
        for (double y = -0.42; y <= -0.02; y += pitch) {
            pts.push_back({0.50f, float(y), float(z), -1.f, 0.f, 0.f, 175, 180, 185, 195});
        }
    }

    double cellCm2 = (pitch * 100.0) * (pitch * 100.0);
    double areaCm2 = double(rustCountDeck + rustCountBevel) * cellCm2;
    Mat4 T_bs = Mat4::lookAtOpticalZ({0.32, -0.25, -0.05}, {0.63, -0.25, -0.43});
    Mat4 T_bf = T_bs * defaultFlangeToScanner().rigidInverse();
    exportSceneBundle(rootDir + "/02_stepped_bracket", "02_stepped_bracket", pts,
        T_bf, defaultFlangeToScanner(), defaultFlangeToLaser(), 0.00008, seed + 1,
        "PASS", areaCm2, "Multi-face bracket with 45-deg bevel and two 25mm void through-holes");
}

// 3. Doubly-Curved Aerospace/Automotive Panel (800mm x 550mm dome, exact analytical normals)
static void genCurvedPanel(const std::string& rootDir, uint64_t seed) {
    std::vector<PlyVertexRGBA> pts;
    const double pitch = 0.0025; // 2.5mm pitch across large 800x550mm surface
    addWorktable(pts, 0.60, 0.006, 0.35, 0.90, -0.40, 0.40);

    size_t rustCount = 0;
    double areaCm2 = 0.0;
    // Smooth doubly-curved dome centered at (cx=0.54, cy=0.0), z_peak = -0.38m
    // Keeps 1.000m normal-offset wrist center well inside UR12e |a2|+|a3| = 1.184m downward-wrist reach envelope!
    const double cx = 0.54, cy = 0.0;
    const double Rx = 1.35, Ry = 1.45;
    for (double x = cx - 0.250; x <= cx + 0.250; x += pitch) {
        for (double y = cy - 0.350; y <= cy + 0.350; y += pitch) {
            double dx = x - cx, dy = y - cy;
            double z = -0.38 - (dx * dx) / (2.0 * Rx) - (dy * dy) / (2.0 * Ry);
            // dz/dx = -dx/Rx, dz/dy = -dy/Ry -> outward normal proportional to (-dz/dx, -dz/dy, 1)
            double dzdx = -dx / Rx;
            double dzdy = -dy / Ry;
            Vec3 n = Vec3{-dzdx, -dzdy, 1.0}.normalized();

            // Diagonal target coating swath (600mm x 350mm rotated 20 deg)
            double ca = std::cos(0.35), sa = std::sin(0.35);
            double u =  dx * ca + dy * sa;
            double v = -dx * sa + dy * ca;
            bool isTarget = (std::fabs(u) <= 0.175 && std::fabs(v) <= 0.300);
            if (isTarget) {
                rustCount++;
                double dA = pitch * pitch * std::sqrt(1.0 + dzdx * dzdx + dzdy * dzdy);
                areaCm2 += dA * 10000.0;
            }
            pts.push_back({
                float(x), float(y), float(z),
                float(n.x), float(n.y), float(n.z),
                uint8_t(isTarget ? 170 : 185), uint8_t(isTarget ? 70 : 190), uint8_t(isTarget ? 45 : 195), 255
            });
        }
    }

    Mat4 T_bs = Mat4::lookAtOpticalZ({0.32, 0.0, +0.10}, {0.62, 0.0, -0.38});
    Mat4 T_bf = T_bs * defaultFlangeToScanner().rigidInverse();
    exportSceneBundle(rootDir + "/03_curved_panel", "03_curved_panel", pts,
        T_bf, defaultFlangeToScanner(), defaultFlangeToLaser(), 0.00010, seed + 2,
        "PASS", areaCm2, "Doubly-curved dome requiring multi-pass BWT sweep / multi-tile SLERP");
}

// 4. Deep-Pocket Collision & IK Reach Trap (with raycast MIRACO occlusion shadows)
static void genCollisionTrap(const std::string& rootDir, uint64_t seed, bool safeOnly) {
    std::vector<PlyVertexRGBA> pts;
    const double pitch = 0.0025;
    addWorktable(pts, 0.55, 0.006, 0.43, 0.93, -0.25, 0.25);

    // Recessed floor: x in [0.43, 0.93], y in [-0.25, 0.25], z = -0.50m
    size_t targetPts = 0;
    for (double x = 0.43; x <= 0.93; x += pitch) {
        for (double y = -0.25; y <= 0.25; y += pitch) {
            if (std::fabs(y - 0.02) < 0.008 && x >= 0.50 && x <= 0.85) continue; // central rib footprint
            // Safe Zone A: accessible narrow weld-fillet strip centered in front-left pocket channel (180mm x 32mm, AR ~ 5.6)
            bool isZoneA = (x >= 0.48 && x <= 0.66 && y >= -0.155 && y <= -0.123);
            if (isZoneA) targetPts++;
            pts.push_back({
                float(x), float(y), -0.50f,
                0.f, 0.f, 1.f,
                uint8_t(isZoneA ? 165 : 175), uint8_t(isZoneA ? 65 : 180), uint8_t(isZoneA ? 40 : 185), 255
            });
        }
    }

    // Three tall 350mm outer obstacle walls (back x=0.93, left y=-0.25, right y=+0.25), rising z=-0.55..-0.15m
    for (double z = -0.55; z <= -0.15; z += pitch) {
        for (double y = -0.25; y <= 0.25; y += pitch) {
            pts.push_back({0.93f, float(y), float(z), -1.f, 0.f, 0.f, 140, 145, 150, 255});
        }
        for (double x = 0.43; x <= 0.93; x += pitch) {
            pts.push_back({float(x), -0.25f, float(z), 0.f, 1.f, 0.f, 140, 145, 150, 255});
            pts.push_back({float(x), +0.25f, float(z), 0.f, -1.f, 0.f, 140, 145, 150, 255});
        }
    }

    // Central 300mm tall dividing rib at y = +0.02m, x in [0.50, 0.85], z in [-0.50, -0.20]
    for (double z = -0.50; z <= -0.20; z += pitch) {
        for (double x = 0.50; x <= 0.85; x += pitch) {
            pts.push_back({float(x), 0.012f, float(z), 0.f, -1.f, 0.f, 135, 140, 145, 255});
            pts.push_back({float(x), 0.028f, float(z), 0.f, +1.f, 0.f, 135, 140, 145, 255});
        }
    }

    // Steep 60-degree outward-tilted gusset tucked at x=0.80..0.90, y=-0.22..-0.08 (visible to MIRACO in front of rib,
    // while 1.000m normal-offset pushes wrist to x ~ 1.72m > 1.30m UR12e max reach AND collides with 350mm outer wall!)
    const float nxG = 0.8660254f, nzG = 0.5000000f;
    for (double s = 0.0; s <= 0.12; s += pitch) {
        double x = 0.86 - s * 0.5;
        double z = -0.50 + s * 0.8660254;
        for (double y = -0.22; y <= -0.08; y += pitch) {
            bool isTrapTarget = (!safeOnly) && (s >= 0.02 && s <= 0.09 && y >= -0.20 && y <= -0.10);
            if (isTrapTarget) targetPts++;
            pts.push_back({
                float(x), float(y), float(z),
                nxG, 0.f, nzG,
                uint8_t(isTrapTarget ? 165 : 175), uint8_t(isTrapTarget ? 65 : 180), uint8_t(isTrapTarget ? 40 : 185), 255
            });
        }
    }

    // Raycast line-of-sight occlusion from MIRACO optical origin (0.34, -0.14, +0.02) against the central rib (y=0.02, z<=-0.20, x in [0.50,0.85])
    Vec3 camOrigin{0.34, -0.14, +0.02};
    std::vector<bool> visible(pts.size(), true);
    for (size_t i = 0; i < pts.size(); ++i) {
        Vec3 p{pts[i].x, pts[i].y, pts[i].z};
        // Check ray intersection with plane y = 0.02 (central rib) for points behind y > 0.03
        if (p.y > 0.030 && camOrigin.y < 0.020) {
            double t = (0.020 - camOrigin.y) / (p.y - camOrigin.y);
            if (t > 0.0 && t < 0.995) {
                double hitX = camOrigin.x + t * (p.x - camOrigin.x);
                double hitZ = camOrigin.z + t * (p.z - camOrigin.z);
                if (hitX >= 0.50 && hitX <= 0.85 && hitZ >= -0.50 && hitZ <= -0.20) {
                    visible[i] = false; // Occluded shadow behind central rib!
                }
            }
        }
    }

    std::string name = safeOnly ? "04a_pocket_safe" : "04b_collision_trap";
    Mat4 T_bs = Mat4::lookAtOpticalZ(camOrigin, {0.66, 0.0, -0.45});
    Mat4 T_bf = T_bs * defaultFlangeToScanner().rigidInverse();
    double areaCm2 = double(targetPts) * (pitch * 100.0) * (pitch * 100.0);
    exportSceneBundle(rootDir + "/" + name, name, pts,
        T_bf, defaultFlangeToScanner(), defaultFlangeToLaser(), 0.00009, seed + (safeOnly ? 3 : 4),
        safeOnly ? "PASS" : "BLOCK_APPROVAL", areaCm2,
        safeOnly ? "Safe overhead pocket floor with rib clearance" : "60-deg gusset IK reach & 350mm wall collision trap + occlusion shadow",
        &visible);
}

// 5. 8-Pose Eye-in-Hand Calibration Dataset
static void genCalibrationDataset(const std::string& rootDir, uint64_t seed) {
    std::string outDir = rootDir + "/05_calib_8pose";
    fs::create_directories(outDir);

    // 4 asymmetric 3D fiducial bosses on datum plate at (0.60, 0.00, -0.53)
    struct Boss { double x, y, r, h; };
    const std::array<Boss, 4> bosses{{
        {0.50, -0.09, 0.014, 0.025},
        {0.70, -0.08, 0.014, 0.035},
        {0.68, +0.10, 0.014, 0.045},
        {0.52, +0.07, 0.014, 0.055}
    }};

    std::vector<PlyVertexRGBA> plateBase;
    const double pitch = 0.0015;
    for (double x = 0.44; x <= 0.76; x += pitch) {
        for (double y = -0.13; y <= 0.13; y += pitch) {
            double z = -0.53;
            uint8_t r = 45, g = 45, b = 50;
            for (int bi = 0; bi < 4; ++bi) {
                double d = std::hypot(x - bosses[size_t(bi)].x, y - bosses[size_t(bi)].y);
                if (d <= bosses[size_t(bi)].r) {
                    z = -0.53 + bosses[size_t(bi)].h;
                    if (d <= 0.006) {
                        // Encode fiducial boss ID in high-contrast bright ring + exact apex
                        r = 245; g = 245; b = uint8_t(200 + bi * 15);
                    } else {
                        r = 140; g = 145; b = 150;
                    }
                    break;
                }
            }
            plateBase.push_back({float(x), float(y), float(z), 0.f, 0.f, 1.f, r, g, b, 255});
        }
    }

    Mat4 T_flange_scanner_gt = defaultFlangeToScanner();
    Mat4 T_flange_laser_gt   = defaultFlangeToLaser();

    // 8 varied camera viewpoints around (0.60, 0.00, -0.50) at ~0.48..0.62m standoff with varied roll/up vectors
    const std::array<Vec3, 8> camPositions{{
        {0.34, -0.18, -0.06},
        {0.36, +0.19, -0.05},
        {0.45, -0.22, +0.02},
        {0.46, +0.21, +0.03},
        {0.60, -0.24, +0.04},
        {0.60, +0.24, +0.05},
        {0.76, -0.14, +0.01},
        {0.78, +0.15, +0.00}
    }};
    const std::array<Vec3, 8> upVectors{{
        {0.0, 0.0, 1.0},
        {0.15, 0.10, 0.98},
        {-0.12, 0.18, 0.97},
        {0.20, -0.15, 0.96},
        {0.05, 0.25, 0.96},
        {-0.18, -0.20, 0.96},
        {0.25, 0.05, 0.96},
        {-0.22, 0.12, 0.97}
    }};

    std::mt19937_64 rng(seed + 100);
    std::normal_distribution<double> gauss(0.0, 0.00006); // 0.06mm MIRACO precision

    for (int p = 0; p < 8; ++p) {
        Mat4 T_base_scanner = Mat4::lookAtOpticalZ(camPositions[size_t(p)], {0.60, 0.00, -0.50}, upVectors[size_t(p)]);
        Mat4 T_base_flange  = T_base_scanner * T_flange_scanner_gt.rigidInverse();
        Mat4 T_scanner_base = T_base_scanner.rigidInverse();

        std::vector<PlyVertexRGBA> scanPts;
        scanPts.reserve(plateBase.size());
        for (const auto& v : plateBase) {
            Vec3 pNoisy = Vec3{v.x, v.y, v.z} + Vec3{0, 0, 1} * gauss(rng);
            Vec3 ps = T_scanner_base.transformPoint(pNoisy);
            Vec3 ns = T_scanner_base.transformVector({v.nx, v.ny, v.nz}).normalized();
            scanPts.push_back({float(ps.x), float(ps.y), float(ps.z), float(ns.x), float(ns.y), float(ns.z), v.r, v.g, v.b, 255});
        }

        char buf[64];
        std::snprintf(buf, sizeof(buf), "scan_%02d.ply", p);
        saveBinaryPly((fs::path(outDir) / buf).string(), scanPts);

        std::snprintf(buf, sizeof(buf), "pose_%02d.json", p);
        auto ur = T_base_flange.toUrPose();
        std::ofstream pf(fs::path(outDir) / buf);
        pf << "{\n  \"pose_index\": " << p << ",\n"
           << "  \"ur12_flange_pose_rtde\": [" << ur[0] << ", " << ur[1] << ", " << ur[2] << ", " << ur[3] << ", " << ur[4] << ", " << ur[5] << "],\n"
           << "  \"T_base_flange\": "; writeMat4Json(pf, T_base_flange); pf << "\n}\n";
    }

    std::ofstream gt(fs::path(outDir) / "ground_truth_calib.json");
    gt << "{\n"
       << "  \"T_flange_scanner_gt\": "; writeMat4Json(gt, T_flange_scanner_gt); gt << ",\n"
       << "  \"T_flange_laser_gt\": "; writeMat4Json(gt, T_flange_laser_gt); gt << ",\n"
       << "  \"bosses_base_m\": [\n";
    for (int bi = 0; bi < 4; ++bi) {
        gt << "    {\"id\": " << bi << ", \"x\": " << bosses[size_t(bi)].x
           << ", \"y\": " << bosses[size_t(bi)].y << ", \"z\": " << (-0.53 + bosses[size_t(bi)].h) << "}"
           << (bi < 3 ? "," : "") << "\n";
    }
    gt << "  ]\n}\n";
    std::printf("[GEN] 05_calib_8pose         -> 8 viewpoints x %zu pts exported -> %s\n", plateBase.size(), outDir.c_str());
}

// 6. Multi-Contaminant Gearbox Housing Flange (Rust + Heavy Grease Slick + Shop Dirt/Grime + 25mm Bearing Bore)
static void genGreaseGrimeHousing(const std::string& rootDir, uint64_t seed) {
    std::vector<PlyVertexRGBA> pts;
    const double pitch = 0.0018;
    // Worktable around housing (x in [0.50, 0.78], y in [-0.38, +0.06], lateral Y offset clears J1 shoulder cylinder)
    for (double x = 0.25; x <= 1.05; x += 0.004) {
        for (double y = -0.55; y <= 0.35; y += 0.004) {
            bool underPart = (x >= 0.50 && x <= 0.78 && y >= -0.38 && y <= 0.06);
            double dBore = std::hypot(x - 0.64, y - (-0.16));
            if (underPart && dBore > 0.025) continue;
            pts.push_back({float(x), float(y), float(kTableZ), 0.f, 0.f, 1.f, 120, 125, 130, 185});
        }
    }

    size_t contamPts = 0;
    for (double x = 0.50; x <= 0.78; x += pitch) {
        for (double y = -0.38; y <= 0.06; y += pitch) {
            double dBore = std::hypot(x - 0.64, y - (-0.16));
            if (dBore <= 0.025) continue; // 50mm diameter machined bearing bore!

            // Clean machined steel substrate baseline
            uint8_t r = 184, g = 188, b = 192, ir = 198;

            // Zone 1: Ferric Rust patch (left lobe: x in [0.54, 0.63], y in [-0.34, -0.25])
            bool inRust = (x >= 0.54 && x <= 0.63 && y >= -0.34 && y <= -0.25);

            // Zone 2: Dark Hydrocarbon Grease / Oil ring around bearing bore (radial ring r in [27mm..68mm] with soft outer film!)
            double greaseDist = std::hypot(x - 0.64, y - (-0.16));
            bool inCoreGrease = (greaseDist > 0.026 && greaseDist <= 0.056);
            bool inFaintOil   = (greaseDist > 0.056 && greaseDist <= 0.072); // Caught when Threshold lowered < 35%!

            // Zone 3: Matte Shop Dirt / Soot Grime patch (right lobe: x in [0.60, 0.73], y in [-0.06, +0.03])
            bool inGrime = (x >= 0.60 && x <= 0.73 && y >= -0.06 && y <= 0.03);

            if (inRust) {
                r = 168; g = 64; b = 38; ir = 90;
                contamPts++;
            } else if (inCoreGrease) {
                r = 36; g = 30; b = 18; ir = 36; // Dark amber-black molybdenum/oil sludge
                contamPts++;
            } else if (inFaintOil) {
                r = 56; g = 50; b = 38; ir = 58; // Thin oil film halo (threshold-sensitive!)
            } else if (inGrime) {
                r = 102; g = 95; b = 82; ir = 122; // Matte shop dirt / grime build-up
                contamPts++;
            }

            pts.push_back({float(x), float(y), float(-0.46), 0.f, 0.f, 1.f, r, g, b, ir});
        }
    }

    double areaCm2 = double(contamPts) * (pitch * 100.0) * (pitch * 100.0);
    Mat4 T_bs = Mat4::lookAtOpticalZ({0.34, -0.16, -0.04}, {0.64, -0.16, -0.46});
    Mat4 T_bf = T_bs * defaultFlangeToScanner().rigidInverse();
    exportSceneBundle(rootDir + "/06_grease_grime_housing", "06_grease_grime_housing", pts,
        T_bf, defaultFlangeToScanner(), defaultFlangeToLaser(), 0.00008, seed + 6,
        "PASS", areaCm2, "Gearbox housing with distinct Rust, Heavy Grease/Oil halo, Dirt/Grime, and 50mm bearing bore");
}

// 7. Large 1.50m Automotive Door Lower Rocker Panel (3 Overlapping MIRACO Views -> Stitched + 3 Mobile Tank Stops)
static void genCarDoorMultiView(const std::string& rootDir, uint64_t seed) {
    std::string outDir = rootDir + "/07_car_door_3view";
    fs::create_directories(outDir);

    // Full-length 1.50m (Y in [-0.75m, +0.75m]) gently crowned 0.8mm automotive outer door skin
    // with lower rocker road-salt rust + tar/grime band and a stamped door-handle recess void!
    std::vector<PlyVertexRGBA> worldDoor;
    const double pitch = 0.0040;
    addWorktable(worldDoor, 0.70, 0.008, 0.35, 0.90, -0.85, 0.85);

    for (double x = 0.50; x <= 0.76; x += pitch) {
        for (double y = -0.74; y <= 0.74; y += pitch) {
            // Stamped door-handle cutout at x in [0.68, 0.73], y in [0.18, 0.34]
            if (x >= 0.68 && x <= 0.73 && y >= 0.18 && y <= 0.34) continue;

            double dx = x - 0.63;
            double z = -0.44 - 0.18 * dx * dx; // Subtle automotive door-skin crown
            Vec3 n = Vec3{0.36 * dx, 0.0, 1.0}.normalized();

            // Lower rocker rust + tar grime band spanning the ENTIRE 1.44m length (impossible from 1 stationary UR12e FOV!)
            bool inRockerRust = (x >= 0.52 && x <= 0.61 && y >= -0.70 && y <= 0.70);
            bool inRoadGrime  = (x >  0.61 && x <= 0.65 && y >= -0.68 && y <= 0.68);
            uint8_t r = 186, g = 190, b = 195, ir = 200;
            if (inRockerRust) { r = 166; g = 62; b = 36; ir = 88; }
            else if (inRoadGrime) { r = 98; g = 92; b = 80; ir = 118; }

            worldDoor.push_back({float(x), float(y), float(z), float(n.x), float(n.y), float(n.z), r, g, b, ir});
        }
    }

    // Capture from 3 overlapping mobile-tank / robot viewpoints along Y: y_cam = -0.48m, 0.00m, +0.48m
    // Each MIRACO Far-Mode view sees a ~0.68m lateral window (30% overlap between adjacent views!)
    const double viewCentersY[3] = {-0.48, 0.00, +0.48};
    Mat4 T_fs = defaultFlangeToScanner();
    std::mt19937_64 rng(seed + 70);
    std::normal_distribution<double> zNoise(0.0, 0.00010); // 0.10 mm realistic MIRACO Far-Mode precision

    for (int v = 0; v < 3; ++v) {
        double yc = viewCentersY[v];
        Mat4 T_world_base = Mat4::identity();
        T_world_base(1, 3) = yc + 0.16; // Parked tracked-tank Y stop
        Mat4 T_world_scanner = Mat4::lookAtOpticalZ({0.32, yc, +0.05}, {0.62, yc, -0.44});
        Mat4 T_base_flange = T_world_base.rigidInverse() * T_world_scanner * T_fs.rigidInverse();
        Mat4 T_scanner_world = T_world_scanner.rigidInverse();

        std::vector<PlyVertexRGBA> viewScan;
        for (const auto& wp : worldDoor) {
            if (std::fabs(double(wp.y) - yc) > 0.36) continue; // Realistic 720mm wide Far-Mode frustum clip!
            Vec3 ps = T_scanner_world.transformPoint({wp.x, wp.y, wp.z + float(zNoise(rng))});
            Vec3 ns = T_scanner_world.transformVector({wp.nx, wp.ny, wp.nz}).normalized();
            viewScan.push_back({float(ps.x), float(ps.y), float(ps.z), float(ns.x), float(ns.y), float(ns.z), wp.r, wp.g, wp.b, wp.a});
        }

        char plyBuf[64], jsBuf[64];
        std::snprintf(plyBuf, sizeof(plyBuf), "/view_%02d.ply", v);
        std::snprintf(jsBuf,  sizeof(jsBuf),  "/view_%02d_pose.json", v);
        saveBinaryPly(outDir + plyBuf, viewScan);

        auto dumpMat = [](std::ofstream& f, const char* key, const Mat4& M, bool comma) {
            f << "  \"" << key << "\": [";
            for (int i = 0; i < 16; ++i) f << M.m[size_t(i)] << (i < 15 ? ", " : "");
            f << "]" << (comma ? "," : "") << "\n";
        };
        std::ofstream jf(outDir + jsBuf);
        jf << std::fixed << std::setprecision(7) << "{\n";
        dumpMat(jf, "T_world_base", T_world_base, true);
        dumpMat(jf, "T_base_flange", T_base_flange, true);
        dumpMat(jf, "T_flange_scanner", T_fs, true);
        dumpMat(jf, "T_flange_laser", defaultFlangeToLaser(), false);
        jf << "}\n";
    }
    std::printf("[GEN] 07_car_door_3view      -> 3 overlapping views of 1.50m car door -> %s\n", outDir.c_str());
}

// 8. Multi-Sided 3D Cast-Iron Gearbox Housing (Top Deck +Z, Front Vertical Wall -X, Side Vertical Wall +Y)
//    Mounted on a 140mm shop fixture riser with lateral -Y offset (X in [0.74, 0.98], Y in [-0.46, -0.22], Z in [-0.41, -0.19])
//    so all 3 perpendicular faces have unobstructed 0.800m orthogonal UR12e reach, pedestal clearance, and table clearance!
static void genMultiSidedHousing(const std::string& rootDir, uint64_t seed) {
    std::vector<PlyVertexRGBA> pts;
    const double pitch = 0.0035;
    addWorktable(pts, 0.72, 0.008, 0.35, 1.12, -0.60, 0.15);

    const double x0 = 0.64, x1 = 0.88;
    const double y0 = -0.46, y1 = -0.22;
    const double z0 = -0.39, z1 = -0.15;
    size_t contamPts = 0;

    // 1. Horizontal Top Deck (+Z face at z = z1 = -0.15m) with Rust patch
    for (double x = x0; x <= x1; x += pitch) {
        for (double y = y0; y <= y1; y += pitch) {
            bool isRust = (x >= 0.70 && x <= 0.81 && y >= -0.39 && y <= -0.28);
            if (isRust) contamPts++;
            pts.push_back({
                float(x), float(y), float(z1), 0.f, 0.f, 1.f,
                uint8_t(isRust ? 168 : 182), uint8_t(isRust ? 64 : 186), uint8_t(isRust ? 38 : 190), uint8_t(isRust ? 88 : 196)
            });
        }
    }

    // 2. Front Vertical Wall (-X face at x = x0 = 0.64m, outward normal = (-1, 0, 0)) with Grease slick
    for (double y = y0; y <= y1; y += pitch) {
        for (double z = z0; z <= z1 - pitch; z += pitch) {
            bool isGrease = (y >= -0.38 && y <= -0.29 && z >= -0.31 && z <= -0.22);
            if (isGrease) contamPts++;
            pts.push_back({
                float(x0), float(y), float(z), -1.f, 0.f, 0.f,
                uint8_t(isGrease ? 36 : 178), uint8_t(isGrease ? 30 : 182), uint8_t(isGrease ? 18 : 186), uint8_t(isGrease ? 38 : 192)
            });
        }
    }

    // 3. Inner/Right Vertical Side Wall (+Y face at y = y1 = -0.22m, outward normal = (0, +1, 0)) with Grime patch
    for (double x = x0 + pitch; x <= x1; x += pitch) {
        for (double z = z0; z <= z1 - pitch; z += pitch) {
            bool isGrime = (x >= 0.70 && x <= 0.80 && z >= -0.31 && z <= -0.22);
            if (isGrime) contamPts++;
            pts.push_back({
                float(x), float(y1), float(z), 0.f, 1.f, 0.f,
                uint8_t(isGrime ? 100 : 178), uint8_t(isGrime ? 94 : 182), uint8_t(isGrime ? 82 : 186), uint8_t(isGrime ? 120 : 192)
            });
        }
    }

    // Single elevated corner viewpoint at (0.34, +0.08, +0.16) sees all 3 orthogonal faces (+Z, -X, +Y) cleanly at ~55 deg!
    Mat4 T_bs = Mat4::lookAtOpticalZ({0.34, +0.08, +0.16}, {0.74, -0.30, -0.26});
    Mat4 T_bf = T_bs * defaultFlangeToScanner().rigidInverse();
    double areaCm2 = double(contamPts) * (pitch * 100.0) * (pitch * 100.0);
    exportSceneBundle(rootDir + "/08_multisided_housing", "08_multisided_housing", pts,
        T_bf, defaultFlangeToScanner(), defaultFlangeToLaser(), 0.00008, seed + 8,
        "PASS", areaCm2, "3-sided cast gearbox housing (+Z rust deck, -X vertical grease wall, +Y vertical grime wall) @ 0.800m");
}

int main(int argc, char** argv) {
    std::string outDir = "test_data";
    uint64_t seed = 42;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--out-dir") == 0 && i + 1 < argc) outDir = argv[++i];
        else if (std::strcmp(argv[i], "--seed") == 0 && i + 1 < argc) seed = std::stoull(argv[++i]);
    }

    std::printf("=== Big-Boi-Laser Synthetic Benchmark Suite Generator (z_table = %.2f m) ===\n", kTableZ);
    genFlatCoupon(outDir, seed);
    genSteppedBracket(outDir, seed);
    genCurvedPanel(outDir, seed);
    genCollisionTrap(outDir, seed, true);
    genCollisionTrap(outDir, seed, false);
    genCalibrationDataset(outDir, seed);
    genGreaseGrimeHousing(outDir, seed);
    genCarDoorMultiView(outDir, seed);
    genMultiSidedHousing(outDir, seed);
    std::printf("=== All synthetic benchmark scenes generated in %s ===\n", outDir.c_str());
    return 0;
}
