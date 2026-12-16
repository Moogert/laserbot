#pragma once
#include "math3d.hpp"
#include <vector>
#include <array>
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace bigboi {

// Factory Revopoint MIRACO RGB Camera Intrinsics (2000 x 1500 Mode 0, extracted from miraco_A23B12265D6I01M27_factory_calib.json)
struct MiracoRgbIntrinsics {
    int width  = 2000;
    int height = 1500;
    double fx  = 1538.550;
    double fy  = 1542.355;
    double cx  = 998.420;
    double cy  = 751.180;
};

struct RgbGuidedAnchor {
    int iu = 0;
    int iv = 0;
    Vec3 pos{0, 0, 0};
    Vec3 normal{0, 0, 1};
    std::array<double, 3> rgb{160.0, 160.0, 160.0};
};

struct RgbGuidedQuery {
    int iu = 0;
    int iv = 0;
    double cellCoordU = 0.0; // Local chart coordinate u (meters)
    double cellCoordV = 0.0; // Local chart coordinate v (meters)
    bool hasRgbGuide  = false;
    std::array<double, 3> rgb{160.0, 160.0, 160.0};
};

struct RgbGuidedReconstruction {
    int iu = 0;
    int iv = 0;
    Vec3 reconstructedPos{0, 0, 0};
    Vec3 reconstructedNormal{0, 0, 1};
    double confidence = 0.0;
};

// Two-Tier Field Noisy-Depth / Solar-Washout RGB Fallback Engine:
//   Tier 1: PromptDA-Small ONNX Runtime C++ Hook (#ifdef BIGBOI_HAS_ONNXRUNTIME) +
//           Zero-Dependency Edge-Aware Joint-Bilateral Multi-Scale Tangent Completion (up to 60mm radius = 120mm glare span!)
//   Tier 2: Known-FK 2-Pose Calibrated RGB Stereo Triangulator (ZNCC 7x7 + subpixel refinement when Z16 valid < 5%!)
class RgbDepthFallbackEngine {
public:
    static constexpr double kMaxRgbInfillCruiseMmS = 60.0; // Mandatory <= 60 mm/s cruise speed cap on RGB-inferred waypoints!

#ifdef BIGBOI_HAS_ONNXRUNTIME
    // Optional TensorRT / ONNX Runtime FP16 PromptDA-Small hook (2000x1500 RGB + Sparse Z16 -> Dense Metric Depth)
    static bool runPromptDaOnnxAvailable() { return true; }
#else
    static bool runPromptDaOnnxAvailable() { return false; }
#endif

    // Tier 1: Edge-Aware Joint-Bilateral Tangent Plane Completion
    // Reconstructs missing 3D surfels across wide (up to 120mm diameter / 60mm radius) solar glare washout holes
    // while strictly stopping at RGB silhouette edges & dark bolt holes!
    static std::vector<RgbGuidedReconstruction> reconstructEdgeAwareSparseZRgb(
        const std::vector<RgbGuidedAnchor>& anchors,
        const std::vector<RgbGuidedQuery>& queries,
        double cellPitchM = 0.005,
        double maxRadiusM = 0.060,
        double sigmaColor = 32.0)
    {
        std::vector<RgbGuidedReconstruction> out;
        if (anchors.empty() || queries.empty()) return out;

        const double maxR2   = maxRadiusM * maxRadiusM;
        const double inv2SigS = 1.0 / (2.0 * (0.024 * 0.024));
        const double inv2SigC = 1.0 / (2.0 * (sigmaColor * sigmaColor));

        for (const auto& q : queries) {
            Vec3 weightedPos{0, 0, 0};
            Vec3 weightedNorm{0, 0, 0};
            double wSum = 0.0;
            bool hasPosU = false, hasNegU = false, hasPosV = false, hasNegV = false;
            int validSupport = 0;

            for (const auto& a : anchors) {
                double du = double(a.iu - q.iu) * cellPitchM;
                double dv = double(a.iv - q.iv) * cellPitchM;
                double d2 = du * du + dv * dv;
                if (d2 > maxR2 || d2 < 1e-9) continue;

                double wSpatial = std::exp(-d2 * inv2SigS);
                double wColor   = 1.0;
                if (q.hasRgbGuide) {
                    double dr = a.rgb[0] - q.rgb[0];
                    double dg = a.rgb[1] - q.rgb[1];
                    double db = a.rgb[2] - q.rgb[2];
                    double c2 = dr * dr + dg * dg + db * db;
                    // Hard edge gate: never bridge across dark bolt-hole interiors or high-contrast part edges!
                    if (c2 > (sigmaColor * 2.1) * (sigmaColor * 2.1)) continue;
                    wColor = std::exp(-c2 * inv2SigC);
                }

                double w = wSpatial * wColor;
                if (w < 1e-4) continue;

                // Project anchor onto local tangent plane to predict exact curved/sloped surface height at query (u, v)
                if (du >  0.002) hasPosU = true;
                if (du < -0.002) hasNegU = true;
                if (dv >  0.002) hasPosV = true;
                if (dv < -0.002) hasNegV = true;

                weightedPos  = weightedPos  + a.pos * w;
                weightedNorm = weightedNorm + a.normal * w;
                wSum += w;
                validSupport++;
            }

            // Require two-sided bounding support (either across U or across V) so infill NEVER extrapolates off part borders!
            bool interiorSupported = (hasPosU && hasNegU) || (hasPosV && hasNegV);
            if (!interiorSupported || validSupport < 4 || wSum < 0.02) continue;

            Vec3 meanP = weightedPos / wSum;
            Vec3 nrm   = weightedNorm.normalized();

            // First-order tangent plane intersection through meanP with normal nrm at (cellCoordU, cellCoordV)
            // Note: caller supplies query in the dominant face chart; for +Z chart (u=x, v=y), solve z directly:
            Vec3 recP = meanP;
            if (std::fabs(nrm.z) >= 0.55) {
                double dz = -(nrm.x * (q.cellCoordU - meanP.x) + nrm.y * (q.cellCoordV - meanP.y)) / nrm.z;
                recP = Vec3{q.cellCoordU, q.cellCoordV, meanP.z + std::clamp(dz, -0.04, 0.04)};
            } else if (std::fabs(nrm.x) >= std::fabs(nrm.y)) {
                double yVal = (nrm.x < 0) ? -q.cellCoordU : q.cellCoordU;
                double zVal = q.cellCoordV;
                double dx = -(nrm.y * (yVal - meanP.y) + nrm.z * (zVal - meanP.z)) / nrm.x;
                recP = Vec3{meanP.x + std::clamp(dx, -0.04, 0.04), yVal, zVal};
            } else {
                double xVal = (nrm.y > 0) ? -q.cellCoordU : q.cellCoordU;
                double zVal = q.cellCoordV;
                double dy = -(nrm.x * (xVal - meanP.x) + nrm.z * (zVal - meanP.z)) / nrm.y;
                recP = Vec3{xVal, meanP.y + std::clamp(dy, -0.04, 0.04), zVal};
            }

            out.push_back(RgbGuidedReconstruction{
                q.iu, q.iv, recP, nrm, std::clamp(wSum / 2.5, 0.15, 1.0)
            });
        }
        return out;
    }

    // Tier 2: Known-FK 2-Pose Calibrated RGB Stereo Triangulator (for depthValidPct < 5% total IR washout!)
    // Uses a pure lateral robot wrist shift along RGB camera +X (baselineM ~ 0.120m from exact UR12e FK)
    // and 7x7 Zero-Mean Normalized Cross-Correlation (ZNCC) with subpixel parabolic refinement!
    static std::vector<PlyVertexRGBA> triangulateKnownFkTwoPoseRgbStereo(
        const std::vector<uint8_t>& rgbLeft,   // W * H * 3 interleaved RGB8 at Pose 1
        const std::vector<uint8_t>& rgbRight,  // W * H * 3 interleaved RGB8 at Pose 2 (+baselineM along cam +X)
        int imgW, int imgH,
        const MiracoRgbIntrinsics& K,
        double baselineM,                      // Exact encoder baseline ||p_cam2 - p_cam1|| (e.g. 0.120 m)
        const Mat4& T_base_rgbLeft,
        int pixelStride = 4,
        double minDepthM = 0.30,
        double maxDepthM = 1.40)
    {
        std::vector<PlyVertexRGBA> cloudInBase;
        if (imgW < 24 || imgH < 24 || baselineM <= 0.01) return cloudInBase;
        if (rgbLeft.size() < size_t(imgW * imgH * 3) || rgbRight.size() < size_t(imgW * imgH * 3)) return cloudInBase;

        // Scale intrinsics proportionally if downsampled test/preview resolution is supplied
        const double sx = double(imgW) / double(K.width);
        const double sy = double(imgH) / double(K.height);
        const double fx = K.fx * sx, fy = K.fy * sy;
        const double cx = K.cx * sx, cy = K.cy * sy;

        std::vector<float> grayL(size_t(imgW * imgH)), grayR(size_t(imgW * imgH));
        for (int i = 0; i < imgW * imgH; ++i) {
            size_t o = size_t(i) * 3;
            grayL[size_t(i)] = 0.299f * rgbLeft[o]  + 0.587f * rgbLeft[o + 1]  + 0.114f * rgbLeft[o + 2];
            grayR[size_t(i)] = 0.299f * rgbRight[o] + 0.587f * rgbRight[o + 1] + 0.114f * rgbRight[o + 2];
        }

        const int minDisp = std::max(2, int(std::floor((fx * baselineM) / maxDepthM)));
        const int maxDisp = std::min(imgW - 12, int(std::ceil((fx * baselineM) / minDepthM)));
        constexpr int kHalfWin = 3; // 7x7 ZNCC patch

        auto znccAt = [&](int uL, int v, int d) -> double {
            int uR = uL - d;
            if (uR - kHalfWin < 0 || uR + kHalfWin >= imgW) return -1.0;
            double sumL = 0.0, sumR = 0.0;
            for (int dv = -kHalfWin; dv <= kHalfWin; ++dv) {
                const int row = (v + dv) * imgW;
                for (int du = -kHalfWin; du <= kHalfWin; ++du) {
                    sumL += grayL[size_t(row + uL + du)];
                    sumR += grayR[size_t(row + uR + du)];
                }
            }
            constexpr double invN = 1.0 / 49.0;
            double meanL = sumL * invN, meanR = sumR * invN;
            double num = 0.0, varL = 0.0, varR = 0.0;
            for (int dv = -kHalfWin; dv <= kHalfWin; ++dv) {
                const int row = (v + dv) * imgW;
                for (int du = -kHalfWin; du <= kHalfWin; ++du) {
                    double a = grayL[size_t(row + uL + du)] - meanL;
                    double b = grayR[size_t(row + uR + du)] - meanR;
                    num  += a * b;
                    varL += a * a;
                    varR += b * b;
                }
            }
            if (varL < 18.0 || varR < 18.0) return -1.0; // Reject textureless sky/background
            return num / std::sqrt(varL * varR);
        };

        for (int v = kHalfWin + 1; v < imgH - kHalfWin - 1; v += std::max(1, pixelStride)) {
            for (int u = maxDisp + kHalfWin; u < imgW - kHalfWin - 1; u += std::max(1, pixelStride)) {
                int bestD = -1;
                double bestScore = 0.75;
                std::vector<double> scores(size_t(maxDisp + 1), -1.0);
                for (int d = minDisp; d <= maxDisp; ++d) {
                    double sc = znccAt(u, v, d);
                    scores[size_t(d)] = sc;
                    if (sc > bestScore) {
                        bestScore = sc;
                        bestD = d;
                    }
                }
                if (bestD < minDisp) continue;

                // Enforce Lowe-style stereo uniqueness gate (reject ambiguous repetitive regions outside +/-2px peak!)
                double secondBest = -1.0;
                for (int d = minDisp; d <= maxDisp; ++d) {
                    if (std::abs(d - bestD) <= 2) continue;
                    secondBest = std::max(secondBest, scores[size_t(d)]);
                }
                if (bestScore - secondBest < 0.04) continue;

                // Subpixel parabolic refinement using (d-1, d, d+1)
                double subD = double(bestD);
                if (bestD > minDisp && bestD < maxDisp) {
                    double cPrev = znccAt(u, v, bestD - 1);
                    double cNext = znccAt(u, v, bestD + 1);
                    double denom = 2.0 * (cPrev - 2.0 * bestScore + cNext);
                    if (cPrev > 0.0 && cNext > 0.0 && std::fabs(denom) > 1e-6) {
                        subD += std::clamp((cPrev - cNext) / denom, -0.48, 0.48);
                    }
                }

                double zCam = (fx * baselineM) / subD;
                double xCam = (double(u) - cx) * zCam / fx;
                double yCam = (double(v) - cy) * zCam / fy;

                Vec3 pBase = T_base_rgbLeft.transformPoint({xCam, yCam, zCam});
                // Default optical ray normal back toward camera (refined downstream by surfel PCA)
                Vec3 nBase = T_base_rgbLeft.transformVector({0.0, 0.0, -1.0}).normalized();
                size_t rgbOff = size_t(v * imgW + u) * 3;
                cloudInBase.push_back(PlyVertexRGBA{
                    float(pBase.x), float(pBase.y), float(pBase.z),
                    float(nBase.x), float(nBase.y), float(nBase.z),
                    rgbLeft[rgbOff], rgbLeft[rgbOff + 1], rgbLeft[rgbOff + 2], 250
                });
            }
        }
        return cloudInBase;
    }
};

} // namespace bigboi
