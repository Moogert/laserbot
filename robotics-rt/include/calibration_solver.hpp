#pragma once
#include "math3d.hpp"
#include <vector>
#include <array>
#include <cmath>

namespace bigboi {

// Exact 3x3 Symmetric Jacobi Eigensolver -> Horn's Unit-Quaternion Absolute Orientation (Kabsch/Umeyama)
// Solves T_A_B minimizing sum_i || p_A_i - (R * p_B_i + t) ||^2 with zero external dependencies
class RigidRegistrationSolver {
public:
    static Mat4 solveHornQuaternion(const std::vector<Vec3>& ptsB, const std::vector<Vec3>& ptsA) {
        const size_t n = ptsB.size();
        if (n < 3 || ptsA.size() != n) return Mat4::identity();

        Vec3 cB{0, 0, 0}, cA{0, 0, 0};
        for (size_t i = 0; i < n; ++i) {
            cB = cB + ptsB[i];
            cA = cA + ptsA[i];
        }
        cB = cB / double(n);
        cA = cA / double(n);

        double Sxx = 0, Sxy = 0, Sxz = 0;
        double Syx = 0, Syy = 0, Syz = 0;
        double Szx = 0, Szy = 0, Szz = 0;
        for (size_t i = 0; i < n; ++i) {
            Vec3 b = ptsB[i] - cB;
            Vec3 a = ptsA[i] - cA;
            Sxx += b.x * a.x; Sxy += b.x * a.y; Sxz += b.x * a.z;
            Syx += b.y * a.x; Syy += b.y * a.y; Syz += b.y * a.z;
            Szx += b.z * a.x; Szy += b.z * a.y; Szz += b.z * a.z;
        }

        // Horn's symmetric 4x4 matrix N
        double N[4][4] = {
            { Sxx + Syy + Szz,  Syz - Szy,        Szx - Sxz,        Sxy - Syx },
            { Syz - Szy,        Sxx - Syy - Szz,  Sxy + Syx,        Szx + Sxz },
            { Szx - Sxz,        Sxy + Syx,       -Sxx + Syy - Szz,  Syz + Szy },
            { Sxy - Syx,        Szx + Sxz,        Syz + Szy,       -Sxx - Syy + Szz }
        };

        // 4x4 Jacobi eigenvalue decomposition for largest eigenvalue's eigenvector (w, x, y, z)
        double V[4][4] = {{1,0,0,0},{0,1,0,0},{0,0,1,0},{0,0,0,1}};
        for (int iter = 0; iter < 60; ++iter) {
            int p = 0, q = 1;
            double maxOff = 0.0;
            for (int r = 0; r < 4; ++r) {
                for (int c = r + 1; c < 4; ++c) {
                    if (std::fabs(N[r][c]) > maxOff) {
                        maxOff = std::fabs(N[r][c]);
                        p = r; q = c;
                    }
                }
            }
            if (maxOff < 1e-15) break;

            double diff = N[q][q] - N[p][p];
            double t = 0.0;
            if (std::fabs(diff) < 1e-15) {
                t = (N[p][q] > 0.0) ? 1.0 : -1.0;
            } else {
                double phi = diff / (2.0 * N[p][q]);
                t = 1.0 / (std::fabs(phi) + std::sqrt(phi * phi + 1.0));
                if (phi < 0.0) t = -t;
            }
            double cs = 1.0 / std::sqrt(1.0 + t * t);
            double sn = t * cs;
            double tau = sn / (1.0 + cs);

            double h = t * N[p][q];
            N[p][p] -= h;
            N[q][q] += h;
            N[p][q] = N[q][p] = 0.0;

            for (int j = 0; j < 4; ++j) {
                if (j != p && j != q) {
                    double g = N[j][p];
                    double hj = N[j][q];
                    N[j][p] = N[p][j] = g - sn * (hj + g * tau);
                    N[j][q] = N[q][j] = hj + sn * (g - hj * tau);
                }
            }
            for (int j = 0; j < 4; ++j) {
                double g = V[j][p];
                double hj = V[j][q];
                V[j][p] = g - sn * (hj + g * tau);
                V[j][q] = hj + sn * (g - hj * tau);
            }
        }

        int bestIdx = 0;
        for (int i = 1; i < 4; ++i) {
            if (N[i][i] > N[bestIdx][bestIdx]) bestIdx = i;
        }
        double qw = V[0][bestIdx], qx = V[1][bestIdx], qy = V[2][bestIdx], qz = V[3][bestIdx];
        double qn = std::sqrt(qw*qw + qx*qx + qy*qy + qz*qz);
        qw /= qn; qx /= qn; qy /= qn; qz /= qn;

        Mat4 T = Mat4::identity();
        T(0, 0) = 1.0 - 2.0 * (qy*qy + qz*qz); T(0, 1) = 2.0 * (qx*qy - qz*qw);       T(0, 2) = 2.0 * (qx*qz + qy*qw);
        T(1, 0) = 2.0 * (qx*qy + qz*qw);       T(1, 1) = 1.0 - 2.0 * (qx*qx + qz*qz); T(1, 2) = 2.0 * (qy*qz - qx*qw);
        T(2, 0) = 2.0 * (qx*qz - qy*qw);       T(2, 1) = 2.0 * (qy*qz + qx*qw);       T(2, 2) = 1.0 - 2.0 * (qx*qx + qy*qy);

        Vec3 rotCb = T.transformVector(cB);
        Vec3 trans = cA - rotCb;
        T(0, 3) = trans.x; T(1, 3) = trans.y; T(2, 3) = trans.z;
        return T;
    }

    // Extract 4 fiducial boss centroids in MIRACO scanner frame from high-contrast ring encodings
    static std::array<Vec3, 4> extractBossCentroidsInScanner(const std::vector<PlyVertexRGBA>& scan) {
        std::array<Vec3, 4> sums{};
        std::array<size_t, 4> counts{0, 0, 0, 0};
        for (const auto& v : scan) {
            if (v.r >= 240 && v.g >= 240 && v.b >= 195) {
                int id = int(std::round((double(v.b) - 200.0) / 15.0));
                if (id >= 0 && id < 4) {
                    sums[size_t(id)] = sums[size_t(id)] + Vec3{v.x, v.y, v.z};
                    counts[size_t(id)]++;
                }
            }
        }
        for (int i = 0; i < 4; ++i) {
            if (counts[size_t(i)] > 0) sums[size_t(i)] = sums[size_t(i)] / double(counts[size_t(i)]);
        }
        return sums;
    }

    // Multi-pose Eye-in-Hand calibration:
    // Given known base-frame fiducial positions P_base[j] and UR12e poses T_base_flange[k],
    // P_flange[k,j] = (T_base_flange[k])^-1 * P_base[j] = T_flange_scanner * P_scanner[k,j]
    static Mat4 solveEyeInHandMultiPose(
        const std::vector<Mat4>& T_base_flanges,
        const std::vector<std::array<Vec3, 4>>& scannerCentroidsPerPose,
        const std::array<Vec3, 4>& baseFiducials)
    {
        std::vector<Vec3> allScannerPts;
        std::vector<Vec3> allFlangePts;
        for (size_t k = 0; k < T_base_flanges.size(); ++k) {
            Mat4 T_flange_base = T_base_flanges[k].rigidInverse();
            for (size_t j = 0; j < 4; ++j) {
                allScannerPts.push_back(scannerCentroidsPerPose[k][j]);
                allFlangePts.push_back(T_flange_base.transformPoint(baseFiducials[j]));
            }
        }
        return solveHornQuaternion(allScannerPts, allFlangePts);
    }
};

} // namespace bigboi
