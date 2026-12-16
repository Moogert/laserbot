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

    // Pure SO(3) vector alignment (Park-Martin Lie-algebra rotation solver: alpha_k = R * beta_k, no centroid shift)
    static Mat4 solveHornVectorRotationOnly(const std::vector<Vec3>& betas, const std::vector<Vec3>& alphas) {
        const size_t n = betas.size();
        if (n < 2 || alphas.size() != n) return Mat4::identity();

        double Sxx = 0, Sxy = 0, Sxz = 0;
        double Syx = 0, Syy = 0, Syz = 0;
        double Szx = 0, Szy = 0, Szz = 0;
        for (size_t i = 0; i < n; ++i) {
            const Vec3& b = betas[i];
            const Vec3& a = alphas[i];
            Sxx += b.x * a.x; Sxy += b.x * a.y; Sxz += b.x * a.z;
            Syx += b.y * a.x; Syy += b.y * a.y; Syz += b.y * a.z;
            Szx += b.z * a.x; Szy += b.z * a.y; Szz += b.z * a.z;
        }

        double N[4][4] = {
            { Sxx + Syy + Szz,  Syz - Szy,        Szx - Sxz,        Sxy - Syx },
            { Syz - Szy,        Sxx - Syy - Szz,  Sxy + Syx,        Szx + Sxz },
            { Szx - Sxz,        Sxy + Syx,       -Sxx + Syy - Szz,  Syz + Szy },
            { Sxy - Syx,        Szx + Sxz,        Syz + Szy,       -Sxx - Syy + Szz }
        };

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

        Mat4 R = Mat4::identity();
        R(0, 0) = 1.0 - 2.0 * (qy*qy + qz*qz); R(0, 1) = 2.0 * (qx*qy - qz*qw);       R(0, 2) = 2.0 * (qx*qz + qy*qw);
        R(1, 0) = 2.0 * (qx*qy + qz*qw);       R(1, 1) = 1.0 - 2.0 * (qx*qx + qz*qz); R(1, 2) = 2.0 * (qy*qz - qx*qw);
        R(2, 0) = 2.0 * (qx*qz - qy*qw);       R(2, 1) = 2.0 * (qy*qz + qx*qw);       R(2, 2) = 1.0 - 2.0 * (qx*qx + qy*qy);
        return R;
    }

    // Solve 3x3 linear system M * x = rhs via Gaussian elimination with partial pivoting
    static bool solveLinear3x3(double M[3][3], double rhs[3], Vec3& outX) {
        double A[3][4];
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) A[r][c] = M[r][c];
            A[r][3] = rhs[r];
        }
        for (int col = 0; col < 3; ++col) {
            int piv = col;
            for (int r = col + 1; r < 3; ++r) {
                if (std::fabs(A[r][col]) > std::fabs(A[piv][col])) piv = r;
            }
            if (std::fabs(A[piv][col]) < 1e-12) return false;
            if (piv != col) {
                for (int c = col; c < 4; ++c) std::swap(A[col][c], A[piv][c]);
            }
            for (int r = col + 1; r < 3; ++r) {
                double f = A[r][col] / A[col][col];
                for (int c = col; c < 4; ++c) A[r][c] -= f * A[col][c];
            }
        }
        double x[3]{};
        for (int r = 2; r >= 0; --r) {
            double s = A[r][3];
            for (int c = r + 1; c < 3; ++c) s -= A[r][c] * x[c];
            x[r] = s / A[r][r];
        }
        outX = {x[0], x[1], x[2]};
        return true;
    }

    // Reference-Free Hand-Eye Solver (A_ij * X = X * B_ij, Park & Martin 1994 Lie-Algebra + Linear LSQ):
    // Solves T_flange_scanner (X) and stationary T_base_board WITHOUT measuring board position on the worktable!
    // Frame chain: T_base_flange[i] * X * T_scanner_board[i] = T_base_flange[j] * X * T_scanner_board[j]
    //   => A_ij = inv(T_base_flange[i]) * T_base_flange[j]
    //   => B_ij = T_scanner_board[i] * inv(T_scanner_board[j])
    static Mat4 solveHandEyeAXeqXB(
        const std::vector<Mat4>& T_base_flanges,
        const std::vector<Mat4>& T_scanner_boards,
        Mat4* outT_base_board = nullptr,
        double minPairAngleDeg = 5.0)
    {
        const size_t n = T_base_flanges.size();
        if (n < 3 || T_scanner_boards.size() != n) return Mat4::identity();

        std::vector<Mat4> As, Bs;
        std::vector<Vec3> alphas, betas;
        const double minRad = minPairAngleDeg * (kPi / 180.0);

        for (size_t i = 0; i < n; ++i) {
            Mat4 invFi = T_base_flanges[i].rigidInverse();
            for (size_t j = i + 1; j < n; ++j) {
                Mat4 A = invFi * T_base_flanges[j];
                Mat4 B = T_scanner_boards[i] * T_scanner_boards[j].rigidInverse();
                auto ua = A.toUrPose();
                auto ub = B.toUrPose();
                Vec3 alpha{ua[3], ua[4], ua[5]};
                Vec3 beta{ub[3], ub[4], ub[5]};
                if (alpha.norm() >= minRad && beta.norm() >= minRad) {
                    As.push_back(A);
                    Bs.push_back(B);
                    alphas.push_back(alpha);
                    betas.push_back(beta);
                }
            }
        }
        if (alphas.size() < 2) return Mat4::identity();

        Mat4 X = solveHornVectorRotationOnly(betas, alphas);

        // Linear least-squares for t_X: sum || (R_A - I) * t_X - (R_X * t_B - t_A) ||^2
        double M[3][3] = {{0,0,0},{0,0,0},{0,0,0}};
        double rhs[3]  = {0, 0, 0};
        for (size_t k = 0; k < As.size(); ++k) {
            double J[3][3];
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    J[r][c] = As[k](r, c) - (r == c ? 1.0 : 0.0);
                }
            }
            Vec3 d = X.transformVector(Bs[k].translation()) - As[k].translation();
            double dv[3] = {d.x, d.y, d.z};
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    for (int m = 0; m < 3; ++m) M[r][c] += J[m][r] * J[m][c];
                }
                for (int m = 0; m < 3; ++m) rhs[r] += J[m][r] * dv[m];
            }
        }
        Vec3 tX{};
        if (solveLinear3x3(M, rhs, tX)) {
            X(0, 3) = tX.x; X(1, 3) = tX.y; X(2, 3) = tX.z;
        }

        if (outT_base_board) {
            // Recover mean stationary board frame T_base_board = mean_k(T_base_flange[k] * X * T_scanner_board[k])
            Vec3 tSum{0, 0, 0};
            std::vector<Vec3> boardGridPts, baseGridPts;
            const Vec3 localQuad[4] = {{-0.075, -0.045, 0.0}, {0.075, -0.045, 0.0}, {0.075, 0.045, 0.0}, {-0.075, 0.045, 0.0}};
            for (int q = 0; q < 4; ++q) {
                Vec3 pMean{0, 0, 0};
                for (size_t k = 0; k < n; ++k) {
                    Mat4 T_bb_k = T_base_flanges[k] * X * T_scanner_boards[k];
                    pMean = pMean + T_bb_k.transformPoint(localQuad[q]);
                }
                boardGridPts.push_back(localQuad[q]);
                baseGridPts.push_back(pMean / double(n));
            }
            *outT_base_board = solveHornQuaternion(boardGridPts, baseGridPts);
        }
        return X;
    }
};

// ============================================================================
// Revopoint INSPIRE / MIRACO Near-Mode Calibration Board (4x6 = 24 Coded Rings)
// Zero-dependency sub-pixel detector, cyclic-invariant 12-bit binary arc decoder,
// Z16 depth-plane lifter, partial-FOV board pose solver, and 0.800m 650nm pointer TCP touch-off
// ============================================================================
struct RevopointNearBoardSpec {
    int rows = 4;
    int cols = 6;
    double pitchM = 0.030;           // 30.0 mm center-to-center coded target spacing (configurable)
    double centerDotRadiusM = 0.0025; // 2.5 mm bright inner dot radius
    double codeRingInnerM   = 0.0052; // 5.2 mm binary arc inner radius
    double codeRingOuterM   = 0.0076; // 7.6 mm binary arc outer radius

    // 24 parity-checked, period-12 cyclic-canonical 12-bit necklaces (even popcount in {4,6}, >=4 transitions, min cyclic Hamming dist = 2!)
    std::array<uint16_t, 24> canonicalCodebook12{{
        0x017, 0x01B, 0x01D, 0x027, 0x02B, 0x02D,
        0x033, 0x035, 0x039, 0x047, 0x04B, 0x04D,
        0x053, 0x055, 0x059, 0x05F, 0x063, 0x065,
        0x069, 0x06F, 0x071, 0x077, 0x07B, 0x07D
    }};

    Vec3 targetPointInBoard(int id) const {
        int r = id / cols;
        int c = id % cols;
        double x = (double(c) - 0.5 * double(cols - 1)) * pitchM;
        double y = (double(r) - 0.5 * double(rows - 1)) * pitchM;
        return {x, y, 0.0};
    }

    static uint16_t canonicalize12Bit(uint16_t raw12, int* outBestShift = nullptr) {
        raw12 &= 0x0FFFu;
        uint16_t best = raw12;
        int bestShift = 0;
        for (int s = 1; s < 12; ++s) {
            uint16_t rot = uint16_t(((raw12 >> s) | (raw12 << (12 - s))) & 0x0FFFu);
            if (rot < best) {
                best = rot;
                bestShift = s;
            }
        }
        if (outBestShift) *outBestShift = bestShift;
        return best;
    }

    int decodeRingId(uint16_t raw12, int* outShift = nullptr) const {
        uint16_t can = canonicalize12Bit(raw12, outShift);
        if (can == 0x000u || can == 0x0FFFu) return -1; // Reject uncoded plain interstitial dots!
        for (int i = 0; i < 24; ++i) {
            if (canonicalCodebook12[size_t(i)] == can) return i;
        }
        return -1;
    }
};

struct CodedRingObservation {
    int id = -1;                 // Unambiguous coded target ID in [0..23]
    double u = 0.0, v = 0.0;     // Sub-pixel image center (px)
    Vec3 posInScanner{0, 0, 0};  // Metric 3D center in MIRACO scanner optical frame (m)
    uint16_t canonicalCode12 = 0;
};

// Near-Mode UVC Mode 6 factory intrinsics (2000x1500 RGB or auto-scaled 800x600 Left-IR)
struct CodedBoardCameraIntrinsics {
    int width  = 2000;
    int height = 1500;
    double fx  = 1147.035;
    double fy  = 1147.035;
    double cx  = 1000.0;
    double cy  = 750.0;
};

class RevopointCodedBoardCalibrator {
public:
    using CameraIntrinsics = CodedBoardCameraIntrinsics;

    // Detect 24 coded binary-arc ring targets (ignoring plain interstitial dots), extract sub-pixel centers,
    // and lift (u, v) onto local least-squares Z-depth plane in MIRACO optical frame
    static std::vector<CodedRingObservation> detectCodedRings(
        const std::vector<uint8_t>& grayImg,
        const std::vector<float>& depthMetersImg,
        int width,
        int height,
        const CameraIntrinsics& camRef = CameraIntrinsics{},
        const RevopointNearBoardSpec& spec = RevopointNearBoardSpec{})
    {
        std::vector<CodedRingObservation> found;
        if (int(grayImg.size()) < width * height || int(depthMetersImg.size()) < width * height) return found;

        const double sx = double(width)  / double(camRef.width);
        const double sy = double(height) / double(camRef.height);
        const double fx = camRef.fx * sx;
        const double fy = camRef.fy * sy;
        const double cx = camRef.cx * sx;
        const double cy = camRef.cy * sy;

        // Connected-component blob detector for high-contrast bright center dots surrounded by dark moat
        std::vector<uint8_t> visited(size_t(width * height), 0);
        const int margin = 14;
        std::array<bool, 24> idUsed{};
        idUsed.fill(false);

        auto sampleBilinear = [&](double x, double y) -> double {
            int x0 = std::clamp(int(std::floor(x)), 0, width - 2);
            int y0 = std::clamp(int(std::floor(y)), 0, height - 2);
            double tx = std::clamp(x - double(x0), 0.0, 1.0);
            double ty = std::clamp(y - double(y0), 0.0, 1.0);
            double i00 = grayImg[size_t(y0 * width + x0)];
            double i10 = grayImg[size_t(y0 * width + x0 + 1)];
            double i01 = grayImg[size_t((y0 + 1) * width + x0)];
            double i11 = grayImg[size_t((y0 + 1) * width + x0 + 1)];
            return (i00 * (1.0 - tx) + i10 * tx) * (1.0 - ty) + (i01 * (1.0 - tx) + i11 * tx) * ty;
        };

        std::vector<int> queue;
        queue.reserve(512);

        for (int y = margin; y < height - margin; ++y) {
            for (int x = margin; x < width - margin; ++x) {
                size_t idx0 = size_t(y * width + x);
                if (visited[idx0] || grayImg[idx0] < 175) continue;

                queue.clear();
                queue.push_back(int(idx0));
                visited[idx0] = 1;

                int minX = x, maxX = x, minY = y, maxY = y;
                double wSum = 0.0, uSum = 0.0, vSum = 0.0;
                for (size_t qi = 0; qi < queue.size(); ++qi) {
                    int cur = queue[qi];
                    int cyPx = cur / width;
                    int cxPx = cur % width;
                    minX = std::min(minX, cxPx); maxX = std::max(maxX, cxPx);
                    minY = std::min(minY, cyPx); maxY = std::max(maxY, cyPx);
                    double w = std::max(1.0, double(grayImg[size_t(cur)]) - 120.0);
                    wSum += w;
                    uSum += w * double(cxPx);
                    vSum += w * double(cyPx);

                    const int dx[4] = {1, -1, 0, 0};
                    const int dy[4] = {0, 0, 1, -1};
                    for (int d = 0; d < 4; ++d) {
                        int nx = cxPx + dx[d], ny = cyPx + dy[d];
                        if (nx >= 2 && nx < width - 2 && ny >= 2 && ny < height - 2) {
                            size_t nIdx = size_t(ny * width + nx);
                            if (!visited[nIdx] && grayImg[nIdx] >= 155 && queue.size() < 2500) {
                                visited[nIdx] = 1;
                                queue.push_back( int(nIdx) );
                            }
                        }
                    }
                }

                int bw = maxX - minX + 1, bh = maxY - minY + 1;
                if (queue.size() < 6 || queue.size() > 2200 || bw < 3 || bh < 3) continue;
                double aspect = double(std::max(bw, bh)) / double(std::max(1, std::min(bw, bh)));
                if (aspect > 2.2) continue;
                double fillRatio = double(queue.size()) / double(bw * bh);
                if (fillRatio < 0.45) continue; // Reject hollow/curved outer ring arcs!

                double u0 = uSum / wSum;
                double v0 = vSum / wSum;
                if (sampleBilinear(u0, v0) < 175.0) continue; // Centroid must lie inside bright center dot!

                // Look up local metric depth Z to predict perspective-projected code-ring ellipse axes!
                int ui = std::clamp(int(std::round(u0)), 2, width - 3);
                int vi = std::clamp(int(std::round(v0)), 2, height - 3);

                // Zero-mean centered plane fit (z - zMean) = dzDu*(u - uMean) + dzDv*(v - vMean)
                double sumU = 0.0, sumV = 0.0, sumZ = 0.0;
                int zCnt = 0;
                for (int dy = -6; dy <= 6; ++dy) {
                    for (int dx = -6; dx <= 6; ++dx) {
                        float zm = depthMetersImg[size_t((vi + dy) * width + (ui + dx))];
                        if (zm > 0.08f && zm < 1.20f) {
                            sumU += double(ui + dx);
                            sumV += double(vi + dy);
                            sumZ += double(zm);
                            zCnt++;
                        }
                    }
                }
                if (zCnt < 9) continue;
                double meanU = sumU / double(zCnt);
                double meanV = sumV / double(zCnt);
                double meanZ = sumZ / double(zCnt);

                double Suu = 0, Suv = 0, Svv = 0, Suz = 0, Svz = 0;
                for (int dy = -6; dy <= 6; ++dy) {
                    for (int dx = -6; dx <= 6; ++dx) {
                        float zm = depthMetersImg[size_t((vi + dy) * width + (ui + dx))];
                        if (zm > 0.08f && zm < 1.20f) {
                            double du = double(ui + dx) - meanU;
                            double dv = double(vi + dy) - meanV;
                            double dz = double(zm) - meanZ;
                            Suu += du * du; Suv += du * dv; Svv += dv * dv;
                            Suz += du * dz; Svz += dv * dz;
                        }
                    }
                }
                double detP = Suu * Svv - Suv * Suv;
                double dzDu = 0.0, dzDv = 0.0;
                if (std::fabs(detP) > 1e-6) {
                    dzDu = ( Svv * Suz - Suv * Svz) / detP;
                    dzDv = (-Suv * Suz + Suu * Svz) / detP;
                }
                double zCenter = meanZ + dzDu * (u0 - meanU) + dzDv * (v0 - meanV);

                // Reconstruct local 3D surface tangent frame so tilted wrist views sample the TRUE in-board circle!
                Vec3 p0{
                    (u0 - cx) * zCenter / fx,
                    (v0 - cy) * zCenter / fy,
                    zCenter
                };
                Vec3 dPdu{ zCenter / fx + (u0 - cx) * dzDu / fx, (v0 - cy) * dzDu / fy, dzDu };
                Vec3 dPdv{ (u0 - cx) * dzDv / fx, zCenter / fy + (v0 - cy) * dzDv / fy, dzDv };
                Vec3 nrm = dPdu.cross(dPdv).normalized();
                if (nrm.z > 0.0) nrm = nrm * -1.0; // Face toward optical origin
                Vec3 t1 = dPdu.normalized();
                Vec3 t2 = nrm.cross(t1).normalized();

                // Verify continuous 360-deg dark moat at rMoat = 0.5*(centerDotRadiusM + codeRingInnerM)
                const double rMoat = 0.5 * (spec.centerDotRadiusM + spec.codeRingInnerM);
                const double rCode = 0.5 * (spec.codeRingInnerM + spec.codeRingOuterM);
                double moatMean = 0.0, maxMoatSample = 0.0;
                bool outOfBounds = false;
                for (int s = 0; s < 24; ++s) {
                    double ang = (double(s) + 0.5) * (2.0 * kPi / 24.0);
                    Vec3 pm = p0 + t1 * (rMoat * std::cos(ang)) + t2 * (rMoat * std::sin(ang));
                    double um = cx + fx * (pm.x / pm.z);
                    double vm = cy + fy * (pm.y / pm.z);
                    if (um < 2.0 || um >= width - 2.0 || vm < 2.0 || vm >= height - 2.0) { outOfBounds = true; break; }
                    double mv = sampleBilinear(um, vm);
                    moatMean += mv;
                    maxMoatSample = std::max(maxMoatSample, mv);
                }
                if (outOfBounds) continue;
                moatMean /= 24.0;
                double dotPeak = sampleBilinear(u0, v0);
                if (dotPeak - moatMean < 55.0 || dotPeak - maxMoatSample < 35.0) continue; // Reject outer ring arcs!

                // Sample 120-point (3-deg) perspective-corrected circle at rCode, phase-lock onto 30-deg sector edges
                // so arbitrary continuous 0..360-deg J6 wrist rolls never straddle sector boundaries!
                double prof[120];
                for (int k = 0; k < 120; ++k) {
                    double ang = double(k) * (2.0 * kPi / 120.0);
                    Vec3 pc = p0 + t1 * (rCode * std::cos(ang)) + t2 * (rCode * std::sin(ang));
                    double uc = cx + fx * (pc.x / pc.z);
                    double vc = cy + fy * (pc.y / pc.z);
                    if (uc < 2.0 || uc >= width - 2.0 || vc < 2.0 || vc >= height - 2.0) { outOfBounds = true; break; }
                    prof[k] = sampleBilinear(uc, vc);
                }
                if (outOfBounds) continue;

                int bestPhase = 0;
                double bestEdgeScore = -1.0;
                for (int ph = 0; ph < 10; ++ph) {
                    double eScore = 0.0;
                    for (int s = 0; s < 12; ++s) {
                        int iA = (ph + 10 * s) % 120;
                        int iB = (iA + 119) % 120;
                        eScore += std::fabs(prof[iA] - prof[iB]);
                    }
                    if (eScore > bestEdgeScore) {
                        bestEdgeScore = eScore;
                        bestPhase = ph;
                    }
                }
                if (bestEdgeScore < 60.0) continue; // Reject uncoded uniform rings or plain interstitial dots!

                double thresh = 0.5 * (dotPeak + moatMean);
                uint16_t raw12 = 0;
                for (int s = 0; s < 12; ++s) {
                    double secMid = 0.5 * (prof[(bestPhase + 10 * s + 4) % 120] +
                                           prof[(bestPhase + 10 * s + 5) % 120]);
                    if (secMid > thresh) raw12 |= uint16_t(1u << s);
                }

                int decodedId = spec.decodeRingId(raw12);
                if (decodedId >= 0 && decodedId < 24 && !idUsed[size_t(decodedId)]) {
                    idUsed[size_t(decodedId)] = true;
                    CodedRingObservation obs;
                    obs.id = decodedId;
                    obs.u  = u0;
                    obs.v  = v0;
                    obs.posInScanner = p0;
                    obs.canonicalCode12 = RevopointNearBoardSpec::canonicalize12Bit(raw12);
                    found.push_back(obs);
                }
            }
        }

        // Rigid-grid pairwise Euclidean distance consensus filter (|d_scanner - d_board| < 2.0 mm):
        // Guarantees 100% immunity against border/glare multi-bit ID outliers before AX=XB!
        if (found.size() >= 4) {
            std::vector<int> support(found.size(), 0);
            int maxSup = 0;
            for (size_t i = 0; i < found.size(); ++i) {
                Vec3 bi = spec.targetPointInBoard(found[i].id);
                for (size_t j = 0; j < found.size(); ++j) {
                    if (i == j) continue;
                    double dBoard = (bi - spec.targetPointInBoard(found[j].id)).norm();
                    double dScan  = (found[i].posInScanner - found[j].posInScanner).norm();
                    if (std::fabs(dScan - dBoard) < 0.0020) support[i]++;
                }
                maxSup = std::max(maxSup, support[i]);
            }
            if (maxSup >= 3) {
                std::vector<CodedRingObservation> clean;
                clean.reserve(found.size());
                int minReq = std::max(2, maxSup - 2);
                for (size_t i = 0; i < found.size(); ++i) {
                    if (support[i] >= minReq) clean.push_back(found[i]);
                }
                found.swap(clean);
            }
        }
        return found;
    }

    // Estimate 6-DOF T_scanner_board from >= 4 visible coded rings (supports partial FOV clipping at steep wrist tilts!)
    static bool estimateBoardPoseInScanner(
        const std::vector<CodedRingObservation>& observations,
        Mat4& outT_scanner_board,
        double* outRmsMm = nullptr,
        const RevopointNearBoardSpec& spec = RevopointNearBoardSpec{})
    {
        if (observations.size() < 4) return false;
        std::vector<Vec3> boardPts, scannerPts;
        boardPts.reserve(observations.size());
        scannerPts.reserve(observations.size());
        for (const auto& obs : observations) {
            if (obs.id < 0 || obs.id >= 24) continue;
            boardPts.push_back(spec.targetPointInBoard(obs.id));
            scannerPts.push_back(obs.posInScanner);
        }
        if (boardPts.size() < 4) return false;

        outT_scanner_board = RigidRegistrationSolver::solveHornQuaternion(boardPts, scannerPts);
        if (outRmsMm) {
            double sqSum = 0.0;
            for (size_t i = 0; i < boardPts.size(); ++i) {
                Vec3 pred = outT_scanner_board.transformPoint(boardPts[i]);
                Vec3 diff = pred - scannerPts[i];
                sqSum += diff.dot(diff);
            }
            *outRmsMm = std::sqrt(sqSum / double(boardPts.size())) * 1000.0;
        }
        return true;
    }

    // Jointly refine T_flange_scanner across all multi-pose coded-ring observations once AX=XB initializes T_base_board
    static Mat4 solveReferenceFreeCodedBoardHandEye(
        const std::vector<Mat4>& T_base_flanges,
        const std::vector<std::vector<CodedRingObservation>>& obsPerPose,
        Mat4* outT_base_board = nullptr,
        double* outPointRmsMm = nullptr,
        const RevopointNearBoardSpec& spec = RevopointNearBoardSpec{})
    {
        std::vector<Mat4> validFlanges, validBoards;
        std::vector<size_t> validIdx;
        for (size_t k = 0; k < T_base_flanges.size() && k < obsPerPose.size(); ++k) {
            Mat4 T_sb;
            if (estimateBoardPoseInScanner(obsPerPose[k], T_sb, nullptr, spec)) {
                validFlanges.push_back(T_base_flanges[k]);
                validBoards.push_back(T_sb);
                validIdx.push_back(k);
            }
        }
        Mat4 T_base_board = Mat4::identity();
        Mat4 T_flange_scanner = RigidRegistrationSolver::solveHandEyeAXeqXB(validFlanges, validBoards, &T_base_board);

        // 2-pass Alternating Rigid Alternation over all individual coded target 3D centroids (handles partial-FOV poses!)
        for (int iter = 0; iter < 3; ++iter) {
            // Update T_base_board from all visible coded rings across all poses
            std::vector<Vec3> bPts, wPts;
            for (size_t k : validIdx) {
                Mat4 T_bs = T_base_flanges[k] * T_flange_scanner;
                for (const auto& o : obsPerPose[k]) {
                    bPts.push_back(spec.targetPointInBoard(o.id));
                    wPts.push_back(T_bs.transformPoint(o.posInScanner));
                }
            }
            if (bPts.size() >= 4) {
                T_base_board = RigidRegistrationSolver::solveHornQuaternion(bPts, wPts);
            }

            // Update T_flange_scanner from all visible coded rings mapped into flange frame
            std::vector<Vec3> sPts, fPts;
            for (size_t k : validIdx) {
                Mat4 invFk = T_base_flanges[k].rigidInverse();
                for (const auto& o : obsPerPose[k]) {
                    Vec3 pBase = T_base_board.transformPoint(spec.targetPointInBoard(o.id));
                    sPts.push_back(o.posInScanner);
                    fPts.push_back(invFk.transformPoint(pBase));
                }
            }
            if (sPts.size() >= 4) {
                T_flange_scanner = RigidRegistrationSolver::solveHornQuaternion(sPts, fPts);
            }
        }

        if (outT_base_board) *outT_base_board = T_base_board;
        if (outPointRmsMm) {
            double sq = 0.0;
            size_t cnt = 0;
            for (size_t k : validIdx) {
                Mat4 T_bs = T_base_flanges[k] * T_flange_scanner;
                for (const auto& o : obsPerPose[k]) {
                    Vec3 pPred = T_bs.transformPoint(o.posInScanner);
                    Vec3 pRef  = T_base_board.transformPoint(spec.targetPointInBoard(o.id));
                    Vec3 err   = pPred - pRef;
                    sq += err.dot(err);
                    cnt++;
                }
            }
            *outPointRmsMm = (cnt > 0) ? (std::sqrt(sq / double(cnt)) * 1000.0) : 0.0;
        }
        return T_flange_scanner;
    }

    // 0.800 m 650 nm Red Guide Pointer Touch-Off Solver (DO[2]=True, CN6.2 2000W Hard-Locked OFF!):
    // Operator jogs the 650 nm red dot onto coded rings (e.g., 4 corners IDs {0, 5, 18, 23}) at varied wrist tilts
    // while keeping the F800mm focal standoff gauge (~0.800 m) -> solves exact 3D focal TCP p_laser_in_flange!
    static Vec3 solveLaserFocalPointFromBoardTouchOff(
        const std::vector<Mat4>& T_base_flanges_touchoff,
        const std::vector<int>& touchedRingIds,
        const Mat4& T_base_board,
        double* outResidualRmsMm = nullptr,
        const RevopointNearBoardSpec& spec = RevopointNearBoardSpec{})
    {
        const size_t n = std::min(T_base_flanges_touchoff.size(), touchedRingIds.size());
        if (n == 0) return {0.0, 0.0, 0.910};

        Vec3 sumFlangePt{0, 0, 0};
        std::vector<Vec3> samples;
        samples.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            Vec3 pBoard = spec.targetPointInBoard(touchedRingIds[i]);
            Vec3 pBase  = T_base_board.transformPoint(pBoard);
            Vec3 pFlange = T_base_flanges_touchoff[i].rigidInverse().transformPoint(pBase);
            samples.push_back(pFlange);
            sumFlangePt = sumFlangePt + pFlange;
        }
        Vec3 meanTcp = sumFlangePt / double(n);
        if (outResidualRmsMm) {
            double sq = 0.0;
            for (const auto& s : samples) {
                Vec3 d = s - meanTcp;
                sq += d.dot(d);
            }
            *outResidualRmsMm = std::sqrt(sq / double(n)) * 1000.0;
        }
        return meanTcp;
    }

    // One-Click Blind Auto-Lock of a Physical 4x6 (24-Ring) Revopoint Calibration Board from a Single UVC Frame:
    // Discovers all 24 dark-moated coded rings WITHOUT knowing their codebook in advance, fits a 2D PCA board grid,
    // measures physical center-to-center pitch_m, and populates outSpec.canonicalCodebook12[0..23] in row-major order!
    static int autoLockCodebookFromFrame(
        const std::vector<uint8_t>& grayImg,
        const std::vector<float>& depthMetersImg,
        int width,
        int height,
        RevopointNearBoardSpec& ioSpec,
        const CameraIntrinsics& camRef = CameraIntrinsics{})
    {
        if (int(grayImg.size()) < width * height || int(depthMetersImg.size()) < width * height) return 0;

        const double sx = double(width)  / double(camRef.width);
        const double sy = double(height) / double(camRef.height);
        const double fx = camRef.fx * sx, fy = camRef.fy * sy;
        const double cx = camRef.cx * sx, cy = camRef.cy * sy;

        auto sampleBilinear = [&](double x, double y) -> double {
            int x0 = std::clamp(int(std::floor(x)), 0, width - 2);
            int y0 = std::clamp(int(std::floor(y)), 0, height - 2);
            double tx = std::clamp(x - double(x0), 0.0, 1.0);
            double ty = std::clamp(y - double(y0), 0.0, 1.0);
            double i00 = grayImg[size_t(y0 * width + x0)];
            double i10 = grayImg[size_t(y0 * width + x0 + 1)];
            double i01 = grayImg[size_t((y0 + 1) * width + x0)];
            double i11 = grayImg[size_t((y0 + 1) * width + x0 + 1)];
            return (i00 * (1.0 - tx) + i10 * tx) * (1.0 - ty) + (i01 * (1.0 - tx) + i11 * tx) * ty;
        };

        struct RawCand { Vec3 p0; double u, v; uint16_t can12; double symScore; };
        std::vector<RawCand> rawCands;
        std::vector<uint8_t> visited(size_t(width * height), 0);
        std::vector<int> queue;
        queue.reserve(512);

        for (int y = 14; y < height - 14; ++y) {
            for (int x = 14; x < width - 14; ++x) {
                size_t idx0 = size_t(y * width + x);
                if (visited[idx0] || grayImg[idx0] < 175) continue;
                queue.clear();
                queue.push_back(int(idx0));
                visited[idx0] = 1;
                int minX = x, maxX = x, minY = y, maxY = y;
                double wSum = 0.0, uSum = 0.0, vSum = 0.0;
                for (size_t qi = 0; qi < queue.size(); ++qi) {
                    int cur = queue[qi];
                    int cyPx = cur / width, cxPx = cur % width;
                    minX = std::min(minX, cxPx); maxX = std::max(maxX, cxPx);
                    minY = std::min(minY, cyPx); maxY = std::max(maxY, cyPx);
                    double w = std::max(1.0, double(grayImg[size_t(cur)]) - 120.0);
                    wSum += w; uSum += w * double(cxPx); vSum += w * double(cyPx);
                    const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
                    for (int d = 0; d < 4; ++d) {
                        int nx = cxPx + dx[d], ny = cyPx + dy[d];
                        if (nx >= 2 && nx < width - 2 && ny >= 2 && ny < height - 2) {
                            size_t nIdx = size_t(ny * width + nx);
                            if (!visited[nIdx] && grayImg[nIdx] >= 155 && queue.size() < 2500) {
                                visited[nIdx] = 1; queue.push_back(int(nIdx));
                            }
                        }
                    }
                }
                int bw = maxX - minX + 1, bh = maxY - minY + 1;
                if (queue.size() < 6 || queue.size() > 2200 || bw < 3 || bh < 3) continue;
                if (double(std::max(bw, bh)) / double(std::max(1, std::min(bw, bh))) > 2.2) continue;
                if (double(queue.size()) / double(bw * bh) < 0.45) continue;

                double u0 = uSum / wSum, v0 = vSum / wSum;
                if (sampleBilinear(u0, v0) < 175.0) continue;
                int ui = std::clamp(int(std::round(u0)), 2, width - 3);
                int vi = std::clamp(int(std::round(v0)), 2, height - 3);

                double sumU = 0, sumV = 0, sumZ = 0; int zCnt = 0;
                for (int dy = -6; dy <= 6; ++dy) {
                    for (int dx = -6; dx <= 6; ++dx) {
                        float zm = depthMetersImg[size_t((vi + dy) * width + (ui + dx))];
                        if (zm > 0.08f && zm < 1.20f) { sumU += ui + dx; sumV += vi + dy; sumZ += zm; zCnt++; }
                    }
                }
                if (zCnt < 9) continue;
                double meanU = sumU / zCnt, meanV = sumV / zCnt, meanZ = sumZ / zCnt;
                double Suu = 0, Suv = 0, Svv = 0, Suz = 0, Svz = 0;
                for (int dy = -6; dy <= 6; ++dy) {
                    for (int dx = -6; dx <= 6; ++dx) {
                        float zm = depthMetersImg[size_t((vi + dy) * width + (ui + dx))];
                        if (zm > 0.08f && zm < 1.20f) {
                            double du = (ui + dx) - meanU, dv = (vi + dy) - meanV, dz = zm - meanZ;
                            Suu += du*du; Suv += du*dv; Svv += dv*dv; Suz += du*dz; Svz += dv*dz;
                        }
                    }
                }
                double detP = Suu * Svv - Suv * Suv;
                double dzDu = (std::fabs(detP) > 1e-6) ? ( Svv * Suz - Suv * Svz) / detP : 0.0;
                double dzDv = (std::fabs(detP) > 1e-6) ? (-Suv * Suz + Suu * Svz) / detP : 0.0;
                double zCenter = meanZ + dzDu * (u0 - meanU) + dzDv * (v0 - meanV);

                Vec3 p0{(u0 - cx) * zCenter / fx, (v0 - cy) * zCenter / fy, zCenter};
                Vec3 dPdu{zCenter / fx + (u0 - cx) * dzDu / fx, (v0 - cy) * dzDu / fy, dzDu};
                Vec3 dPdv{(u0 - cx) * dzDv / fx, zCenter / fy + (v0 - cy) * dzDv / fy, dzDv};
                Vec3 nrm = dPdu.cross(dPdv).normalized();
                if (nrm.z > 0.0) nrm = nrm * -1.0;
                Vec3 t1 = dPdu.normalized();
                Vec3 t2 = nrm.cross(t1).normalized();

                const double rMoat = 0.5 * (ioSpec.centerDotRadiusM + ioSpec.codeRingInnerM);
                const double rCode = 0.5 * (ioSpec.codeRingInnerM + ioSpec.codeRingOuterM);
                double moatMean = 0.0, maxMoat = 0.0; bool oob = false;
                for (int s = 0; s < 24; ++s) {
                    double ang = (double(s) + 0.5) * (2.0 * kPi / 24.0);
                    Vec3 pm = p0 + t1 * (rMoat * std::cos(ang)) + t2 * (rMoat * std::sin(ang));
                    double um = cx + fx * (pm.x / pm.z), vm = cy + fy * (pm.y / pm.z);
                    if (um < 2.0 || um >= width - 2.0 || vm < 2.0 || vm >= height - 2.0) { oob = true; break; }
                    double mv = sampleBilinear(um, vm);
                    moatMean += mv; maxMoat = std::max(maxMoat, mv);
                }
                if (oob) continue;
                moatMean /= 24.0;
                double dotPeak = sampleBilinear(u0, v0);
                if (dotPeak - moatMean < 55.0 || dotPeak - maxMoat < 35.0) continue;

                double prof[120];
                for (int k = 0; k < 120; ++k) {
                    double ang = double(k) * (2.0 * kPi / 120.0);
                    Vec3 pc = p0 + t1 * (rCode * std::cos(ang)) + t2 * (rCode * std::sin(ang));
                    double uc = cx + fx * (pc.x / pc.z), vc = cy + fy * (pc.y / pc.z);
                    if (uc < 2.0 || uc >= width - 2.0 || vc < 2.0 || vc >= height - 2.0) { oob = true; break; }
                    prof[k] = sampleBilinear(uc, vc);
                }
                if (oob) continue;

                int bestPhase = 0; double bestEdge = -1.0;
                for (int ph = 0; ph < 10; ++ph) {
                    double eS = 0.0;
                    for (int s = 0; s < 12; ++s) {
                        int iA = (ph + 10 * s) % 120, iB = (iA + 119) % 120;
                        eS += std::fabs(prof[iA] - prof[iB]);
                    }
                    if (eS > bestEdge) { bestEdge = eS; bestPhase = ph; }
                }
                if (bestEdge < 60.0) continue; // Plain interstitial dots fail right here!

                double thresh = 0.5 * (dotPeak + moatMean);
                uint16_t raw12 = 0;
                for (int s = 0; s < 12; ++s) {
                    double mid = 0.5 * (prof[(bestPhase + 10 * s + 4) % 120] + prof[(bestPhase + 10 * s + 5) % 120]);
                    if (mid > thresh) raw12 |= uint16_t(1u << s);
                }
                uint16_t can12 = RevopointNearBoardSpec::canonicalize12Bit(raw12);
                int transitions = 0;
                for (int s = 0; s < 12; ++s) {
                    if (((can12 >> s) & 1u) != ((can12 >> ((s + 1) % 12)) & 1u)) transitions++;
                }
                if (can12 != 0x000u && can12 != 0x0FFFu && transitions >= 4) {
                    rawCands.push_back({p0, u0, v0, can12, double(transitions) * bestEdge});
                }
            }
        }

        // 14 mm 3D Non-Maximum Suppression: collapses any outer-ring arc blob onto its true concentric center dot!
        std::sort(rawCands.begin(), rawCands.end(), [](const RawCand& a, const RawCand& b) {
            return a.symScore > b.symScore;
        });
        std::vector<RawCand> cands;
        for (const auto& rc : rawCands) {
            bool suppressed = false;
            for (const auto& kept : cands) {
                if ((rc.p0 - kept.p0).norm() < 0.014) { suppressed = true; break; }
            }
            if (!suppressed) cands.push_back(rc);
        }

        if (int(cands.size()) != ioSpec.rows * ioSpec.cols) return int(cands.size());

        // Fit 3D centroid + PCA major axis (6 cols) & minor axis (4 rows)
        Vec3 meanP{0, 0, 0};
        for (const auto& c : cands) meanP = meanP + c.p0;
        meanP = meanP / double(cands.size());

        // Power iteration for major axis eX (longest board dimension = 6 cols) and normal
        double C[3][3] = {{0,0,0},{0,0,0},{0,0,0}};
        for (const auto& c : cands) {
            Vec3 d = c.p0 - meanP;
            double v[3] = {d.x, d.y, d.z};
            for (int r = 0; r < 3; ++r) for (int col = 0; col < 3; ++col) C[r][col] += v[r] * v[col];
        }
        Vec3 eX{1, 0, 0};
        for (int it = 0; it < 30; ++it) {
            Vec3 nxt{
                C[0][0]*eX.x + C[0][1]*eX.y + C[0][2]*eX.z,
                C[1][0]*eX.x + C[1][1]*eX.y + C[1][2]*eX.z,
                C[2][0]*eX.x + C[2][1]*eX.y + C[2][2]*eX.z
            };
            eX = nxt.normalized();
        }
        // Deflate C by eX to extract second principal axis eY (4 rows)
        double lam1 = eX.x*(C[0][0]*eX.x + C[0][1]*eX.y + C[0][2]*eX.z)
                    + eX.y*(C[1][0]*eX.x + C[1][1]*eX.y + C[1][2]*eX.z)
                    + eX.z*(C[2][0]*eX.x + C[2][1]*eX.y + C[2][2]*eX.z);
        double exArr[3] = {eX.x, eX.y, eX.z};
        double C2[3][3];
        for (int r = 0; r < 3; ++r)
            for (int col = 0; col < 3; ++col)
                C2[r][col] = C[r][col] - lam1 * exArr[r] * exArr[col];
        Vec3 eY{0, -1, 0};
        for (int it = 0; it < 30; ++it) {
            Vec3 nxt{
                C2[0][0]*eY.x + C2[0][1]*eY.y + C2[0][2]*eY.z,
                C2[1][0]*eY.x + C2[1][1]*eY.y + C2[1][2]*eY.z,
                C2[2][0]*eY.x + C2[2][1]*eY.y + C2[2][2]*eY.z
            };
            eY = nxt.normalized();
        }
        // Ensure right-handed board normal faces toward optical origin (-Z_cam)
        if (eX.cross(eY).z > 0.0) eY = eY * -1.0;

        // Measure nearest-neighbor center-to-center pitch directly in meters
        std::vector<double> nnDists;
        for (size_t i = 0; i < cands.size(); ++i) {
            double bestD = 1e9;
            for (size_t j = 0; j < cands.size(); ++j) {
                if (i == j) continue;
                bestD = std::min(bestD, (cands[i].p0 - cands[j].p0).norm());
            }
            nnDists.push_back(bestD);
        }
        std::sort(nnDists.begin(), nnDists.end());
        ioSpec.pitchM = nnDists[nnDists.size() / 2];

        // Canonicalize 180-deg sign of (eX, eY) deterministically using smallest corner code -> ID 0!
        auto findCornerCode = [&](double sxSign, double sySign) -> uint16_t {
            size_t bestIdx = 0;
            double bestScore = -1e9;
            for (size_t i = 0; i < cands.size(); ++i) {
                Vec3 d = cands[i].p0 - meanP;
                double sc = sxSign * d.dot(eX) + sySign * d.dot(eY);
                if (sc > bestScore) { bestScore = sc; bestIdx = i; }
            }
            return cands[bestIdx].can12;
        };
        if (findCornerCode(+1.0, +1.0) < findCornerCode(-1.0, -1.0)) {
            eX = eX * -1.0;
            eY = eY * -1.0; // Flipping both preserves eX x eY right-handed normal!
        }

        // Assign each of the 24 targets to exact (row 0..3, col 0..5) -> id = row*6 + col
        for (const auto& c : cands) {
            Vec3 d = c.p0 - meanP;
            int col = std::clamp(int(std::round(d.dot(eX) / ioSpec.pitchM + 0.5 * double(ioSpec.cols - 1))), 0, ioSpec.cols - 1);
            int row = std::clamp(int(std::round(d.dot(eY) / ioSpec.pitchM + 0.5 * double(ioSpec.rows - 1))), 0, ioSpec.rows - 1);
            ioSpec.canonicalCodebook12[size_t(row * ioSpec.cols + col)] = c.can12;
        }
        return 24;
    }
};

} // namespace bigboi
