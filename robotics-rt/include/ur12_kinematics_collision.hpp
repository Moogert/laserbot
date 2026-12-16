#pragma once
#include "math3d.hpp"
#include "cell_config.hpp"
#include <array>
#include <vector>
#include <cmath>
#include <limits>

namespace bigboi {

struct UrJoints {
    std::array<double, 6> q{0, 0, 0, 0, 0, 0};
};

struct Capsule3D {
    Vec3 a;
    Vec3 b;
    double radius = 0.05;
};

struct IkCollisionVerdict {
    bool ikReachable = false;
    bool umbilicalSafe = false;
    bool collisionFree = false;
    bool beamLineOfSightClear = false;
    bool turretSweepClear = true;
    double minObstacleClearanceM = 1e9;
    double minTableClearanceM = 1e9;
    UrJoints bestJoints{};
    std::vector<UrJoints> safeBranches;
    std::string faultReason;

    bool approved() const {
        return ikReachable && umbilicalSafe && collisionFree && beamLineOfSightClear && turretSweepClear;
    }
};

class Ur12eKinematicsAndCollision {
public:
    static double wrapPi(double ang) {
        while (ang >  kPi) ang -= 2.0 * kPi;
        while (ang < -kPi) ang += 2.0 * kPi;
        return ang;
    }

    static Mat4 dhMatrix(double theta, double d, double a, double alpha) {
        double ct = std::cos(theta), st = std::sin(theta);
        double ca = std::cos(alpha), sa = std::sin(alpha);
        Mat4 A = Mat4::identity();
        A(0, 0) = ct;  A(0, 1) = -st * ca; A(0, 2) =  st * sa; A(0, 3) = a * ct;
        A(1, 0) = st;  A(1, 1) =  ct * ca; A(1, 2) = -ct * sa; A(1, 3) = a * st;
        A(2, 0) = 0.0; A(2, 1) =  sa;      A(2, 2) =  ca;      A(2, 3) = d;
        return A;
    }

    static std::array<Mat4, 7> forwardKinematicsChain(const UrJoints& j, const RobotProfile& prof = RobotProfile{}) {
        std::array<Mat4, 7> chain;
        chain[0] = Mat4::identity();
        for (int i = 0; i < 6; ++i) {
            chain[size_t(i + 1)] = chain[size_t(i)] *
                dhMatrix(j.q[size_t(i)], prof.dhD[size_t(i)], prof.dhA[size_t(i)], prof.dhAlpha[size_t(i)]);
        }
        return chain;
    }

    static Mat4 forwardKinematics(const UrJoints& j, const RobotProfile& prof = RobotProfile{}) {
        return forwardKinematicsChain(j, prof)[6];
    }

    // 1. Exact Closed-Form 8-Branch Analytical IK for any Universal Robots family arm (UR5e, UR10e, UR12e, UR20, UR30)
    static std::vector<UrJoints> inverseKinematicsUrFamily(const Mat4& T06, const RobotProfile& prof) {
        std::vector<UrJoints> solutions;
        const auto& D = prof.dhD;
        const auto& A = prof.dhA;
        const auto& Al = prof.dhAlpha;

        Vec3 p06 = T06.translation();
        Vec3 z06{T06(0, 2), T06(1, 2), T06(2, 2)};
        Vec3 p05 = p06 - z06 * D[5];

        double Rxy = std::hypot(p05.x, p05.y);
        if (Rxy < std::fabs(D[3]) + 1e-7) return solutions;

        double psi = std::atan2(p05.y, p05.x);
        double phi = std::acos(std::clamp(D[3] / Rxy, -1.0, 1.0));

        for (int s1 : {+1, -1}) {
            double q1 = wrapPi(psi + double(s1) * phi + kPi / 2.0);
            Mat4 T01 = dhMatrix(q1, D[0], A[0], Al[0]);
            Mat4 T16 = T01.rigidInverse() * T06;

            double cos5 = T16(2, 2);
            if (std::fabs(cos5) > 1.0 + 1e-6) continue;
            double acos5 = std::acos(std::clamp(cos5, -1.0, 1.0));

            for (int s5 : {+1, -1}) {
                double q5 = double(s5) * acos5;
                double s5_sin = std::sin(q5);
                if (std::fabs(s5_sin) < 1e-4) continue;

                double q6 = wrapPi(std::atan2(-T16(2, 1) / s5_sin, T16(2, 0) / s5_sin));
                Mat4 T45 = dhMatrix(q5, D[4], A[4], Al[4]);
                Mat4 T56 = dhMatrix(q6, D[5], A[5], Al[5]);
                Mat4 T14 = T16 * (T45 * T56).rigidInverse();

                double x = T14(0, 3), y = T14(1, 3);
                double r2 = x * x + y * y;
                double c3 = (r2 - A[1] * A[1] - A[2] * A[2]) / (2.0 * A[1] * A[2]);
                if (std::fabs(c3) > 1.0) continue;
                double acos3 = std::acos(std::clamp(c3, -1.0, 1.0));

                for (int s3 : {+1, -1}) {
                    double q3 = double(s3) * acos3;
                    if (std::fabs(std::sin(q3)) < 0.05) continue;

                    double q2 = wrapPi(std::atan2(y, x) - std::atan2(A[2] * std::sin(q3), A[1] + A[2] * std::cos(q3)));
                    double q234 = std::atan2(T14(1, 0), T14(0, 0));
                    double q4 = wrapPi(q234 - q2 - q3);

                    UrJoints cand{{q1, q2, q3, q4, q5, q6}};
                    Mat4 check = forwardKinematics(cand, prof);
                    if ((check.translation() - p06).norm() < 1e-4 && Mat4::rotationErrorDeg(check, T06) < 0.05) {
                        solutions.push_back(cand);
                    }
                }
            }
        }
        return solutions;
    }

    // 2. General 6-DOF Damped-Least-Squares (Levenberg-Marquardt) Geometric Jacobian IK
    // Enables drop-in support for ANY 6-axis robot (KUKA, FANUC, ABB, Yaskawa) via cell_config.json!
    static std::vector<UrJoints> inverseKinematicsGeneric6Dof(const Mat4& T_target, const RobotProfile& prof) {
        std::vector<UrJoints> sols;
        const Vec3 pTarget = T_target.translation();
        if (pTarget.norm() > prof.reachM * 1.08) return sols;

        double baseYaw = std::atan2(pTarget.y, pTarget.x);
        const std::array<UrJoints, 4> seeds{{
            {{baseYaw, -1.1,  1.2, 0.0,  1.2, 0.0}},
            {{baseYaw, -0.7,  0.8, 0.0, -1.2, 0.0}},
            {{baseYaw, -1.5, -1.1, 0.0,  1.3, 0.0}},
            {{wrapPi(baseYaw + kPi), -1.2, 1.1, 0.0, 1.1, 0.0}}
        }};

        for (auto qCur : seeds) {
            bool converged = false;
            for (int iter = 0; iter < 45; ++iter) {
                auto chain = forwardKinematicsChain(qCur, prof);
                const Mat4& Tcur = chain[6];
                Vec3 dp = pTarget - Tcur.translation();

                // Orientation error vector in world frame: 0.5 * sum(c_k x t_k)
                Vec3 xc{Tcur(0,0), Tcur(1,0), Tcur(2,0)}, xt{T_target(0,0), T_target(1,0), T_target(2,0)};
                Vec3 yc{Tcur(0,1), Tcur(1,1), Tcur(2,1)}, yt{T_target(0,1), T_target(1,1), T_target(2,1)};
                Vec3 zc{Tcur(0,2), Tcur(1,2), Tcur(2,2)}, zt{T_target(0,2), T_target(1,2), T_target(2,2)};
                Vec3 dw = (xc.cross(xt) + yc.cross(yt) + zc.cross(zt)) * 0.5;

                if (dp.norm() < 1e-4 && dw.norm() < 5e-4) {
                    converged = true;
                    break;
                }

                double err[6] = {dp.x, dp.y, dp.z, dw.x, dw.y, dw.z};
                double J[6][6]{};
                Vec3 pEnd = Tcur.translation();
                for (int col = 0; col < 6; ++col) {
                    const Mat4& Tf = chain[size_t(col)];
                    Vec3 zAxis{Tf(0, 2), Tf(1, 2), Tf(2, 2)};
                    Vec3 pJoint = Tf.translation();
                    Vec3 jv = zAxis.cross(pEnd - pJoint);
                    J[0][col] = jv.x; J[1][col] = jv.y; J[2][col] = jv.z;
                    J[3][col] = zAxis.x; J[4][col] = zAxis.y; J[5][col] = zAxis.z;
                }

                // Solve (J * J^T + lambda^2 I) * y = err, dq = J^T * y via Gaussian elimination
                constexpr double kLambda2 = 1e-3;
                double A[6][7]{};
                for (int r = 0; r < 6; ++r) {
                    for (int c = 0; c < 6; ++c) {
                        double s = (r == c) ? kLambda2 : 0.0;
                        for (int k = 0; k < 6; ++k) s += J[r][k] * J[c][k];
                        A[r][c] = s;
                    }
                    A[r][6] = err[r];
                }
                for (int i = 0; i < 6; ++i) {
                    int piv = i;
                    for (int r = i + 1; r < 6; ++r)
                        if (std::fabs(A[r][i]) > std::fabs(A[piv][i])) piv = r;
                    if (piv != i) for (int c = i; c < 7; ++c) std::swap(A[i][c], A[piv][c]);
                    if (std::fabs(A[i][i]) < 1e-12) continue;
                    for (int r = i + 1; r < 6; ++r) {
                        double f = A[r][i] / A[i][i];
                        for (int c = i; c < 7; ++c) A[r][c] -= f * A[i][c];
                    }
                }
                double y[6]{};
                for (int i = 5; i >= 0; --i) {
                    double s = A[i][6];
                    for (int c = i + 1; c < 6; ++c) s -= A[i][c] * y[c];
                    y[i] = (std::fabs(A[i][i]) > 1e-12) ? (s / A[i][i]) : 0.0;
                }
                for (int col = 0; col < 6; ++col) {
                    double dq = 0.0;
                    for (int r = 0; r < 6; ++r) dq += J[r][col] * y[r];
                    dq = std::clamp(dq, -0.35, 0.35);
                    qCur.q[size_t(col)] = wrapPi(qCur.q[size_t(col)] + dq);
                }
            }
            if (converged) {
                Mat4 chk = forwardKinematics(qCur, prof);
                if ((chk.translation() - pTarget).norm() < 2e-4 && Mat4::rotationErrorDeg(chk, T_target) < 0.1) {
                    sols.push_back(qCur);
                    // Also include exact spherical-wrist twin branch (q4+pi, -q5, q6+pi) so Viterbi DP prevents wrist flips!
                    UrJoints twin = qCur;
                    twin.q[3] = wrapPi(qCur.q[3] + kPi);
                    twin.q[4] = -qCur.q[4];
                    twin.q[5] = wrapPi(qCur.q[5] + kPi);
                    Mat4 chkTwin = forwardKinematics(twin, prof);
                    if ((chkTwin.translation() - pTarget).norm() < 2e-4 && Mat4::rotationErrorDeg(chkTwin, T_target) < 0.1) {
                        sols.push_back(twin);
                    }
                }
            }
        }
        return sols;
    }

    static std::vector<UrJoints> inverseKinematicsAnalytical(const Mat4& T06, const RobotProfile& prof = RobotProfile{}) {
        if (prof.kinematicFamily == "ur") {
            return inverseKinematicsUrFamily(T06, prof);
        }
        return inverseKinematicsGeneric6Dof(T06, prof);
    }

    static double pointSegmentDist(const Vec3& p, const Vec3& a, const Vec3& b) {
        Vec3 ab = b - a;
        double len2 = ab.dot(ab);
        if (len2 < 1e-12) return (p - a).norm();
        double t = std::clamp((p - a).dot(ab) / len2, 0.0, 1.0);
        return (p - (a + ab * t)).norm();
    }

    static IkCollisionVerdict verifyPoseAndClearance(
        const Vec3& targetPt,
        const Vec3& surfNormal,
        const Mat4& T_flange_laser,
        const Mat4& T_flange_scanner,
        const std::vector<Vec3>& obstacleCloud,
        double tableZ,
        const UrJoints& seedRef = UrJoints{{0.0, -1.57, -1.57, -1.57, 1.57, 0.0}},
        double standoffM = 0.800,
        const RobotProfile& prof = RobotProfile{},
        bool turret90Mode = false)
    {
        IkCollisionVerdict out;

        Vec3 laserOrigin = targetPt + surfNormal.normalized() * standoffM;
        Vec3 primaryUp = (std::fabs(surfNormal.z) < 0.45) ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
        Mat4 T_base_laser = Mat4::lookAtOpticalZ(laserOrigin, targetPt, primaryUp);
        Mat4 T_base_flange = T_base_laser * T_flange_laser.rigidInverse();

        auto sols = inverseKinematicsAnalytical(T_base_flange, prof);
        std::vector<UrJoints> umbilicalValid;
        auto filterUmbilical = [&](const std::vector<UrJoints>& cands) {
            for (const auto& s : cands) {
                bool baseOk  = (std::fabs(wrapPi(s.q[0])) <= prof.baseQ1MaxAbs);
                bool wristOk = baseOk &&
                               (std::fabs(s.q[5]) <= prof.wristQ6MaxAbs) &&
                               (std::fabs(s.q[4]) >= prof.wristQ5Min && std::fabs(s.q[4]) <= prof.wristQ5Max);
                if (prof.kinematicFamily != "ur") wristOk = baseOk && (std::fabs(s.q[5]) <= prof.wristQ6MaxAbs);
                if (wristOk && turret90Mode) {
                    bool plus90Ok  = (std::fabs(s.q[5] + 0.5 * kPi) <= prof.wristQ6MaxAbs);
                    bool minus90Ok = (std::fabs(s.q[5] - 0.5 * kPi) <= prof.wristQ6MaxAbs);
                    wristOk = (plus90Ok || minus90Ok);
                }
                if (wristOk) umbilicalValid.push_back(s);
            }
        };
        filterUmbilical(sols);

        // On vertical walls (|n.z| < 0.45), allow axial beam-roll relief around +Z_laser so J5 clears singularity
        // and J6 stays comfortably untwisted inside the QBH fiber umbilical bend-radius envelope!
        if (umbilicalValid.empty() && std::fabs(surfNormal.z) < 0.45) {
            const double rollDegs[9] = {25.0, -25.0, 55.0, -55.0, 90.0, -90.0, 135.0, -135.0, 180.0};
            for (double rd : rollDegs) {
                double rad = rd * kPi / 180.0;
                Mat4 Rz = Mat4::identity();
                Rz(0,0) = std::cos(rad); Rz(0,1) = -std::sin(rad);
                Rz(1,0) = std::sin(rad); Rz(1,1) =  std::cos(rad);
                Mat4 T_bl_roll = T_base_laser * Rz;
                Mat4 T_bf_roll = T_bl_roll * T_flange_laser.rigidInverse();
                auto rSols = inverseKinematicsAnalytical(T_bf_roll, prof);
                if (!rSols.empty()) {
                    sols.insert(sols.end(), rSols.begin(), rSols.end());
                    filterUmbilical(rSols);
                    if (!umbilicalValid.empty()) break;
                }
            }
        }

        if (sols.empty()) {
            out.faultReason = "IK_OUT_OF_REACH_OR_SINGULAR";
            return out;
        }
        out.ikReachable = true;

        if (umbilicalValid.empty()) {
            out.faultReason = turret90Mode ? "QBH_TURRET90_WRAP_LIMIT" : "QBH_FIBER_UMBILICAL_LIMIT";
            return out;
        }
        out.umbilicalSafe = true;

        // Beam line-of-sight depends strictly on T_base_laser (identical across IK branches of T_base_flange)
        Vec3 pLaserFixed = laserOrigin;
        Vec3 zLaser{T_base_laser(0, 2), T_base_laser(1, 2), T_base_laser(2, 2)};
        bool beamBlocked = false;
        Vec3 beamVec = targetPt - pLaserFixed;
        double beamLen = beamVec.norm();
        if (beamLen > 0.05) {
            double invLen2 = 1.0 / (beamLen * beamLen);
            for (const auto& obs : obstacleCloud) {
                double tProj = (obs - pLaserFixed).dot(beamVec) * invLen2;
                if (tProj > 0.02 && tProj < 0.96) {
                    Vec3 closestOnBeam = pLaserFixed + beamVec * tProj;
                    // Real F800mm optical cone: wider at galvo exit aperture (~42mm), converging to ~16mm at focal target!
                    double beamRadius = 0.042 * (1.0 - 0.62 * tProj);
                    if ((obs - closestOnBeam).norm() < beamRadius) {
                        beamBlocked = true;
                        break;
                    }
                }
            }
        }

        // Evaluate capsule clearance on EVERY umbilical-safe branch so Viterbi DP can guarantee flip-free passes
        double bestSeedDist = 1e18;
        double bestFallbackTable = -1e9;
        double bestFallbackObs   = -1e9;
        UrJoints fallbackJoints  = umbilicalValid.front();

        for (const auto& s : umbilicalValid) {
            auto chain = forwardKinematicsChain(s, prof);
            Vec3 pShoulder = chain[1].translation();
            Vec3 pElbow    = chain[2].translation();
            Vec3 pWrist1   = chain[3].translation();
            Vec3 pFlange   = chain[6].translation();
            Vec3 pScanner  = (chain[6] * T_flange_scanner).translation();
            Vec3 pLaser    = (chain[6] * T_flange_laser).translation();
            Vec3 pUmbilicalBack = pLaser - zLaser * 0.180;

            std::array<Capsule3D, 5> capsules{{
                {pShoulder, pElbow,         prof.linkRadii[1]},
                {pElbow,    pWrist1,        prof.linkRadii[2]},
                {pWrist1,   pFlange,        prof.linkRadii[3]},
                {pFlange,   pScanner,       0.060},
                {pUmbilicalBack, pLaser,    0.070}
            }};

            double minTable = 1e9;
            for (const auto& c : capsules) {
                double zLow = std::min(c.a.z, c.b.z) - c.radius;
                minTable = std::min(minTable, zLow - tableZ);
            }
            if (minTable > bestFallbackTable) {
                bestFallbackTable = minTable;
                fallbackJoints = s;
            }
            if (minTable < 0.015) continue;

            double minObs = 1e9;
            for (const auto& obs : obstacleCloud) {
                for (const auto& c : capsules) {
                    double clear = pointSegmentDist(obs, c.a, c.b) - c.radius;
                    if (clear < minObs) minObs = clear;
                }
                if (minObs < 0.015) break;
            }
            if (minObs > bestFallbackObs) bestFallbackObs = minObs;
            if (minObs < 0.015) continue;

            // If 90-deg Side-Turret mode is enabled, sweep-check the 90-deg J6/J5 wrist transition arc!
            if (turret90Mode) {
                double dir = (std::fabs(s.q[5] + 0.5 * kPi) <= prof.wristQ6MaxAbs) ? +1.0 : -1.0;
                bool arcOk = true;
                for (int step = 1; step <= 4 && arcOk; ++step) {
                    UrJoints qSweep = s;
                    qSweep.q[5] = s.q[5] + dir * (0.5 * kPi) * (double(step) / 4.0);
                    auto swChain = forwardKinematicsChain(qSweep, prof);
                    Vec3 swFlange = swChain[6].translation();
                    Vec3 swScan   = (swChain[6] * T_flange_scanner).translation();
                    Vec3 swLaser  = (swChain[6] * T_flange_laser).translation();
                    if (std::min(swScan.z, swLaser.z) - 0.065 - tableZ < 0.015) { arcOk = false; break; }
                    for (const auto& obs : obstacleCloud) {
                        if (pointSegmentDist(obs, swFlange, swScan) - 0.060 < 0.015 ||
                            pointSegmentDist(obs, swFlange, swLaser) - 0.065 < 0.015) {
                            arcOk = false;
                            break;
                        }
                    }
                }
                if (!arcOk) {
                    out.turretSweepClear = false;
                    continue;
                }
            }

            // Branch is both table-safe and obstacle-safe!
            if (!beamBlocked) {
                out.safeBranches.push_back(s);
            }

            double d = 0.0;
            for (int i = 0; i < 6; ++i) {
                double diff = wrapPi(s.q[size_t(i)] - seedRef.q[size_t(i)]);
                d += diff * diff;
            }
            if (d < bestSeedDist) {
                bestSeedDist = d;
                out.bestJoints = s;
                out.minTableClearanceM = minTable;
                out.minObstacleClearanceM = minObs;
                out.collisionFree = true;
            }
        }

        if (!out.collisionFree) {
            out.bestJoints = fallbackJoints;
            out.minTableClearanceM = bestFallbackTable;
            out.minObstacleClearanceM = (bestFallbackObs > -1e8) ? bestFallbackObs : 0.0;
            out.faultReason = !out.turretSweepClear
                ? "TURRET_90_SWEEP_COLLISION"
                : ((bestFallbackTable < 0.015) ? "TABLE_PLANE_COLLISION" : "OBSTACLE_CAPSULE_COLLISION");
            return out;
        }

        if (beamBlocked) {
            out.faultReason = "LASER_BEAM_OCCLUDED";
            return out;
        }
        out.beamLineOfSightClear = true;
        out.faultReason = "OK";
        return out;
    }
};

} // namespace bigboi
