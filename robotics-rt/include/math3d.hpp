#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <array>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <algorithm>

namespace bigboi {

constexpr double kPi = 3.14159265358979323846;

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    double norm() const { return std::sqrt(x * x + y * y + z * z); }
    Vec3 normalized() const {
        double n = norm();
        return (n > 1e-12) ? (*this / n) : Vec3{0.0, 0.0, 1.0};
    }
};

struct Mat4 {
    // Row-major 4x4 homogeneous transform
    std::array<double, 16> m{
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    };

    static Mat4 identity() { return Mat4{}; }

    double& operator()(int r, int c) { return m[size_t(r * 4 + c)]; }
    double operator()(int r, int c) const { return m[size_t(r * 4 + c)]; }

    Mat4 operator*(const Mat4& B) const {
        Mat4 C{};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k) s += (*this)(r, k) * B(k, c);
                C(r, c) = s;
            }
        }
        return C;
    }

    Vec3 transformPoint(const Vec3& p) const {
        return {
            m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3],
            m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7],
            m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11]
        };
    }

    Vec3 transformVector(const Vec3& v) const {
        return {
            m[0] * v.x + m[1] * v.y + m[2] * v.z,
            m[4] * v.x + m[5] * v.y + m[6] * v.z,
            m[8] * v.x + m[9] * v.y + m[10] * v.z
        };
    }

    Vec3 translation() const { return {m[3], m[7], m[11]}; }

    // Rigid SE(3) inverse: [R^T, -R^T * t]
    Mat4 rigidInverse() const {
        Mat4 inv = Mat4::identity();
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                inv(r, c) = (*this)(c, r);
        Vec3 t = translation();
        Vec3 it = inv.transformVector(t * -1.0);
        inv(0, 3) = it.x;
        inv(1, 3) = it.y;
        inv(2, 3) = it.z;
        return inv;
    }

    // Universal Robots [x, y, z, rx, ry, rz] axis-angle pose -> Mat4
    static Mat4 fromUrPose(double x, double y, double z, double rx, double ry, double rz) {
        Mat4 T = Mat4::identity();
        double theta = std::sqrt(rx * rx + ry * ry + rz * rz);
        if (theta > 1e-12) {
            double kx = rx / theta, ky = ry / theta, kz = rz / theta;
            double ct = std::cos(theta), st = std::sin(theta), vt = 1.0 - ct;
            T(0, 0) = kx * kx * vt + ct;      T(0, 1) = kx * ky * vt - kz * st; T(0, 2) = kx * kz * vt + ky * st;
            T(1, 0) = ky * kx * vt + kz * st; T(1, 1) = ky * ky * vt + ct;      T(1, 2) = ky * kz * vt - kx * st;
            T(2, 0) = kz * kx * vt - ky * st; T(2, 1) = kz * ky * vt + kx * st; T(2, 2) = kz * kz * vt + ct;
        }
        T(0, 3) = x; T(1, 3) = y; T(2, 3) = z;
        return T;
    }

    // Mat4 -> Universal Robots [x, y, z, rx, ry, rz]
    std::array<double, 6> toUrPose() const {
        double trace = (*this)(0, 0) + (*this)(1, 1) + (*this)(2, 2);
        double cosTheta = std::clamp((trace - 1.0) * 0.5, -1.0, 1.0);
        double theta = std::acos(cosTheta);
        double rx = 0.0, ry = 0.0, rz = 0.0;
        if (theta > 1e-8) {
            double s = theta / (2.0 * std::sin(theta));
            rx = ((*this)(2, 1) - (*this)(1, 2)) * s;
            ry = ((*this)(0, 2) - (*this)(2, 0)) * s;
            rz = ((*this)(1, 0) - (*this)(0, 1)) * s;
        }
        return {m[3], m[7], m[11], rx, ry, rz};
    }

    // Construct camera/tool frame at origin `pos` looking at `target` (+Z = normalize(target - pos))
    static Mat4 lookAtOpticalZ(const Vec3& pos, const Vec3& target, const Vec3& worldUp = {0, 0, 1}) {
        Vec3 zAxis = (target - pos).normalized();
        Vec3 xAxis = zAxis.cross(worldUp);
        if (xAxis.norm() < 1e-6) xAxis = zAxis.cross(Vec3{0, 1, 0});
        xAxis = xAxis.normalized();
        // OpenCV optical frame: +X right, +Y down (z cross x), +Z forward
        Vec3 yAxis = zAxis.cross(xAxis).normalized();
        Mat4 T = Mat4::identity();
        T(0, 0) = xAxis.x; T(0, 1) = yAxis.x; T(0, 2) = zAxis.x; T(0, 3) = pos.x;
        T(1, 0) = xAxis.y; T(1, 1) = yAxis.y; T(1, 2) = zAxis.y; T(1, 3) = pos.y;
        T(2, 0) = xAxis.z; T(2, 1) = yAxis.z; T(2, 2) = zAxis.z; T(2, 3) = pos.z;
        return T;
    }

    static double rotationErrorDeg(const Mat4& A, const Mat4& B) {
        // tr(R_A^T * R_B)
        double tr = 0.0;
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r)
                tr += A(r, c) * B(r, c);
        double cosAng = std::clamp((tr - 1.0) * 0.5, -1.0, 1.0);
        return std::acos(cosAng) * (180.0 / kPi);
    }
};

#pragma pack(push, 1)
struct PlyVertexRGBA {
    float x, y, z;
    float nx, ny, nz;
    uint8_t r, g, b, a;
};
#pragma pack(pop)

static_assert(sizeof(PlyVertexRGBA) == 28, "PlyVertexRGBA must match MIRACO 28-byte RGBA stride");

inline bool saveBinaryPly(const std::string& path, const std::vector<PlyVertexRGBA>& verts) {
    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    out << "ply\n"
        << "format binary_little_endian 1.0\n"
        << "comment big-boi-laser standardized 28-byte RGBA meters PLY\n"
        << "element vertex " << verts.size() << "\n"
        << "property float x\n"
        << "property float y\n"
        << "property float z\n"
        << "property float nx\n"
        << "property float ny\n"
        << "property float nz\n"
        << "property uchar red\n"
        << "property uchar green\n"
        << "property uchar blue\n"
        << "property uchar alpha\n"
        << "end_header\n";
    if (!verts.empty()) {
        out.write(reinterpret_cast<const char*>(verts.data()), verts.size() * sizeof(PlyVertexRGBA));
    }
    return out.good();
}

inline bool loadBinaryPly(const std::string& path, std::vector<PlyVertexRGBA>& outVerts, bool scaleMmToMeters = false) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    std::string line;
    size_t vertexCount = 0;
    bool hasAlpha = false;
    bool inVertexElem = false;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line == "end_header") break;
        std::istringstream iss(line);
        std::string tok;
        iss >> tok;
        if (tok == "element") {
            std::string etype;
            iss >> etype;
            inVertexElem = (etype == "vertex");
            if (inVertexElem) iss >> vertexCount;
        } else if (tok == "property" && inVertexElem) {
            std::string ptype, pname;
            iss >> ptype >> pname;
            if (pname == "alpha") hasAlpha = true;
        }
    }
    outVerts.resize(vertexCount);
    if (hasAlpha) {
        in.read(reinterpret_cast<char*>(outVerts.data()), vertexCount * sizeof(PlyVertexRGBA));
    } else {
        // 27-byte RGB fallback
        for (size_t i = 0; i < vertexCount; ++i) {
            in.read(reinterpret_cast<char*>(&outVerts[i]), 27);
            outVerts[i].a = 255;
        }
    }
    if (scaleMmToMeters) {
        for (auto& v : outVerts) {
            v.x *= 0.001f; v.y *= 0.001f; v.z *= 0.001f;
        }
    }
    return in.good() || in.eof();
}

} // namespace bigboi
