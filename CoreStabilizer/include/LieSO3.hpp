#pragma once

#include <cmath>
#include <cstdint>

namespace hc {

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }
    Vec3 operator*(double s) const { return Vec3(x * s, y * s, z * s); }

    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return Vec3(
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        );
    }

    double normSquared() const { return x * x + y * y + z * z; }
    double norm() const { return std::sqrt(normSquared()); }

    Vec3 normalized() const {
        const double n = norm();
        if (n < 1e-12) return Vec3(0.0, 0.0, 0.0);
        const double inv = 1.0 / n;
        return Vec3(x * inv, y * inv, z * inv);
    }
};

struct Mat3 {
    double m[9] = {1, 0, 0,  0, 1, 0,  0, 0, 1};

    static Mat3 identity() { return Mat3{}; }

    Vec3 multiply(const Vec3& v) const {
        return Vec3(
            m[0] * v.x + m[1] * v.y + m[2] * v.z,
            m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z
        );
    }
};

struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    static constexpr Quat identity() { return Quat(1.0, 0.0, 0.0, 0.0); }

    double normSquared() const { return w * w + x * x + y * y + z * z; }
    double norm() const { return std::sqrt(normSquared()); }

    Quat normalized() const {
        const double n = norm();
        if (n < 1e-12 || !std::isfinite(n)) return identity();
        const double inv = 1.0 / n;
        return Quat(w * inv, x * inv, y * inv, z * inv);
    }

    Quat conjugate() const { return Quat(w, -x, -y, -z); }

    Quat operator*(const Quat& q) const {
        return Quat(
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w
        );
    }

    Vec3 rotateVector(const Vec3& v) const {
        const double qx = x, qy = y, qz = z, qw = w;
        const double tx = 2.0 * (qy * v.z - qz * v.y);
        const double ty = 2.0 * (qz * v.x - qx * v.z);
        const double tz = 2.0 * (qx * v.y - qy * v.x);
        return Vec3(
            v.x + qw * tx + (qy * tz - qz * ty),
            v.y + qw * ty + (qz * tx - qx * tz),
            v.z + qw * tz + (qx * ty - qy * tx)
        );
    }

    static Quat fromAxisAngle(const Vec3& axis, double angleRad);
    static Quat fromTwoVectors(const Vec3& fromDir, const Vec3& toDir);
    static Quat fromBasis(const Vec3& right, const Vec3& down, const Vec3& forward);
    static Quat slerp(const Quat& a, const Quat& b, double t);
    void toRotationMatrix(double outR[9]) const;
};

namespace lie {

Quat expSO3(const Vec3& omegaDt);
Vec3 logSO3(const Quat& qIn);
double geodesicAngle(const Quat& a, const Quat& b);

/// 4th-order Magnus / RK4 strapdown integration with coning compensation
Quat integrateMagnus4(const Quat& qPrev, const Vec3& w0, const Vec3& wMid, const Vec3& w1, double dt);

/// Simple exact SO(3) exponential step qPrev * exp(omega * dt)
Quat integrateStep(const Quat& qPrev, const Vec3& omega, double dt);

/// C1 Cubic Hermite spline in so(3) tangent space using exact angular velocity tangents
Quat hermiteInterpolateSO3(const Quat& q0, const Vec3& w0, const Quat& q1, const Vec3& w1, double spanSec, double u);

/// Swing-Twist decomposition: q = qSwing * qTwist where qTwist rotates around twistAxis
void decomposeSwingTwist(const Quat& q, const Vec3& twistAxis, Quat& outSwing, Quat& outTwist);

/// Singularity-free horizon-locked orientation with zenith/nadir smooth guard
Quat computeHorizonLockedQuat(
    const Quat& qSmoothRef,
    const Vec3& worldGravityDown,
    int quadrantDeg,
    double tiltOffsetRad,
    double zenithGuardCos = 0.985
);

/// Compute signed roll error (degrees) of qWC relative to worldGravityDown
double computeRollErrorDeg(const Quat& qWC, const Vec3& worldGravityDown, int quadrantDeg);

/// Detect nearest 90-degree screen orientation quadrant from camera gravity vector
int detectGravityQuadrantDeg(const Vec3& gCam);

/// Apply full radial (k1, k2) + tangential (p1, p2) Brown-Conrady distortion
void applyBrownConrady(
    double xn,
    double yn,
    double k1,
    double k2,
    double p1,
    double p2,
    double& outXd,
    double& outYd
);

/// Viewfinder-safe roll error (deg) accounting for mirrored front camera preview
double computeViewfinderRollDeg(const Quat& qWC, const Vec3& worldGravityDown, int quadrantDeg, bool isFrontCamera);

/// UI icon rotation (radians) for a given quadrantDeg & camera facing
double uiIconRotationRadForQuadrant(int quadrantDeg, bool isFrontCamera);

/// Smooth C1 Level45 horizon constraint with continuous release past +-90..180 deg (zero +-180 wrap jump)
Quat computeLevel45Quat(const Quat& qRef, const Quat& qHorFull, double horizonAmount);

} // namespace lie

} // namespace hc
