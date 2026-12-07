#include "LieSO3.hpp"

#include <algorithm>

namespace hc {

namespace {
constexpr double kPi = 3.14159265358979323846;
} // namespace

Quat Quat::fromAxisAngle(const Vec3& axis, double angleRad) {
    const Vec3 n = axis.normalized();
    if (n.normSquared() < 1e-12 || std::fabs(angleRad) < 1e-14) {
        return Quat::identity();
    }
    const double half = 0.5 * angleRad;
    const double s = std::sin(half);
    return Quat(std::cos(half), n.x * s, n.y * s, n.z * s).normalized();
}

Quat Quat::fromTwoVectors(const Vec3& fromDir, const Vec3& toDir) {
    const Vec3 u = fromDir.normalized();
    const Vec3 v = toDir.normalized();
    if (u.normSquared() < 1e-12 || v.normSquared() < 1e-12) {
        return Quat::identity();
    }
    const double d = std::min(1.0, std::max(-1.0, u.dot(v)));
    if (d > 0.9999999) {
        return Quat::identity();
    }
    if (d < -0.9999999) {
        Vec3 ortho = Vec3(1.0, 0.0, 0.0).cross(u);
        if (ortho.normSquared() < 1e-6) {
            ortho = Vec3(0.0, 1.0, 0.0).cross(u);
        }
        return fromAxisAngle(ortho.normalized(), kPi);
    }
    const Vec3 c = u.cross(v);
    return Quat(1.0 + d, c.x, c.y, c.z).normalized();
}

Quat Quat::fromBasis(const Vec3& right, const Vec3& down, const Vec3& forward) {
    const double m00 = right.x, m01 = down.x, m02 = forward.x;
    const double m10 = right.y, m11 = down.y, m12 = forward.y;
    const double m20 = right.z, m21 = down.z, m22 = forward.z;

    const double trace = m00 + m11 + m22;
    Quat q;
    if (trace > 0.0) {
        const double s = 2.0 * std::sqrt(trace + 1.0);
        q.w = 0.25 * s;
        q.x = (m21 - m12) / s;
        q.y = (m02 - m20) / s;
        q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        const double s = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
        q.w = (m21 - m12) / s;
        q.x = 0.25 * s;
        q.y = (m01 + m10) / s;
        q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        const double s = 2.0 * std::sqrt(1.0 + m11 - m00 - m22);
        q.w = (m02 - m20) / s;
        q.x = (m01 + m10) / s;
        q.y = 0.25 * s;
        q.z = (m12 + m21) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + m22 - m00 - m11);
        q.w = (m10 - m01) / s;
        q.x = (m02 + m20) / s;
        q.y = (m12 + m21) / s;
        q.z = 0.25 * s;
    }
    return q.normalized();
}

Quat Quat::slerp(const Quat& aIn, const Quat& bIn, double t) {
    const double tc = std::min(1.0, std::max(0.0, t));
    Quat a = aIn.normalized();
    Quat b = bIn.normalized();
    double dotVal = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (dotVal < 0.0) {
        b = Quat(-b.w, -b.x, -b.y, -b.z);
        dotVal = -dotVal;
    }
    if (dotVal > 0.99995) {
        return Quat(
            a.w + tc * (b.w - a.w),
            a.x + tc * (b.x - a.x),
            a.y + tc * (b.y - a.y),
            a.z + tc * (b.z - a.z)
        ).normalized();
    }
    const double theta0 = std::acos(std::min(1.0, std::max(-1.0, dotVal)));
    const double theta = theta0 * tc;
    const double sinTheta0 = std::sin(theta0);
    const double s0 = std::cos(theta) - dotVal * std::sin(theta) / sinTheta0;
    const double s1 = std::sin(theta) / sinTheta0;
    return Quat(
        s0 * a.w + s1 * b.w,
        s0 * a.x + s1 * b.x,
        s0 * a.y + s1 * b.y,
        s0 * a.z + s1 * b.z
    ).normalized();
}

void Quat::toRotationMatrix(double outR[9]) const {
    const Quat q = normalized();
    const double xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;

    outR[0] = 1.0 - 2.0 * (yy + zz);
    outR[1] = 2.0 * (xy - wz);
    outR[2] = 2.0 * (xz + wy);

    outR[3] = 2.0 * (xy + wz);
    outR[4] = 1.0 - 2.0 * (xx + zz);
    outR[5] = 2.0 * (yz - wx);

    outR[6] = 2.0 * (xz - wy);
    outR[7] = 2.0 * (yz + wx);
    outR[8] = 1.0 - 2.0 * (xx + yy);
}

namespace lie {

Quat expSO3(const Vec3& r) {
    const double theta = r.norm();
    if (theta < 1e-8) {
        const double t2 = theta * theta;
        const double halfScale = 0.5 - t2 / 48.0;
        return Quat(1.0 - t2 / 8.0, r.x * halfScale, r.y * halfScale, r.z * halfScale).normalized();
    }
    const double half = 0.5 * theta;
    const double s = std::sin(half) / theta;
    return Quat(std::cos(half), r.x * s, r.y * s, r.z * s).normalized();
}

Vec3 logSO3(const Quat& qIn) {
    Quat q = qIn.normalized();
    if (q.w < 0.0) {
        q = Quat(-q.w, -q.x, -q.y, -q.z);
    }
    const double vNorm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (vNorm < 1e-9) {
        return Vec3(2.0 * q.x, 2.0 * q.y, 2.0 * q.z);
    }
    const double theta = 2.0 * std::atan2(vNorm, q.w);
    const double scale = theta / vNorm;
    return Vec3(q.x * scale, q.y * scale, q.z * scale);
}

double geodesicAngle(const Quat& a, const Quat& b) {
    Quat dq = (a.conjugate() * b).normalized();
    if (dq.w < 0.0) {
        dq = Quat(-dq.w, -dq.x, -dq.y, -dq.z);
    }
    return 2.0 * std::acos(std::min(1.0, std::max(-1.0, dq.w)));
}

Quat integrateMagnus4(const Quat& qPrev, const Vec3& w0, const Vec3& wMid, const Vec3& w1, double dt) {
    if (std::fabs(dt) < 1e-12) {
        return qPrev.normalized();
    }
    // 4th-order Magnus expansion: Omega_1 = (dt/6)(w0 + 4*wMid + w1) + (dt^2/12)(w0 x w1)
    const Vec3 avgW = (w0 + wMid * 4.0 + w1) * (dt / 6.0);
    const Vec3 coning = w0.cross(w1) * ((dt * dt) / 12.0);
    return (qPrev * expSO3(avgW + coning)).normalized();
}

Quat integrateStep(const Quat& qPrev, const Vec3& omega, double dt) {
    return (qPrev * expSO3(omega * dt)).normalized();
}

Quat hermiteInterpolateSO3(const Quat& q0, const Vec3& w0, const Quat& q1, const Vec3& w1, double spanSec, double u) {
    const double uc = std::min(1.0, std::max(0.0, u));
    const Vec3 p1 = logSO3(q0.conjugate() * q1);
    const Vec3 m0 = w0 * spanSec;
    const Vec3 m1 = w1 * spanSec;
    const double u2 = uc * uc;
    const double u3 = u2 * uc;
    const double h10 = u3 - 2.0 * u2 + uc;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;
    const Vec3 rInterp = m0 * h10 + p1 * h01 + m1 * h11;
    return (q0 * expSO3(rInterp)).normalized();
}

void decomposeSwingTwist(const Quat& qIn, const Vec3& twistAxis, Quat& outSwing, Quat& outTwist) {
    const Quat q = qIn.normalized();
    const Vec3 a = twistAxis.normalized();
    const Vec3 r(q.x, q.y, q.z);
    const double proj = r.dot(a);
    const Vec3 p = a * proj;
    outTwist = Quat(q.w, p.x, p.y, p.z);
    if (outTwist.normSquared() < 1e-12) {
        outTwist = Quat::identity();
    } else {
        outTwist = outTwist.normalized();
    }
    outSwing = (q * outTwist.conjugate()).normalized();
}

Quat computeHorizonLockedQuat(
    const Quat& qSmoothRef,
    const Vec3& worldGravityDown,
    int quadrantDeg,
    double tiltOffsetRad,
    double zenithGuardCos
) {
    const Vec3 gW = worldGravityDown.normalized();
    if (gW.normSquared() < 1e-8) {
        return qSmoothRef;
    }

    const Vec3 zc = qSmoothRef.rotateVector(Vec3(0.0, 0.0, 1.0)).normalized();
    const double dotZ = zc.dot(gW);
    const double absDotZ = std::fabs(dotZ);

    // Project gravity onto plane perpendicular to optical axis zc
    Vec3 yc = gW - zc * dotZ;
    const double ycNormSq = yc.normSquared();
    if (ycNormSq < 1e-8) {
        return qSmoothRef;
    }
    yc = yc * (1.0 / std::sqrt(ycNormSq));
    const Vec3 xc = yc.cross(zc).normalized();

    const double alignRad = static_cast<double>(quadrantDeg) * (kPi / 180.0) + tiltOffsetRad;
    const Quat screenAlignQ = Quat::fromAxisAngle(Vec3(0.0, 0.0, 1.0), alignRad);
    const Quat qHor = (Quat::fromBasis(xc, yc, zc) * screenAlignQ).normalized();

    // Smooth zenith/nadir singularity guard: blend gracefully when looking >80 deg straight up/down
    if (absDotZ > zenithGuardCos) {
        const double t = std::min(1.0, std::max(0.0, (absDotZ - zenithGuardCos) / (1.0 - zenithGuardCos)));
        const double smoothT = t * t * (3.0 - 2.0 * t);
        return Quat::slerp(qHor, qSmoothRef, smoothT);
    }
    return qHor;
}

double computeRollErrorDeg(const Quat& qWC, const Vec3& worldGravityDown, int quadrantDeg) {
    const double rotRad = static_cast<double>(quadrantDeg) * (kPi / 180.0);
    const Quat rotQ = Quat::fromAxisAngle(Vec3(0.0, 0.0, 1.0), -rotRad);
    const Vec3 screenRightCam = rotQ.rotateVector(Vec3(1.0, 0.0, 0.0));
    const Vec3 screenDownCam = rotQ.rotateVector(Vec3(0.0, 1.0, 0.0));

    const Vec3 rightW = qWC.rotateVector(screenRightCam).normalized();
    const Vec3 downW = qWC.rotateVector(screenDownCam).normalized();
    const Vec3 forwardW = qWC.rotateVector(Vec3(0.0, 0.0, 1.0)).normalized();

    Vec3 gProj = worldGravityDown - forwardW * worldGravityDown.dot(forwardW);
    if (gProj.normSquared() < 1e-6) {
        return 0.0;
    }
    gProj = gProj.normalized();

    const double sinRoll = gProj.dot(rightW);
    const double cosRoll = gProj.dot(downW);
    return std::atan2(sinRoll, cosRoll) * (180.0 / kPi);
}

int detectGravityQuadrantDeg(const Vec3& gCam) {
    if (std::fabs(gCam.y) >= std::fabs(gCam.x)) {
        return (gCam.y >= 0.0) ? 0 : 180;
    }
    return (gCam.x >= 0.0) ? 90 : 270;
}

void applyBrownConrady(
    double xn,
    double yn,
    double k1,
    double k2,
    double p1,
    double p2,
    double& outXd,
    double& outYd
) {
    const double r2 = xn * xn + yn * yn;
    const double radial = 1.0 + k1 * r2 + k2 * r2 * r2;
    const double xy2 = 2.0 * xn * yn;
    outXd = xn * radial + p1 * xy2 + p2 * (r2 + 2.0 * xn * xn);
    outYd = yn * radial + p1 * (r2 + 2.0 * yn * yn) + p2 * xy2;
}

double computeViewfinderRollDeg(const Quat& qWC, const Vec3& worldGravityDown, int quadrantDeg, bool isFrontCamera) {
    const double rawRoll = computeRollErrorDeg(qWC, worldGravityDown, quadrantDeg);
    return isFrontCamera ? -rawRoll : rawRoll;
}

double uiIconRotationRadForQuadrant(int quadrantDeg, bool isFrontCamera) {
    const int norm = ((quadrantDeg % 360) + 360) % 360;
    if (isFrontCamera) {
        // Unmirrored front buffer has upright portrait at quadrant 270
        switch (norm) {
            case 270: return 0.0;
            case 90:  return kPi;
            case 0:   return -0.5 * kPi;
            default:  return 0.5 * kPi;
        }
    }
    switch (norm) {
        case 90:  return 0.0;
        case 270: return kPi;
        case 0:   return 0.5 * kPi;
        default:  return -0.5 * kPi;
    }
}

Quat computeLevel45Quat(const Quat& qRef, const Quat& qHorFull, double horizonAmount) {
    const double hAmount = std::min(1.0, std::max(0.0, horizonAmount));
    if (hAmount <= 1e-6) {
        return qRef;
    }
    Quat qDiff = qRef.conjugate() * qHorFull;
    if (qDiff.w < 0.0) {
        qDiff = Quat(-qDiff.w, -qDiff.x, -qDiff.y, -qDiff.z);
    }
    const double rawRoll = 2.0 * std::atan2(qDiff.z, qDiff.w);
    const double absRoll = std::fabs(rawRoll);
    const double sign = (rawRoll >= 0.0) ? 1.0 : -1.0;

    constexpr double kKneeRad = 35.0 * (kPi / 180.0);
    constexpr double kSpanRad = 10.0 * (kPi / 180.0);
    constexpr double kReleaseStartRad = 65.0 * (kPi / 180.0);
    constexpr double kReleaseEndRad = 115.0 * (kPi / 180.0);

    double corrRoll = rawRoll;
    if (absRoll > kKneeRad) {
        corrRoll = sign * (kKneeRad + kSpanRad * std::tanh((absRoll - kKneeRad) / kSpanRad));
    }
    // Smooth C1 release back to 0 past 65..115 deg so +-180 deg wrap has zero discontinuity
    if (absRoll > kReleaseStartRad) {
        const double t = std::min(1.0, std::max(0.0, (absRoll - kReleaseStartRad) / (kReleaseEndRad - kReleaseStartRad)));
        const double smoothRelease = 1.0 - (t * t * (3.0 - 2.0 * t));
        corrRoll *= smoothRelease;
    }
    return (qRef * Quat::fromAxisAngle(Vec3(0.0, 0.0, 1.0), corrRoll * hAmount)).normalized();
}

} // namespace lie

} // namespace hc
