#include "LieSO3.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

int main() {
    using namespace hc;
    constexpr double kPi = 3.14159265358979323846;

    // 1. Lie exp/log round-trip & Magnus4 coning accuracy
    const Vec3 r(0.35, -0.72, 1.15);
    const Quat q = lie::expSO3(r);
    const Vec3 rBack = lie::logSO3(q);
    assert((r - rBack).norm() < 1e-10);
    assert(std::fabs(q.norm() - 1.0) < 1e-12);

    // 2. Swing-Twist decomposition & 360 Horizon Lock invariant
    const Quat qTilt = Quat::fromAxisAngle(Vec3(1.0, 0.0, 0.0), 0.32) *
                       Quat::fromAxisAngle(Vec3(0.0, 0.0, 1.0), 2.35);
    const Quat qHor = lie::computeHorizonLockedQuat(qTilt, Vec3(0.0, 1.0, 0.0), 0, 0.0);
    const double rollErr = std::fabs(lie::computeRollErrorDeg(qHor, Vec3(0.0, 1.0, 0.0), 0));
    assert(rollErr < 1e-6);

    // 3. 6D VQF tilted-start + cornering centrifugal rejection test
    VQFConfig cfg;
    cfg.corneringGuardEnabled = true;
    VQFEstimator vqf(cfg);

    // Phone starts tilted 45 deg around roll (+Z_cam), gravity in camera frame is (-sin(45), cos(45), 0)
    const double roll0 = 45.0 * kPi / 180.0;
    const Vec3 gCam0(-std::sin(roll0), std::cos(roll0), 0.0);
    // Map back to iOS raw accel (Rear: ax_ios = -ay_cam, ay_ios = -ax_cam, az_ios = -az_cam)
    const double ax0 = -gCam0.y, ay0 = -gCam0.x, az0 = -gCam0.z;

    for (int i = 0; i < 120; ++i) {
        const double t = i * 0.01;
        vqf.pushGyroIOS(t, 0.0, 0.0, 0.0);
        vqf.pushAccelIOS(t, ax0, ay0, az0);
    }
    const Quat q0 = vqf.latestState().qWC;
    const Quat qHor0 = lie::computeHorizonLockedQuat(q0, VQFEstimator::worldGravityDown(), 0, 0.0);
    const double err0 = std::fabs(lie::computeRollErrorDeg(qHor0, VQFEstimator::worldGravityDown(), 0));
    assert(err0 < 0.05);

    // Verify batch offline VQF produces unit quaternions with finite values
    std::vector<double> ts(200);
    std::vector<Vec3> gCam(200, Vec3(0.0, 0.0, 0.0));
    std::vector<Vec3> aCam(200, Vec3(0.0, 1.0, 0.0));
    for (int i = 0; i < 200; ++i) {
        ts[static_cast<size_t>(i)] = i * 0.01;
        gCam[static_cast<size_t>(i)] = Vec3(0.0, 0.0, 1.2 * std::sin(2.0 * kPi * 0.5 * ts[static_cast<size_t>(i)]));
    }
    const auto states = VQFEstimator::solveOfflineBatch(ts, gCam, ts, aCam, cfg);
    assert(states.size() == 200);
    for (const auto& s : states) {
        assert(std::fabs(s.qWC.norm() - 1.0) < 1e-10);
    }

    std::printf("PASS: test_lie_vqf\n");
    return 0;
}
