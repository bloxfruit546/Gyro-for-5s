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

    // 4. 12s Violent Shake + +-45 deg Large Roll Tilt + Uncalibrated Raw Bias + +-1.6g Accel (Zero Static Rest)
    {
        const double imuHz = 200.0;
        const double dtImu = 1.0 / imuHz;
        const int nSamples = 2400; // 12 seconds
        std::vector<double> vTs(static_cast<size_t>(nSamples));
        std::vector<Vec3> vGyro(static_cast<size_t>(nSamples));
        std::vector<Vec3> vAccel(static_cast<size_t>(nSamples));

        const Vec3 trueBias(0.032, -0.024, 0.038);
        Quat qTrue = Quat::fromAxisAngle(Vec3(0.0, 0.0, 1.0), 40.0 * kPi / 180.0);
        for (int i = 0; i < nSamples; ++i) {
            const double t = 100.0 + i * dtImu;
            vTs[static_cast<size_t>(i)] = t;
            const double tr = t - 100.0;
            const Vec3 wTrue(
                1.65 * std::cos(2.0 * kPi * 3.1 * tr) + 0.55 * std::sin(2.0 * kPi * 6.4 * tr),
                1.40 * std::sin(2.0 * kPi * 2.7 * tr) + 0.45 * std::cos(2.0 * kPi * 5.8 * tr),
                2.20 * std::cos(2.0 * kPi * 1.4 * tr) + 0.70 * std::sin(2.0 * kPi * 4.2 * tr)
            );
            vGyro[static_cast<size_t>(i)] = wTrue + trueBias;
            if (i > 0) {
                qTrue = lie::integrateStep(qTrue, wTrue, dtImu);
            }
            const Vec3 linAccW(
                1.10 * std::sin(2.0 * kPi * 3.1 * tr),
                0.75 * std::cos(2.0 * kPi * 2.9 * tr),
                0.95 * std::sin(2.0 * kPi * 2.7 * tr)
            );
            const Vec3 gravW(0.0, 1.0, 0.0);
            vAccel[static_cast<size_t>(i)] = qTrue.conjugate().rotateVector(gravW + linAccW);
        }

        VQFConfig shakeCfg;
        shakeCfg.corneringGuardEnabled = false;
        shakeCfg.tauAccSec = 3.0;
        const auto resShake = VQFEstimator::solveOfflineBatch(vTs, vGyro, vTs, vAccel, shakeCfg);
        assert(resShake.size() == static_cast<size_t>(nSamples));

        // Reconstruct true world gravity vector via qWC * qTrue^T -> should equal (0, 1, 0)
        // More directly: qTrue * gCamTrue == worldGravityDown, and qWC * gCamEst == worldGravityDown.
        // Compare roll/pitch error of gEstCam = qWC^T * (0,1,0) vs gTrueCam = qTrue^T * (0,1,0)
        Quat qTrueCheck = Quat::fromAxisAngle(Vec3(0.0, 0.0, 1.0), 40.0 * kPi / 180.0);
        double maxErrDeg = 0.0;
        double sumErrSq = 0.0;
        double startErrSum = 0.0;
        double endErrSum = 0.0;
        int startCnt = 0;
        int endCnt = 0;
        for (int i = 0; i < nSamples; ++i) {
            const double tr = i * dtImu;
            const Vec3 wTrue(
                1.65 * std::cos(2.0 * kPi * 3.1 * tr) + 0.55 * std::sin(2.0 * kPi * 6.4 * tr),
                1.40 * std::sin(2.0 * kPi * 2.7 * tr) + 0.45 * std::cos(2.0 * kPi * 5.8 * tr),
                2.20 * std::cos(2.0 * kPi * 1.4 * tr) + 0.70 * std::sin(2.0 * kPi * 4.2 * tr)
            );
            if (i > 0) qTrueCheck = lie::integrateStep(qTrueCheck, wTrue, dtImu);
            const Vec3 gTrueCam = qTrueCheck.conjugate().rotateVector(Vec3(0.0, 1.0, 0.0)).normalized();
            const Vec3 gEstCam = resShake[static_cast<size_t>(i)].qWC.conjugate().rotateVector(Vec3(0.0, 1.0, 0.0)).normalized();
            const double dotG = std::min(1.0, std::max(-1.0, gTrueCam.dot(gEstCam)));
            const double errDeg = std::acos(dotG) * (180.0 / kPi);
            maxErrDeg = std::max(maxErrDeg, errDeg);
            sumErrSq += errDeg * errDeg;
            if (i >= 100 && i < 300) {
                startErrSum += errDeg;
                ++startCnt;
            }
            if (i >= nSamples - 300 && i < nSamples - 100) {
                endErrSum += errDeg;
                ++endCnt;
            }
        }
        const double rmsErrDeg = std::sqrt(sumErrSq / static_cast<double>(nSamples));
        const double driftDeg = std::fabs((endErrSum / endCnt) - (startErrSum / startCnt));
        assert(maxErrDeg < 2.0);
        assert(rmsErrDeg < 0.9);
        assert(driftDeg < 0.6);
    }

    // 5. Moto cornering (corneringGuardEnabled = true, tauAccSec = 8.0) with 4s sustained 0.4g turn
    {
        const double dtImu = 1.0 / 200.0;
        const int nSamples = 1200; // 6 seconds
        std::vector<double> mTs(static_cast<size_t>(nSamples));
        std::vector<Vec3> mGyro(static_cast<size_t>(nSamples));
        std::vector<Vec3> mAccel(static_cast<size_t>(nSamples));

        Quat qTrue = Quat::identity();
        for (int i = 0; i < nSamples; ++i) {
            const double t = i * dtImu;
            mTs[static_cast<size_t>(i)] = t;
            const bool inTurn = (t >= 1.0 && t <= 5.0);
            const Vec3 wTrue(0.0, inTurn ? 0.35 : 0.0, 0.0);
            mGyro[static_cast<size_t>(i)] = wTrue;
            if (i > 0) qTrue = lie::integrateStep(qTrue, wTrue, dtImu);
            const Vec3 centripetalW = inTurn ? Vec3(0.40, 0.0, 0.0) : Vec3(0.0, 0.0, 0.0);
            mAccel[static_cast<size_t>(i)] = qTrue.conjugate().rotateVector(Vec3(0.0, 1.0, 0.0) + centripetalW);
        }

        VQFConfig motoCfg;
        motoCfg.corneringGuardEnabled = true;
        motoCfg.tauAccSec = 8.0;
        const auto resMoto = VQFEstimator::solveOfflineBatch(mTs, mGyro, mTs, mAccel, motoCfg);
        assert(resMoto.size() == static_cast<size_t>(nSamples));

        Quat qTrueCheck = Quat::identity();
        double maxMotoErrDeg = 0.0;
        for (int i = 0; i < nSamples; ++i) {
            const double t = i * dtImu;
            const bool inTurn = (t >= 1.0 && t <= 5.0);
            const Vec3 wTrue(0.0, inTurn ? 0.35 : 0.0, 0.0);
            if (i > 0) qTrueCheck = lie::integrateStep(qTrueCheck, wTrue, dtImu);
            const Vec3 gTrueCam = qTrueCheck.conjugate().rotateVector(Vec3(0.0, 1.0, 0.0)).normalized();
            const Vec3 gEstCam = resMoto[static_cast<size_t>(i)].qWC.conjugate().rotateVector(Vec3(0.0, 1.0, 0.0)).normalized();
            const double dotG = std::min(1.0, std::max(-1.0, gTrueCam.dot(gEstCam)));
            maxMotoErrDeg = std::max(maxMotoErrDeg, std::acos(dotG) * (180.0 / kPi));
        }
        assert(maxMotoErrDeg < 1.5);
    }

    std::printf("PASS: test_lie_vqf\n");
    return 0;
}
