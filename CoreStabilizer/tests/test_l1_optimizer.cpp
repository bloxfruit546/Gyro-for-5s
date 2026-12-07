#include "BenchmarkMetrics.hpp"
#include "ConstrainedPathOptimizer.hpp"
#include "FrameWarpCalculator.hpp"
#include "LieSO3.hpp"
#include "LookaheadTrajectorySolver.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

int main() {
    // 1. 7-diagonal Banded LDL^T exactness check on SPD system
    {
        const int n = 40;
        std::vector<double> d0(n, 10.0), d1(n, -2.5), d2(n, 0.7), d3(n, -0.15), rhs(n, 0.0), x;
        std::vector<double> xTrue(n, 0.0);
        for (int i = 0; i < n; ++i) {
            xTrue[i] = std::sin(0.25 * i) + 0.3 * std::cos(0.11 * i);
        }
        for (int i = 0; i < n; ++i) {
            double s = d0[i] * xTrue[i];
            if (i - 1 >= 0) s += d1[i - 1] * xTrue[i - 1];
            if (i + 1 < n)  s += d1[i] * xTrue[i + 1];
            if (i - 2 >= 0) s += d2[i - 2] * xTrue[i - 2];
            if (i + 2 < n)  s += d2[i] * xTrue[i + 2];
            if (i - 3 >= 0) s += d3[i - 3] * xTrue[i - 3];
            if (i + 3 < n)  s += d3[i] * xTrue[i + 3];
            rhs[i] = s;
        }
        assert(hc::ConstrainedPathOptimizer::solveBandedLDLT(d0, d1, d2, d3, rhs, x));
        assert(static_cast<int>(x.size()) == n);
        double maxErr = 0.0;
        for (int i = 0; i < n; ++i) {
            maxErr = std::max(maxErr, std::fabs(x[i] - xTrue[i]));
        }
        assert(maxErr < 1e-10);
    }

    // 2. 240-frame L1 Cinema ADMM optimization + 360 Horizon Lock + maxZoomCap check
    {
        const double fps = 30.0;
        const double imuHz = 120.0;
        const int nImu = 1000;
        const double dtImu = 1.0 / imuHz;
        const double t0 = 5.0;

        std::vector<double> imuTs(nImu);
        std::vector<hc::Vec3> gyroCam(nImu), accelCam(nImu);
        hc::Quat qTrue = hc::Quat::identity();

        for (int i = 0; i < nImu; ++i) {
            const double t = t0 - 0.15 + i * dtImu;
            imuTs[i] = t;
            const double dtRel = t - t0;
            const hc::Vec3 w(
                0.42 * std::cos(2.0 * kPi * 2.2 * dtRel) + 0.18 * std::sin(2.0 * kPi * 5.1 * dtRel),
                0.28 * std::sin(2.0 * kPi * 0.30 * dtRel) + 0.30 * std::sin(2.0 * kPi * 2.2 * dtRel + 0.8),
                0.24 * std::sin(2.0 * kPi * 2.6 * dtRel)
            );
            gyroCam[i] = w;
            if (i > 0) qTrue = hc::lie::integrateStep(qTrue, w, dtImu);
            accelCam[i] = qTrue.conjugate().rotateVector(hc::Vec3(0.0, 1.0, 0.0));
        }

        hc::VQFConfig vcfg;
        vcfg.corneringGuardEnabled = true;
        vcfg.tauAccSec = 3.0;
        const auto imuStates = hc::VQFEstimator::solveOfflineBatch(imuTs, gyroCam, imuTs, accelCam, vcfg);
        assert(!imuStates.empty());

        const int nFrames = 240;
        std::vector<double> frameTs(nFrames);
        for (int f = 0; f < nFrames; ++f) {
            frameTs[f] = t0 + f / fps;
        }

        const auto prof = hc::SensorFormatProfile::iPhone5s1080p30();
        hc::TrajectorySolveConfig tcfg;
        tcfg.smoothness = 0.85;
        tcfg.maxZoomCap = 1.35;
        tcfg.autoBoostZoom = true;
        tcfg.horizonMode = hc::HorizonMode::Lock360;
        tcfg.useL1OptimalPath = true;

        const auto traj = hc::LookaheadTrajectorySolver::solveFullClip(imuStates, frameTs, prof, tcfg);
        assert(traj.valid);
        assert(traj.poses.size() == static_cast<size_t>(nFrames));
        assert(traj.maxHorizonErrorDeg < 0.01);

        const auto warps = hc::FrameWarpCalculator::computeAllFramesWithRollingShutter(
            imuStates, traj, prof, fps, tcfg.maxZoomCap, true, true, nullptr, nullptr,
            hc::EdgeFillMode::StandardCrop, 1.0
        );
        assert(warps.frameLUTs.size() == static_cast<size_t>(nFrames));
        assert(warps.maxZoom <= tcfg.maxZoomCap + 0.03);

        // Compute raw jerk vs stabilized jerk
        double rawJerkSq = 0.0;
        for (int f = 3; f < nFrames; ++f) {
            const hc::Vec3 w0 = hc::lie::logSO3(traj.poses[f - 3].qRawMid.conjugate() * traj.poses[f - 2].qRawMid) * fps;
            const hc::Vec3 w1 = hc::lie::logSO3(traj.poses[f - 2].qRawMid.conjugate() * traj.poses[f - 1].qRawMid) * fps;
            const hc::Vec3 w2 = hc::lie::logSO3(traj.poses[f - 1].qRawMid.conjugate() * traj.poses[f].qRawMid) * fps;
            const hc::Vec3 j = (w2 - w1 * 2.0 + w0) * (fps * fps);
            rawJerkSq += j.normSquared();
        }
        const double rawJerkRms = std::sqrt(rawJerkSq / std::max(1, nFrames - 3));
        const auto rep = hc::BenchmarkMetrics::evaluateTrajectory(traj.poses, fps, 3.0);
        assert(rep.jerkRms < rawJerkRms * 0.20);
        assert(rep.liuStabilityScore > 0.90);
    }

    // 3. Level45 C^1 continuity across +-180 deg wrap (zero sign flip / discontinuity)
    {
        const hc::Vec3 gWorld(0.0, 1.0, 0.0);
        double maxStepDeg = 0.0;
        hc::Quat prevQ = hc::Quat::identity();
        bool hasPrev = false;
        for (int deg2 = -360; deg2 <= 360; ++deg2) {
            const double rollRad = (deg2 * 0.5) * kPi / 180.0;
            const hc::Quat qRaw = hc::lie::expSO3(hc::Vec3(0.0, 0.0, rollRad));
            const hc::Quat qHorFull = hc::lie::computeHorizonLockedQuat(qRaw, gWorld, 0, 0.0);
            const hc::Quat qLvl = hc::lie::computeLevel45Quat(qRaw, qHorFull, 1.0);
            if (hasPrev) {
                const double stepDeg = hc::lie::logSO3(prevQ.conjugate() * qLvl).norm() * 180.0 / kPi;
                if (stepDeg > maxStepDeg) maxStepDeg = stepDeg;
            }
            prevQ = qLvl;
            hasPrev = true;
        }
        assert(maxStepDeg < 2.0);
        const hc::Quat qRawNeg180 = hc::lie::expSO3(hc::Vec3(0.0, 0.0, -kPi));
        const hc::Quat qRawPos1795 = hc::lie::expSO3(hc::Vec3(0.0, 0.0, 179.5 * kPi / 180.0));
        const hc::Quat qNeg180 = hc::lie::computeLevel45Quat(
            qRawNeg180, hc::lie::computeHorizonLockedQuat(qRawNeg180, gWorld, 0, 0.0), 1.0);
        const hc::Quat qPos1795 = hc::lie::computeLevel45Quat(
            qRawPos1795, hc::lie::computeHorizonLockedQuat(qRawPos1795, gWorld, 0, 0.0), 1.0);
        const double wrapStepDeg = hc::lie::logSO3(qNeg180.conjugate() * qPos1795).norm() * 180.0 / kPi;
        assert(wrapStepDeg < 0.6);
    }

    // 4. Real-Device Tilted (28 deg) + Shaky 60fps Regression at maxZoomCap = 1.36
    {
        const double fps = 60.0;
        const double imuHz = 200.0;
        const int nImu = 700;
        const double dtImu = 1.0 / imuHz;
        const double t0 = 14523.45; // Non-zero mach_absolute_time domain

        std::vector<double> imuTs(nImu);
        std::vector<hc::Vec3> gyroCam(nImu), accelCam(nImu);
        // Phone held at 28 deg roll tilt relative to World
        hc::Quat qTrue = hc::lie::expSO3(hc::Vec3(0.0, 0.0, 28.0 * kPi / 180.0));

        for (int i = 0; i < nImu; ++i) {
            const double t = t0 - 0.20 + i * dtImu;
            imuTs[i] = t;
            const double dtRel = t - t0;
            const hc::Vec3 w(
                0.28 * std::cos(2.0 * kPi * 2.2 * dtRel) + 0.14 * std::sin(2.0 * kPi * 5.1 * dtRel),
                0.24 * std::sin(2.0 * kPi * 2.4 * dtRel) + 0.12 * std::cos(2.0 * kPi * 4.8 * dtRel),
                0.15 * std::sin(2.0 * kPi * 1.9 * dtRel)
            );
            gyroCam[i] = w;
            if (i > 0) qTrue = hc::lie::integrateStep(qTrue, w, dtImu);
            accelCam[i] = qTrue.conjugate().rotateVector(hc::Vec3(0.0, 1.0, 0.0));
        }

        hc::VQFConfig vcfg;
        vcfg.corneringGuardEnabled = true;
        vcfg.tauAccSec = 3.0;
        const auto imuStates = hc::VQFEstimator::solveOfflineBatch(imuTs, gyroCam, imuTs, accelCam, vcfg);
        assert(!imuStates.empty());

        const int nFrames = 180;
        std::vector<double> frameTs(nFrames);
        for (int f = 0; f < nFrames; ++f) {
            frameTs[f] = t0 + f / fps;
        }

        const auto prof = hc::SensorFormatProfile::iPhone5s720p60();
        hc::TrajectorySolveConfig tcfg;
        tcfg.smoothness = 0.78;
        tcfg.maxZoomCap = 1.36;
        tcfg.autoBoostZoom = true;
        tcfg.horizonMode = hc::HorizonMode::Lock360;
        tcfg.useL1OptimalPath = true;
        tcfg.screenQuadrantDeg = 0;

        const auto traj = hc::LookaheadTrajectorySolver::solveFullClip(imuStates, frameTs, prof, tcfg);
        assert(traj.valid);

        const auto warps = hc::FrameWarpCalculator::computeAllFramesWithRollingShutter(
            imuStates, traj, prof, fps, tcfg.maxZoomCap, true, true, nullptr, nullptr,
            hc::EdgeFillMode::TemporalFullFrame, 1.0, hc::HorizonMode::Lock360
        );
        assert(warps.frameLUTs.size() == static_cast<size_t>(nFrames));
        assert(warps.adjustedSmoothQuats.size() == static_cast<size_t>(nFrames));

        // 1. Horizon roll error MUST remain < 0.05 deg (28 deg tilt NOT sacrificed to 1.36x zoom cap)
        double maxAdjHorErrDeg = 0.0;
        std::vector<hc::SolvedFramePose> adjPoses = traj.poses;
        for (int f = 0; f < nFrames; ++f) {
            adjPoses[f].qSmooth = warps.adjustedSmoothQuats[f];
            const double herr = std::fabs(hc::lie::computeRollErrorDeg(
                warps.adjustedSmoothQuats[f], hc::VQFEstimator::worldGravityDown(), 0
            ));
            if (herr > maxAdjHorErrDeg) maxAdjHorErrDeg = herr;
        }
        assert(maxAdjHorErrDeg < 0.05);

        // 2. Smoothness MUST NOT collapse at 60fps (> 85% jerk reduction)
        double rawJerkSq = 0.0;
        for (int f = 3; f < nFrames; ++f) {
            const hc::Vec3 w0 = hc::lie::logSO3(traj.poses[f - 3].qRawMid.conjugate() * traj.poses[f - 2].qRawMid) * fps;
            const hc::Vec3 w1 = hc::lie::logSO3(traj.poses[f - 2].qRawMid.conjugate() * traj.poses[f - 1].qRawMid) * fps;
            const hc::Vec3 w2 = hc::lie::logSO3(traj.poses[f - 1].qRawMid.conjugate() * traj.poses[f].qRawMid) * fps;
            const hc::Vec3 j = (w2 - w1 * 2.0 + w0) * (fps * fps);
            rawJerkSq += j.normSquared();
        }
        const double rawJerkRms = std::sqrt(rawJerkSq / std::max(1, nFrames - 3));
        const auto repAdj = hc::BenchmarkMetrics::evaluateTrajectory(adjPoses, fps, 3.0);
        assert(repAdj.jerkRms < rawJerkRms * 0.15);

        // 3. Per-frame homographies must evolve dynamically (not frozen at frame 0)
        double diffNorm = 0.0;
        for (int k = 0; k < 9; ++k) {
            const double d = static_cast<double>(warps.frameLUTs[0].sliceH[32][k]) -
                             static_cast<double>(warps.frameLUTs[25].sliceH[32][k]);
            diffNorm += d * d;
        }
        assert(std::sqrt(diffNorm) > 0.02);
    }

    std::printf("[PASS] test_l1_optimizer (Banded LDLT, L1 ADMM, Level45 +-180, 28deg-60fps Horizon Regression)\n");
    return 0;
}
