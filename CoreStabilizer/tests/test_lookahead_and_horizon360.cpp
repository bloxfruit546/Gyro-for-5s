#include "BenchmarkMetrics.hpp"
#include "LookaheadTrajectorySolver.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

int main() {
    using namespace hc;
    constexpr double kPi = 3.14159265358979323846;

    // Synthesize 4 seconds of 360-deg barrel roll + high-frequency hand shake
    const double fps = 30.0;
    const int nImu = 480;
    std::vector<double> imuTs(static_cast<size_t>(nImu));
    std::vector<Vec3> gyroCam(static_cast<size_t>(nImu));
    std::vector<Vec3> accelCam(static_cast<size_t>(nImu));

    Quat qTrue = Quat::identity();
    for (int i = 0; i < nImu; ++i) {
        const double t = i / 120.0;
        imuTs[static_cast<size_t>(i)] = t;
        const Vec3 w(
            0.35 * std::cos(2.0 * kPi * 2.5 * t),
            0.25 * std::sin(2.0 * kPi * 1.8 * t),
            1.60 + 0.30 * std::sin(2.0 * kPi * 3.1 * t)
        );
        gyroCam[static_cast<size_t>(i)] = w;
        if (i > 0) {
            qTrue = lie::integrateStep(qTrue, w, 1.0 / 120.0);
        }
        accelCam[static_cast<size_t>(i)] = qTrue.conjugate().rotateVector(Vec3(0.0, 1.0, 0.0));
    }

    VQFConfig vcfg;
    const auto states = VQFEstimator::solveOfflineBatch(imuTs, gyroCam, imuTs, accelCam, vcfg);
    std::vector<double> frameTs(120);
    for (int f = 0; f < 120; ++f) {
        frameTs[static_cast<size_t>(f)] = f / fps;
    }

    TrajectorySolveConfig tcfg;
    tcfg.smoothness = 0.85;
    tcfg.horizonMode = HorizonMode::Lock360;
    tcfg.maxZoomCap = 1.65;
    tcfg.autoBoostZoom = true;

    const auto prof = SensorFormatProfile::iPhone5sOpenGate4x3(1920, 1440);
    const auto res = LookaheadTrajectorySolver::solveFullClip(states, frameTs, prof, tcfg);
    assert(res.valid);
    assert(res.poses.size() == 120);
    assert(res.maxHorizonErrorDeg < 0.05);

    const auto report = BenchmarkMetrics::evaluateTrajectory(res.poses, fps);
    assert(report.accelDiscontinuityCount == 0);
    assert(report.liuStabilityScore > 0.90);

    std::printf("PASS: test_lookahead_and_horizon360 (horErr=%.4f deg, liu=%.4f, jumps=%d)\n",
                res.maxHorizonErrorDeg, report.liuStabilityScore, report.accelDiscontinuityCount);
    return 0;
}
