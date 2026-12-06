#pragma once

#include "LieSO3.hpp"
#include "LookaheadTrajectorySolver.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace hc {

struct QualityReport {
    double highFreqOmegaEnergyAbove2Hz = 0.0;
    double highFreqOmegaRmsAbove2Hz = 0.0;
    double jerkRms = 0.0;
    double liuStabilityScore = 1.0;
    double liuStabilityScoreMean = 1.0;
    double meanCroppingRatio = 1.0;
    double minCroppingRatio = 1.0;
    double avgZoom = 1.0;
    double maxZoom = 1.0;
    int accelDiscontinuityCount = 0;
    double maxAccelJumpRadPerSec2 = 0.0;
    double maxHorizonErrorDeg = 0.0;
    double meshMaxGeometricErrorPx = 0.0;
    size_t frameCount = 0;
    double nominalFps = 30.0;
};

class BenchmarkMetrics {
public:
    static QualityReport evaluateTrajectory(
        const std::vector<SolvedFramePose>& poses,
        double nominalFps,
        double accelJumpThresholdRadPerSec2 = 3.0
    );

    static std::string toJson(const QualityReport& report, const std::string& clipName);
};

} // namespace hc
