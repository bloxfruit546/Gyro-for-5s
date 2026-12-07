#pragma once

#include "LieSO3.hpp"
#include "LookaheadTrajectorySolver.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <cstdint>
#include <vector>

namespace hc {

struct ConstrainedPathInput {
    const std::vector<VQFImuState>* imuStates = nullptr;
    const std::vector<Quat>* rawFrameQuats = nullptr;
    const std::vector<double>* frameTimestampsSec = nullptr;
    SensorFormatProfile profile = SensorFormatProfile::iPhone5s1080p30();
    double nominalFps = 30.0;
    int detectedQuadrantDeg = 0;
};

struct ConstrainedPathResult {
    std::vector<Quat> smoothFrameQuats;
    int detectedGravityQuadrantDeg = 0;
    double avgPanRatio = 0.0;
    double maxSwingCapDeg = 24.45;
    int outerIterationsUsed = 0;
    bool valid = false;
};

/**
 * Offline L1 Optimal Camera Path Solver (Grundmann 2011 / Karpenko 2011 inspired).
 * Jointly minimizes Charbonnier-L1 velocity, acceleration, and jerk under roll-aware
 * anisotropic crop constraints via O(N) 7-diagonal Banded LDL^T IRLS + Over-Relaxed ADMM,
 * followed by a 3-pass RS-slice verification loop.
 */
class ConstrainedPathOptimizer {
public:
    static ConstrainedPathResult solve(
        const ConstrainedPathInput& input,
        const TrajectorySolveConfig& config
    );

    /// Solves SPD 7-diagonal (half-bandwidth 3) linear system H * x = rhs in O(N).
    static bool solveBandedLDLT(
        const std::vector<double>& diag0,
        const std::vector<double>& diag1,
        const std::vector<double>& diag2,
        const std::vector<double>& diag3,
        const std::vector<double>& rhs,
        std::vector<double>& outX
    );
};

} // namespace hc
