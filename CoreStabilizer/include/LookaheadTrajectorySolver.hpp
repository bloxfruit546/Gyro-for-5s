#pragma once

#include "LieSO3.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <vector>

namespace hc {

enum class HorizonMode : int {
    Off = 0,
    Level45 = 1,
    Lock360 = 2
};

struct TrajectorySolveConfig {
    double smoothness = 0.80;         // [0, 1] master smoothing strength
    double velocityDamping = 1.0;     // Pan tracking responsiveness
    double timeOffsetMs = 0.0;        // Fine IMU-to-video sync offset
    double maxZoomCap = 1.45;         // <= 1.0 disables cap
    bool autoBoostZoom = true;        // Predictive smooth dynamic zoom
    bool rollingShutterCorrection = true;
    HorizonMode horizonMode = HorizonMode::Lock360;
    double horizonAmount = 1.0;       // [0, 1]
    double horizonTiltOffsetDeg = 0.0;
    bool motoMode = false;
    int screenQuadrantDeg = 0;        // 0, 90, 180, 270
    double pitchSmoothness = -1.0;    // < 0 uses master `smoothness`
    double yawSmoothness = -1.0;      // < 0 uses master `smoothness`
    double rollSmoothness = -1.0;     // < 0 uses master `smoothness`
    bool useL1OptimalPath = true;     // true = ConstrainedPathOptimizer (L1 Banded LDLT + ADMM)
    bool fixedCropZoom = false;       // true = 0% breathing constant zoom across clip
    double userBaseZoom = 1.0;        // 1.0x, 1.5x, 2.0x user framing zoom
};

struct SolvedFramePose {
    double timestampMidSec = 0.0;
    Quat qRawMid = Quat::identity();
    Quat qSmooth = Quat::identity();
    double zoomUsed = 1.0;
    double horizonRollErrorDeg = 0.0;
};

struct FullClipTrajectoryResult {
    std::vector<SolvedFramePose> poses;
    double maxHorizonErrorDeg = 0.0;
    double avgZoom = 1.0;
    double maxZoom = 1.0;
    bool valid = false;
};

/**
 * SOTA SO(3) Velocity-Damped Trajectory Solver with:
 *   1. Intentional-Pan vs Shake Separation
 *   2. Zero-Phase SO(3) Geodesic Filtering + Lie-Algebra Gaussian Polish
 *   3. Singularity-Free 360 Horizon Lock / ±45° Leveling
 *   4. Predictive AutoBoost Zoom + C-infinity Smooth Boundary Pullback (0 accel discontinuities)
 */
class LookaheadTrajectorySolver {
public:
    /// Compute required zoom for a correction quaternion so all boundary points stay inside sensor
    static double computeRequiredZoom(
        const Quat& qCorr,
        const SensorFormatProfile& profile,
        double borderMarginPx = 4.0
    );

    /// Compute max required zoom across top/mid/bottom rolling shutter scanlines
    static double computeRequiredZoomWithRS(
        const Quat& qRawTop,
        const Quat& qRawMid,
        const Quat& qRawBot,
        const Quat& qSmooth,
        const SensorFormatProfile& profile,
        bool rollingShutterCorrection
    );

    /// Zero-lag causal preview orientation for the live 30/60fps MTKView viewfinder
    static Quat solveLivePreviewPose(
        const VQFEstimator& vqf,
        double frameMidSec,
        const TrajectorySolveConfig& config,
        Quat& ioPrevPreviewQuat,
        bool& ioHasPrev
    );

    /// Real-time 400ms Lookahead window solver for a delayed recording frame at `targetIdx`
    static SolvedFramePose solveLookaheadWindowFrame(
        const VQFEstimator& vqf,
        const std::vector<double>& windowFrameMidTs,
        size_t targetIdx,
        const SensorFormatProfile& profile,
        const TrajectorySolveConfig& config,
        double prevZoomUsed
    );

    /// Full-clip bidirectional zero-phase solver for Ultra Re-Stabilize & offline benchmarks
    static FullClipTrajectoryResult solveFullClip(
        const std::vector<VQFImuState>& imuStates,
        const std::vector<double>& frameMidTimestampsSec,
        const SensorFormatProfile& profile,
        const TrajectorySolveConfig& config
    );
};

} // namespace hc
