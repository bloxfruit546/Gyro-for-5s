#pragma once

#include "LieSO3.hpp"
#include "LookaheadTrajectorySolver.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <cstdint>
#include <vector>

namespace hc {

static constexpr int kWarpRollingShutterSlices = 64;

enum class EdgeFillMode : int {
    StandardCrop = 0,
    TemporalFullFrame = 1,
    MirrorEdge = 2
};

struct HCWarpMatrixPacket {
    float m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    float zoomUsed = 1.0f;
};

struct HCWarpFrameLUT {
    float sliceH[kWarpRollingShutterSlices][9]{};
    float zoomUsed = 1.0f;
};

struct WarpComputationResult {
    std::vector<HCWarpMatrixPacket> packets;
    std::vector<HCWarpFrameLUT> frameLUTs;
    std::vector<double> sub1HzZoomCurve;
    std::vector<Quat> adjustedSmoothQuats;
    std::vector<double> appliedShiftX;
    std::vector<double> appliedShiftY;
    std::vector<double> appliedResRollRad;
    double minZoom = 1.0;
    double maxZoom = 1.0;
    double avgZoom = 1.0;
};

struct StillPhotoWarpResult {
    float sliceH[kWarpRollingShutterSlices][9]{};
    double zoomUsed = 1.0;
    double rollCorrectedDeg = 0.0;
    int targetOutputQuadrantDeg = 0;
    uint32_t targetOutWidth = 3264;
    uint32_t targetOutHeight = 2448;
    bool mirrorOutputHoriz = false;
};

class FrameWarpCalculator {
public:
    static void computeRotationMatrix3x3(const Quat& q, double outR[9]);

    /// Computes dst -> src inverse homography: H = T_shift * K_real * R(qCorr) * K_virt(zoom)^-1
    static void computeInverseHomography(
        const Quat& qCorr,
        double fx,
        double fy,
        double cx,
        double cy,
        double zoom,
        float outH[9],
        double shiftXBase = 0.0,
        double shiftYBase = 0.0,
        double outWidth = 0.0,
        double outHeight = 0.0
    );

    /// Checks all 20 perimeter points THROUGH full Brown-Conrady (k1, k2, p1, p2) distortion
    static double computeRequiredZoom(
        const Quat& qCorr,
        uint32_t inWidth,
        uint32_t inHeight,
        double fx,
        double fy,
        double cx,
        double cy,
        double k1 = 0.0,
        double k2 = 0.0,
        double p1 = 0.0,
        double p2 = 0.0,
        double borderMarginPx = 4.0,
        double shiftXBase = 0.0,
        double shiftYBase = 0.0,
        uint32_t outWidth = 0,
        uint32_t outHeight = 0
    );

    static WarpComputationResult computeAllFramesWithRollingShutter(
        const std::vector<VQFImuState>& imuStates,
        const FullClipTrajectoryResult& traj,
        const SensorFormatProfile& profile,
        double nominalFps,
        double maxZoomLimit,
        bool rollingShutterCorrection,
        bool dynamicZoomEnabled,
        const std::vector<double>* residualShiftX = nullptr,
        const std::vector<double>* residualShiftY = nullptr,
        EdgeFillMode edgeFillMode = EdgeFillMode::TemporalFullFrame,
        double userBaseZoom = 1.0,
        HorizonMode horizonMode = HorizonMode::Lock360,
        const std::vector<double>* residualScaleMult = nullptr,
        const std::vector<double>* residualRollRad = nullptr
    );

    /// Computes exact 360-deg horizon-locked inverse homography for an 8MP / Square still photo
    static StillPhotoWarpResult computeStillPhotoWarp(
        const SensorFormatProfile& profile,
        const Quat& qWCAtExposure,
        const Vec3& worldGravityDown,
        int quadrantDeg,
        HorizonMode horizonMode,
        double horizonTiltOffsetDeg,
        double userZoomFactor = 1.0
    );

    static std::vector<double> lowPassFilterZoomSub1Hz(const std::vector<double>& zoomRaw, double fps);
};

} // namespace hc
