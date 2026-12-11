#pragma once

#include "LookaheadTrajectorySolver.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <cstdint>
#include <vector>

namespace hc {

struct Translational2DResult {
    bool valid = false;
    std::vector<double> shiftXBase; // Full-res shift in Zoom=1.0 space (px)
    std::vector<double> shiftYBase; // Full-res shift in Zoom=1.0 space (px)
    std::vector<double> scaleMult;  // Axis 6 Z-surge counter-scale multiplier (1.0 = neutral)
    std::vector<double> resRollRad; // Axis 3 high-pass visual micro-roll counter-rotation (rad)
    double maxShiftPx = 0.0;
    double rmsShiftPx = 0.0;
    double maxScalePct = 0.0;
    double maxResRollDeg = 0.0;
    size_t validFrameCount = 0;
};

/// Streaming zero-RAM (57.6 KB fixed footprint) 160x90 Gyro-Rectified 2D Translational Stabilizer.
/// Measures and removes 1.5-4.5 Hz footstep bounce after 3D gyro rectification.
class TranslationalStabilizer2D {
public:
    void reset(
        const SensorFormatProfile& profile,
        const FullClipTrajectoryResult& traj,
        double strength = 0.0,
        const std::vector<VQFImuState>* imuStates = nullptr,
        double maxZoomCap = 1.55
    );

    void feedLumaFrame(size_t frameIndex, const uint8_t* fullLuma, int srcW, int srcH, int srcStride);

    Translational2DResult finalize(double nominalFps) const;

    int rectWidth() const { return rectW_; }
    int rectHeight() const { return rectH_; }

private:
    SensorFormatProfile profile_{};
    std::vector<Quat> rawQuats_;
    std::vector<Quat> smoothQuats_;
    std::vector<double> frameMidTimes_;
    const std::vector<VQFImuState>* imuStates_ = nullptr;
    double strength_ = 0.0;
    double maxZoomCap_ = 1.55;

    int rectW_ = 160;
    int rectH_ = 90;

    std::vector<uint8_t> scratchDown_;
    std::vector<uint8_t> prevRaw_;
    std::vector<uint8_t> prevRect_;
    std::vector<uint8_t> currRect_;
    std::vector<uint8_t> prevMask_;
    std::vector<uint8_t> currMask_;
    bool hasPrev_ = false;

    struct FrameDelta {
        double dx160 = 0.0;
        double dy160 = 0.0;
        double confidence = 0.0;
        double ds = 0.0;
        double dtheta = 0.0;
        bool hasSim = false;
    };
    std::vector<FrameDelta> deltas_;
};

} // namespace hc
