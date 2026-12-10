#pragma once

#include "LieSO3.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace hc {

struct VQFConfig {
    double tauAccSec = 3.0;              // Almost-inertial gravity LPF time constant
    double restThresholdGyro = 0.025;    // rad/s stationary threshold for online bias estimation
    double restThresholdAcc = 0.035;     // g deviation threshold for stationary rest detection
    double restBiasGain = 0.035;         // Online bias convergence rate when stationary
    double corneringYawThreshold = 0.07; // rad/s yaw rate to detect motorbike/running turns
    bool corneringGuardEnabled = true;
    bool isFrontCamera = false;
    Vec3 initialBiasCam{0.0, 0.0, 0.0};
    double scaleCam[3] = {1.0, 1.0, 1.0};
    double clockOffsetA_sec = 0.0;
    double clockDriftB_secPerSec = 0.0;
    double clockRefSec = 0.0;
    bool hasClockRefSec = false;
    bool biasAlreadyRefined = false;
    double mahonyKp = 0.35;
    bool enableGatedMahony = true;
};

struct VQFImuState {
    double timestampSec = 0.0;
    Quat qWC = Quat::identity();         // Camera-to-World orientation (World +Y is canonical Gravity Down)
    Vec3 omegaCam{0.0, 0.0, 0.0};        // Bias-corrected angular velocity in camera frame
    Vec3 gyroBiasCam{0.0, 0.0, 0.0};
    bool isResting = false;
};

/**
 * 6D Versatile Quaternion-based Filter (VQF - Laidig & Seel 2023):
 *   - Separates strapdown gyro integration qGyro from almost-inertial inclination correction qInc.
 *   - Canonical world frame has Gravity Down = (0, +1, 0), so horizon-lock is exact from frame 0
 *     regardless of phone orientation when recording begins.
 *   - Supports both real-time causal streaming (bounded ring buffer) and zero-phase offline batch.
 */
class VQFEstimator {
public:
    static constexpr size_t kMaxRingCapacity = 4096;

    explicit VQFEstimator(const VQFConfig& config = VQFConfig{});

    void reset(const VQFConfig& config);
    void setStaticBiasCam(const Vec3& biasCam);

    /// Streaming API (inputs are raw iOS CoreMotion coordinates)
    void pushGyroIOS(double timestampSec, double gx, double gy, double gz);
    void pushAccelIOS(double timestampSec, double ax, double ay, double az);

    /// Sample interpolated Camera-to-World quaternion at any timestamp in the ring buffer
    Quat sampleOrientationAt(double timestampSec) const;
    Vec3 sampleOmegaCamAt(double timestampSec) const;
    VQFImuState latestState() const;
    double latestOmegaNorm() const;
    size_t stateCount() const { return ringCount_; }

    /// Robustly detect initial 90-deg quadrant even if phone starts flat on a table
    static int detectRobustClipQuadrantDeg(const std::vector<Vec3>& accelCam, int fallbackQuadrantDeg = 90);

    /// Canonical world gravity down vector (always (0, 1, 0) in VQF world frame)
    static constexpr Vec3 worldGravityDown() { return Vec3(0.0, 1.0, 0.0); }

    /// Offline zero-phase bidirectional VQF batch solver for Ultra Re-Stabilize & CLI benchmarks
    static std::vector<VQFImuState> solveOfflineBatch(
        const std::vector<double>& gyroTs,
        const std::vector<Vec3>& gyroCam,
        const std::vector<double>& accelTs,
        const std::vector<Vec3>& accelCam,
        const VQFConfig& config
    );

private:
    void appendState(const VQFImuState& st);
    const VQFImuState& ringAt(size_t logicalIdx) const;

    VQFConfig config_;

    Quat qGyro_ = Quat::identity();
    Quat qInc_ = Quat::identity();
    bool hasInitInc_ = false;
    bool hasPrevGyro_ = false;
    double prevGyroTs_ = 0.0;
    Vec3 prevOmegaCam_{0.0, 0.0, 0.0};
    Vec3 prevPrevOmegaCam_{0.0, 0.0, 0.0};
    Vec3 gyroBiasCam_{0.0, 0.0, 0.0};

    bool hasPrevAccel_ = false;
    double prevAccelTs_ = 0.0;
    Vec3 prevAccelCam_{0.0, 1.0, 0.0};
    Vec3 gAlmostInertial_{0.0, 1.0, 0.0};
    double accRestAccumSec_ = 0.0;

    std::vector<VQFImuState> ring_;
    size_t ringHead_ = 0;
    size_t ringCount_ = 0;
};

} // namespace hc
