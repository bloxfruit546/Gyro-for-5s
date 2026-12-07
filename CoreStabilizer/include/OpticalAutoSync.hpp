#pragma once

#include "LieSO3.hpp"
#include "SensorCalibration.hpp"
#include "SidecarStream.hpp"

#include <cstdint>
#include <vector>

namespace hc {

struct LumaSyncFrame {
    int width = 0;
    int height = 0;
    double frameMidSec = 0.0;
    std::vector<uint8_t> luma;
};

struct OpticalAutoSyncResult {
    bool valid = false;
    double bestOffsetMs = 0.0;
    double bestNCC = 0.0;
    double focalScale = 1.0;
    double signedReadoutTimeMs = 15.2;
    bool hasReadoutEstimate = false;
    int axisPresetIndex = 0;
    double axisMatrix[9] = {0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0};
};

struct AxisPreset {
    const char* name;
    double m[9];
};

/**
 * Gyroflow-class Visual-Inertial Auto-Sync:
 *   - Estimates 3D visual angular velocity via 5x3 SAD block matching + pinhole rotational Jacobian + Huber IRLS.
 *   - Sweeps 8 orthogonal IMU->Camera axis presets and [-80 ms, +80 ms] time offsets + 14-iter Golden-Section (< 0.005 ms).
 *   - Refines effective focal length scale (focalScale) via Huber-weighted visual-to-gyro ratio.
 */
class OpticalAutoSync {
public:
    static const std::vector<AxisPreset>& getAxisPresets(bool isFrontCamera = false);

    static OpticalAutoSyncResult solve(
        const std::vector<LumaSyncFrame>& frames,
        const SensorFormatProfile& profile,
        const std::vector<HCImuSampleRecord>& gyroRecords
    );
};

} // namespace hc
