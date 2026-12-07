#include "FrameWarpCalculator.hpp"
#include "LieSO3.hpp"
#include "LookaheadTrajectorySolver.hpp"
#include "SensorCalibration.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {
constexpr double kPi = 3.14159265358979323846;

bool checkHomographyCornersInBounds(
    const float H[9],
    uint32_t outW,
    uint32_t outH,
    const hc::SensorFormatProfile& prof
) {
    const double cxList[4] = {0.0, static_cast<double>(outW - 1), 0.0, static_cast<double>(outW - 1)};
    const double cyList[4] = {0.0, 0.0, static_cast<double>(outH - 1), static_cast<double>(outH - 1)};
    for (int i = 0; i < 4; ++i) {
        const double x = cxList[i];
        const double y = cyList[i];
        const double w = static_cast<double>(H[6]) * x + static_cast<double>(H[7]) * y + static_cast<double>(H[8]);
        if (std::fabs(w) < 1e-8) return false;
        const double sx = (static_cast<double>(H[0]) * x + static_cast<double>(H[1]) * y + static_cast<double>(H[2])) / w;
        const double sy = (static_cast<double>(H[3]) * x + static_cast<double>(H[4]) * y + static_cast<double>(H[5])) / w;

        const double nx = (sx - prof.cx) / prof.fx;
        const double ny = (sy - prof.cy) / prof.fy;
        double dx = nx, dy = ny;
        hc::lie::applyBrownConrady(nx, ny, prof.k1, prof.k2, prof.p1, prof.p2, dx, dy);
        const double px = dx * prof.fx + prof.cx;
        const double py = dy * prof.fy + prof.cy;

        if (px < -0.5 || px > static_cast<double>(prof.inWidth) - 0.5 ||
            py < -0.5 || py > static_cast<double>(prof.inHeight) - 0.5) {
            return false;
        }
    }
    return true;
}

} // namespace

int main() {
    // 1. Rear & Front upright Portrait viewfinder roll & UI icon rotation must both be 0.0
    {
        const hc::Vec3 gWorld(0.0, 1.0, 0.0);

        // Upright Portrait Rear camera: aCam = (+1, 0, 0) -> quadrantDeg = 90
        const hc::Vec3 aRearPortrait = hc::mapIOSImuToCameraFrame(hc::Vec3(0.0, -1.0, 0.0), false);
        assert(std::fabs(aRearPortrait.x - 1.0) < 1e-6);
        assert(hc::lie::detectGravityQuadrantDeg(aRearPortrait) == 90);
        const hc::Quat qRearWC = hc::Quat::fromTwoVectors(aRearPortrait, gWorld);
        const double rearRoll = hc::lie::computeViewfinderRollDeg(qRearWC, gWorld, 90, false);
        assert(std::fabs(rearRoll) < 1e-6);
        assert(std::fabs(hc::lie::uiIconRotationRadForQuadrant(90, false)) < 1e-6);

        // Upright Portrait Front camera: aCam = (-1, 0, 0) -> quadrantDeg = 270
        const hc::Vec3 aFrontPortrait = hc::mapIOSImuToCameraFrame(hc::Vec3(0.0, -1.0, 0.0), true);
        assert(std::fabs(aFrontPortrait.x - (-1.0)) < 1e-6);
        assert(hc::lie::detectGravityQuadrantDeg(aFrontPortrait) == 270);
        const hc::Quat qFrontWC = hc::Quat::fromTwoVectors(aFrontPortrait, gWorld);
        const double frontRoll = hc::lie::computeViewfinderRollDeg(qFrontWC, gWorld, 270, true);
        assert(std::fabs(frontRoll) < 1e-6);
        assert(std::fabs(hc::lie::uiIconRotationRadForQuadrant(270, true)) < 1e-6);
    }

    // 2. 8MP Rear, Square Rear, Front, Square Front 360 Horizon Lock still photo warp in-bounds proof
    const hc::SensorFormatProfile profiles[4] = {
        hc::SensorFormatProfile::iPhone5sPhoto8MPRear(),
        hc::SensorFormatProfile::iPhone5sSquarePhotoRear(),
        hc::SensorFormatProfile::iPhone5sPhotoFront(),
        hc::SensorFormatProfile::iPhone5sSquarePhotoFront()
    };

    for (int pIdx = 0; pIdx < 4; ++pIdx) {
        const auto& prof = profiles[pIdx];
        const int quad = prof.isFrontCamera ? 270 : 90;
        for (int step = 0; step < 36; ++step) {
            const double rollRad = (step * 10.0) * kPi / 180.0;
            const double pitchRad = 0.08 * std::sin(rollRad * 2.0);
            const double yawRad = 0.06 * std::cos(rollRad);
            const hc::Quat qWC = hc::lie::expSO3(hc::Vec3(pitchRad, yawRad, rollRad));

            const auto res = hc::FrameWarpCalculator::computeStillPhotoWarp(
                prof, qWC, hc::Vec3(0.0, 1.0, 0.0), quad, hc::HorizonMode::Lock360, 0.0, 1.0
            );
            assert(res.zoomUsed >= 1.0 && res.zoomUsed <= 2.8);
            assert(res.mirrorOutputHoriz == prof.isFrontCamera);
            assert(res.targetOutWidth == prof.outHeight && res.targetOutHeight == prof.outWidth);
            assert(checkHomographyCornersInBounds(res.sliceH[0], prof.outWidth, prof.outHeight, prof));
            assert(checkHomographyCornersInBounds(res.sliceH[hc::kWarpRollingShutterSlices - 1], prof.outWidth, prof.outHeight, prof));
        }
    }

    std::printf("[PASS] test_photo_horizon (Rear/Front parity & 360-deg 8MP/Square Brown-Conrady bounds)\n");
    return 0;
}
