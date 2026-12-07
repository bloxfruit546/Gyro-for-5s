#include "OpticalAutoSync.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

uint8_t evalSyntheticPattern(double u, double v) {
    const double a = std::sin(0.085 * u + 0.02 * v) * std::cos(0.075 * v - 0.015 * u);
    const double b = 0.6 * std::sin(0.19 * u - 0.14 * v) + 0.4 * std::cos(0.11 * u + 0.21 * v);
    const double val = 128.0 + 70.0 * a + 45.0 * b;
    if (val < 0.0) return 0;
    if (val > 255.0) return 255;
    return static_cast<uint8_t>(val);
}

uint8_t sampleBilinear(const std::vector<uint8_t>& img, int w, int h, double u, double v) {
    if (u < 0.0 || v < 0.0 || u >= w - 1 || v >= h - 1) return 128;
    const int x0 = static_cast<int>(u);
    const int y0 = static_cast<int>(v);
    const double fx = u - x0;
    const double fy = v - y0;
    const double v00 = img[static_cast<size_t>(y0 * w + x0)];
    const double v10 = img[static_cast<size_t>(y0 * w + x0 + 1)];
    const double v01 = img[static_cast<size_t>((y0 + 1) * w + x0)];
    const double v11 = img[static_cast<size_t>((y0 + 1) * w + x0 + 1)];
    const double top = v00 * (1.0 - fx) + v10 * fx;
    const double bot = v01 * (1.0 - fx) + v11 * fx;
    return static_cast<uint8_t>(top * (1.0 - fy) + bot * fy);
}

} // namespace

int main() {
    using namespace hc;
    constexpr double kPi = 3.14159265358979323846;

    const int dsW = 240;
    const int dsH = 135;
    SensorFormatProfile prof = SensorFormatProfile::iPhone5s1080p30(); // 1920x1080, fx=1815
    const double trueFocalScale = 1.06;
    const double fxDs = prof.fx * trueFocalScale * (static_cast<double>(dsW) / prof.inWidth);
    const double fyDs = prof.fy * trueFocalScale * (static_cast<double>(dsH) / prof.inHeight);
    const double cxDs = prof.cx * (static_cast<double>(dsW) / prof.inWidth);
    const double cyDs = prof.cy * (static_cast<double>(dsH) / prof.inHeight);

    // Base textured canvas
    const int bgW = 640;
    const int bgH = 480;
    std::vector<uint8_t> bg(static_cast<size_t>(bgW * bgH));
    for (int y = 0; y < bgH; ++y) {
        for (int x = 0; x < bgW; ++x) {
            bg[static_cast<size_t>(y * bgW + x)] = evalSyntheticPattern(x, y);
        }
    }

    auto trueOmegaCam = [&](double t) -> Vec3 {
        return Vec3(
            0.55 * std::sin(2.0 * kPi * 1.4 * t),
            0.70 * std::cos(2.0 * kPi * 1.1 * t),
            0.30 * std::sin(2.0 * kPi * 0.9 * t)
        );
    };

    // Integrate camera pose across 45 frames @ 30fps
    const int nFrames = 45;
    const double fps = 30.0;
    std::vector<LumaSyncFrame> frames(static_cast<size_t>(nFrames));
    Quat qCam = Quat::identity();
    for (int i = 0; i < nFrames; ++i) {
        const double t = i / fps;
        if (i > 0) {
            const double subDt = (1.0 / fps) / 10.0;
            for (int s = 0; s < 10; ++s) {
                qCam = lie::integrateStep(qCam, trueOmegaCam((i - 1) / fps + (s + 0.5) * subDt), subDt);
            }
        }
        frames[static_cast<size_t>(i)].width = dsW;
        frames[static_cast<size_t>(i)].height = dsH;
        frames[static_cast<size_t>(i)].frameMidSec = t;
        frames[static_cast<size_t>(i)].luma.resize(static_cast<size_t>(dsW * dsH));

        for (int y = 0; y < dsH; ++y) {
            for (int x = 0; x < dsW; ++x) {
                const Vec3 ray((x - cxDs) / fxDs, (y - cyDs) / fyDs, 1.0);
                const Vec3 rayW = qCam.rotateVector(ray);
                const double bgU = (rayW.x / rayW.z) * fxDs + bgW * 0.5;
                const double bgV = (rayW.y / rayW.z) * fyDs + bgH * 0.5;
                frames[static_cast<size_t>(i)].luma[static_cast<size_t>(y * dsW + x)] = sampleBilinear(bg, bgW, bgH, bgU, bgV);
            }
        }
    }

    // Generate 200Hz rear-camera iOS gyro records shifted by +12.5 ms (so tGyro = tCam + 0.0125 -> bestOffsetMs ~ +12.5 ms)
    const double injectedDelaySec = 0.0125;
    std::vector<HCImuSampleRecord> gyroRecs;
    for (int k = -40; k < 400; ++k) {
        const double tCam = k / 200.0;
        const Vec3 wCam = trueOmegaCam(tCam);
        // Inverse of rear camera map (-y, -x, -z) is (-y, -x, -z)
        HCImuSampleRecord rec;
        rec.kind = 0;
        rec.timestampSec = tCam + injectedDelaySec;
        rec.x = -wCam.y;
        rec.y = -wCam.x;
        rec.z = -wCam.z;
        gyroRecs.push_back(rec);
    }

    const auto res = OpticalAutoSync::solve(frames, prof, gyroRecs);
    assert(res.valid);
    assert(res.axisPresetIndex == 0);
    assert(res.bestNCC > 0.90);
    assert(std::fabs(res.bestOffsetMs - 12.5) < 1.5);
    assert(std::fabs(res.focalScale - trueFocalScale) < 0.04);

    std::printf("PASS: test_optical_autosync (offset=%.2fms, ncc=%.4f, focalScale=%.3f)\n",
                res.bestOffsetMs, res.bestNCC, res.focalScale);
    return 0;
}
