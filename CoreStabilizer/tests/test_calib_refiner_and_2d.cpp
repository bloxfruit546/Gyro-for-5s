#include "CalibrationRefiner.hpp"
#include "LieSO3.hpp"
#include "LookaheadTrajectorySolver.hpp"
#include "SidecarStream.hpp"
#include "TranslationalStabilizer2D.hpp"
#include "VirtualGyroEngine.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

namespace {

void generateTexturedFrame(
    int w,
    int h,
    double shiftX,
    double shiftY,
    std::vector<uint8_t>& outLuma
) {
    outLuma.resize(static_cast<size_t>(w) * static_cast<size_t>(h));
    for (int y = 0; y < h; ++y) {
        const double yy = y - shiftY;
        for (int x = 0; x < w; ++x) {
            const double xx = x - shiftX;
            const double v = 128.0
                + 48.0 * std::sin(0.09 * xx + 0.03 * yy)
                + 38.0 * std::cos(0.07 * yy - 0.04 * xx)
                + 24.0 * std::sin(0.19 * xx) * std::cos(0.17 * yy);
            const int iv = static_cast<int>(std::lround(std::max(0.0, std::min(255.0, v))));
            outLuma[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] = static_cast<uint8_t>(iv);
        }
    }
}

} // namespace

int main() {
    // 1. RefinedCalibration JSON round-trip
    {
        hc::RefinedCalibration c;
        c.valid = true;
        c.usedPriorFallback = false;
        c.axisPresetIndex = 0;
        c.autoOffsetA_ms = 14.25;
        c.driftB_msPerSec = -0.32;
        c.referenceStartSec = 100.5;
        c.scale[0] = 1.02;
        c.scale[1] = 0.99;
        c.scale[2] = 1.01;
        c.bias[0] = 0.003;
        c.bias[1] = -0.002;
        c.bias[2] = 0.001;
        c.readoutMs = 15.1;
        c.focalScale = 1.03;
        c.confidence = 0.88;

        const std::string json = c.toJson();
        hc::RefinedCalibration parsed;
        assert(hc::RefinedCalibration::fromJson(json, parsed));
        assert(parsed.valid);
        assert(!parsed.usedPriorFallback);
        assert(std::fabs(parsed.autoOffsetA_ms - 14.25) < 1e-4);
        assert(std::fabs(parsed.driftB_msPerSec - (-0.32)) < 1e-4);
        assert(std::fabs(parsed.scale[0] - 1.02) < 1e-4);
        assert(std::fabs(parsed.focalScale - 1.03) < 1e-4);
    }

    // 2. CalibrationRefiner preserves OpticalAutoSync offset on low-motion fallback
    {
        hc::HCMetaHeader hdr;
        hdr.inWidth = 320;
        hdr.inHeight = 180;
        hdr.outWidth = 320;
        hdr.outHeight = 180;
        hdr.fx = 300.0;
        hdr.fy = 300.0;
        hdr.cx = 160.0;
        hdr.cy = 90.0;
        hdr.nominalFps = 30.0;
        hdr.readoutTimeSec = 0.0152;

        std::vector<hc::HCImuSampleRecord> gyro(60);
        for (int i = 0; i < 60; ++i) {
            gyro[i].kind = 0;
            gyro[i].timestampSec = 10.0 + i / 120.0;
        }
        std::vector<hc::HCFrameMetaRecord> frames(15);
        for (int i = 0; i < 15; ++i) {
            frames[i].frameIndex = static_cast<uint32_t>(i);
            frames[i].ptsSec = 10.0 + i / 30.0;
        }

        hc::OpticalAutoSyncResult initSync;
        initSync.valid = true;
        initSync.bestOffsetMs = 18.5;
        initSync.axisPresetIndex = 0;
        initSync.focalScale = 1.0;

        hc::CalibrationRefiner refiner;
        refiner.reset(hdr, gyro, frames, nullptr, &initSync, false);
        std::vector<uint8_t> img;
        for (int i = 0; i < 15; ++i) {
            generateTexturedFrame(320, 180, 0.0, 0.0, img);
            assert(refiner.pushDownsampledLumaFrame(img.data(), 320, 180, frames[i].ptsSec, static_cast<size_t>(i)));
        }
        const auto res = refiner.finalize();
        assert(res.valid);
        assert(res.usedPriorFallback);
        assert(std::fabs(res.autoOffsetA_ms - 18.5) < 1e-6);
    }

    // 3. TranslationalStabilizer2D reduces 2D footstep bounce
    {
        const int nFrames = 45;
        const int w = 320, h = 180;
        const auto prof = hc::SensorFormatProfile::iPhone5s1080p30();
        hc::FullClipTrajectoryResult traj;
        traj.valid = true;
        traj.poses.resize(nFrames);
        for (int i = 0; i < nFrames; ++i) {
            traj.poses[i].timestampMidSec = 10.0 + i / 30.0;
            traj.poses[i].qRawMid = hc::Quat::identity();
            traj.poses[i].qSmooth = hc::Quat::identity();
        }

        hc::TranslationalStabilizer2D stab2d;
        stab2d.reset(prof, traj, 0.85);
        std::vector<uint8_t> luma;
        for (int i = 0; i < nFrames; ++i) {
            const double dy = 3.0 * std::sin(2.0 * 3.14159265358979 * 2.5 * (i / 30.0));
            const double dx = 1.8 * std::cos(2.0 * 3.14159265358979 * 2.5 * (i / 30.0));
            generateTexturedFrame(w, h, dx, dy, luma);
            stab2d.feedLumaFrame(static_cast<size_t>(i), luma.data(), w, h, w);
        }
        const auto r2d = stab2d.finalize(30.0);
        assert(r2d.valid);
        assert(r2d.shiftXBase.size() == static_cast<size_t>(nFrames));
        assert(r2d.shiftYBase.size() == static_cast<size_t>(nFrames));
        assert(r2d.rmsShiftPx > 0.05);
    }

    // 4. VirtualGyroEngine generates readable .hcmeta sidecar
    {
        hc::VirtualGyroConfig vcfg;
        vcfg.videoWidth = 320;
        vcfg.videoHeight = 180;
        vcfg.nominalFps = 30.0;
        vcfg.lensFx = 300.0;
        vcfg.lensFy = 300.0;
        vcfg.lensCx = 160.0;
        vcfg.lensCy = 90.0;

        hc::VirtualGyroEngine vg(vcfg);
        std::vector<uint8_t> luma;
        for (int i = 0; i < 12; ++i) {
            generateTexturedFrame(320, 180, i * 1.4, i * 0.3, luma);
            assert(vg.pushLumaFrame(luma.data(), 320, 180, 1.0 + i / 30.0));
        }

        const std::string sidecarPath = "hc_test_virtual_gyro.hcmeta";
        const auto vgRes = vg.finalizeAndWrite(sidecarPath);
        assert(vgRes.success);
        assert(vgRes.frameCount == 12);
        assert(vgRes.gyroCount >= 12);

        hc::HCMetaHeader outHdr;
        std::vector<hc::HCImuSampleRecord> outG, outA;
        std::vector<hc::HCFrameMetaRecord> outF;
        assert(hc::SidecarStreamReader::readAll(sidecarPath, outHdr, outG, outA, outF));
        assert(outF.size() == 12);
        assert(!outG.empty());
        std::remove(sidecarPath.c_str());
    }

    // 5. TranslationalStabilizer2D suppresses shifts during violent 3.0 rad/s rotational shake
    {
        const int nFrames = 30;
        const int w = 320, h = 180;
        const auto prof = hc::SensorFormatProfile::iPhone5s1080p30();
        hc::FullClipTrajectoryResult traj;
        traj.valid = true;
        traj.poses.resize(nFrames);
        hc::Quat q = hc::Quat::identity();
        for (int i = 0; i < nFrames; ++i) {
            traj.poses[i].timestampMidSec = 10.0 + i / 30.0;
            if (i > 0) {
                q = hc::lie::integrateStep(q, hc::Vec3(0.0, 0.0, 3.0), 1.0 / 30.0);
            }
            traj.poses[i].qRawMid = q;
            traj.poses[i].qSmooth = hc::Quat::identity();
        }

        hc::TranslationalStabilizer2D stab2d;
        stab2d.reset(prof, traj, 0.85);
        std::vector<uint8_t> luma;
        for (int i = 0; i < nFrames; ++i) {
            generateTexturedFrame(w, h, i * 1.5, i * 1.0, luma);
            stab2d.feedLumaFrame(static_cast<size_t>(i), luma.data(), w, h, w);
        }
        const auto r2d = stab2d.finalize(30.0);
        assert(r2d.maxShiftPx < 0.1);
    }

    std::printf("[PASS] test_calib_refiner_and_2d (CalibrationRefiner, 2D Footstep Polish, VirtualGyroEngine)\n");
    return 0;
}
