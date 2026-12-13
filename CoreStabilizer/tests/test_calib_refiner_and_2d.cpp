#include "CalibrationRefiner.hpp"
#include "FrameWarpCalculator.hpp"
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

void generateSimilarityFrame(
    int w,
    int h,
    double shiftX,
    double shiftY,
    double scale,
    double rollRad,
    std::vector<uint8_t>& outLuma
) {
    outLuma.resize(static_cast<size_t>(w) * static_cast<size_t>(h));
    const double cx = 0.5 * static_cast<double>(w);
    const double cy = 0.5 * static_cast<double>(h);
    const double c = std::cos(rollRad);
    const double s = std::sin(rollRad);
    const double invScale = 1.0 / std::max(0.5, scale);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const double dx = (static_cast<double>(x) - shiftX - cx) * invScale;
            const double dy = (static_cast<double>(y) - shiftY - cy) * invScale;
            const double xx = cx + c * dx + s * dy;
            const double yy = cy - s * dx + c * dy;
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

    // 6. Stabilized-Frame Integration under 90-deg roll preserves dominant raw X bounce
    {
        const int nFrames = 45;
        const int w = 320, h = 180;
        const auto prof = hc::SensorFormatProfile::iPhone5s1080p30();
        hc::FullClipTrajectoryResult traj;
        traj.valid = true;
        traj.poses.resize(nFrames);
        const hc::Quat qRaw90 = hc::Quat::fromAxisAngle(hc::Vec3(0.0, 0.0, 1.0), 1.5707963267948966);
        for (int i = 0; i < nFrames; ++i) {
            traj.poses[i].timestampMidSec = 10.0 + i / 30.0;
            traj.poses[i].qRawMid = qRaw90;
            traj.poses[i].qSmooth = hc::Quat::identity();
        }

        hc::TranslationalStabilizer2D stab2d;
        stab2d.reset(prof, traj, 0.90, nullptr, 1.58);
        std::vector<uint8_t> luma;
        for (int i = 0; i < nFrames; ++i) {
            const double dx = 3.0 * std::sin(2.0 * 3.14159265358979 * 2.5 * (i / 30.0));
            generateTexturedFrame(w, h, dx, 0.0, luma);
            stab2d.feedLumaFrame(static_cast<size_t>(i), luma.data(), w, h, w);
        }
        const auto r2d = stab2d.finalize(30.0);
        assert(r2d.valid);
        assert(r2d.rmsShiftPx > 8.0);
        double sumX2 = 0.0, sumY2 = 0.0;
        for (int i = 0; i < nFrames; ++i) {
            sumX2 += r2d.shiftXBase[static_cast<size_t>(i)] * r2d.shiftXBase[static_cast<size_t>(i)];
            sumY2 += r2d.shiftYBase[static_cast<size_t>(i)] * r2d.shiftYBase[static_cast<size_t>(i)];
        }
        const double rmsX = std::sqrt(sumX2 / nFrames);
        const double rmsY = std::sqrt(sumY2 / nFrames);
        assert(rmsX > 5.0 * std::max(1e-3, rmsY));
    }

    // 7. 6-Axis Z-scale surge + visual micro-roll separation + zero-black-corner warp check
    {
        const int nFrames = 60;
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
        stab2d.reset(prof, traj, 1.0, nullptr, 1.58);
        std::vector<uint8_t> luma;
        for (int i = 0; i < nFrames; ++i) {
            const double t = i / 30.0;
            const double ph = 2.0 * 3.14159265358979 * 2.5 * t;
            const double dx = 2.0 * std::cos(ph);
            const double dy = 3.0 * std::sin(ph);
            const double sc = 1.0 + 0.03 * std::sin(ph);
            const double rr = 0.007 * std::cos(ph);
            generateSimilarityFrame(w, h, dx, dy, sc, rr, luma);
            stab2d.feedLumaFrame(static_cast<size_t>(i), luma.data(), w, h, w);
        }
        const auto r2d = stab2d.finalize(30.0);
        assert(r2d.valid);
        assert(r2d.scaleMult.size() == static_cast<size_t>(nFrames));
        assert(r2d.resRollRad.size() == static_cast<size_t>(nFrames));
        assert(r2d.maxScalePct > 0.7 && r2d.maxScalePct < 2.3);
        assert(r2d.maxResRollDeg > 0.15 && r2d.maxResRollDeg < 0.70);

        std::vector<hc::VQFImuState> imuStates(nFrames);
        for (int i = 0; i < nFrames; ++i) {
            imuStates[static_cast<size_t>(i)].timestampSec = traj.poses[static_cast<size_t>(i)].timestampMidSec;
            imuStates[static_cast<size_t>(i)].qWC = hc::Quat::identity();
            imuStates[static_cast<size_t>(i)].omegaCam = hc::Vec3(0.0, 0.0, 0.0);
        }

        const auto warps = hc::FrameWarpCalculator::computeAllFramesWithRollingShutter(
            imuStates, traj, prof, 30.0, 1.58, false, true,
            &r2d.shiftXBase, &r2d.shiftYBase, hc::EdgeFillMode::StandardCrop,
            1.0, hc::HorizonMode::Lock360, &r2d.scaleMult, &r2d.resRollRad
        );
        assert(warps.frameLUTs.size() == static_cast<size_t>(nFrames));
        const double corners[4][2] = {
            {0.0, 0.0},
            {static_cast<double>(prof.outWidth), 0.0},
            {static_cast<double>(prof.outWidth), static_cast<double>(prof.outHeight)},
            {0.0, static_cast<double>(prof.outHeight)}
        };
        const int checkSlices[3] = {0, 31, 63};
        for (int i = 0; i < nFrames; ++i) {
            for (int si = 0; si < 3; ++si) {
                const float* H = warps.frameLUTs[static_cast<size_t>(i)].sliceH[checkSlices[si]];
                for (int c = 0; c < 4; ++c) {
                    const double u = corners[c][0];
                    const double v = corners[c][1];
                    const double wv = static_cast<double>(H[6]) * u + static_cast<double>(H[7]) * v + static_cast<double>(H[8]);
                    assert(wv > 0.25);
                    const double usUndist = (static_cast<double>(H[0]) * u + static_cast<double>(H[1]) * v + static_cast<double>(H[2])) / wv;
                    const double vsUndist = (static_cast<double>(H[3]) * u + static_cast<double>(H[4]) * v + static_cast<double>(H[5])) / wv;
                    const double xn = (usUndist - prof.cx) / prof.fx;
                    const double yn = (vsUndist - prof.cy) / prof.fy;
                    double xd = xn, yd = yn;
                    hc::lie::applyBrownConrady(xn, yn, prof.k1, prof.k2, prof.p1, prof.p2, xd, yd);
                    const double us = xd * prof.fx + prof.cx;
                    const double vs = yd * prof.fy + prof.cy;
                    assert(us >= 0.0 && us <= static_cast<double>(prof.inWidth - 1));
                    assert(vs >= 0.0 && vs <= static_cast<double>(prof.inHeight - 1));
                }
            }
        }
    }

    // 8. RS-aware tracking remains active at 1.8 rad/s when imuStates are provided
    {
        const int nFrames = 45;
        const int w = 320, h = 180;
        const auto prof = hc::SensorFormatProfile::iPhone5s1080p30();
        const double omegaZ = 1.8;

        std::vector<hc::VQFImuState> imuStates;
        const int nImu = 400;
        for (int k = 0; k <= nImu; ++k) {
            const double t = 9.8 + k * 0.005;
            hc::VQFImuState st;
            st.timestampSec = t;
            st.qWC = hc::Quat::fromAxisAngle(hc::Vec3(0.0, 0.0, 1.0), omegaZ * (t - 10.0));
            st.omegaCam = hc::Vec3(0.0, 0.0, omegaZ);
            imuStates.push_back(st);
        }

        hc::FullClipTrajectoryResult traj;
        traj.valid = true;
        traj.poses.resize(nFrames);
        for (int i = 0; i < nFrames; ++i) {
            const double t = 10.0 + i / 30.0;
            traj.poses[static_cast<size_t>(i)].timestampMidSec = t;
            traj.poses[static_cast<size_t>(i)].qRawMid = hc::Quat::fromAxisAngle(hc::Vec3(0.0, 0.0, 1.0), omegaZ * (t - 10.0));
            traj.poses[static_cast<size_t>(i)].qSmooth = hc::Quat::identity();
        }

        hc::TranslationalStabilizer2D stab2d;
        stab2d.reset(prof, traj, 0.95, &imuStates, 1.58);
        std::vector<uint8_t> luma(static_cast<size_t>(w * h), 0);
        const double scaleX = static_cast<double>(w) / static_cast<double>(prof.inWidth);
        const double scaleY = static_cast<double>(h) / static_cast<double>(prof.inHeight);
        const double fxS = prof.fx * scaleX;
        const double fyS = prof.fy * scaleY;
        const double cxS = prof.cx * scaleX;
        const double cyS = prof.cy * scaleY;

        for (int i = 0; i < nFrames; ++i) {
            const double tMid = traj.poses[static_cast<size_t>(i)].timestampMidSec;
            const double dy = 2.8 * std::sin(2.0 * 3.14159265358979 * 2.5 * (tMid - 10.0));
            for (int y = 0; y < h; ++y) {
                const double frac = (static_cast<double>(y) + 0.5) / static_cast<double>(h) - 0.5;
                const double tRow = tMid + frac * prof.readoutTimeSec;
                const hc::Quat qRow = hc::Quat::fromAxisAngle(hc::Vec3(0.0, 0.0, 1.0), omegaZ * (tRow - 10.0));
                float H[9];
                hc::FrameWarpCalculator::computeInverseHomography(qRow, fxS, fyS, cxS, cyS, 1.0, H);
                for (int x = 0; x < w; ++x) {
                    const double px = static_cast<double>(x) + 0.5;
                    const double py = static_cast<double>(y) + 0.5;
                    const double wv = static_cast<double>(H[6]) * px + static_cast<double>(H[7]) * py + static_cast<double>(H[8]);
                    const double xx = (static_cast<double>(H[0]) * px + static_cast<double>(H[1]) * py + static_cast<double>(H[2])) / wv - 0.5;
                    const double yy = ((static_cast<double>(H[3]) * px + static_cast<double>(H[4]) * py + static_cast<double>(H[5])) / wv - 0.5) - dy;
                    const double v = 128.0
                        + 48.0 * std::sin(0.09 * xx + 0.03 * yy)
                        + 38.0 * std::cos(0.07 * yy - 0.04 * xx)
                        + 24.0 * std::sin(0.19 * xx) * std::cos(0.17 * yy);
                    const int iv = static_cast<int>(std::lround(std::max(0.0, std::min(255.0, v))));
                    luma[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] = static_cast<uint8_t>(iv);
                }
            }
            stab2d.feedLumaFrame(static_cast<size_t>(i), luma.data(), w, h, w);
        }
        const auto r2d = stab2d.finalize(30.0);
        assert(r2d.valid);
        assert(r2d.rmsShiftPx > 1.0);
    }

    // 9. Zero step-cliff across tracking dropout (0.15s PTS gap)
    {
        const int nFrames = 45;
        const int w = 320, h = 180;
        const auto prof = hc::SensorFormatProfile::iPhone5s1080p30();
        hc::FullClipTrajectoryResult traj;
        traj.valid = true;
        traj.poses.resize(nFrames);
        for (int i = 0; i < nFrames; ++i) {
            const double extraGap = (i >= 22) ? 0.15 : 0.0;
            traj.poses[static_cast<size_t>(i)].timestampMidSec = 10.0 + i / 30.0 + extraGap;
            traj.poses[static_cast<size_t>(i)].qRawMid = hc::Quat::identity();
            traj.poses[static_cast<size_t>(i)].qSmooth = hc::Quat::identity();
        }

        hc::TranslationalStabilizer2D stab2d;
        stab2d.reset(prof, traj, 1.0, nullptr, 1.58);
        std::vector<uint8_t> luma;
        for (int i = 0; i < nFrames; ++i) {
            const double t = i / 30.0;
            const double dy = 0.6 * static_cast<double>(i) + 2.5 * std::sin(2.0 * 3.14159265358979 * 2.5 * t);
            generateTexturedFrame(w, h, 0.0, dy, luma);
            stab2d.feedLumaFrame(static_cast<size_t>(i), luma.data(), w, h, w);
        }
        const auto r2d = stab2d.finalize(30.0);
        assert(r2d.valid);
        double maxStepY = 0.0;
        for (int i = 0; i + 1 < nFrames; ++i) {
            const double stepY = std::fabs(r2d.shiftYBase[static_cast<size_t>(i + 1)] - r2d.shiftYBase[static_cast<size_t>(i)]);
            maxStepY = std::max(maxStepY, stepY);
        }
        assert(maxStepY < 5.0);
    }

    std::printf("[PASS] test_calib_refiner_and_2d (CalibrationRefiner, 6-Axis Hybrid EIS, VirtualGyroEngine)\n");
    return 0;
}
