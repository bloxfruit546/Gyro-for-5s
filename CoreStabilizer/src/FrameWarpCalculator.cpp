#include "FrameWarpCalculator.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace hc {

namespace {

constexpr double kPi = 3.14159265358979323846;

Quat sampleImuOrientationAt(const std::vector<VQFImuState>& states, double t) {
    if (states.empty()) return Quat::identity();
    if (states.size() == 1) return states.front().qWC;
    if (t <= states.front().timestampSec) {
        return lie::integrateStep(states.front().qWC, states.front().omegaCam, std::max(-0.10, t - states.front().timestampSec));
    }
    if (t >= states.back().timestampSec) {
        return lie::integrateStep(states.back().qWC, states.back().omegaCam, std::min(0.10, t - states.back().timestampSec));
    }
    auto it = std::lower_bound(
        states.begin(), states.end(), t,
        [](const VQFImuState& s, double ts) { return s.timestampSec < ts; }
    );
    if (it == states.begin()) return it->qWC;
    const VQFImuState& s1 = *it;
    const VQFImuState& s0 = *(it - 1);
    const double span = s1.timestampSec - s0.timestampSec;
    if (span <= 1e-9) return s0.qWC;
    return lie::hermiteInterpolateSO3(s0.qWC, s0.omegaCam, s1.qWC, s1.omegaCam, span, (t - s0.timestampSec) / span);
}

} // namespace

void FrameWarpCalculator::computeRotationMatrix3x3(const Quat& qIn, double outR[9]) {
    qIn.normalized().toRotationMatrix(outR);
}

void FrameWarpCalculator::computeInverseHomography(
    const Quat& qCorr,
    double fx,
    double fy,
    double cx,
    double cy,
    double zoom,
    float outH[9],
    double shiftXBase,
    double shiftYBase,
    double outWidth,
    double outHeight
) {
    double R[9];
    computeRotationMatrix3x3(qCorr, R);

    const double scaleW = (outWidth > 10.0) ? (outWidth / (2.0 * std::max(1.0, cx))) : 1.0;
    const double fVirtX = fx * scaleW * std::max(1.0, zoom);
    const double fVirtY = fy * scaleW * std::max(1.0, zoom);
    const double cxV = (outWidth > 10.0) ? (0.5 * outWidth) : cx;
    const double cyV = (outHeight > 10.0) ? (0.5 * outHeight) : cy;

    const double invFxZ = 1.0 / std::max(1.0, fVirtX);
    const double invFyZ = 1.0 / std::max(1.0, fVirtY);
    const double tx = -cxV * invFxZ;
    const double ty = -cyV * invFyZ;

    double B[9];
    B[0] = R[0] * invFxZ;
    B[1] = R[1] * invFyZ;
    B[2] = R[0] * tx + R[1] * ty + R[2];

    B[3] = R[3] * invFxZ;
    B[4] = R[4] * invFyZ;
    B[5] = R[3] * tx + R[4] * ty + R[5];

    B[6] = R[6] * invFxZ;
    B[7] = R[7] * invFyZ;
    B[8] = R[6] * tx + R[7] * ty + R[8];

    double H0 = fx * B[0] + cx * B[6];
    double H1 = fx * B[1] + cx * B[7];
    double H2 = fx * B[2] + cx * B[8];

    double H3 = fy * B[3] + cy * B[6];
    double H4 = fy * B[4] + cy * B[7];
    double H5 = fy * B[5] + cy * B[8];

    const double H6 = B[6];
    const double H7 = B[7];
    const double H8 = B[8];

    if (std::fabs(shiftXBase) > 1e-6 || std::fabs(shiftYBase) > 1e-6) {
        H0 += shiftXBase * H6;
        H1 += shiftXBase * H7;
        H2 += shiftXBase * H8;

        H3 += shiftYBase * H6;
        H4 += shiftYBase * H7;
        H5 += shiftYBase * H8;
    }

    outH[0] = static_cast<float>(H0);
    outH[1] = static_cast<float>(H1);
    outH[2] = static_cast<float>(H2);

    outH[3] = static_cast<float>(H3);
    outH[4] = static_cast<float>(H4);
    outH[5] = static_cast<float>(H5);

    outH[6] = static_cast<float>(H6);
    outH[7] = static_cast<float>(H7);
    outH[8] = static_cast<float>(H8);
}

double FrameWarpCalculator::computeRequiredZoom(
    const Quat& qCorr,
    uint32_t inWidth,
    uint32_t inHeight,
    double fx,
    double fy,
    double cx,
    double cy,
    double k1,
    double k2,
    double p1,
    double p2,
    double borderMarginPx,
    double shiftXBase,
    double shiftYBase,
    uint32_t outWidth,
    uint32_t outHeight
) {
    const double inMaxU = static_cast<double>(inWidth - 1);
    const double inMaxV = static_cast<double>(inHeight - 1);
    const double oW = (outWidth > 10) ? static_cast<double>(outWidth) : static_cast<double>(inWidth);
    const double oH = (outHeight > 10) ? static_cast<double>(outHeight) : static_cast<double>(inHeight);

    std::array<std::pair<double, double>, 20> boundaryPts{};
    int idx = 0;
    for (int k = 0; k < 5; ++k) {
        const double t = static_cast<double>(k) / 5.0;
        boundaryPts[idx++] = {t * oW, 0.0};
        boundaryPts[idx++] = {oW, t * oH};
        boundaryPts[idx++] = {(1.0 - t) * oW, oH};
        boundaryPts[idx++] = {0.0, (1.0 - t) * oH};
    }

    const double minValidX = borderMarginPx;
    const double maxValidX = inMaxU - borderMarginPx;
    const double minValidY = borderMarginPx;
    const double maxValidY = inMaxV - borderMarginPx;

    auto fitsInside = [&](double z) -> bool {
        float H[9];
        computeInverseHomography(qCorr, fx, fy, cx, cy, z, H, shiftXBase, shiftYBase, oW, oH);
        for (const auto& pt : boundaryPts) {
            const double u = pt.first;
            const double v = pt.second;
            const double w = static_cast<double>(H[6]) * u + static_cast<double>(H[7]) * v + static_cast<double>(H[8]);
            if (w <= 0.25) return false;

            const double usUndist = (static_cast<double>(H[0]) * u + static_cast<double>(H[1]) * v + static_cast<double>(H[2])) / w;
            const double vsUndist = (static_cast<double>(H[3]) * u + static_cast<double>(H[4]) * v + static_cast<double>(H[5])) / w;

            const double xn = (usUndist - cx) / fx;
            const double yn = (vsUndist - cy) / fy;
            if ((xn * xn + yn * yn) >= 2.2) return false;

            double xd = xn, yd = yn;
            lie::applyBrownConrady(xn, yn, k1, k2, p1, p2, xd, yd);
            const double us = xd * fx + cx;
            const double vs = yd * fy + cy;
            if (us < minValidX || us > maxValidX || vs < minValidY || vs > maxValidY) {
                return false;
            }
        }
        return true;
    };

    if (fitsInside(1.0)) {
        return 1.0;
    }

    double lo = 1.0;
    double hi = 4.5;
    if (!fitsInside(hi)) {
        return hi;
    }
    for (int iter = 0; iter < 18; ++iter) {
        const double mid = 0.5 * (lo + hi);
        if (fitsInside(mid)) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    return hi;
}

std::vector<double> FrameWarpCalculator::lowPassFilterZoomSub1Hz(const std::vector<double>& zoomRaw, double fps) {
    const size_t n = zoomRaw.size();
    if (n < 4) return zoomRaw;
    const double fs = (fps > 1.0) ? fps : 30.0;
    const double fc = std::min(0.85, fs * 0.20);
    const double k = std::tan(kPi * fc / fs);
    const double k2 = k * k;
    const double norm = 1.0 / (1.0 + std::sqrt(2.0) * k + k2);
    const double b0 = k2 * norm;
    const double b1 = 2.0 * b0;
    const double b2 = b0;
    const double a1 = 2.0 * (k2 - 1.0) * norm;
    const double a2 = (1.0 - std::sqrt(2.0) * k + k2) * norm;

    auto biquad = [&](const std::vector<double>& x) {
        std::vector<double> y(n, x[0]);
        double x1 = x[0], x2 = x[0], y1 = x[0], y2 = x[0];
        for (size_t i = 0; i < n; ++i) {
            const double xi = x[i];
            const double yi = b0 * xi + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            y[i] = yi;
            x2 = x1; x1 = xi;
            y2 = y1; y1 = yi;
        }
        return y;
    };

    std::vector<double> fwd = biquad(zoomRaw);
    std::reverse(fwd.begin(), fwd.end());
    std::vector<double> bwd = biquad(fwd);
    std::reverse(bwd.begin(), bwd.end());
    for (double& z : bwd) {
        if (!std::isfinite(z) || z < 1.0) z = 1.0;
    }
    return bwd;
}

WarpComputationResult FrameWarpCalculator::computeAllFramesWithRollingShutter(
    const std::vector<VQFImuState>& imuStates,
    const FullClipTrajectoryResult& traj,
    const SensorFormatProfile& profile,
    double nominalFps,
    double maxZoomLimit,
    bool rollingShutterCorrection,
    bool dynamicZoomEnabled,
    const std::vector<double>* residualShiftX,
    const std::vector<double>* residualShiftY,
    EdgeFillMode edgeFillMode,
    double userBaseZoom,
    HorizonMode horizonMode,
    const std::vector<double>* residualScaleMult,
    const std::vector<double>* residualRollRad
) {
    WarpComputationResult res;
    const size_t n = traj.poses.size();
    if (n == 0) return res;

    const bool hasResidual = (residualShiftX != nullptr && residualShiftY != nullptr &&
                              residualShiftX->size() == n && residualShiftY->size() == n);
    const bool hasScale = (residualScaleMult != nullptr && residualScaleMult->size() == n);
    const bool hasResRoll = (residualRollRad != nullptr && residualRollRad->size() == n);
    auto getRawShift = [&](size_t idx) -> std::pair<double, double> {
        if (!hasResidual) return {0.0, 0.0};
        return {(*residualShiftX)[idx], (*residualShiftY)[idx]};
    };
    auto getRawRoll = [&](size_t idx) -> double {
        if (!hasResRoll) return 0.0;
        return (*residualRollRad)[idx];
    };

    const double dt = (nominalFps > 1.0) ? (1.0 / nominalFps) : (1.0 / 30.0);
    const bool useRS = rollingShutterCorrection && (std::fabs(profile.readoutTimeSec) > 1e-5) && !imuStates.empty();
    const double baseZoom = std::max(1.0, userBaseZoom);
    const double effMaxZoom = (maxZoomLimit > 1.0) ? std::max(baseZoom, maxZoomLimit * baseZoom) : 0.0;

    auto evalSliceZoom = [&](size_t i, const Quat& qSm, const std::pair<double, double>& shift, double visRollRad) -> double {
        const Quat qVisRoll = (std::fabs(visRollRad) > 1e-6)
            ? lie::expSO3(Vec3(0.0, 0.0, visRollRad))
            : Quat::identity();
        double zReq = computeRequiredZoom(
            (qVisRoll * (traj.poses[i].qRawMid.conjugate() * qSm)).normalized(),
            profile.inWidth, profile.inHeight,
            profile.fx, profile.fy, profile.cx, profile.cy,
            profile.k1, profile.k2, profile.p1, profile.p2,
            4.0, shift.first, shift.second, profile.outWidth, profile.outHeight
        );
        if (useRS) {
            const double tMid = traj.poses[i].timestampMidSec;
            const Quat qTop = sampleImuOrientationAt(imuStates, tMid - 0.5 * profile.readoutTimeSec);
            const Quat qBot = sampleImuOrientationAt(imuStates, tMid + 0.5 * profile.readoutTimeSec);
            zReq = std::max(zReq, computeRequiredZoom(
                (qVisRoll * (qTop.conjugate() * qSm)).normalized(),
                profile.inWidth, profile.inHeight,
                profile.fx, profile.fy, profile.cx, profile.cy,
                profile.k1, profile.k2, profile.p1, profile.p2,
                4.0, shift.first, shift.second, profile.outWidth, profile.outHeight
            ));
            zReq = std::max(zReq, computeRequiredZoom(
                (qVisRoll * (qBot.conjugate() * qSm)).normalized(),
                profile.inWidth, profile.inHeight,
                profile.fx, profile.fy, profile.cx, profile.cy,
                profile.k1, profile.k2, profile.p1, profile.p2,
                4.0, shift.first, shift.second, profile.outWidth, profile.outHeight
            ));
        }
        return std::max(baseZoom, zReq);
    };

    // Priority 1 & 2 (Step 1): Horizon-Preserving Iterative Trajectory Pull-back (never steals budget for 2D/6D!)
    std::vector<Quat> adjustedSmooth(n);
    std::vector<Quat> qAnchor(n);
    std::vector<Quat> qSavedTwist(n, Quat::identity());
    std::vector<double> zTwistFloor(n, baseZoom);
    const Vec3 zAxis(0.0, 0.0, 1.0);
    const bool keepHorizonRoll = (horizonMode != HorizonMode::Off);
    const std::pair<double, double> zeroShift{0.0, 0.0};

    for (size_t i = 0; i < n; ++i) {
        adjustedSmooth[i] = traj.poses[i].qSmooth;
        if (keepHorizonRoll) {
            const Quat qCorrFull = (traj.poses[i].qRawMid.conjugate() * adjustedSmooth[i]).normalized();
            Quat qSw, qTw;
            lie::decomposeSwingTwist(qCorrFull, zAxis, qSw, qTw);
            qSavedTwist[i] = qTw;
            qAnchor[i] = (traj.poses[i].qRawMid * qTw).normalized();
            zTwistFloor[i] = evalSliceZoom(i, qAnchor[i], zeroShift, 0.0);
        } else {
            qAnchor[i] = traj.poses[i].qRawMid;
            zTwistFloor[i] = baseZoom;
        }
    }

    if (effMaxZoom > 1.0) {
        std::vector<double> pullFactor(n, 1.0);
        bool anyPull = false;
        for (size_t i = 0; i < n; ++i) {
            const double zReq = evalSliceZoom(i, adjustedSmooth[i], zeroShift, 0.0);
            const double effFrameCap = std::min(2.55, std::max(effMaxZoom, zTwistFloor[i] * 1.14));
            if (zReq > effFrameCap) {
                anyPull = true;
                double lo = 0.0, hi = 1.0;
                for (int iter = 0; iter < 12; ++iter) {
                    const double mid = 0.5 * (lo + hi);
                    const Quat qTest = Quat::slerp(qAnchor[i], adjustedSmooth[i], mid);
                    if (evalSliceZoom(i, qTest, zeroShift, 0.0) <= effFrameCap) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                pullFactor[i] = lo;
            }
        }
        if (anyPull) {
            const double alphaPull = std::exp(-dt / 0.50);
            for (size_t i = 1; i < n; ++i) {
                pullFactor[i] = std::min(pullFactor[i], alphaPull * pullFactor[i - 1] + (1.0 - alphaPull) * pullFactor[i]);
            }
            for (size_t i = n - 1; i > 0; --i) {
                const size_t idx = i - 1;
                pullFactor[idx] = std::min(pullFactor[idx], alphaPull * pullFactor[idx + 1] + (1.0 - alphaPull) * pullFactor[idx]);
            }

            std::vector<double> vx(n, 0.0), vy(n, 0.0), vz(n, 0.0);
            for (size_t i = 0; i < n; ++i) {
                if (pullFactor[i] < 0.9999) {
                    const Vec3 vPull = lie::logSO3((adjustedSmooth[i].conjugate() * qAnchor[i]).normalized());
                    const double pull = 1.0 - pullFactor[i];
                    vx[i] = vPull.x * pull;
                    vy[i] = vPull.y * pull;
                    vz[i] = vPull.z * pull;
                }
            }
            const double sigma = 8.0;
            const int kRad = 16;
            std::vector<double> sx(n, 0.0), sy(n, 0.0), sz(n, 0.0);
            for (size_t i = 0; i < n; ++i) {
                double wSum = 0.0;
                double ax = 0.0, ay = 0.0, az = 0.0;
                for (int k = -kRad; k <= kRad; ++k) {
                    const int idx = std::min(static_cast<int>(n) - 1, std::max(0, static_cast<int>(i) + k));
                    const double w = std::exp(-0.5 * static_cast<double>(k * k) / (sigma * sigma));
                    ax += vx[static_cast<size_t>(idx)] * w;
                    ay += vy[static_cast<size_t>(idx)] * w;
                    az += vz[static_cast<size_t>(idx)] * w;
                    wSum += w;
                }
                const double invW = 1.0 / std::max(wSum, 1e-9);
                sx[i] = ax * invW; sy[i] = ay * invW; sz[i] = az * invW;
            }
            for (size_t i = 0; i < n; ++i) {
                Quat qPulled = (adjustedSmooth[i] * lie::expSO3(Vec3(sx[i], sy[i], sz[i]))).normalized();
                if (keepHorizonRoll) {
                    const Quat qCorrCur = (traj.poses[i].qRawMid.conjugate() * qPulled).normalized();
                    Quat qSwCur, qTwCur;
                    lie::decomposeSwingTwist(qCorrCur, zAxis, qSwCur, qTwCur);
                    qPulled = (traj.poses[i].qRawMid * qSwCur * qSavedTwist[i]).normalized();
                }
                adjustedSmooth[i] = qPulled;
            }
        }
    }

    // Priority 3 (Step 1B): Adaptive 2D/6D Residual Yielding within zoom budget
    std::vector<double> appliedShiftX(n, 0.0), appliedShiftY(n, 0.0), appliedRoll(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        const auto s = getRawShift(i);
        appliedShiftX[i] = s.first;
        appliedShiftY[i] = s.second;
        appliedRoll[i] = getRawRoll(i);
    }

    if (effMaxZoom > 1.0 && (hasResidual || hasResRoll)) {
        std::vector<double> resGain(n, 1.0);
        bool anyYield = false;
        for (size_t i = 0; i < n; ++i) {
            const double sx = appliedShiftX[i];
            const double sy = appliedShiftY[i];
            const double rr = appliedRoll[i];
            if (std::fabs(sx) < 1e-6 && std::fabs(sy) < 1e-6 && std::fabs(rr) < 1e-7) continue;

            const double effFrameCap = std::min(2.55, std::max(effMaxZoom, zTwistFloor[i] * 1.14));
            if (evalSliceZoom(i, adjustedSmooth[i], {sx, sy}, rr) > effFrameCap) {
                anyYield = true;
                double lo = 0.0, hi = 1.0;
                for (int iter = 0; iter < 10; ++iter) {
                    const double mid = 0.5 * (lo + hi);
                    if (evalSliceZoom(i, adjustedSmooth[i], {sx * mid, sy * mid}, rr * mid) <= effFrameCap) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                resGain[i] = lo;
            }
        }
        if (anyYield) {
            const double alphaYield = std::exp(-dt / 0.25);
            for (size_t i = 1; i < n; ++i) {
                resGain[i] = std::min(resGain[i], alphaYield * resGain[i - 1] + (1.0 - alphaYield) * resGain[i]);
            }
            for (size_t i = n - 1; i > 0; --i) {
                const size_t idx = i - 1;
                resGain[idx] = std::min(resGain[idx], alphaYield * resGain[idx + 1] + (1.0 - alphaYield) * resGain[idx]);
            }
            for (size_t i = 0; i < n; ++i) {
                appliedShiftX[i] *= resGain[i];
                appliedShiftY[i] *= resGain[i];
                appliedRoll[i] *= resGain[i];
            }
        }
    }

    // Step 2: Minimum safe zoom per frame across all RS slices & 6-axis shifts + Z-scale headroom
    std::vector<double> zMin(n, baseZoom);
    std::vector<double> effScaleMult(n, 1.0);
    std::vector<double> zMinForEnvelope(n, baseZoom);
    for (size_t i = 0; i < n; ++i) {
        zMin[i] = evalSliceZoom(i, adjustedSmooth[i], {appliedShiftX[i], appliedShiftY[i]}, appliedRoll[i]);
        double s = hasScale ? std::min(1.020, std::max(0.980, (*residualScaleMult)[i])) : 1.0;
        if (effMaxZoom > 1.0 && s < 1.0) {
            const double effFrameCap = std::min(2.55, std::max(effMaxZoom, zTwistFloor[i] * 1.14));
            if (zMin[i] / s > effFrameCap) {
                s = std::min(1.0, zMin[i] / std::max(zMin[i], effFrameCap));
            }
        }
        effScaleMult[i] = s;
        zMinForEnvelope[i] = std::max(baseZoom, zMin[i] / effScaleMult[i]);
    }

    // Step 3: Cinema Anti-Spike Dynamic Zoom OR Fixed Crop (0% breathing) on zMinForEnvelope
    std::vector<double> zSmooth = zMinForEnvelope;
    if (dynamicZoomEnabled) {
        const double effFps = (nominalFps > 1.0) ? nominalFps : 30.0;
        const int holdFrames = std::max(6, static_cast<int>(std::round(1.20 * effFps)));
        const int attackFrames = std::max(8, static_cast<int>(std::round(1.40 * effFps)));

        std::vector<double> sortedEnv = zMinForEnvelope;
        std::sort(sortedEnv.begin(), sortedEnv.end());
        const double zP80 = sortedEnv[static_cast<size_t>(0.80 * static_cast<double>(n - 1))];
        const double zP65 = sortedEnv[static_cast<size_t>(0.65 * static_cast<double>(n - 1))];
        const double clipDurSec = static_cast<double>(n) * dt;
        const double floorTarget = (clipDurSec <= 15.0) ? (zP80 * 0.96) : (zP65 * 0.94);
        const double zFloor = std::max(baseZoom, floorTarget);

        std::vector<double> zMinEnvFloored(n, zFloor);
        for (size_t i = 0; i < n; ++i) {
            zMinEnvFloored[i] = std::max(zFloor, zMinForEnvelope[i]);
        }

        std::vector<double> zHold(n, zFloor);
        for (size_t i = 0; i < n; ++i) {
            const int kLo = std::max(0, static_cast<int>(i) - holdFrames);
            double peak = zMinEnvFloored[i];
            for (int k = kLo; k <= static_cast<int>(i); ++k) {
                peak = std::max(peak, zMinEnvFloored[static_cast<size_t>(k)]);
            }
            zHold[i] = peak;
        }

        const double alphaRel = std::exp(-dt / 3.50);
        const double maxDropPerFrame = 0.04 * dt;
        std::vector<double> zRel(n, zFloor);
        zRel[0] = zHold[0];
        for (size_t i = 1; i < n; ++i) {
            if (zHold[i] >= zRel[i - 1]) {
                zRel[i] = zHold[i];
            } else {
                const double expTarget = alphaRel * zRel[i - 1] + (1.0 - alphaRel) * zHold[i];
                const double rateCapped = std::max(zHold[i], zRel[i - 1] - maxDropPerFrame);
                zRel[i] = std::max(zHold[i], std::max(expTarget, rateCapped));
            }
        }

        zSmooth = zRel;
        for (size_t i = 0; i < n; ++i) {
            const int kHi = std::min(static_cast<int>(n) - 1, static_cast<int>(i) + attackFrames);
            double zMax = zRel[i];
            for (int k = static_cast<int>(i) + 1; k <= kHi; ++k) {
                const double u = static_cast<double>(k - static_cast<int>(i)) / static_cast<double>(attackFrames + 1);
                const double w = 0.5 * (1.0 + std::cos(kPi * u));
                const double cand = zFloor + w * std::max(0.0, zRel[static_cast<size_t>(k)] - zFloor);
                zMax = std::max(zMax, cand);
            }
            zSmooth[i] = std::max(zMinEnvFloored[i], zMax);
        }

        for (int pass = 0; pass < 2; ++pass) {
            std::vector<double> zPolished = zSmooth;
            for (size_t i = 1; i + 1 < n; ++i) {
                const double val = 0.25 * zSmooth[i - 1] + 0.50 * zSmooth[i] + 0.25 * zSmooth[i + 1];
                zPolished[i] = std::max(zMinForEnvelope[i], val);
            }
            zSmooth = std::move(zPolished);
        }
    } else {
        double staticMax = baseZoom;
        for (double z : zMinForEnvelope) {
            staticMax = std::max(staticMax, z);
        }
        std::fill(zSmooth.begin(), zSmooth.end(), staticMax);
    }

    // Step 4: Build 64-slice LUTs, NEVER clamping zFinal below zMin[i] unless edgeFillMode != StandardCrop
    res.packets.resize(n);
    res.frameLUTs.resize(n);
    res.minZoom = 1e9;
    res.maxZoom = 0.0;
    double sumZoom = 0.0;
    std::vector<double> finalZooms(n, 1.0);

    for (size_t i = 0; i < n; ++i) {
        const double shiftX = appliedShiftX[i];
        const double shiftY = appliedShiftY[i];
        const double visRoll = appliedRoll[i];
        const Quat qVisRoll = (std::fabs(visRoll) > 1e-6)
            ? lie::expSO3(Vec3(0.0, 0.0, visRoll))
            : Quat::identity();

        double zFinal = zSmooth[i] * effScaleMult[i];
        if (edgeFillMode == EdgeFillMode::StandardCrop || edgeFillMode == EdgeFillMode::MirrorEdge) {
            // Strict zero-black-corner guarantee: never clamp below zMin[i]
            zFinal = std::max(zMin[i], zFinal);
        } else {
            // TemporalFullFrame: allow at most 3.5% temporal edge recovery when angular speed < 1.2 rad/s
            // and 2D translational shift <= 15 px, while NEVER clipping horizon roll zoom floor
            const double omegaFrame = (i > 0)
                ? (lie::geodesicAngle(traj.poses[i - 1].qRawMid, traj.poses[i].qRawMid) / std::max(dt, 1e-4))
                : 0.0;
            const double safeTemporalFloor = (omegaFrame >= 1.2 || std::hypot(shiftX, shiftY) > 15.0)
                ? zMin[i]
                : std::max(baseZoom, std::max(zTwistFloor[i], zMin[i] * 0.965));
            if (effMaxZoom > 1.0) {
                zFinal = std::min(zFinal, std::max(effMaxZoom, safeTemporalFloor));
            }
            zFinal = std::max(safeTemporalFloor, zFinal);
        }
        finalZooms[i] = zFinal;

        const Quat qCorrMid = (qVisRoll * (traj.poses[i].qRawMid.conjugate() * adjustedSmooth[i])).normalized();
        HCWarpMatrixPacket pkt{};
        computeInverseHomography(
            qCorrMid, profile.fx, profile.fy, profile.cx, profile.cy, zFinal, pkt.m,
            shiftX, shiftY,
            static_cast<double>(profile.outWidth), static_cast<double>(profile.outHeight)
        );
        pkt.zoomUsed = static_cast<float>(zFinal);
        res.packets[i] = pkt;

        HCWarpFrameLUT lut{};
        lut.zoomUsed = static_cast<float>(zFinal);
        for (int s = 0; s < kWarpRollingShutterSlices; ++s) {
            if (useRS) {
                const double frac = (static_cast<double>(s) / static_cast<double>(kWarpRollingShutterSlices - 1)) - 0.5;
                const double tRow = traj.poses[i].timestampMidSec + frac * profile.readoutTimeSec;
                const Quat qRawRow = sampleImuOrientationAt(imuStates, tRow);
                const Quat qCorrRow = (qVisRoll * (qRawRow.conjugate() * adjustedSmooth[i])).normalized();
                computeInverseHomography(
                    qCorrRow, profile.fx, profile.fy, profile.cx, profile.cy, zFinal, lut.sliceH[s],
                    shiftX, shiftY,
                    static_cast<double>(profile.outWidth), static_cast<double>(profile.outHeight)
                );
            } else {
                std::copy(std::begin(pkt.m), std::end(pkt.m), std::begin(lut.sliceH[s]));
            }
        }
        res.frameLUTs[i] = lut;

        res.minZoom = std::min(res.minZoom, zFinal);
        res.maxZoom = std::max(res.maxZoom, zFinal);
        sumZoom += zFinal;
    }

    res.sub1HzZoomCurve = lowPassFilterZoomSub1Hz(finalZooms, nominalFps);
    res.adjustedSmoothQuats = std::move(adjustedSmooth);
    res.appliedShiftX = std::move(appliedShiftX);
    res.appliedShiftY = std::move(appliedShiftY);
    res.appliedResRollRad = std::move(appliedRoll);
    res.avgZoom = sumZoom / static_cast<double>(n);
    return res;
}

StillPhotoWarpResult FrameWarpCalculator::computeStillPhotoWarp(
    const SensorFormatProfile& profile,
    const Quat& qWCAtExposure,
    const Vec3& worldGravityDown,
    int quadrantDeg,
    HorizonMode horizonMode,
    double horizonTiltOffsetDeg,
    double userZoomFactor
) {
    StillPhotoWarpResult res;
    const int normQuad = ((quadrantDeg % 360) + 360) % 360;
    res.targetOutputQuadrantDeg = normQuad;
    res.mirrorOutputHoriz = profile.isFrontCamera;

    const bool isPortrait = (normQuad == 90 || normQuad == 270);
    const uint32_t outW = (profile.outWidth > 0) ? profile.outWidth : profile.inWidth;
    const uint32_t outH = (profile.outHeight > 0) ? profile.outHeight : profile.inHeight;
    res.targetOutWidth = isPortrait ? outH : outW;
    res.targetOutHeight = isPortrait ? outW : outH;

    Quat qTarget = qWCAtExposure;
    if (horizonMode != HorizonMode::Off) {
        const double tiltRad = horizonTiltOffsetDeg * (kPi / 180.0);
        const Quat qHorFull = lie::computeHorizonLockedQuat(qWCAtExposure, worldGravityDown, normQuad, tiltRad, 0.985);
        if (horizonMode == HorizonMode::Lock360) {
            qTarget = qHorFull;
        } else {
            qTarget = lie::computeLevel45Quat(qWCAtExposure, qHorFull, 1.0);
        }
    }

    const Quat qCorr = (qWCAtExposure.conjugate() * qTarget).normalized();
    const double zReq = computeRequiredZoom(
        qCorr,
        profile.inWidth, profile.inHeight,
        profile.fx, profile.fy, profile.cx, profile.cy,
        profile.k1, profile.k2, profile.p1, profile.p2,
        4.0, 0.0, 0.0,
        outW, outH
    );
    const double zFinal = std::max(zReq, std::max(1.0, userZoomFactor));
    res.zoomUsed = zFinal;
    res.rollCorrectedDeg = lie::computeRollErrorDeg(qWCAtExposure, worldGravityDown, normQuad);

    float baseH[9];
    computeInverseHomography(
        qCorr, profile.fx, profile.fy, profile.cx, profile.cy, zFinal, baseH,
        0.0, 0.0, static_cast<double>(outW), static_cast<double>(outH)
    );
    for (int s = 0; s < kWarpRollingShutterSlices; ++s) {
        std::copy(std::begin(baseH), std::end(baseH), std::begin(res.sliceH[s]));
    }
    return res;
}

} // namespace hc
