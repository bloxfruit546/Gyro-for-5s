#include "LookaheadTrajectorySolver.hpp"
#include "ConstrainedPathOptimizer.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace hc {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;

void smoothScalarGaussian(std::vector<double>& vals, double sigma) {
    const size_t n = vals.size();
    if (n < 3 || sigma <= 0.15) return;
    const int rad = std::max(1, static_cast<int>(std::ceil(2.5 * sigma)));
    std::vector<double> kernel(static_cast<size_t>(2 * rad + 1));
    double wSum = 0.0;
    for (int k = -rad; k <= rad; ++k) {
        const double w = std::exp(-0.5 * (static_cast<double>(k * k)) / (sigma * sigma));
        kernel[static_cast<size_t>(k + rad)] = w;
        wSum += w;
    }
    for (double& w : kernel) w /= wSum;

    std::vector<double> out(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        double acc = 0.0;
        double normW = 0.0;
        for (int k = -rad; k <= rad; ++k) {
            const int idx = std::min(static_cast<int>(n) - 1, std::max(0, static_cast<int>(i) + k));
            const double w = kernel[static_cast<size_t>(k + rad)];
            acc += vals[static_cast<size_t>(idx)] * w;
            normW += w;
        }
        out[i] = acc / std::max(normW, 1e-9);
    }
    vals = std::move(out);
}

void zeroPhaseButterworth2nd(std::vector<double>& vals, double fps, double fc) {
    const size_t n = vals.size();
    if (n < 6 || fps <= 2.2 * fc) return;
    const double w0 = 2.0 * kPi * fc / fps;
    const double cosW0 = std::cos(w0);
    const double sinW0 = std::sin(w0);
    const double alpha = sinW0 / std::sqrt(2.0);
    const double a0 = 1.0 + alpha;
    const double b0 = ((1.0 - cosW0) * 0.5) / a0;
    const double b1 = (1.0 - cosW0) / a0;
    const double b2 = b0;
    const double a1 = (-2.0 * cosW0) / a0;
    const double a2 = (1.0 - alpha) / a0;

    auto pass = [&](bool rev) {
        auto get = [&](size_t i) { return rev ? vals[n - 1 - i] : vals[i]; };
        auto set = [&](size_t i, double v) {
            if (rev) vals[n - 1 - i] = v;
            else vals[i] = v;
        };
        double x1 = get(0), x2 = get(0);
        double y1 = get(0), y2 = get(0);
        for (size_t i = 0; i < n; ++i) {
            const double x0 = get(i);
            const double y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            set(i, y0);
            x2 = x1; x1 = x0;
            y2 = y1; y1 = y0;
        }
    };
    pass(false);
    pass(true);
}

Quat sampleImuListAt(const std::vector<VQFImuState>& states, double t) {
    if (states.empty()) return Quat::identity();
    if (states.size() == 1) return states.front().qWC;
    if (t <= states.front().timestampSec) {
        const double dt = std::max(-0.10, t - states.front().timestampSec);
        return lie::integrateStep(states.front().qWC, states.front().omegaCam, dt);
    }
    if (t >= states.back().timestampSec) {
        const double dt = std::min(0.10, t - states.back().timestampSec);
        return lie::integrateStep(states.back().qWC, states.back().omegaCam, dt);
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

Quat applyHorizonConstraint(const Quat& qSmooth, const TrajectorySolveConfig& cfg) {
    if (cfg.horizonMode == HorizonMode::Off || cfg.horizonAmount <= 1e-4) {
        return qSmooth;
    }
    const double tiltRad = cfg.horizonTiltOffsetDeg * kDeg2Rad;
    const Quat qLocked = lie::computeHorizonLockedQuat(
        qSmooth, VQFEstimator::worldGravityDown(), cfg.screenQuadrantDeg, tiltRad
    );
    if (cfg.horizonMode == HorizonMode::Lock360) {
        return (cfg.horizonAmount >= 0.999) ? qLocked : Quat::slerp(qSmooth, qLocked, cfg.horizonAmount);
    }

    // Level45: smooth C1 tilt leveling with continuous release past +-65..115 deg (zero +-180 wrap jump)
    return lie::computeLevel45Quat(qSmooth, qLocked, cfg.horizonAmount);
}

void smoothTrajectorySO3(
    const std::vector<Quat>& rawQuats,
    double fps,
    const TrajectorySolveConfig& cfg,
    std::vector<Quat>& outSmooth
) {
    const size_t n = rawQuats.size();
    outSmooth = rawQuats;
    if (n < 3 || cfg.smoothness <= 1e-4) {
        for (size_t i = 0; i < n; ++i) {
            outSmooth[i] = applyHorizonConstraint(outSmooth[i], cfg);
        }
        return;
    }

    const double dt = 1.0 / std::max(1.0, fps);
    const int rad = std::max(2, static_cast<int>(std::round(0.45 * fps)));
    std::vector<double> stepAng(n, 0.0);
    for (size_t i = 1; i < n; ++i) {
        stepAng[i] = lie::geodesicAngle(rawQuats[i - 1], rawQuats[i]);
    }

    std::vector<double> panWeight(n, 0.0);
    for (size_t i = 0; i < n; ++i) {
        const size_t lo = static_cast<size_t>(std::max(0, static_cast<int>(i) - rad));
        const size_t hi = static_cast<size_t>(std::min(static_cast<int>(n) - 1, static_cast<int>(i) + rad));
        double pathLen = 0.0;
        for (size_t k = lo + 1; k <= hi; ++k) pathLen += stepAng[k];
        const double netDisp = lie::geodesicAngle(rawQuats[lo], rawQuats[hi]);
        const double ratio = netDisp / (pathLen + 1e-4);
        const double omegaNet = netDisp / std::max(1e-4, static_cast<double>(hi - lo) * dt);
        const double dirWeight = std::min(1.0, std::max(0.0, (ratio - 0.68) / 0.24));
        const double speedWeight = std::min(1.0, omegaNet / 0.45);
        panWeight[i] = dirWeight * speedWeight;
    }
    smoothScalarGaussian(panWeight, 3.0);

    const double s = std::min(1.0, std::max(0.0, cfg.smoothness));
    const double tauMax = 0.12 + 2.4 * s * s + (s > 0.70 ? 2.2 * std::pow((s - 0.70) / 0.30, 1.35) : 0.0);
    const double tauMin = 0.24;

    // Two-pass zero-phase geodesic velocity-damped smoothing
    std::vector<Quat> fwd(n);
    std::vector<Quat> bwd(n);
    std::vector<Quat> cur = rawQuats;
    for (int pass = 0; pass < 2; ++pass) {
        fwd[0] = cur[0];
        for (size_t i = 1; i < n; ++i) {
            const double tau = std::max(tauMin, tauMax / (1.0 + 4.5 * cfg.velocityDamping * panWeight[i]));
            const double alpha = std::exp(-dt / tau);
            fwd[i] = Quat::slerp(cur[i], fwd[i - 1], alpha);
        }
        bwd[n - 1] = fwd[n - 1];
        for (size_t i = n - 1; i > 0; --i) {
            const size_t idx = i - 1;
            const double tau = std::max(tauMin, tauMax / (1.0 + 4.5 * cfg.velocityDamping * panWeight[idx]));
            const double alpha = std::exp(-dt / tau);
            bwd[idx] = Quat::slerp(fwd[idx], bwd[idx + 1], alpha);
        }
        cur = bwd;
    }

    // Lie-algebra Gaussian polish (sigma = 2.0 frames) to eliminate >2Hz residual & minimize jerk
    const int kRad = 5;
    const double sigma = 2.0;
    double gw[11];
    double gwSum = 0.0;
    for (int k = -kRad; k <= kRad; ++k) {
        gw[k + kRad] = std::exp(-0.5 * static_cast<double>(k * k) / (sigma * sigma));
        gwSum += gw[k + kRad];
    }
    for (double& w : gw) w /= gwSum;

    outSmooth.resize(n);
    for (size_t i = 0; i < n; ++i) {
        const Quat& qC = cur[i];
        Vec3 rAvg(0.0, 0.0, 0.0);
        double wAcc = 0.0;
        for (int k = -kRad; k <= kRad; ++k) {
            const int idx = std::min(static_cast<int>(n) - 1, std::max(0, static_cast<int>(i) + k));
            const double w = gw[k + kRad];
            rAvg = rAvg + lie::logSO3(qC.conjugate() * cur[static_cast<size_t>(idx)]) * w;
            wAcc += w;
        }
        const Quat qPolished = (qC * lie::expSO3(rAvg * (1.0 / std::max(wAcc, 1e-9)))).normalized();
        outSmooth[i] = applyHorizonConstraint(qPolished, cfg);
    }
}

} // namespace

double LookaheadTrajectorySolver::computeRequiredZoom(
    const Quat& qCorr,
    const SensorFormatProfile& profile,
    double borderMarginPx
) {
    double R[9];
    qCorr.toRotationMatrix(R);

    const double outW = static_cast<double>(profile.outWidth);
    const double outH = static_cast<double>(profile.outHeight);
    const double inW = static_cast<double>(profile.inWidth);
    const double inH = static_cast<double>(profile.inHeight);

    const double minValidX = borderMarginPx;
    const double maxValidX = inW - 1.0 - borderMarginPx;
    const double minValidY = borderMarginPx;
    const double maxValidY = inH - 1.0 - borderMarginPx;

    // Virtual output intrinsics aligned with aspect-matched focal length
    const double fVirt = profile.fx * (outW / inW);
    const double cxVirt = 0.5 * outW;
    const double cyVirt = 0.5 * outH;

    std::array<std::pair<double, double>, 16> pts{};
    int idx = 0;
    for (int k = 0; k < 4; ++k) {
        const double t = static_cast<double>(k) / 4.0;
        pts[idx++] = {t * (outW - 1.0), 0.0};
        pts[idx++] = {outW - 1.0, t * (outH - 1.0)};
        pts[idx++] = {(1.0 - t) * (outW - 1.0), outH - 1.0};
        pts[idx++] = {0.0, (1.0 - t) * (outH - 1.0)};
    }

    auto fits = [&](double z) -> bool {
        const double invFZ = 1.0 / (fVirt * z);
        for (const auto& pt : pts) {
            const double xV = (pt.first - cxVirt) * invFZ;
            const double yV = (pt.second - cyVirt) * invFZ;
            const double rx = R[0] * xV + R[1] * yV + R[2];
            const double ry = R[3] * xV + R[4] * yV + R[5];
            const double rz = R[6] * xV + R[7] * yV + R[8];
            if (rz <= 0.25) return false;
            const double xn = rx / rz;
            const double yn = ry / rz;
            const double r2 = xn * xn + yn * yn;
            if (r2 >= 2.2) return false;
            double xd = xn, yd = yn;
            lie::applyBrownConrady(xn, yn, profile.k1, profile.k2, profile.p1, profile.p2, xd, yd);
            const double us = xd * profile.fx + profile.cx;
            const double vs = yd * profile.fy + profile.cy;
            if (us < minValidX || us > maxValidX || vs < minValidY || vs > maxValidY) {
                return false;
            }
        }
        return true;
    };

    if (fits(1.0)) return 1.0;
    double lo = 1.0;
    double hi = 4.0;
    if (!fits(hi)) return hi;
    for (int it = 0; it < 16; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (fits(mid)) hi = mid;
        else lo = mid;
    }
    return hi;
}

double LookaheadTrajectorySolver::computeRequiredZoomWithRS(
    const Quat& qRawTop,
    const Quat& qRawMid,
    const Quat& qRawBot,
    const Quat& qSmooth,
    const SensorFormatProfile& profile,
    bool rollingShutterCorrection
) {
    double z = computeRequiredZoom((qRawMid.conjugate() * qSmooth).normalized(), profile, 4.0);
    if (rollingShutterCorrection && std::fabs(profile.readoutTimeSec) > 1e-5) {
        z = std::max(z, computeRequiredZoom((qRawTop.conjugate() * qSmooth).normalized(), profile, 4.0));
        z = std::max(z, computeRequiredZoom((qRawBot.conjugate() * qSmooth).normalized(), profile, 4.0));
    }
    return z;
}

Quat LookaheadTrajectorySolver::solveLivePreviewPose(
    const VQFEstimator& vqf,
    double frameMidSec,
    const TrajectorySolveConfig& config,
    Quat& ioPrevPreviewQuat,
    bool& ioHasPrev
) {
    const Quat qRaw = vqf.sampleOrientationAt(frameMidSec + config.timeOffsetMs * 0.001);
    const double alpha = ioHasPrev ? std::exp(-(1.0 / 30.0) / std::max(0.06, 0.25 * config.smoothness)) : 0.0;
    const Quat qSm = ioHasPrev ? Quat::slerp(qRaw, ioPrevPreviewQuat, alpha) : qRaw;
    ioPrevPreviewQuat = qSm;
    ioHasPrev = true;
    return applyHorizonConstraint(qSm, config);
}

SolvedFramePose LookaheadTrajectorySolver::solveLookaheadWindowFrame(
    const VQFEstimator& vqf,
    const std::vector<double>& windowFrameMidTs,
    size_t targetIdx,
    const SensorFormatProfile& profile,
    const TrajectorySolveConfig& config,
    double prevZoomUsed
) {
    SolvedFramePose pose;
    if (windowFrameMidTs.empty() || targetIdx >= windowFrameMidTs.size()) {
        return pose;
    }

    const size_t n = windowFrameMidTs.size();
    const double offSec = config.timeOffsetMs * 0.001;
    std::vector<Quat> rawQ(n);
    for (size_t i = 0; i < n; ++i) {
        rawQ[i] = vqf.sampleOrientationAt(windowFrameMidTs[i] + offSec);
    }

    std::vector<Quat> smoothQ;
    smoothTrajectorySO3(rawQ, profile.nominalFps, config, smoothQ);

    const double tMid = windowFrameMidTs[targetIdx] + offSec;
    pose.timestampMidSec = tMid;
    pose.qRawMid = rawQ[targetIdx];
    Quat qTarget = smoothQ[targetIdx];

    // Predictive zoom scan across future frames in window
    double futureMaxZoom = 1.0;
    for (size_t i = targetIdx; i < n; ++i) {
        const double t = windowFrameMidTs[i] + offSec;
        const Quat qTop = vqf.sampleOrientationAt(t - 0.5 * profile.readoutTimeSec);
        const Quat qBot = vqf.sampleOrientationAt(t + 0.5 * profile.readoutTimeSec);
        const double z = computeRequiredZoomWithRS(
            qTop, rawQ[i], qBot, smoothQ[i], profile, config.rollingShutterCorrection
        );
        futureMaxZoom = std::max(futureMaxZoom, z);
    }

    const Quat qTopT = vqf.sampleOrientationAt(tMid - 0.5 * profile.readoutTimeSec);
    const Quat qBotT = vqf.sampleOrientationAt(tMid + 0.5 * profile.readoutTimeSec);
    const double zNeededNow = computeRequiredZoomWithRS(
        qTopT, rawQ[targetIdx], qBotT, qTarget, profile, config.rollingShutterCorrection
    );

    const bool hasCap = (config.maxZoomCap > 1.001);
    const double cap = hasCap ? config.maxZoomCap : 3.5;

    if (zNeededNow > cap) {
        double lo = 0.0, hi = 1.0;
        for (int it = 0; it < 12; ++it) {
            const double mid = 0.5 * (lo + hi);
            const Quat qTest = applyHorizonConstraint(Quat::slerp(rawQ[targetIdx], qTarget, mid), config);
            if (computeRequiredZoomWithRS(qTopT, rawQ[targetIdx], qBotT, qTest, profile, config.rollingShutterCorrection) <= cap) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        qTarget = applyHorizonConstraint(Quat::slerp(rawQ[targetIdx], qTarget, lo), config);
        pose.zoomUsed = cap;
    } else if (config.autoBoostZoom) {
        const double desiredZoom = std::min(cap, futureMaxZoom);
        const double dt = 1.0 / std::max(1.0, profile.nominalFps);
        const double alphaZ = (desiredZoom > prevZoomUsed) ? std::exp(-dt / 0.22) : std::exp(-dt / 2.0);
        pose.zoomUsed = std::max(zNeededNow, alphaZ * prevZoomUsed + (1.0 - alphaZ) * desiredZoom);
        pose.zoomUsed = std::min(cap, pose.zoomUsed);
    } else {
        pose.zoomUsed = std::max(zNeededNow, cap);
    }

    pose.qSmooth = qTarget;
    pose.horizonRollErrorDeg = std::fabs(
        lie::computeRollErrorDeg(qTarget, VQFEstimator::worldGravityDown(), config.screenQuadrantDeg)
    );
    return pose;
}

FullClipTrajectoryResult LookaheadTrajectorySolver::solveFullClip(
    const std::vector<VQFImuState>& imuStates,
    const std::vector<double>& frameMidTimestampsSec,
    const SensorFormatProfile& profile,
    const TrajectorySolveConfig& config
) {
    FullClipTrajectoryResult res;
    const size_t n = frameMidTimestampsSec.size();
    if (n == 0 || imuStates.empty()) {
        return res;
    }

    const double offSec = config.timeOffsetMs * 0.001;
    std::vector<Quat> rawQ(n);
    std::vector<Quat> rawTop(n);
    std::vector<Quat> rawBot(n);
    for (size_t i = 0; i < n; ++i) {
        const double tMid = frameMidTimestampsSec[i] + offSec;
        rawQ[i] = sampleImuListAt(imuStates, tMid);
        rawTop[i] = sampleImuListAt(imuStates, tMid - 0.5 * profile.readoutTimeSec);
        rawBot[i] = sampleImuListAt(imuStates, tMid + 0.5 * profile.readoutTimeSec);
    }

    std::vector<Quat> smoothQ;
    bool usedL1 = false;
    if (config.useL1OptimalPath && n >= 8) {
        std::vector<double> shiftedTs(n);
        for (size_t i = 0; i < n; ++i) {
            shiftedTs[i] = frameMidTimestampsSec[i] + offSec;
        }
        ConstrainedPathInput cpIn;
        cpIn.imuStates = &imuStates;
        cpIn.rawFrameQuats = &rawQ;
        cpIn.frameTimestampsSec = &shiftedTs;
        cpIn.profile = profile;
        cpIn.nominalFps = profile.nominalFps;
        cpIn.detectedQuadrantDeg = config.screenQuadrantDeg;
        ConstrainedPathResult cpRes = ConstrainedPathOptimizer::solve(cpIn, config);
        if (cpRes.valid && cpRes.smoothFrameQuats.size() == n) {
            smoothQ = std::move(cpRes.smoothFrameQuats);
            usedL1 = true;
        }
    }
    if (!usedL1) {
        smoothTrajectorySO3(rawQ, profile.nominalFps, config, smoothQ);
    }

    // Smooth C-infinity Boundary Pullback when maxZoomCap is active (pulls pitch/yaw toward horizon-locked qHorRaw)
    std::vector<Quat> qHorRaw(n);
    std::vector<double> zHorFloor(n, 1.0);
    for (size_t i = 0; i < n; ++i) {
        qHorRaw[i] = applyHorizonConstraint(rawQ[i], config);
        zHorFloor[i] = computeRequiredZoomWithRS(
            rawTop[i], rawQ[i], rawBot[i], qHorRaw[i], profile, config.rollingShutterCorrection
        );
    }

    const double baseUserZoom = std::max(1.0, config.userBaseZoom);
    const bool hasCap = (config.maxZoomCap > 1.001);
    if (hasCap && !usedL1) {
        std::vector<double> rRaw(n, 1.0);
        bool anyExceed = false;
        for (size_t i = 0; i < n; ++i) {
            const double effCap = std::min(2.35, std::max(config.maxZoomCap, zHorFloor[i] * 1.015));
            const double zReq = computeRequiredZoomWithRS(
                rawTop[i], rawQ[i], rawBot[i], smoothQ[i], profile, config.rollingShutterCorrection
            );
            if (zReq > effCap) {
                anyExceed = true;
                double lo = 0.0, hi = 1.0;
                for (int it = 0; it < 12; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    const Quat qTest = applyHorizonConstraint(Quat::slerp(qHorRaw[i], smoothQ[i], mid), config);
                    if (computeRequiredZoomWithRS(rawTop[i], rawQ[i], rawBot[i], qTest, profile, config.rollingShutterCorrection) <= effCap) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                rRaw[i] = lo;
            }
        }

        if (anyExceed) {
            // Wide tangent-space residual pullback (sigma = 10.0 frames): zero >2Hz raw jitter leak
            std::vector<double> vx(n, 0.0), vy(n, 0.0), vz(n, 0.0);
            for (size_t i = 0; i < n; ++i) {
                if (rRaw[i] < 0.9999) {
                    const Vec3 vCorr = lie::logSO3(smoothQ[i].conjugate() * qHorRaw[i]);
                    const double pull = 1.0 - rRaw[i];
                    vx[i] = vCorr.x * pull;
                    vy[i] = vCorr.y * pull;
                    vz[i] = vCorr.z * pull;
                }
            }
            smoothScalarGaussian(vx, 10.0);
            smoothScalarGaussian(vy, 10.0);
            smoothScalarGaussian(vz, 10.0);
            for (size_t i = 0; i < n; ++i) {
                const Quat qShifted = (smoothQ[i] * lie::expSO3(Vec3(vx[i], vy[i], vz[i]))).normalized();
                smoothQ[i] = applyHorizonConstraint(qShifted, config);
            }
        }
    }

    // Compute per-frame zoom curve (never clamp below zReqArr[i] so zero mirrorUV artifacts ever appear)
    std::vector<double> zReqArr(n, baseUserZoom);
    for (size_t i = 0; i < n; ++i) {
        zReqArr[i] = std::max(baseUserZoom, computeRequiredZoomWithRS(
            rawTop[i], rawQ[i], rawBot[i], smoothQ[i], profile, config.rollingShutterCorrection
        ));
    }

    std::vector<double> zCurve(n, baseUserZoom);
    if (config.autoBoostZoom && !config.fixedCropZoom) {
        const int holdFrames = std::max(3, static_cast<int>(std::round(0.45 * profile.nominalFps)));
        std::vector<double> zHold(n, baseUserZoom);
        for (size_t i = 0; i < n; ++i) {
            const int lo = std::max(0, static_cast<int>(i) - holdFrames / 2);
            const int hi = std::min(static_cast<int>(n) - 1, static_cast<int>(i) + holdFrames / 2);
            double peak = baseUserZoom;
            for (int k = lo; k <= hi; ++k) {
                peak = std::max(peak, zReqArr[static_cast<size_t>(k)]);
            }
            zHold[i] = peak;
        }
        zCurve = zHold;
        zeroPhaseButterworth2nd(zCurve, profile.nominalFps, 0.55);
        for (size_t i = 0; i < n; ++i) {
            zCurve[i] = std::max(zReqArr[i], zCurve[i]);
        }
    } else {
        double fixedZ = baseUserZoom;
        for (double z : zReqArr) fixedZ = std::max(fixedZ, z);
        std::fill(zCurve.begin(), zCurve.end(), fixedZ);
    }

    res.poses.resize(n);
    double zSum = 0.0;
    double zMax = 1.0;
    double maxHorErr = 0.0;

    for (size_t i = 0; i < n; ++i) {
        SolvedFramePose& p = res.poses[i];
        p.timestampMidSec = frameMidTimestampsSec[i] + offSec;
        p.qRawMid = rawQ[i];
        p.qSmooth = smoothQ[i];
        p.zoomUsed = zCurve[i];
        p.horizonRollErrorDeg = std::fabs(
            lie::computeRollErrorDeg(smoothQ[i], VQFEstimator::worldGravityDown(), config.screenQuadrantDeg)
        );
        zSum += p.zoomUsed;
        zMax = std::max(zMax, p.zoomUsed);
        maxHorErr = std::max(maxHorErr, p.horizonRollErrorDeg);
    }

    res.avgZoom = zSum / static_cast<double>(n);
    res.maxZoom = zMax;
    res.maxHorizonErrorDeg = maxHorErr;
    res.valid = true;
    return res;
}

} // namespace hc
