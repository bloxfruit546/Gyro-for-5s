#include "VQFEstimator.hpp"
#include "SensorCalibration.hpp"

#include <algorithm>
#include <cmath>

namespace hc {

namespace {

constexpr double kPi = 3.14159265358979323846;

double computeAccelTrustWeight(
    double accNorm,
    double accJerk,
    double omegaMag,
    double omegaYaw,
    const VQFConfig& cfg
) {
    const double magDev = std::fabs(accNorm - 1.0);
    const double maxMagDev = cfg.corneringGuardEnabled ? 0.065 : 0.085;
    const double maxJerk = cfg.corneringGuardEnabled ? 2.4 : 4.0;

    if (cfg.corneringGuardEnabled && omegaYaw > cfg.corneringYawThreshold && magDev > 0.018) {
        return 1e-5;
    }
    if (omegaMag < 0.18 && magDev < 0.035 && accJerk < 1.0) {
        return 8.0;
    }
    if (!cfg.corneringGuardEnabled && accNorm < 2.6) {
        const double wMag = (magDev <= 0.025) ? 1.0 : std::max(0.25, 1.0 - (magDev - 0.025) / 0.25);
        const double wJerk = (accJerk <= 1.0) ? 1.0 : std::max(0.25, 1.0 - (accJerk - 1.0) / 5.0);
        return std::max(0.25, wMag * wJerk);
    }
    if (omegaMag <= 0.65 && magDev <= maxMagDev && accJerk <= maxJerk) {
        const double wMag = (magDev <= 0.025) ? 1.0 : (1.0 - (magDev - 0.025) / (maxMagDev - 0.025));
        const double wJerk = (accJerk <= 1.0) ? 1.0 : (1.0 - (accJerk - 1.0) / (maxJerk - 1.0));
        return std::max(1e-4, wMag * wJerk);
    }
    return 1e-5;
}

void zeroPhaseButterworthVec3(std::vector<Vec3>& data, double fs, double fc) {
    const size_t n = data.size();
    if (n < 12 || fs <= 2.2 * fc) return;
    const double w0 = 2.0 * kPi * fc / fs;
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
        auto get = [&](size_t i) -> Vec3 { return rev ? data[n - 1 - i] : data[i]; };
        auto set = [&](size_t i, const Vec3& v) {
            if (rev) data[n - 1 - i] = v;
            else data[i] = v;
        };
        Vec3 x1 = get(0), x2 = get(0);
        Vec3 y1 = get(0), y2 = get(0);
        for (size_t i = 0; i < n; ++i) {
            const Vec3 x0 = get(i);
            const Vec3 y0(
                b0 * x0.x + b1 * x1.x + b2 * x2.x - a1 * y1.x - a2 * y2.x,
                b0 * x0.y + b1 * x1.y + b2 * x2.y - a1 * y1.y - a2 * y2.y,
                b0 * x0.z + b1 * x1.z + b2 * x2.z - a1 * y1.z - a2 * y2.z
            );
            set(i, y0);
            x2 = x1; x1 = x0;
            y2 = y1; y1 = y0;
        }
    };
    pass(false);
    pass(true);
}

} // namespace

VQFEstimator::VQFEstimator(const VQFConfig& config) {
    ring_.resize(kMaxRingCapacity);
    reset(config);
}

void VQFEstimator::reset(const VQFConfig& config) {
    config_ = config;
    qGyro_ = Quat::identity();
    qInc_ = Quat::identity();
    hasInitInc_ = false;
    hasPrevGyro_ = false;
    prevGyroTs_ = 0.0;
    prevOmegaCam_ = Vec3(0.0, 0.0, 0.0);
    prevPrevOmegaCam_ = Vec3(0.0, 0.0, 0.0);
    gyroBiasCam_ = config.initialBiasCam;

    hasPrevAccel_ = false;
    prevAccelTs_ = 0.0;
    prevAccelCam_ = Vec3(0.0, 1.0, 0.0);
    gAlmostInertial_ = Vec3(0.0, 1.0, 0.0);
    accRestAccumSec_ = 0.0;

    ringHead_ = 0;
    ringCount_ = 0;
}

void VQFEstimator::setStaticBiasCam(const Vec3& biasCam) {
    gyroBiasCam_ = biasCam;
}

void VQFEstimator::pushGyroIOS(double timestampSec, double gx, double gy, double gz) {
    const Vec3 wRaw = mapIOSImuToCameraFrame(Vec3(gx, gy, gz), config_.isFrontCamera);
    const Vec3 wCorr(
        (wRaw.x - gyroBiasCam_.x) / config_.scaleCam[0],
        (wRaw.y - gyroBiasCam_.y) / config_.scaleCam[1],
        (wRaw.z - gyroBiasCam_.z) / config_.scaleCam[2]
    );

    if (!hasPrevGyro_) {
        hasPrevGyro_ = true;
        prevGyroTs_ = timestampSec;
        prevOmegaCam_ = wCorr;
        prevPrevOmegaCam_ = wCorr;
    } else {
        const double dt = timestampSec - prevGyroTs_;
        if (dt > 1e-6 && dt < 0.15) {
            const Vec3 wMid = (prevOmegaCam_ + wCorr) * 0.5;
            qGyro_ = lie::integrateMagnus4(qGyro_, prevOmegaCam_, wMid, wCorr, dt);
        }
        prevPrevOmegaCam_ = prevOmegaCam_;
        prevOmegaCam_ = wCorr;
        prevGyroTs_ = timestampSec;
    }

    VQFImuState st;
    st.timestampSec = timestampSec;
    st.qWC = (qInc_ * qGyro_).normalized();
    st.omegaCam = wCorr;
    st.gyroBiasCam = gyroBiasCam_;
    st.isResting = (accRestAccumSec_ >= 0.25);
    appendState(st);
}

void VQFEstimator::pushAccelIOS(double timestampSec, double ax, double ay, double az) {
    const Vec3 aCam = mapIOSImuToCameraFrame(Vec3(ax, ay, az), config_.isFrontCamera);
    const double aNorm = aCam.norm();
    if (aNorm < 1e-4) {
        return;
    }

    double dtA = 0.01;
    double accJerk = 0.0;
    if (hasPrevAccel_) {
        dtA = std::min(0.15, std::max(1e-4, timestampSec - prevAccelTs_));
        accJerk = (aCam - prevAccelCam_).norm() / dtA;
    }
    hasPrevAccel_ = true;
    prevAccelTs_ = timestampSec;
    prevAccelCam_ = aCam;

    // Rest detection & online bias update
    const double wMag = prevOmegaCam_.norm();
    const double magDev = std::fabs(aNorm - 1.0);
    if (wMag < config_.restThresholdGyro && magDev < config_.restThresholdAcc && accJerk < 0.8) {
        accRestAccumSec_ += dtA;
        if (accRestAccumSec_ >= 0.20) {
            const double alphaB = 1.0 - std::exp(-dtA * config_.restBiasGain * 10.0);
            gyroBiasCam_ = gyroBiasCam_ + prevOmegaCam_ * alphaB;
        }
    } else {
        accRestAccumSec_ = 0.0;
    }

    // Transform un-normalized soft-clamped accel measurement into the almost-inertial frame via qGyro_
    const Vec3 aClamped = (aNorm > 2.8) ? (aCam * (2.8 / aNorm)) : aCam;
    const Vec3 aInertial = qGyro_.rotateVector(aClamped);

    if (!hasInitInc_) {
        hasInitInc_ = true;
        gAlmostInertial_ = (aInertial.normSquared() > 1e-8) ? aInertial.normalized() : worldGravityDown();
        qInc_ = Quat::fromTwoVectors(gAlmostInertial_, worldGravityDown());
        return;
    }

    // Estimate yaw rate around current world gravity
    const Quat qCurWC = (qInc_ * qGyro_).normalized();
    const Vec3 gCamEst = qCurWC.conjugate().rotateVector(worldGravityDown());
    const double omegaYaw = std::fabs(prevOmegaCam_.dot(gCamEst));

    const double wTrust = computeAccelTrustWeight(aNorm, accJerk, wMag, omegaYaw, config_);
    const double tauEff = std::max(0.15, config_.tauAccSec / wTrust);
    const double alpha = std::exp(-dtA / tauEff);

    gAlmostInertial_ = gAlmostInertial_ * alpha + aInertial * (1.0 - alpha);
    const Vec3 gUnit = (gAlmostInertial_.normSquared() > 0.0225) ? gAlmostInertial_.normalized() : worldGravityDown();

    // Update inclination quaternion qInc_ so qInc_ * gUnit == (0, 1, 0)
    // Apply via gentle geodesic step to avoid high-frequency tilt jitter
    const Quat qTargetInc = Quat::fromTwoVectors(gUnit, worldGravityDown());
    const double incBlend = std::min(1.0, 1.0 - std::exp(-dtA * wTrust * 1.8));
    qInc_ = Quat::slerp(qInc_, qTargetInc, incBlend);
}

void VQFEstimator::appendState(const VQFImuState& st) {
    if (ring_.empty()) {
        ring_.resize(kMaxRingCapacity);
    }
    if (ringCount_ < kMaxRingCapacity) {
        const size_t idx = (ringHead_ + ringCount_) % kMaxRingCapacity;
        ring_[idx] = st;
        ++ringCount_;
    } else {
        ring_[ringHead_] = st;
        ringHead_ = (ringHead_ + 1) % kMaxRingCapacity;
    }
}

const VQFImuState& VQFEstimator::ringAt(size_t logicalIdx) const {
    return ring_[(ringHead_ + logicalIdx) % kMaxRingCapacity];
}

VQFImuState VQFEstimator::latestState() const {
    if (ringCount_ == 0) {
        return VQFImuState{};
    }
    return ringAt(ringCount_ - 1);
}

double VQFEstimator::latestOmegaNorm() const {
    if (ringCount_ == 0) {
        return 0.0;
    }
    return ringAt(ringCount_ - 1).omegaCam.norm();
}

int VQFEstimator::detectRobustClipQuadrantDeg(const std::vector<Vec3>& accelCam, int fallbackQuadrantDeg) {
    for (const Vec3& a : accelCam) {
        if (std::hypot(a.x, a.y) >= 0.28) {
            return lie::detectGravityQuadrantDeg(a);
        }
    }
    return fallbackQuadrantDeg;
}

Quat VQFEstimator::sampleOrientationAt(double timestampSec) const {
    if (ringCount_ == 0) {
        return Quat::identity();
    }
    if (ringCount_ == 1) {
        return ringAt(0).qWC;
    }

    const VQFImuState& first = ringAt(0);
    if (timestampSec <= first.timestampSec) {
        const double dt = std::max(-0.100, timestampSec - first.timestampSec);
        return lie::integrateStep(first.qWC, first.omegaCam, dt);
    }
    const VQFImuState& last = ringAt(ringCount_ - 1);
    if (timestampSec >= last.timestampSec) {
        const double dt = std::min(0.100, timestampSec - last.timestampSec);
        return lie::integrateStep(last.qWC, last.omegaCam, dt);
    }

    // Binary search in logical circular buffer
    size_t lo = 0;
    size_t hi = ringCount_ - 1;
    while (lo + 1 < hi) {
        const size_t mid = lo + (hi - lo) / 2;
        if (ringAt(mid).timestampSec <= timestampSec) {
            lo = mid;
        } else {
            hi = mid;
        }
    }

    const VQFImuState& s0 = ringAt(lo);
    const VQFImuState& s1 = ringAt(hi);
    const double span = s1.timestampSec - s0.timestampSec;
    if (span <= 1e-9) {
        return s0.qWC;
    }
    const double u = (timestampSec - s0.timestampSec) / span;
    return lie::hermiteInterpolateSO3(s0.qWC, s0.omegaCam, s1.qWC, s1.omegaCam, span, u);
}

Vec3 VQFEstimator::sampleOmegaCamAt(double timestampSec) const {
    if (ringCount_ == 0) {
        return Vec3(0.0, 0.0, 0.0);
    }
    if (ringCount_ == 1 || timestampSec <= ringAt(0).timestampSec) {
        return ringAt(0).omegaCam;
    }
    if (timestampSec >= ringAt(ringCount_ - 1).timestampSec) {
        return ringAt(ringCount_ - 1).omegaCam;
    }
    size_t lo = 0;
    size_t hi = ringCount_ - 1;
    while (lo + 1 < hi) {
        const size_t mid = lo + (hi - lo) / 2;
        if (ringAt(mid).timestampSec <= timestampSec) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    const VQFImuState& s0 = ringAt(lo);
    const VQFImuState& s1 = ringAt(hi);
    const double span = s1.timestampSec - s0.timestampSec;
    if (span <= 1e-9) return s0.omegaCam;
    const double u = (timestampSec - s0.timestampSec) / span;
    return s0.omegaCam * (1.0 - u) + s1.omegaCam * u;
}

std::vector<VQFImuState> VQFEstimator::solveOfflineBatch(
    const std::vector<double>& gyroTs,
    const std::vector<Vec3>& gyroCam,
    const std::vector<double>& accelTs,
    const std::vector<Vec3>& accelCam,
    const VQFConfig& config
) {
    const size_t nG = std::min(gyroTs.size(), gyroCam.size());
    std::vector<VQFImuState> out(nG);
    if (nG == 0) {
        return out;
    }

    const size_t nA = std::min(accelTs.size(), accelCam.size());

    // Apply exact linear clock drift inversion: t_corr = t_ref + (t_raw - t_ref - offsetA) / (1 + offsetB)
    std::vector<double> gTs(nG);
    const double tRef = config.hasClockRefSec ? config.clockRefSec : gyroTs[0];
    const double denomDrift = std::max(0.5, 1.0 + config.clockDriftB_secPerSec);
    for (size_t i = 0; i < nG; ++i) {
        gTs[i] = tRef + (gyroTs[i] - tRef - config.clockOffsetA_sec) / denomDrift;
    }
    std::vector<double> aTs(nA);
    for (size_t k = 0; k < nA; ++k) {
        aTs[k] = tRef + (accelTs[k] - tRef - config.clockOffsetA_sec) / denomDrift;
    }

    // 0. Refine stationary rest-bias across the full clip in the synced camera frame;
    //    if biasAlreadyRefined is set, require >= 0.80s static segment and >= 60 samples to override.
    Vec3 effectiveBias = config.initialBiasCam;
    const double minStillSpan = config.biasAlreadyRefined ? 0.80 : 0.35;
    const size_t minStillSamples = config.biasAlreadyRefined ? 60 : 20;
    if (nG > 35 && nA > 20) {
        Vec3 restSum(0.0, 0.0, 0.0);
        size_t restTotal = 0;
        size_t segStart = 0;
        bool inSeg = false;
        size_t aProbe = 0;

        for (size_t i = 0; i < nG; ++i) {
            while (aProbe + 1 < nA && std::fabs(aTs[aProbe + 1] - gTs[i]) <= std::fabs(aTs[aProbe] - gTs[i])) {
                ++aProbe;
            }
            const double dt = (i > 0) ? std::max(1e-4, gTs[i] - gTs[i - 1]) : 0.01;
            const double angAccel = (i > 0) ? ((gyroCam[i] - gyroCam[i - 1]).norm() / dt) : 0.0;
            const double accMagDev = std::fabs(accelCam[aProbe].norm() - 1.0);
            const Vec3 gRel = gyroCam[i] - config.initialBiasCam;
            const bool isStill = (gRel.norm() < 0.032 && angAccel < 0.16 && accMagDev < 0.032);

            if (isStill) {
                if (!inSeg) {
                    inSeg = true;
                    segStart = i;
                }
            } else if (inSeg) {
                if ((gTs[i - 1] - gTs[segStart]) >= minStillSpan) {
                    for (size_t k = segStart; k < i; ++k) {
                        restSum = restSum + gyroCam[k];
                        ++restTotal;
                    }
                }
                inSeg = false;
            }
        }
        if (inSeg && (gTs[nG - 1] - gTs[segStart]) >= minStillSpan) {
            for (size_t k = segStart; k < nG; ++k) {
                restSum = restSum + gyroCam[k];
                ++restTotal;
            }
        }
        if (restTotal >= minStillSamples) {
            effectiveBias = restSum * (1.0 / static_cast<double>(restTotal));
        }
    }

    // 1. Apply bias + scale calibration, zero-phase MEMS noise LPF (fc=42/45Hz if fs>95Hz), and 4th-order Magnus integration
    std::vector<Vec3> wCorr(nG);
    std::vector<Quat> qGyro(nG, Quat::identity());
    const double sx = (std::fabs(config.scaleCam[0]) > 0.1) ? config.scaleCam[0] : 1.0;
    const double sy = (std::fabs(config.scaleCam[1]) > 0.1) ? config.scaleCam[1] : 1.0;
    const double sz = (std::fabs(config.scaleCam[2]) > 0.1) ? config.scaleCam[2] : 1.0;

    auto integrateWithBias = [&](const Vec3& biasVec) {
        double dtSum = 0.0;
        for (size_t i = 0; i < nG; ++i) {
            wCorr[i] = Vec3(
                (gyroCam[i].x - biasVec.x) / sx,
                (gyroCam[i].y - biasVec.y) / sy,
                (gyroCam[i].z - biasVec.z) / sz
            );
            if (i > 0) {
                dtSum += std::min(0.15, std::max(1e-6, gTs[i] - gTs[i - 1]));
            }
        }
        if (nG >= 24 && dtSum > 1e-5) {
            const double fsG = static_cast<double>(nG - 1) / dtSum;
            if (fsG > 95.0) {
                const double fc = (config.tauAccSec > 6.0) ? 45.0 : 42.0;
                zeroPhaseButterworthVec3(wCorr, fsG, fc);
            }
        }
        qGyro[0] = Quat::identity();
        for (size_t i = 1; i < nG; ++i) {
            const double dt = std::min(0.15, std::max(1e-6, gTs[i] - gTs[i - 1]));
            const Vec3 wMid = (wCorr[i - 1] + wCorr[i]) * 0.5;
            qGyro[i] = lie::integrateMagnus4(qGyro[i - 1], wCorr[i - 1], wMid, wCorr[i], dt);
        }
    };

    integrateWithBias(effectiveBias);

    if (nA == 0) {
        for (size_t i = 0; i < nG; ++i) {
            out[i].timestampSec = gTs[i];
            out[i].qWC = qGyro[i];
            out[i].omegaCam = wCorr[i];
            out[i].gyroBiasCam = effectiveBias;
        }
        return out;
    }

    // 2. Transform UN-NORMALIZED soft-clamped accel samples into qGyro frame & run Linear Zero-Phase LPF
    const bool isMoto = (config.corneringGuardEnabled && config.tauAccSec > 6.0);
    std::vector<Vec3> aRawI(nA);
    std::vector<double> wAcc(nA, 1e-5);
    std::vector<uint8_t> isRestSample(nA, 0);
    std::vector<Vec3> gSmooth(nA, Vec3(0.0, 1.0, 0.0));

    auto estimateGravityInertial = [&]() {
        size_t gIdx = 0;
        Vec3 gMeanRaw(0.0, 0.0, 0.0);
        for (size_t k = 0; k < nA; ++k) {
            while (gIdx + 1 < nG && std::fabs(gTs[gIdx + 1] - aTs[k]) <= std::fabs(gTs[gIdx] - aTs[k])) {
                ++gIdx;
            }
            const Vec3& a = accelCam[k];
            const double aNorm = a.norm();
            if (aNorm > 1e-4) {
                const Vec3 aClamped = (aNorm > 2.8) ? (a * (2.8 / aNorm)) : a;
                aRawI[k] = qGyro[gIdx].rotateVector(aClamped);
                const double wApprox = (std::fabs(aNorm - 1.0) < 0.15) ? 10.0 : 0.5;
                gMeanRaw = gMeanRaw + aRawI[k] * wApprox;
            } else {
                aRawI[k] = Vec3(0.0, 1.0, 0.0);
            }
        }
        const Vec3 gApproxInertial = (gMeanRaw.normSquared() > 1e-8) ? gMeanRaw.normalized() : Vec3(0.0, 1.0, 0.0);

        gIdx = 0;
        for (size_t k = 0; k < nA; ++k) {
            while (gIdx + 1 < nG && std::fabs(gTs[gIdx + 1] - aTs[k]) <= std::fabs(gTs[gIdx] - aTs[k])) {
                ++gIdx;
            }
            const Vec3& a = accelCam[k];
            const double aNorm = a.norm();
            double jerk = 0.0;
            if (k > 0) {
                const double dtA = std::max(1e-4, aTs[k] - aTs[k - 1]);
                jerk = (a - accelCam[k - 1]).norm() / dtA;
            }
            const double magDev = std::fabs(aNorm - 1.0);
            const double wMagVal = wCorr[gIdx].norm();
            const Vec3 gCamApprox = qGyro[gIdx].conjugate().rotateVector(gApproxInertial).normalized();
            const double omegaYaw = std::fabs(wCorr[gIdx].dot(gCamApprox));
            const bool cornering = (config.corneringGuardEnabled && omegaYaw > config.corneringYawThreshold && magDev > 0.018);
            const bool restingNow = (wMagVal < config.restThresholdGyro && magDev < config.restThresholdAcc && jerk < 0.25);
            const bool gravityAnchorNow = (!cornering && wMagVal < 0.20 && magDev < 0.04 && jerk < 1.0);

            if (cornering || aNorm < 1e-4) {
                wAcc[k] = 1e-5;
                isRestSample[k] = 0;
            } else if (gravityAnchorNow) {
                wAcc[k] = 15.0;
                isRestSample[k] = restingNow ? 1 : 0;
            } else if (isMoto) {
                const double tMag = std::exp(-(magDev * magDev) / (0.055 * 0.055));
                const double tJerk = std::exp(-(jerk * jerk) / (2.2 * 2.2));
                const double tRate = std::exp(-(wMagVal * wMagVal) / (0.70 * 0.70));
                wAcc[k] = std::max(1e-5, std::min(1.0, tMag * tJerk * tRate));
                isRestSample[k] = 0;
            } else {
                const double tMag = std::exp(-(magDev * magDev) / (0.12 * 0.12));
                const double tJerk = std::exp(-(jerk * jerk) / (4.5 * 4.5));
                const double tRate = std::exp(-(wMagVal * wMagVal) / (1.8 * 1.8));
                const double minShakeW = (aNorm < 2.6) ? 0.35 : 0.05;
                wAcc[k] = std::max(minShakeW, std::min(1.0, tMag * tJerk * tRate));
                isRestSample[k] = 0;
            }
        }

        // 15-iteration Huber-IRLS on un-normalized aRawI (symmetric +-2g shakes cancel cleanly)
        Vec3 gHuber = gApproxInertial;
        {
            Vec3 gWMean(0.0, 0.0, 0.0);
            for (size_t k = 0; k < nA; ++k) gWMean = gWMean + aRawI[k] * wAcc[k];
            if (gWMean.normSquared() > 1e-8) gHuber = gWMean.normalized();

            constexpr double kHuberDelta = 0.060;
            for (int iter = 0; iter < 15; ++iter) {
                Vec3 accVec(0.0, 0.0, 0.0);
                for (size_t k = 0; k < nA; ++k) {
                    const double err = (aRawI[k] - gHuber).norm();
                    const double hW = (err <= kHuberDelta) ? 1.0 : (kHuberDelta / err);
                    accVec = accVec + aRawI[k] * (wAcc[k] * hW);
                }
                if (accVec.normSquared() > 1e-8) {
                    gHuber = accVec.normalized();
                }
            }
        }

        // 3. Linear (un-normalized inside loop) Zero-Phase Weighted LPF in R^3
        auto computeHannMean = [&](const std::vector<Vec3>& arr, size_t sIdx, size_t eIdx) -> Vec3 {
            if (eIdx <= sIdx) return gHuber;
            const size_t m = eIdx - sIdx;
            if (m == 1) return arr[sIdx];
            Vec3 acc(0.0, 0.0, 0.0);
            double wSum = 0.0;
            for (size_t j = 0; j < m; ++j) {
                const double hw = 0.5 * (1.0 - std::cos(2.0 * kPi * static_cast<double>(j) / static_cast<double>(m - 1)));
                acc = acc + arr[sIdx + j] * hw;
                wSum += hw;
            }
            return (wSum > 1e-12) ? (acc * (1.0 / wSum)) : gHuber;
        };

        if (isMoto) {
            const double tauG = 12.0;
            std::vector<Vec3> gFwd(nA, gHuber);
            for (size_t k = 1; k < nA; ++k) {
                const double dtA = std::min(0.15, std::max(1e-4, aTs[k] - aTs[k - 1]));
                const double alpha = std::exp(-dtA * wAcc[k] / tauG);
                gFwd[k] = gFwd[k - 1] * alpha + aRawI[k] * (1.0 - alpha);
            }
            gSmooth = gFwd;
            for (size_t k = nA - 1; k > 0; --k) {
                const size_t idx = k - 1;
                const double dtA = std::min(0.15, std::max(1e-4, aTs[k] - aTs[idx]));
                const double alpha = std::exp(-dtA * wAcc[idx] / tauG);
                gSmooth[idx] = gSmooth[idx + 1] * alpha + gFwd[idx] * (1.0 - alpha);
            }
        } else {
            const double dtAvgA = (nA > 1) ? std::max(1e-4, (aTs.back() - aTs.front()) / static_cast<double>(nA - 1)) : 0.01;
            const size_t winB = std::min(nA, std::max<size_t>(10, static_cast<size_t>(std::round(2.0 / dtAvgA))));
            const Vec3 m0 = computeHannMean(aRawI, 0, winB);
            const Vec3 m1 = computeHannMean(aRawI, nA - winB, nA);
            const double tauG = 1.0;
            std::vector<Vec3> cur = aRawI;
            for (int pass = 0; pass < 2; ++pass) {
                std::vector<Vec3> gFwd(nA, m0);
                for (size_t k = 0; k < nA; ++k) {
                    const double dtA = (k > 0) ? std::min(0.15, std::max(1e-4, aTs[k] - aTs[k - 1])) : dtAvgA;
                    const double w = (wAcc[k] >= 10.0) ? 4.0 : 1.0;
                    const double alpha = std::exp(-dtA * w / tauG);
                    const Vec3 prev = (k == 0) ? m0 : gFwd[k - 1];
                    gFwd[k] = prev * alpha + cur[k] * (1.0 - alpha);
                }
                std::vector<Vec3> gBwd(nA, m1);
                for (size_t k = nA; k > 0; --k) {
                    const size_t idx = k - 1;
                    const double dtA = (idx + 1 < nA) ? std::min(0.15, std::max(1e-4, aTs[idx + 1] - aTs[idx])) : dtAvgA;
                    const double w = (wAcc[idx] >= 10.0) ? 4.0 : 1.0;
                    const double alpha = std::exp(-dtA * w / tauG);
                    const Vec3 nxt = (idx + 1 >= nA) ? m1 : gBwd[idx + 1];
                    gBwd[idx] = nxt * alpha + gFwd[idx] * (1.0 - alpha);
                }
                cur = std::move(gBwd);
            }
            gSmooth = std::move(cur);
        }
        for (size_t k = 0; k < nA; ++k) {
            gSmooth[k] = (gSmooth[k].normSquared() > 0.0225) ? gSmooth[k].normalized() : gHuber;
        }
    };

    estimateGravityInertial();

    // 2B. Offline Hann-Windowed Integral Gauss-Newton Gyro Bias Recovery / Polish (delta_b)
    const double aSpan = aTs.back() - aTs.front();
    if (!isMoto && nA >= 80 && aSpan >= 2.0) {
        auto computeHannBlock = [&](size_t sIdx, size_t eIdx) -> Vec3 {
            const size_t m = eIdx - sIdx;
            if (m <= 1) return aRawI[sIdx];
            Vec3 acc(0.0, 0.0, 0.0);
            double wSum = 0.0;
            for (size_t j = 0; j < m; ++j) {
                const double hw = 0.5 * (1.0 - std::cos(2.0 * kPi * static_cast<double>(j) / static_cast<double>(m - 1)));
                acc = acc + aRawI[sIdx + j] * hw;
                wSum += hw;
            }
            return (wSum > 1e-12 && acc.normSquared() > 1e-10) ? acc.normalized() : Vec3(0.0, 1.0, 0.0);
        };

        bool biasUpdated = false;
        const double dtAvg = aSpan / static_cast<double>(nA - 1);
        const size_t win = std::min(nA, std::max<size_t>(20, static_cast<size_t>(std::round(1.5 / std::max(1e-4, dtAvg)))));
        const size_t step = std::max<size_t>(10, win / 3);

        const int maxBiasIters = config.biasAlreadyRefined ? 1 : 2;
        const double maxDeltaStep = config.biasAlreadyRefined ? 0.015 : 0.08;
        for (int bIter = 0; bIter < maxBiasIters; ++bIter) {
            struct HannBlock {
                double tMid;
                size_t idxMid;
                Vec3 gUnit;
            };
            std::vector<HannBlock> blocks;
            for (size_t s = 0; s + win <= nA; s += step) {
                const size_t e = s + win;
                const size_t idxMid = (s + e) / 2;
                const double tMid = 0.5 * (aTs[s] + aTs[e - 1]);
                blocks.push_back({tMid, idxMid, computeHannBlock(s, e)});
            }
            if (blocks.size() < 2) break;

            const size_t gap = std::max<size_t>(1, std::min<size_t>(blocks.size() - 1, 5));
            double ATA[3][3] = {};
            double ATy[3] = {};
            size_t pairCount = 0;

            for (size_t bi = 0; bi + gap < blocks.size(); ++bi) {
                const auto& b0 = blocks[bi];
                const auto& b1 = blocks[bi + gap];
                const double dtSpan = b1.tMid - b0.tMid;
                if (dtSpan <= 1e-4 || b1.idxMid <= b0.idxMid) continue;

                const Vec3 y = b1.gUnit - b0.gUnit;
                const size_t spanIdx = b1.idxMid - b0.idxMid;
                const size_t stride = std::max<size_t>(1, spanIdx / 25);
                const size_t numSamples = (spanIdx + stride - 1) / stride;
                const double dtSub = dtSpan / static_cast<double>(std::max<size_t>(1, numSamples));

                Vec3 Jcols[3] = {Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0)};
                size_t gIdxK = 0;
                for (size_t j = 0; j < numSamples; ++j) {
                    const size_t k = std::min(b1.idxMid - 1, b0.idxMid + j * stride);
                    const double u = (static_cast<double>(j) + 0.5) / static_cast<double>(numSamples);
                    const Vec3 gmBlend = b0.gUnit * (1.0 - u) + b1.gUnit * u;
                    const Vec3 gm = (gmBlend.normSquared() > 1e-8) ? gmBlend.normalized() : b0.gUnit;
                    while (gIdxK + 1 < nG && std::fabs(gTs[gIdxK + 1] - aTs[k]) <= std::fabs(gTs[gIdxK] - aTs[k])) {
                        ++gIdxK;
                    }
                    double R[9];
                    qGyro[gIdxK].toRotationMatrix(R);
                    for (int c = 0; c < 3; ++c) {
                        const Vec3 rCol(R[c], R[3 + c], R[6 + c]);
                        Jcols[c] = Jcols[c] + rCol.cross(gm) * dtSub;
                    }
                }

                ++pairCount;
                for (int r = 0; r < 3; ++r) {
                    ATy[r] += Jcols[r].dot(y);
                    for (int c = 0; c < 3; ++c) {
                        ATA[r][c] += Jcols[r].dot(Jcols[c]);
                    }
                }
            }
            if (pairCount == 0) break;

            const double trA = ATA[0][0] + ATA[1][1] + ATA[2][2];
            const double reg = std::max(1e-2, 0.03 * trA / 3.0);
            for (int d = 0; d < 3; ++d) {
                ATA[d][d] += reg;
            }
            double M[3][4];
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) M[r][c] = ATA[r][c];
                M[r][3] = ATy[r];
            }
            bool okSolve = true;
            for (int col = 0; col < 3; ++col) {
                int piv = col;
                double maxV = std::fabs(M[col][col]);
                for (int r = col + 1; r < 3; ++r) {
                    if (std::fabs(M[r][col]) > maxV) {
                        maxV = std::fabs(M[r][col]);
                        piv = r;
                    }
                }
                if (maxV < 1e-10) {
                    okSolve = false;
                    break;
                }
                if (piv != col) {
                    for (int c = col; c < 4; ++c) std::swap(M[col][c], M[piv][c]);
                }
                const double invP = 1.0 / M[col][col];
                for (int r = col + 1; r < 3; ++r) {
                    const double f = M[r][col] * invP;
                    for (int c = col; c < 4; ++c) M[r][c] -= f * M[col][c];
                }
            }
            if (!okSolve) break;
            double sol[3] = {};
            for (int r = 2; r >= 0; --r) {
                double s = M[r][3];
                for (int c = r + 1; c < 3; ++c) s -= M[r][c] * sol[c];
                sol[r] = s / M[r][r];
            }
            const Vec3 deltaB(
                std::max(-maxDeltaStep, std::min(maxDeltaStep, sol[0])),
                std::max(-maxDeltaStep, std::min(maxDeltaStep, sol[1])),
                std::max(-maxDeltaStep, std::min(maxDeltaStep, sol[2]))
            );
            if (!std::isfinite(deltaB.x) || !std::isfinite(deltaB.y) || !std::isfinite(deltaB.z) ||
                deltaB.norm() <= 0.0008) {
                break;
            }
            effectiveBias = effectiveBias + deltaB;
            biasUpdated = true;
            integrateWithBias(effectiveBias);
            size_t gIdxR = 0;
            for (size_t k = 0; k < nA; ++k) {
                while (gIdxR + 1 < nG && std::fabs(gTs[gIdxR + 1] - aTs[k]) <= std::fabs(gTs[gIdxR] - aTs[k])) {
                    ++gIdxR;
                }
                const Vec3& a = accelCam[k];
                const double aNorm = a.norm();
                if (aNorm > 1e-4) {
                    const Vec3 aClamped = (aNorm > 2.8) ? (a * (2.8 / aNorm)) : a;
                    aRawI[k] = qGyro[gIdxR].rotateVector(aClamped);
                } else {
                    aRawI[k] = Vec3(0.0, 1.0, 0.0);
                }
            }
        }
        if (biasUpdated) {
            estimateGravityInertial();
        }
    }

    // 4. Linearly interpolated gSmooth(tG) + Parallel-Transport qInc on S^2 (zero twist jumps)
    size_t aIdx = 0;
    Quat qIncCur = Quat::identity();
    for (size_t i = 0; i < nG; ++i) {
        const double tG = gTs[i];
        while (aIdx + 1 < nA && aTs[aIdx + 1] <= tG) {
            ++aIdx;
        }
        Vec3 gAtT = gSmooth[aIdx];
        if (aIdx + 1 < nA && tG > aTs[aIdx]) {
            const double spanA = aTs[aIdx + 1] - aTs[aIdx];
            if (spanA > 1e-7) {
                const double u = std::min(1.0, std::max(0.0, (tG - aTs[aIdx]) / spanA));
                const Vec3 interp = gSmooth[aIdx] * (1.0 - u) + gSmooth[aIdx + 1] * u;
                if (interp.normSquared() > 1e-8) {
                    gAtT = interp.normalized();
                }
            }
        }
        if (i == 0) {
            qIncCur = Quat::fromTwoVectors(gAtT, worldGravityDown());
        } else {
            const Vec3 gMapped = qIncCur.rotateVector(gAtT);
            qIncCur = (Quat::fromTwoVectors(gMapped, worldGravityDown()) * qIncCur).normalized();
        }
        out[i].timestampSec = tG;
        out[i].qWC = (qIncCur * qGyro[i]).normalized();
        out[i].omegaCam = wCorr[i];
        out[i].gyroBiasCam = effectiveBias;
        out[i].isResting = (isRestSample[aIdx] != 0);
    }

    return out;
}

} // namespace hc
