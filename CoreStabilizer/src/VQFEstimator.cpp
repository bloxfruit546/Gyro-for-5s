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
    if (omegaMag <= 0.65 && magDev <= maxMagDev && accJerk <= maxJerk) {
        const double wMag = (magDev <= 0.025) ? 1.0 : (1.0 - (magDev - 0.025) / (maxMagDev - 0.025));
        const double wJerk = (accJerk <= 1.0) ? 1.0 : (1.0 - (accJerk - 1.0) / (maxJerk - 1.0));
        return std::max(1e-4, wMag * wJerk);
    }
    return 1e-5;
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

    // Transform accel measurement into the almost-inertial frame via qGyro_
    const Vec3 aInertial = qGyro_.rotateVector(aCam * (1.0 / aNorm));

    if (!hasInitInc_) {
        hasInitInc_ = true;
        gAlmostInertial_ = aInertial;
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

    gAlmostInertial_ = (gAlmostInertial_ * alpha + aInertial * (1.0 - alpha)).normalized();

    // Update inclination quaternion qInc_ so qInc_ * gAlmostInertial_ == (0, 1, 0)
    // Apply via gentle geodesic step to avoid high-frequency tilt jitter
    const Quat qTargetInc = Quat::fromTwoVectors(gAlmostInertial_, worldGravityDown());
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

    // 0. Automatic offline rest-bias refinement when no initial bias was supplied
    Vec3 effectiveBias = config.initialBiasCam;
    if (effectiveBias.normSquared() < 1e-12 && nG > 40 && nA > 20) {
        Vec3 restSum(0.0, 0.0, 0.0);
        size_t restTotal = 0;
        size_t segStart = 0;
        bool inSeg = false;
        size_t aProbe = 0;

        for (size_t i = 0; i < nG; ++i) {
            while (aProbe + 1 < nA && std::fabs(accelTs[aProbe + 1] - gyroTs[i]) <= std::fabs(accelTs[aProbe] - gyroTs[i])) {
                ++aProbe;
            }
            const double dt = (i > 0) ? std::max(1e-4, gyroTs[i] - gyroTs[i - 1]) : 0.01;
            const double angAccel = (i > 0) ? ((gyroCam[i] - gyroCam[i - 1]).norm() / dt) : 0.0;
            const double accMagDev = std::fabs(accelCam[aProbe].norm() - 1.0);
            const bool isStill = (gyroCam[i].norm() < 0.030 && angAccel < 0.15 && accMagDev < 0.030);

            if (isStill) {
                if (!inSeg) {
                    inSeg = true;
                    segStart = i;
                }
            } else if (inSeg) {
                if ((gyroTs[i - 1] - gyroTs[segStart]) >= 0.40) {
                    for (size_t k = segStart; k < i; ++k) {
                        restSum = restSum + gyroCam[k];
                        ++restTotal;
                    }
                }
                inSeg = false;
            }
        }
        if (inSeg && (gyroTs[nG - 1] - gyroTs[segStart]) >= 0.40) {
            for (size_t k = segStart; k < nG; ++k) {
                restSum = restSum + gyroCam[k];
                ++restTotal;
            }
        }
        if (restTotal >= 20) {
            effectiveBias = restSum * (1.0 / static_cast<double>(restTotal));
        }
    }

    // 1. Apply bias + scale calibration and integrate pure strapdown gyro with 4th-order Magnus
    std::vector<Vec3> wCorr(nG);
    std::vector<Quat> qGyro(nG, Quat::identity());
    for (size_t i = 0; i < nG; ++i) {
        wCorr[i] = Vec3(
            (gyroCam[i].x - effectiveBias.x) / config.scaleCam[0],
            (gyroCam[i].y - effectiveBias.y) / config.scaleCam[1],
            (gyroCam[i].z - effectiveBias.z) / config.scaleCam[2]
        );
        if (i > 0) {
            const double dt = std::min(0.15, std::max(1e-6, gyroTs[i] - gyroTs[i - 1]));
            const Vec3 wMid = (wCorr[i - 1] + wCorr[i]) * 0.5;
            qGyro[i] = lie::integrateMagnus4(qGyro[i - 1], wCorr[i - 1], wMid, wCorr[i], dt);
        }
    }

    if (nA == 0) {
        for (size_t i = 0; i < nG; ++i) {
            out[i].timestampSec = gyroTs[i];
            out[i].qWC = qGyro[i];
            out[i].omegaCam = wCorr[i];
            out[i].gyroBiasCam = effectiveBias;
        }
        return out;
    }

    // 2. Transform accelerometer samples into almost-inertial frame & compute trust weights
    std::vector<Vec3> aInertial(nA);
    std::vector<double> wAcc(nA, 1e-4);
    Vec3 gApproxInertial(0.0, 0.0, 0.0);
    {
        const double t0 = accelTs[0];
        for (size_t k = 0; k < nA; ++k) {
            if (accelTs[k] > t0 + 0.5) break;
            gApproxInertial = gApproxInertial + accelCam[k];
        }
        gApproxInertial = (gApproxInertial.normSquared() > 1e-8) ? gApproxInertial.normalized() : Vec3(0.0, 1.0, 0.0);
    }

    size_t gIdx = 0;
    for (size_t k = 0; k < nA; ++k) {
        while (gIdx + 1 < nG && std::fabs(gyroTs[gIdx + 1] - accelTs[k]) <= std::fabs(gyroTs[gIdx] - accelTs[k])) {
            ++gIdx;
        }
        const Vec3& a = accelCam[k];
        const double aNorm = a.norm();
        double jerk = 0.0;
        if (k > 0) {
            const double dtA = std::max(1e-4, accelTs[k] - accelTs[k - 1]);
            jerk = (a - accelCam[k - 1]).norm() / dtA;
        }
        const double wMag = wCorr[gIdx].norm();
        const Vec3 gCamApprox = qGyro[gIdx].conjugate().rotateVector(gApproxInertial).normalized();
        const double omegaYaw = std::fabs(wCorr[gIdx].dot(gCamApprox));
        wAcc[k] = computeAccelTrustWeight(aNorm, jerk, wMag, omegaYaw, config);
        aInertial[k] = (aNorm > 1e-4) ? qGyro[gIdx].rotateVector(a * (1.0 / aNorm)) : gApproxInertial;
    }

    Vec3 gMean(0.0, 0.0, 0.0);
    for (size_t k = 0; k < nA; ++k) {
        gMean = gMean + aInertial[k] * wAcc[k];
    }
    const Vec3 gInit = (gMean.normSquared() > 1e-8) ? gMean.normalized() : gApproxInertial;

    // 3. Bidirectional Zero-Phase Weighted LPF in almost-inertial frame (VQF inclination)
    const double tauG = std::max(0.5, config.tauAccSec);
    std::vector<Vec3> gFwd(nA, gInit);
    for (size_t k = 1; k < nA; ++k) {
        const double dtA = std::min(0.15, std::max(1e-4, accelTs[k] - accelTs[k - 1]));
        const double alpha = std::exp(-dtA * wAcc[k] / tauG);
        gFwd[k] = (gFwd[k - 1] * alpha + aInertial[k] * (1.0 - alpha)).normalized();
    }
    std::vector<Vec3> gSmooth = gFwd;
    for (size_t k = nA - 1; k > 0; --k) {
        const size_t idx = k - 1;
        const double dtA = std::min(0.15, std::max(1e-4, accelTs[k] - accelTs[idx]));
        const double alpha = std::exp(-dtA * wAcc[idx] / tauG);
        gSmooth[idx] = (gSmooth[idx + 1] * alpha + gFwd[idx] * (1.0 - alpha)).normalized();
    }

    // 4. Map smoothed inclination back to gyro timeline -> qWC = qInc(t) * qGyro(t)
    size_t aIdx = 0;
    for (size_t i = 0; i < nG; ++i) {
        const double tG = gyroTs[i];
        while (aIdx + 1 < nA && std::fabs(accelTs[aIdx + 1] - tG) <= std::fabs(accelTs[aIdx] - tG)) {
            ++aIdx;
        }
        const Quat qInc = Quat::fromTwoVectors(gSmooth[aIdx], worldGravityDown());
        out[i].timestampSec = tG;
        out[i].qWC = (qInc * qGyro[i]).normalized();
        out[i].omegaCam = wCorr[i];
        out[i].gyroBiasCam = effectiveBias;
        out[i].isResting = (wAcc[aIdx] >= 4.0);
    }

    return out;
}

} // namespace hc
