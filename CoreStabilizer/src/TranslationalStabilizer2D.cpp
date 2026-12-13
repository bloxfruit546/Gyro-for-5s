#include "TranslationalStabilizer2D.hpp"
#include "FrameWarpCalculator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#ifdef __APPLE__
#include <Accelerate/Accelerate.h>
#endif

namespace hc {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline double sampleBilinearU8(const uint8_t* img, int w, double x, double y) {
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const double fx = x - x0;
    const double fy = y - y0;
    const uint8_t* r0 = img + y0 * w;
    const uint8_t* r1 = img + (y0 + 1) * w;
    const double v0 = r0[x0] * (1.0 - fx) + r0[x0 + 1] * fx;
    const double v1 = r1[x0] * (1.0 - fx) + r1[x0 + 1] * fx;
    return v0 * (1.0 - fy) + v1 * fy;
}

Quat sampleImuAt(const std::vector<VQFImuState>& states, double t) {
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

void rectifyRSUnzoomedFrame(
    const uint8_t* srcDown, int w, int h,
    const Quat& qRef, double tMid, double readoutTimeSec,
    const std::vector<VQFImuState>& imuStates,
    double fxS, double fyS, double cxS, double cyS,
    uint8_t* outRect, uint8_t* outMask
) {
    constexpr int kBands = 16;
    float H_band[kBands][9];
    for (int b = 0; b < kBands; ++b) {
        const double frac = (static_cast<double>(b) / static_cast<double>(kBands - 1)) - 0.5;
        const Quat qRow = sampleImuAt(imuStates, tMid + frac * readoutTimeSec);
        const Quat qCorr = (qRow.conjugate() * qRef).normalized();
        FrameWarpCalculator::computeInverseHomography(qCorr, fxS, fyS, cxS, cyS, 1.0, H_band[b]);
    }

    const double minX = 2.0;
    const double maxX = static_cast<double>(w - 3);
    const double minY = 2.0;
    const double maxY = static_cast<double>(h - 3);

    for (int y = 0; y < h; ++y) {
        const double py = static_cast<double>(y) + 0.5;
        const double bPos = (py / static_cast<double>(h)) * static_cast<double>(kBands - 1);
        const int b = std::min(kBands - 1, std::max(0, static_cast<int>(std::lround(bPos))));
        const float* H = H_band[b];
        uint8_t* rOut = outRect + y * w;
        uint8_t* mOut = outMask + y * w;
        for (int x = 0; x < w; ++x) {
            const double px = static_cast<double>(x) + 0.5;
            const double wVal = static_cast<double>(H[6]) * px + static_cast<double>(H[7]) * py + static_cast<double>(H[8]);
            if (wVal <= 0.15) {
                rOut[x] = 0;
                mOut[x] = 0;
                continue;
            }
            const double sx = (static_cast<double>(H[0]) * px + static_cast<double>(H[1]) * py + static_cast<double>(H[2])) / wVal - 0.5;
            const double sy = (static_cast<double>(H[3]) * px + static_cast<double>(H[4]) * py + static_cast<double>(H[5])) / wVal - 0.5;
            if (sx < minX || sx > maxX || sy < minY || sy > maxY) {
                rOut[x] = 0;
                mOut[x] = 0;
                continue;
            }
            const double val = sampleBilinearU8(srcDown, w, sx, sy);
            rOut[x] = static_cast<uint8_t>(std::min(255.0, std::max(0.0, val + 0.5)));
            mOut[x] = 1;
        }
    }
}

void downsampleBoxAvg(
    const uint8_t* src, int srcW, int srcH, int srcStride,
    uint8_t* dst, int dstW, int dstH
) {
    for (int dy = 0; dy < dstH; ++dy) {
        const int y0 = (dy * srcH) / dstH;
        const int y1 = std::max(y0 + 1, ((dy + 1) * srcH) / dstH);
        uint8_t* dstRow = dst + dy * dstW;
        for (int dx = 0; dx < dstW; ++dx) {
            const int x0 = (dx * srcW) / dstW;
            const int x1 = std::max(x0 + 1, ((dx + 1) * srcW) / dstW);
            uint32_t sum = 0;
            uint32_t cnt = 0;
            for (int sy = y0; sy < y1; ++sy) {
                const uint8_t* sRow = src + sy * srcStride;
                for (int sx = x0; sx < x1; ++sx) {
                    sum += sRow[sx];
                    ++cnt;
                }
            }
            dstRow[dx] = static_cast<uint8_t>(sum / std::max(1u, cnt));
        }
    }
}

void rectifyUnzoomedFrame(
    const uint8_t* srcDown, int w, int h,
    const Quat& qCorr,
    double fxS, double fyS, double cxS, double cyS,
    uint8_t* outRect, uint8_t* outMask
) {
    float H[9];
    FrameWarpCalculator::computeInverseHomography(qCorr, fxS, fyS, cxS, cyS, 1.0, H);

    const double minX = 2.0;
    const double maxX = static_cast<double>(w - 3);
    const double minY = 2.0;
    const double maxY = static_cast<double>(h - 3);

    for (int y = 0; y < h; ++y) {
        const double py = static_cast<double>(y) + 0.5;
        uint8_t* rOut = outRect + y * w;
        uint8_t* mOut = outMask + y * w;
        for (int x = 0; x < w; ++x) {
            const double px = static_cast<double>(x) + 0.5;
            const double wVal = H[6] * px + H[7] * py + H[8];
            if (wVal <= 0.15) {
                rOut[x] = 0;
                mOut[x] = 0;
                continue;
            }
            const double sx = (H[0] * px + H[1] * py + H[2]) / wVal - 0.5;
            const double sy = (H[3] * px + H[4] * py + H[5]) / wVal - 0.5;
            if (sx < minX || sx > maxX || sy < minY || sy > maxY) {
                rOut[x] = 0;
                mOut[x] = 0;
                continue;
            }
            const double val = sampleBilinearU8(srcDown, w, sx, sy);
            rOut[x] = static_cast<uint8_t>(std::min(255.0, std::max(0.0, val + 0.5)));
            mOut[x] = 1;
        }
    }
}

double computePatchZNCC(
    const uint8_t* p0, int w0, int u0, int v0,
    const uint8_t* p1, int w1, int u1, int v1,
    int patchW, int patchH
) {
    const int n = patchW * patchH;
    double sum0 = 0.0, sum1 = 0.0;
    for (int dy = 0; dy < patchH; ++dy) {
        const uint8_t* r0 = p0 + (v0 + dy) * w0 + u0;
        const uint8_t* r1 = p1 + (v1 + dy) * w1 + u1;
        for (int dx = 0; dx < patchW; ++dx) {
            sum0 += r0[dx];
            sum1 += r1[dx];
        }
    }
    const double mean0 = sum0 / n;
    const double mean1 = sum1 / n;

#ifdef __APPLE__
    float buf0[320];
    float buf1[320];
    int idx = 0;
    for (int dy = 0; dy < patchH; ++dy) {
        const uint8_t* r0 = p0 + (v0 + dy) * w0 + u0;
        const uint8_t* r1 = p1 + (v1 + dy) * w1 + u1;
        for (int dx = 0; dx < patchW; ++dx) {
            buf0[idx] = static_cast<float>(r0[dx] - mean0);
            buf1[idx] = static_cast<float>(r1[dx] - mean1);
            ++idx;
        }
    }
    float dot = 0.0f, n0 = 0.0f, n1 = 0.0f;
    vDSP_dotpr(buf0, 1, buf1, 1, &dot, static_cast<vDSP_Length>(n));
    vDSP_svesq(buf0, 1, &n0, static_cast<vDSP_Length>(n));
    vDSP_svesq(buf1, 1, &n1, static_cast<vDSP_Length>(n));
    const double denom = std::sqrt(static_cast<double>(n0) * static_cast<double>(n1));
    return (denom > 1e-6) ? (static_cast<double>(dot) / denom) : -1.0;
#else
    double dot = 0.0, n0 = 0.0, n1 = 0.0;
    for (int dy = 0; dy < patchH; ++dy) {
        const uint8_t* r0 = p0 + (v0 + dy) * w0 + u0;
        const uint8_t* r1 = p1 + (v1 + dy) * w1 + u1;
        for (int dx = 0; dx < patchW; ++dx) {
            const double a = r0[dx] - mean0;
            const double b = r1[dx] - mean1;
            dot += a * b;
            n0 += a * a;
            n1 += b * b;
        }
    }
    const double denom = std::sqrt(n0 * n1);
    return (denom > 1e-6) ? (dot / denom) : -1.0;
#endif
}

bool refinePatchLK2(
    const uint8_t* img0, const uint8_t* img1, int w, int h,
    int u0, int v0, int patchW, int patchH,
    double& ioDu, double& ioDv
) {
    for (int iter = 0; iter < 3; ++iter) {
        double gxx = 0.0, gxy = 0.0, gyy = 0.0;
        double bx = 0.0, by = 0.0;

        for (int dy = 1; dy < patchH - 1; ++dy) {
            const int y0 = v0 + dy;
            const double y1 = static_cast<double>(y0) + ioDv;
            if (y1 < 1.0 || y1 >= h - 2) return false;

            for (int dx = 1; dx < patchW - 1; ++dx) {
                const int x0 = u0 + dx;
                const double x1 = static_cast<double>(x0) + ioDu;
                if (x1 < 1.0 || x1 >= w - 2) return false;

                const double ix = 0.5 * (static_cast<double>(img0[y0 * w + x0 + 1]) - static_cast<double>(img0[y0 * w + x0 - 1]));
                const double iy = 0.5 * (static_cast<double>(img0[(y0 + 1) * w + x0]) - static_cast<double>(img0[(y0 - 1) * w + x0]));
                const double it = sampleBilinearU8(img1, w, x1, y1) - static_cast<double>(img0[y0 * w + x0]);

                gxx += ix * ix;
                gxy += ix * iy;
                gyy += iy * iy;
                bx += ix * it;
                by += iy * it;
            }
        }

        const double det = gxx * gyy - gxy * gxy;
        if (std::fabs(det) < 1e-3) return false;

        const double stepU = (-gyy * bx + gxy * by) / det;
        const double stepV = (gxy * bx - gxx * by) / det;
        if (std::hypot(stepU, stepV) > 2.0) return false;

        ioDu += stepU;
        ioDv += stepV;
    }
    return std::isfinite(ioDu) && std::isfinite(ioDv);
}

} // namespace

void TranslationalStabilizer2D::reset(
    const SensorFormatProfile& profile,
    const FullClipTrajectoryResult& traj,
    double strength,
    const std::vector<VQFImuState>* imuStates,
    double maxZoomCap
) {
    profile_ = profile;
    rawQuats_.clear();
    smoothQuats_.clear();
    frameMidTimes_.clear();
    rawQuats_.reserve(traj.poses.size());
    smoothQuats_.reserve(traj.poses.size());
    frameMidTimes_.reserve(traj.poses.size());
    for (const auto& p : traj.poses) {
        rawQuats_.push_back(p.qRawMid);
        smoothQuats_.push_back(p.qSmooth);
        frameMidTimes_.push_back(p.timestampMidSec);
    }
    imuStates_ = imuStates;
    strength_ = std::min(1.0, std::max(0.0, strength));
    maxZoomCap_ = (maxZoomCap > 1.05) ? maxZoomCap : 1.55;

    if (profile.inHeight > profile.inWidth) {
        rectW_ = 90;
        rectH_ = 160;
    } else {
        rectW_ = 160;
        rectH_ = 90;
    }

    const size_t nPix = static_cast<size_t>(rectW_ * rectH_);
    scratchDown_.assign(nPix, 0);
    prevRaw_.assign(nPix, 0);
    prevRect_.assign(nPix, 0);
    currRect_.assign(nPix, 0);
    prevMask_.assign(nPix, 0);
    currMask_.assign(nPix, 0);
    hasPrev_ = false;

    deltas_.assign(traj.poses.size(), FrameDelta{});
}

void TranslationalStabilizer2D::feedLumaFrame(size_t frameIndex, const uint8_t* fullLuma, int srcW, int srcH, int srcStride) {
    if (strength_ <= 0.001 || !fullLuma || srcW < 64 || srcH < 64 || profile_.inWidth == 0 || profile_.inHeight == 0) {
        return;
    }

    downsampleBoxAvg(fullLuma, srcW, srcH, srcStride, scratchDown_.data(), rectW_, rectH_);

    if (!hasPrev_) {
        prevRaw_ = scratchDown_;
        prevRect_ = scratchDown_;
        prevMask_.assign(static_cast<size_t>(rectW_ * rectH_), 1);
        hasPrev_ = true;
        return;
    }

    const size_t nTraj = rawQuats_.size();
    Quat qCorr = Quat::identity();
    Quat qPrevMid = Quat::identity();
    double estOmega = 0.0;
    size_t qCur = 0;
    size_t qPrev = 0;
    double dtFrame = 1.0 / ((profile_.nominalFps > 1.0) ? profile_.nominalFps : 30.0);
    if (nTraj > 0 && frameIndex > 0) {
        qCur = std::min(frameIndex, nTraj - 1);
        qPrev = std::min(frameIndex - 1, nTraj - 1);
        qPrevMid = rawQuats_[qPrev];
        qCorr = (rawQuats_[qCur].conjugate() * qPrevMid).normalized();
        if (qCur < frameMidTimes_.size() && qPrev < frameMidTimes_.size()) {
            const double dtMeas = frameMidTimes_[qCur] - frameMidTimes_[qPrev];
            if (dtMeas > 0.08) {
                prevRaw_ = scratchDown_;
                prevRect_ = scratchDown_;
                prevMask_.assign(static_cast<size_t>(rectW_ * rectH_), 1);
                hasPrev_ = true;
                return;
            }
            if (dtMeas > 1e-4) {
                dtFrame = dtMeas;
            }
        }
        const double stepAngle = lie::geodesicAngle(qPrevMid, rawQuats_[qCur]);
        estOmega = stepAngle / std::max(0.005, dtFrame);
    }

    const bool useRS = (imuStates_ != nullptr && !imuStates_->empty() &&
                        std::fabs(profile_.readoutTimeSec) > 1e-5 &&
                        frameIndex > 0 && qCur < frameMidTimes_.size() && qPrev < frameMidTimes_.size());
    const double omegaSkip = useRS ? 2.10 : 1.35;
    if (estOmega >= omegaSkip) {
        prevRaw_ = scratchDown_;
        prevRect_ = scratchDown_;
        prevMask_.assign(static_cast<size_t>(rectW_ * rectH_), 1);
        hasPrev_ = true;
        return;
    }
    const double atten = useRS
        ? ((estOmega > 1.10) ? std::max(0.0, (2.10 - estOmega) / 1.00) : 1.0)
        : ((estOmega > 0.65) ? std::max(0.0, (1.35 - estOmega) / 0.70) : 1.0);

    const double scaleX = static_cast<double>(rectW_) / static_cast<double>(profile_.inWidth);
    const double scaleY = static_cast<double>(rectH_) / static_cast<double>(profile_.inHeight);
    const double fxS = profile_.fx * scaleX;
    const double fyS = profile_.fy * scaleY;
    const double cxS = profile_.cx * scaleX;
    const double cyS = profile_.cy * scaleY;

    if (useRS) {
        rectifyRSUnzoomedFrame(
            prevRaw_.data(), rectW_, rectH_, qPrevMid,
            frameMidTimes_[qPrev], profile_.readoutTimeSec, *imuStates_,
            fxS, fyS, cxS, cyS, prevRect_.data(), prevMask_.data()
        );
        rectifyRSUnzoomedFrame(
            scratchDown_.data(), rectW_, rectH_, qPrevMid,
            frameMidTimes_[qCur], profile_.readoutTimeSec, *imuStates_,
            fxS, fyS, cxS, cyS, currRect_.data(), currMask_.data()
        );
    } else {
        prevRect_ = prevRaw_;
        prevMask_.assign(static_cast<size_t>(rectW_ * rectH_), 1);
        rectifyUnzoomedFrame(
            scratchDown_.data(), rectW_, rectH_, qCorr,
            fxS, fyS, cxS, cyS, currRect_.data(), currMask_.data()
        );
    }

    if (frameIndex < deltas_.size()) {
        const int searchRad = 8;
        const int margin = searchRad + 3;
        const int gridCols = (rectW_ >= rectH_) ? 6 : 4;
        const int gridRows = (rectW_ >= rectH_) ? 4 : 6;
        const int patchW = (rectW_ >= rectH_) ? 20 : 16;
        const int patchH = (rectW_ >= rectH_) ? 16 : 20;
        const int usableW = rectW_ - 2 * margin - patchW;
        const int usableH = rectH_ - 2 * margin - patchH;

        struct Obs2D {
            double x, y;
            double du, dv;
        };
        std::vector<Obs2D> obs;
        obs.reserve(static_cast<size_t>(gridCols * gridRows));

        for (int gy = 0; gy < gridRows; ++gy) {
            for (int gx = 0; gx < gridCols; ++gx) {
                const int u0 = margin + (usableW * gx) / std::max(1, gridCols - 1);
                const int v0 = margin + (usableH * gy) / std::max(1, gridRows - 1);

                bool allValid = true;
                double gradSum = 0.0;
                for (int dy = 0; dy < patchH && allValid; ++dy) {
                    const uint8_t* m0 = prevMask_.data() + (v0 + dy) * rectW_ + u0;
                    const uint8_t* p0 = prevRect_.data() + (v0 + dy) * rectW_ + u0;
                    for (int dx = 0; dx < patchW; ++dx) {
                        if (m0[dx] == 0) {
                            allValid = false;
                            break;
                        }
                        if (dx + 1 < patchW && dy + 1 < patchH) {
                            const int gxV = std::abs(static_cast<int>(p0[dx + 1]) - static_cast<int>(p0[dx]));
                            const int gyV = std::abs(static_cast<int>(prevRect_[(v0 + dy + 1) * rectW_ + u0 + dx]) - static_cast<int>(p0[dx]));
                            gradSum += std::min(gxV, gyV);
                        }
                    }
                }
                if (!allValid || (gradSum / (patchW * patchH)) < 2.2) {
                    continue;
                }

                for (int dy = -searchRad; dy < patchH + searchRad && allValid; ++dy) {
                    const uint8_t* m1 = currMask_.data() + (v0 + dy) * rectW_ + u0;
                    for (int dx = -searchRad; dx < patchW + searchRad; ++dx) {
                        if (m1[dx] == 0) {
                            allValid = false;
                            break;
                        }
                    }
                }
                if (!allValid) {
                    continue;
                }

                int top1Du = 0, top1Dv = 0;
                double top1Zncc = -1.0;
                int top2Du = 0, top2Dv = 0;
                double top2Zncc = -1.0;
                for (int dv = -searchRad; dv <= searchRad; dv += 2) {
                    for (int du = -searchRad; du <= searchRad; du += 2) {
                        const double zncc = computePatchZNCC(
                            prevRect_.data(), rectW_, u0, v0,
                            currRect_.data(), rectW_, u0 + du, v0 + dv,
                            patchW, patchH
                        );
                        if (zncc > top1Zncc) {
                            top2Zncc = top1Zncc; top2Du = top1Du; top2Dv = top1Dv;
                            top1Zncc = zncc; top1Du = du; top1Dv = dv;
                        } else if (zncc > top2Zncc) {
                            top2Zncc = zncc; top2Du = du; top2Dv = dv;
                        }
                    }
                }

                int bestDu = top1Du, bestDv = top1Dv;
                double bestZncc = top1Zncc;
                const int candDu[2] = {top1Du, top2Du};
                const int candDv[2] = {top1Dv, top2Dv};
                const int numCand = (top2Zncc > -0.5) ? 2 : 1;
                for (int c = 0; c < numCand; ++c) {
                    const int dvLo = std::max(-searchRad, candDv[c] - 1);
                    const int dvHi = std::min(searchRad, candDv[c] + 1);
                    const int duLo = std::max(-searchRad, candDu[c] - 1);
                    const int duHi = std::min(searchRad, candDu[c] + 1);
                    for (int dv = dvLo; dv <= dvHi; ++dv) {
                        for (int du = duLo; du <= duHi; ++du) {
                            const double zncc = computePatchZNCC(
                                prevRect_.data(), rectW_, u0, v0,
                                currRect_.data(), rectW_, u0 + du, v0 + dv,
                                patchW, patchH
                            );
                            if (zncc > bestZncc) {
                                bestZncc = zncc;
                                bestDu = du;
                                bestDv = dv;
                            }
                        }
                    }
                }
                if (bestZncc < 0.65) {
                    continue;
                }

                double fDu = static_cast<double>(bestDu);
                double fDv = static_cast<double>(bestDv);
                if (!refinePatchLK2(prevRect_.data(), currRect_.data(), rectW_, rectH_, u0, v0, patchW, patchH, fDu, fDv)) {
                    continue;
                }

                const int u1 = static_cast<int>(std::round(u0 + fDu));
                const int v1 = static_cast<int>(std::round(v0 + fDv));
                if (u1 < 1 || u1 + patchW >= rectW_ - 1 || v1 < 1 || v1 + patchH >= rectH_ - 1) {
                    continue;
                }
                double bDu = -fDu;
                double bDv = -fDv;
                if (!refinePatchLK2(currRect_.data(), prevRect_.data(), rectW_, rectH_, u1, v1, patchW, patchH, bDu, bDv)) {
                    continue;
                }
                const double fbErr = std::hypot(fDu + bDu, fDv + bDv);
                if (fbErr > 0.35) {
                    continue;
                }

                const double px = (static_cast<double>(u0) + 0.5 * static_cast<double>(patchW)) - cxS;
                const double py = (static_cast<double>(v0) + 0.5 * static_cast<double>(patchH)) - cyS;
                obs.push_back({px, py, fDu, fDv});
            }
        }

        if (obs.size() >= 3) {
            int bestInliers = -1;
            double bestErrSum = 1e18;
            double bestTx = 0.0, bestTy = 0.0, bestA = 0.0, bestB = 0.0;
            constexpr double kThresh = 0.45;

            auto evalCandidate = [&](double cTx, double cTy, double cA, double cB, double tieBonus) {
                int inliers = 0;
                double errSum = 0.0;
                for (size_t j = 0; j < obs.size(); ++j) {
                    const double predU = cTx + cA * obs[j].x - cB * obs[j].y;
                    const double predV = cTy + cB * obs[j].x + cA * obs[j].y;
                    const double e = std::hypot(obs[j].du - predU, obs[j].dv - predV);
                    if (e <= kThresh) {
                        ++inliers;
                        errSum += e;
                    } else {
                        errSum += kThresh;
                    }
                }
                const double adjErr = errSum - tieBonus;
                if (inliers > bestInliers || (inliers == bestInliers && adjErr < bestErrSum)) {
                    bestInliers = inliers;
                    bestErrSum = adjErr;
                    bestTx = cTx;
                    bestTy = cTy;
                    bestA = cA;
                    bestB = cB;
                }
            };

            for (size_t i = 0; i < obs.size(); ++i) {
                evalCandidate(obs[i].du, obs[i].dv, 0.0, 0.0, 0.0002);
            }
            for (size_t i = 0; i < obs.size(); ++i) {
                for (size_t j = i + 1; j < obs.size(); ++j) {
                    const double dx = obs[j].x - obs[i].x;
                    const double dy = obs[j].y - obs[i].y;
                    const double d2 = dx * dx + dy * dy;
                    if (d2 < 625.0) continue;
                    const double ddu = obs[j].du - obs[i].du;
                    const double ddv = obs[j].dv - obs[i].dv;
                    const double a = (ddu * dx + ddv * dy) / d2;
                    const double b = (ddv * dx - ddu * dy) / d2;
                    if (std::fabs(a) > 0.08 || std::fabs(b) > 0.08) continue;
                    const double tx = obs[i].du - (a * obs[i].x - b * obs[i].y);
                    const double ty = obs[i].dv - (b * obs[i].x + a * obs[i].y);
                    evalCandidate(tx, ty, a, b, 0.0);
                }
            }

            if (bestInliers >= 3) {
                double tx = bestTx, ty = bestTy, a = bestA, b = bestB;
                bool hasSim = false;
                for (int irls = 0; irls < 3; ++irls) {
                    const double gate = (irls == 0) ? kThresh : 0.65;
                    double sumW = 0.0, sumWX = 0.0, sumWY = 0.0, sumWDu = 0.0, sumWDv = 0.0;
                    int inlierCnt = 0;
                    int quadMask = 0;
                    for (const auto& o : obs) {
                        const double predU = tx + a * o.x - b * o.y;
                        const double predV = ty + b * o.x + a * o.y;
                        const double e = std::hypot(o.du - predU, o.dv - predV);
                        if (e <= gate) {
                            const double w = 1.0 / (1.0 + (e / 0.25) * (e / 0.25));
                            sumW += w;
                            sumWX += w * o.x;
                            sumWY += w * o.y;
                            sumWDu += w * o.du;
                            sumWDv += w * o.dv;
                            if (e <= kThresh) {
                                ++inlierCnt;
                                quadMask |= ((o.x >= 0.0 ? 1 : 0) | (o.y >= 0.0 ? 2 : 0)) == 0 ? 1 :
                                            ((o.x >= 0.0 ? 1 : 0) | (o.y >= 0.0 ? 2 : 0)) == 1 ? 2 :
                                            ((o.x >= 0.0 ? 1 : 0) | (o.y >= 0.0 ? 2 : 0)) == 2 ? 4 : 8;
                            }
                        }
                    }
                    if (sumW <= 1e-6) break;
                    const double xBar = sumWX / sumW;
                    const double yBar = sumWY / sumW;
                    const double duBar = sumWDu / sumW;
                    const double dvBar = sumWDv / sumW;

                    double spreadD = 0.0, numA = 0.0, numB = 0.0;
                    for (const auto& o : obs) {
                        const double predU = tx + a * o.x - b * o.y;
                        const double predV = ty + b * o.x + a * o.y;
                        const double e = std::hypot(o.du - predU, o.dv - predV);
                        if (e <= gate) {
                            const double w = 1.0 / (1.0 + (e / 0.25) * (e / 0.25));
                            const double xc = o.x - xBar;
                            const double yc = o.y - yBar;
                            const double duc = o.du - duBar;
                            const double dvc = o.dv - dvBar;
                            spreadD += w * (xc * xc + yc * yc);
                            numA += w * (xc * duc + yc * dvc);
                            numB += w * (xc * dvc - yc * duc);
                        }
                    }
                    const int quadCount = ((quadMask & 1) ? 1 : 0) + ((quadMask & 2) ? 1 : 0) +
                                          ((quadMask & 4) ? 1 : 0) + ((quadMask & 8) ? 1 : 0);
                    if (inlierCnt >= 6 && spreadD >= 4000.0 && quadCount >= 3) {
                        constexpr double kLambda = 180.0;
                        const bool allowScale = (inlierCnt >= 10 && estOmega < 1.20);
                        a = allowScale ? std::min(0.06, std::max(-0.06, numA / (spreadD + kLambda))) : 0.0;
                        b = std::min(0.05, std::max(-0.05, numB / (spreadD + kLambda)));
                        tx = duBar - (a * xBar - b * yBar);
                        ty = dvBar - (b * xBar + a * yBar);
                        hasSim = true;
                    } else {
                        a = 0.0;
                        b = 0.0;
                        tx = duBar;
                        ty = dvBar;
                        hasSim = false;
                    }
                }
                tx = std::min(3.5, std::max(-3.5, tx));
                ty = std::min(3.5, std::max(-3.5, ty));
                deltas_[frameIndex] = {tx * atten, ty * atten, 1.0, a * atten, b * atten, hasSim};
            }
        }
    }

    prevRaw_ = scratchDown_;
    prevRect_ = scratchDown_;
    prevMask_.assign(static_cast<size_t>(rectW_ * rectH_), 1);
    hasPrev_ = true;
}

Translational2DResult TranslationalStabilizer2D::finalize(double nominalFps) const {
    Translational2DResult res;
    if (strength_ <= 0.001) {
        return res;
    }
    const size_t n = deltas_.size();
    if (n < 3 || profile_.inWidth == 0 || profile_.inHeight == 0) {
        return res;
    }

    const double scaleToFullX = static_cast<double>(profile_.inWidth) / static_cast<double>(rectW_);
    const double scaleToFullY = static_cast<double>(profile_.inHeight) / static_cast<double>(rectH_);
    const double fs = (nominalFps > 1.0) ? nominalFps : 30.0;
    const double dt = 1.0 / fs;
    const double fx = (profile_.fx > 50.0) ? profile_.fx : 1815.0;
    const double fy = (profile_.fy > 50.0) ? profile_.fy : 1815.0;

    std::vector<double> posX(n, 0.0);
    std::vector<double> posY(n, 0.0);
    std::vector<double> logScale(n, 0.0);
    std::vector<double> cumRoll(n, 0.0);
    size_t validCount = 0;

    for (size_t i = 1; i < n; ++i) {
        if (deltas_[i].confidence > 0.5) {
            const double dxFull = deltas_[i].dx160 * scaleToFullX;
            const double dyFull = deltas_[i].dy160 * scaleToFullY;
            if (i - 1 < smoothQuats_.size() && i - 1 < rawQuats_.size()) {
                const Quat qSFromR = (smoothQuats_[i - 1].conjugate() * rawQuats_[i - 1]).normalized();
                const Vec3 raySm = qSFromR.rotateVector(Vec3(dxFull / fx, dyFull / fy, 0.0));
                posX[i] = posX[i - 1] + raySm.x * fx;
                posY[i] = posY[i - 1] + raySm.y * fy;
            } else {
                posX[i] = posX[i - 1] + dxFull;
                posY[i] = posY[i - 1] + dyFull;
            }
            logScale[i] = logScale[i - 1] + std::log(std::max(0.85, 1.0 + deltas_[i].ds));
            cumRoll[i] = cumRoll[i - 1] + deltas_[i].dtheta;
            ++validCount;
        } else {
            posX[i] = posX[i - 1];
            posY[i] = posY[i - 1];
            logScale[i] = logScale[i - 1];
            cumRoll[i] = cumRoll[i - 1];
        }
    }

    auto zeroPhaseButterworthLPF = [&](const std::vector<double>& in, double fc) -> std::vector<double> {
        const size_t len = in.size();
        if (len < 4) return in;
        const size_t pad = std::min<size_t>(
            len - 1,
            static_cast<size_t>(std::max(4, static_cast<int>(std::round(1.5 * fs))))
        );
        std::vector<double> padded(len + 2 * pad);
        for (size_t k = 0; k < pad; ++k) {
            padded[k] = in[pad - k];
        }
        for (size_t k = 0; k < len; ++k) {
            padded[pad + k] = in[k];
        }
        for (size_t k = 0; k < pad; ++k) {
            padded[pad + len + k] = in[len - 2 - k];
        }

        const double fcSafe = std::min(fc, fs * 0.42);
        const double k = std::tan(kPi * fcSafe / fs);
        const double k2 = k * k;
        const double norm = 1.0 / (1.0 + std::sqrt(2.0) * k + k2);
        const double b0 = k2 * norm;
        const double b1 = 2.0 * b0;
        const double b2 = b0;
        const double a1 = 2.0 * (k2 - 1.0) * norm;
        const double a2 = (1.0 - std::sqrt(2.0) * k + k2) * norm;

        auto biquad = [&](const std::vector<double>& x) {
            const size_t m = x.size();
            std::vector<double> y(m, x[0]);
            double x1 = x[0], x2 = x[0], y1 = x[0], y2 = x[0];
            for (size_t idx = 0; idx < m; ++idx) {
                const double xi = x[idx];
                const double yi = b0 * xi + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
                y[idx] = yi;
                x2 = x1; x1 = xi;
                y2 = y1; y1 = yi;
            }
            return y;
        };

        std::vector<double> fwd = biquad(padded);
        std::reverse(fwd.begin(), fwd.end());
        std::vector<double> bwd = biquad(fwd);
        std::reverse(bwd.begin(), bwd.end());

        std::vector<double> out(len);
        for (size_t idx = 0; idx < len; ++idx) {
            out[idx] = std::isfinite(bwd[pad + idx]) ? bwd[pad + idx] : in[idx];
        }
        return out;
    };

    const double fcHighXY = std::min(4.8, 0.35 * fs);
    const std::vector<double> lpX = zeroPhaseButterworthLPF(posX, fcHighXY);
    const std::vector<double> lpY = zeroPhaseButterworthLPF(posY, fcHighXY);
    const std::vector<double> baseDriftX = zeroPhaseButterworthLPF(posX, 0.55);
    const std::vector<double> baseDriftY = zeroPhaseButterworthLPF(posY, 0.55);

    const double fcHighSR = std::min(4.0, 0.30 * fs);
    const std::vector<double> lpS = zeroPhaseButterworthLPF(logScale, fcHighSR);
    const std::vector<double> baseS = zeroPhaseButterworthLPF(logScale, 1.10);
    const std::vector<double> lpR = zeroPhaseButterworthLPF(cumRoll, fcHighSR);
    const std::vector<double> baseR = zeroPhaseButterworthLPF(cumRoll, 1.20);

    const double zBudget = std::min(1.0, std::max(0.20, (maxZoomCap_ - 1.15) / 0.80));
    double maxShiftX = (0.018 + 0.028 * zBudget) * (0.5 * static_cast<double>(profile_.inWidth));
    double maxShiftY = (0.032 + 0.045 * zBudget) * (0.5 * static_cast<double>(profile_.inHeight));
    if (profile_.isOpenGate4x3 && profile_.inHeight > profile_.outHeight && profile_.outHeight > 0) {
        maxShiftY += 0.30 * 0.5 * static_cast<double>(profile_.inHeight - profile_.outHeight);
    }
    maxShiftX = std::min(maxShiftX, 0.065 * static_cast<double>(profile_.inWidth));
    maxShiftY = std::min(maxShiftY, 0.085 * static_cast<double>(profile_.inHeight));

    res.shiftXBase.resize(n, 0.0);
    res.shiftYBase.resize(n, 0.0);
    res.scaleMult.resize(n, 1.0);
    res.resRollRad.resize(n, 0.0);

    double maxAmp = 0.0, sumSq = 0.0;
    double maxScalePct = 0.0, maxRollDeg = 0.0;

    for (size_t i = 0; i < n; ++i) {
        double sxSm = lpX[i] - baseDriftX[i];
        double sySm = lpY[i] - baseDriftY[i];

        const double mag = std::hypot(sxSm, sySm);
        if (mag < 0.25) {
            sxSm = 0.0;
            sySm = 0.0;
        } else {
            const double normR = std::hypot(sxSm / std::max(1.0, maxShiftX), sySm / std::max(1.0, maxShiftY));
            if (normR > 1e-6) {
                const double scaleLim = std::tanh(normR) / normR;
                sxSm *= scaleLim;
                sySm *= scaleLim;
            }
        }

        sxSm *= strength_;
        sySm *= strength_;

        if (i < rawQuats_.size() && i < smoothQuats_.size() && (std::fabs(sxSm) > 1e-9 || std::fabs(sySm) > 1e-9)) {
            const Quat qRFromS = (rawQuats_[i].conjugate() * smoothQuats_[i]).normalized();
            const Vec3 rayRaw = qRFromS.rotateVector(Vec3(sxSm / fx, sySm / fy, 0.0));
            res.shiftXBase[i] = rayRaw.x * fx;
            res.shiftYBase[i] = rayRaw.y * fy;
        } else {
            res.shiftXBase[i] = sxSm;
            res.shiftYBase[i] = sySm;
        }

        const double amp = std::hypot(res.shiftXBase[i], res.shiftYBase[i]);
        maxAmp = std::max(maxAmp, amp);
        sumSq += amp * amp;

        double sHP = lpS[i] - baseS[i];
        if (std::fabs(sHP) < 0.0015) sHP = 0.0;
        const double maxLogS = 0.018 * strength_;
        const double sLim = (maxLogS > 1e-6) ? (maxLogS * std::tanh(sHP / maxLogS)) : 0.0;
        res.scaleMult[i] = std::exp(-sLim);
        maxScalePct = std::max(maxScalePct, std::fabs(res.scaleMult[i] - 1.0) * 100.0);

        double rHP = lpR[i] - baseR[i];
        if (std::fabs(rHP) < 0.0005) rHP = 0.0;
        const double maxRoll = 0.01134 * strength_;
        const double rLim = (maxRoll > 1e-6) ? (maxRoll * std::tanh(rHP / maxRoll)) : 0.0;
        res.resRollRad[i] = rLim;
        maxRollDeg = std::max(maxRollDeg, std::fabs(rLim) * 180.0 / kPi);
    }

    res.maxShiftPx = maxAmp;
    res.rmsShiftPx = std::sqrt(sumSq / static_cast<double>(n));
    res.maxScalePct = maxScalePct;
    res.maxResRollDeg = maxRollDeg;
    res.validFrameCount = validCount;
    res.valid = (validCount > 0);
    return res;
}

} // namespace hc
