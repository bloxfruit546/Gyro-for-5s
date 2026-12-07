#include "WarpMeshGenerator.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace hc {

namespace {

Quat sampleFromStates(const std::vector<VQFImuState>& states, double t) {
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

template <typename SampleRawFn>
void generateMeshImpl(
    SampleRawFn&& sampleRaw,
    double frameMidSec,
    const Quat& qSmooth,
    double zoomUsed,
    const SensorFormatProfile& profile,
    bool rollingShutterCorrection,
    HCVertex* outVertices
) {
    if (!outVertices) return;

    const double outW = static_cast<double>(profile.outWidth);
    const double outH = static_cast<double>(profile.outHeight);
    const double inW = static_cast<double>(profile.inWidth);
    const double inH = static_cast<double>(profile.inHeight);
    const double zoom = std::max(1.0, zoomUsed);

    const double fVirt = profile.fx * (outW / inW) * zoom;
    const double invFVirt = 1.0 / std::max(1.0, fVirt);
    const double cxVirt = 0.5 * outW;
    const double cyVirt = 0.5 * outH;
    const double readout = rollingShutterCorrection ? profile.readoutTimeSec : 0.0;

    // Pre-tabulate 257 hemisphere-continuous quaternions across the frame readout window (~40x faster than 10,725 binary searches)
    const double inHMinus1 = std::max(1.0, inH - 1.0);
    const bool hasRS = (std::fabs(readout) > 1e-5);
    constexpr int kLutSteps = 256;
    std::array<Quat, kLutSteps + 1> qCorrLut;

    if (hasRS) {
        Quat prevQ = Quat::identity();
        for (int k = 0; k <= kLutSteps; ++k) {
            const double rn = static_cast<double>(k) / static_cast<double>(kLutSteps);
            const double tRow = frameMidSec + (rn - 0.5) * readout;
            Quat qC = (sampleRaw(tRow).conjugate() * qSmooth).normalized();
            if (k > 0) {
                const double dot = prevQ.w * qC.w + prevQ.x * qC.x + prevQ.y * qC.y + prevQ.z * qC.z;
                if (dot < 0.0) {
                    qC = Quat(-qC.w, -qC.x, -qC.y, -qC.z);
                }
            }
            prevQ = qC;
            qCorrLut[static_cast<size_t>(k)] = qC;
        }
    } else {
        qCorrLut[0] = (sampleRaw(frameMidSec).conjugate() * qSmooth).normalized();
    }

    for (int gy = 0; gy < kMeshVertexRows; ++gy) {
        const double vNorm = static_cast<double>(gy) / static_cast<double>(kMeshRows);
        const double dstY = vNorm * outH;
        const float ndcY = static_cast<float>(1.0 - 2.0 * vNorm); // Metal NDC +Y is up

        for (int gx = 0; gx < kMeshVertexCols; ++gx) {
            const double uNorm = static_cast<double>(gx) / static_cast<double>(kMeshCols);
            const double dstX = uNorm * outW;
            const float ndcX = static_cast<float>(2.0 * uNorm - 1.0);

            const double xV = (dstX - cxVirt) * invFVirt;
            const double yV = (dstY - cyVirt) * invFVirt;

            double rowNorm = vNorm;
            double srcU = dstX;
            double srcV = dstY;

            const int iters = hasRS ? 5 : 1;
            for (int it = 0; it < iters; ++it) {
                Quat qCorr = qCorrLut[0];
                if (hasRS) {
                    const double pos = std::min(static_cast<double>(kLutSteps), std::max(0.0, rowNorm * static_cast<double>(kLutSteps)));
                    const int idx = std::min(kLutSteps - 1, static_cast<int>(pos));
                    const double frac = pos - static_cast<double>(idx);
                    const Quat& q0 = qCorrLut[static_cast<size_t>(idx)];
                    const Quat& q1 = qCorrLut[static_cast<size_t>(idx + 1)];
                    qCorr = Quat(
                        q0.w * (1.0 - frac) + q1.w * frac,
                        q0.x * (1.0 - frac) + q1.x * frac,
                        q0.y * (1.0 - frac) + q1.y * frac,
                        q0.z * (1.0 - frac) + q1.z * frac
                    ).normalized();
                }

                const Vec3 ray = qCorr.rotateVector(Vec3(xV, yV, 1.0));
                if (ray.z <= 0.10) {
                    srcU = -100.0;
                    srcV = -100.0;
                    break;
                }
                const double xn = ray.x / ray.z;
                const double yn = ray.y / ray.z;
                const double r2 = xn * xn + yn * yn;
                if (r2 > 2.4) {
                    srcU = -100.0;
                    srcV = -100.0;
                    break;
                }
                const double radial = 1.0 + profile.k1 * r2 + profile.k2 * r2 * r2;
                srcU = xn * radial * profile.fx + profile.cx;
                srcV = yn * radial * profile.fy + profile.cy;
                rowNorm = std::min(1.0, std::max(0.0, srcV / inHMinus1));
            }

            HCVertex& v = outVertices[gy * kMeshVertexCols + gx];
            v.ndcX = ndcX;
            v.ndcY = ndcY;
            v.srcNormU = static_cast<float>(srcU / inW);
            v.srcNormV = static_cast<float>(srcV / inH);
        }
    }
}

} // namespace

void WarpMeshGenerator::buildStaticIndexBuffer(std::vector<uint16_t>& outIndices) {
    outIndices.resize(static_cast<size_t>(kMeshIndexCount));
    size_t idx = 0;
    for (int gy = 0; gy < kMeshRows; ++gy) {
        for (int gx = 0; gx < kMeshCols; ++gx) {
            const uint16_t tl = static_cast<uint16_t>(gy * kMeshVertexCols + gx);
            const uint16_t tr = static_cast<uint16_t>(tl + 1);
            const uint16_t bl = static_cast<uint16_t>(tl + kMeshVertexCols);
            const uint16_t br = static_cast<uint16_t>(bl + 1);
            outIndices[idx++] = tl;
            outIndices[idx++] = bl;
            outIndices[idx++] = tr;
            outIndices[idx++] = tr;
            outIndices[idx++] = bl;
            outIndices[idx++] = br;
        }
    }
}

void WarpMeshGenerator::generateFrameMesh(
    const VQFEstimator& vqf,
    double frameMidSec,
    const Quat& qSmooth,
    double zoomUsed,
    const SensorFormatProfile& profile,
    bool rollingShutterCorrection,
    HCVertex* outVertices
) {
    generateMeshImpl(
        [&](double t) { return vqf.sampleOrientationAt(t); },
        frameMidSec, qSmooth, zoomUsed, profile, rollingShutterCorrection, outVertices
    );
}

void WarpMeshGenerator::generateFrameMeshFromStates(
    const std::vector<VQFImuState>& imuStates,
    double frameMidSec,
    const Quat& qSmooth,
    double zoomUsed,
    const SensorFormatProfile& profile,
    bool rollingShutterCorrection,
    HCVertex* outVertices
) {
    generateMeshImpl(
        [&](double t) { return sampleFromStates(imuStates, t); },
        frameMidSec, qSmooth, zoomUsed, profile, rollingShutterCorrection, outVertices
    );
}

} // namespace hc
