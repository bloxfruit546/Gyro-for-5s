#include "OpticalAutoSync.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>

namespace hc {

namespace {

int computeSadPatch(
    const uint8_t* img0, int w0,
    const uint8_t* img1, int w1,
    int u0, int v0,
    int u1, int v1,
    int radius
) {
    int sad = 0;
    for (int dy = -radius; dy <= radius; ++dy) {
        const uint8_t* r0 = img0 + (v0 + dy) * w0 + (u0 - radius);
        const uint8_t* r1 = img1 + (v1 + dy) * w1 + (u1 - radius);
        for (int dx = 0; dx <= 2 * radius; ++dx) {
            sad += std::abs(static_cast<int>(r0[dx]) - static_cast<int>(r1[dx]));
        }
    }
    return sad;
}

double computePatchGradient(const uint8_t* img, int w, int u, int v, int radius) {
    double gradSum = 0.0;
    int cnt = 0;
    for (int dy = -radius; dy <= radius; ++dy) {
        const uint8_t* row = img + (v + dy) * w;
        const uint8_t* rowDn = img + (v + dy + 1) * w;
        for (int dx = -radius; dx <= radius; ++dx) {
            const int gx = std::abs(static_cast<int>(row[u + dx + 1]) - static_cast<int>(row[u + dx]));
            const int gy = std::abs(static_cast<int>(rowDn[u + dx]) - static_cast<int>(row[u + dx]));
            gradSum += static_cast<double>(gx + gy);
            ++cnt;
        }
    }
    return (cnt > 0) ? (gradSum / static_cast<double>(cnt)) : 0.0;
}

bool solve3x3(double A[3][3], double b[3], double x[3]) {
    for (int col = 0; col < 3; ++col) {
        int pivot = col;
        double maxVal = std::fabs(A[col][col]);
        for (int r = col + 1; r < 3; ++r) {
            if (std::fabs(A[r][col]) > maxVal) {
                maxVal = std::fabs(A[r][col]);
                pivot = r;
            }
        }
        if (maxVal < 1e-10) {
            return false;
        }
        if (pivot != col) {
            for (int c = col; c < 3; ++c) {
                std::swap(A[col][c], A[pivot][c]);
            }
            std::swap(b[col], b[pivot]);
        }
        const double invDiag = 1.0 / A[col][col];
        for (int r = col + 1; r < 3; ++r) {
            const double factor = A[r][col] * invDiag;
            for (int c = col; c < 3; ++c) {
                A[r][c] -= factor * A[col][c];
            }
            b[r] -= factor * b[col];
        }
    }

    for (int r = 2; r >= 0; --r) {
        double sum = b[r];
        for (int c = r + 1; c < 3; ++c) {
            sum -= A[r][c] * x[c];
        }
        x[r] = sum / A[r][r];
    }
    return true;
}

bool estimateVisualOmegaPair(
    const LumaSyncFrame& f0,
    const LumaSyncFrame& f1,
    double fxDs,
    double fyDs,
    double cxDs,
    double cyDs,
    Vec3& outOmega
) {
    if (f0.width < 80 || f0.height < 60 || f0.width != f1.width || f0.height != f1.height) {
        return false;
    }
    const double dt = f1.frameMidSec - f0.frameMidSec;
    if (dt < 0.002 || dt > 0.12) {
        return false;
    }

    const int w = f0.width;
    const int h = f0.height;
    const int radius = 4; // 9x9 patch
    const int searchRange = std::min(18, std::max(8, std::min(w, h) / 6));
    const int margin = radius + searchRange + 2;
    if (w <= 2 * margin || h <= 2 * margin) {
        return false;
    }

    struct FlowObs {
        double xn;
        double yn;
        double vx;
        double vy;
    };
    std::vector<FlowObs> obs;
    obs.reserve(15);

    for (int gy = 0; gy < 3; ++gy) {
        const int v0 = margin + ((h - 2 * margin) * (gy + 1)) / 4;
        for (int gx = 0; gx < 5; ++gx) {
            const int u0 = margin + ((w - 2 * margin) * (gx + 1)) / 6;
            if (computePatchGradient(f0.luma.data(), w, u0, v0, radius) < 3.5) {
                continue;
            }

            int bestDx = 0;
            int bestDy = 0;
            int bestSad = 1e9;
            for (int dy = -searchRange; dy <= searchRange; dy += 2) {
                for (int dx = -searchRange; dx <= searchRange; dx += 2) {
                    const int s = computeSadPatch(f0.luma.data(), w, f1.luma.data(), w, u0, v0, u0 + dx, v0 + dy, radius);
                    if (s < bestSad) {
                        bestSad = s;
                        bestDx = dx;
                        bestDy = dy;
                    }
                }
            }

            const int cDx = bestDx;
            const int cDy = bestDy;
            for (int dy = cDy - 1; dy <= cDy + 1; ++dy) {
                for (int dx = cDx - 1; dx <= cDx + 1; ++dx) {
                    if (std::abs(dx) > searchRange || std::abs(dy) > searchRange) continue;
                    const int s = computeSadPatch(f0.luma.data(), w, f1.luma.data(), w, u0, v0, u0 + dx, v0 + dy, radius);
                    if (s < bestSad) {
                        bestSad = s;
                        bestDx = dx;
                        bestDy = dy;
                    }
                }
            }

            // 1D parabolic sub-pixel refinement in X and Y
            double subDx = static_cast<double>(bestDx);
            double subDy = static_cast<double>(bestDy);
            if (std::abs(bestDx) < searchRange) {
                const int sL = computeSadPatch(f0.luma.data(), w, f1.luma.data(), w, u0, v0, u0 + bestDx - 1, v0 + bestDy, radius);
                const int sR = computeSadPatch(f0.luma.data(), w, f1.luma.data(), w, u0, v0, u0 + bestDx + 1, v0 + bestDy, radius);
                const double denom = 2.0 * static_cast<double>(sL - 2 * bestSad + sR);
                if (denom > 1e-3) {
                    subDx += std::max(-0.5, std::min(0.5, static_cast<double>(sL - sR) / denom));
                }
            }
            if (std::abs(bestDy) < searchRange) {
                const int sU = computeSadPatch(f0.luma.data(), w, f1.luma.data(), w, u0, v0, u0 + bestDx, v0 + bestDy - 1, radius);
                const int sD = computeSadPatch(f0.luma.data(), w, f1.luma.data(), w, u0, v0, u0 + bestDx, v0 + bestDy + 1, radius);
                const double denom = 2.0 * static_cast<double>(sU - 2 * bestSad + sD);
                if (denom > 1e-3) {
                    subDy += std::max(-0.5, std::min(0.5, static_cast<double>(sU - sD) / denom));
                }
            }

            // Static camera background tracks OPPOSITE to camera rotation (+dx_img = +vx_norm * fxDs * dt)
            const double xn = (static_cast<double>(u0) - cxDs) / fxDs;
            const double yn = (static_cast<double>(v0) - cyDs) / fyDs;
            const double vx = subDx / (fxDs * dt);
            const double vy = subDy / (fyDs * dt);
            obs.push_back({xn, yn, vx, vy});
        }
    }

    if (obs.size() < 5) {
        return false;
    }

    double omega[3] = {0.0, 0.0, 0.0};
    constexpr double kHuberDelta = 0.25;
    for (int iter = 0; iter < 4; ++iter) {
        double A[3][3] = {};
        double b[3] = {};
        for (const auto& o : obs) {
            // Rotational optical flow Jacobian for camera angular velocity w = (wx, wy, wz):
            //   vx =  xn*yn*wx - (1 + xn^2)*wy + yn*wz
            //   vy = (1 + yn^2)*wx - xn*yn*wy - xn*wz
            const double jx[3] = {o.xn * o.yn, -(1.0 + o.xn * o.xn), o.yn};
            const double jy[3] = {1.0 + o.yn * o.yn, -o.xn * o.yn, -o.xn};

            double wxW = 1.0;
            double wyW = 1.0;
            if (iter > 0) {
                const double px = jx[0] * omega[0] + jx[1] * omega[1] + jx[2] * omega[2];
                const double py = jy[0] * omega[0] + jy[1] * omega[1] + jy[2] * omega[2];
                const double rx = std::fabs(o.vx - px);
                const double ry = std::fabs(o.vy - py);
                if (rx > kHuberDelta) wxW = kHuberDelta / rx;
                if (ry > kHuberDelta) wyW = kHuberDelta / ry;
            }

            for (int r = 0; r < 3; ++r) {
                b[r] += wxW * jx[r] * o.vx + wyW * jy[r] * o.vy;
                for (int c = 0; c < 3; ++c) {
                    A[r][c] += wxW * jx[r] * jx[c] + wyW * jy[r] * jy[c];
                }
            }
        }
        double sol[3] = {};
        if (!solve3x3(A, b, sol)) {
            return false;
        }
        omega[0] = sol[0];
        omega[1] = sol[1];
        omega[2] = sol[2];
    }

    outOmega = Vec3(omega[0], omega[1], omega[2]);
    return std::isfinite(outOmega.x) && std::isfinite(outOmega.y) && std::isfinite(outOmega.z) && outOmega.norm() < 12.0;
}

Vec3 sampleRawGyroAt(const std::vector<HCImuSampleRecord>& gyro, double t) {
    if (gyro.empty()) return Vec3(0.0, 0.0, 0.0);
    if (t <= gyro.front().timestampSec) return Vec3(gyro.front().x, gyro.front().y, gyro.front().z);
    if (t >= gyro.back().timestampSec) return Vec3(gyro.back().x, gyro.back().y, gyro.back().z);
    auto it = std::lower_bound(
        gyro.begin(), gyro.end(), t,
        [](const HCImuSampleRecord& r, double ts) { return r.timestampSec < ts; }
    );
    if (it == gyro.begin()) return Vec3(it->x, it->y, it->z);
    const auto& g1 = *it;
    const auto& g0 = *(it - 1);
    const double span = g1.timestampSec - g0.timestampSec;
    if (span <= 1e-9) return Vec3(g0.x, g0.y, g0.z);
    const double u = (t - g0.timestampSec) / span;
    return Vec3(
        g0.x + u * (g1.x - g0.x),
        g0.y + u * (g1.y - g0.y),
        g0.z + u * (g1.z - g0.z)
    );
}

Vec3 integrateAverageRawGyro(const std::vector<HCImuSampleRecord>& gyro, double t0, double t1) {
    if (gyro.empty() || t1 <= t0 + 1e-7) {
        return sampleRawGyroAt(gyro, 0.5 * (t0 + t1));
    }
    auto it = std::upper_bound(
        gyro.begin(), gyro.end(), t0,
        [](double val, const HCImuSampleRecord& r) { return val < r.timestampSec; }
    );
    double prevT = t0;
    Vec3 prevW = sampleRawGyroAt(gyro, t0);
    Vec3 integral(0.0, 0.0, 0.0);
    while (it != gyro.end() && it->timestampSec < t1) {
        const double curT = it->timestampSec;
        const Vec3 curW(it->x, it->y, it->z);
        const double h = curT - prevT;
        if (h > 0.0) {
            integral = integral + (prevW + curW) * (0.5 * h);
        }
        prevT = curT;
        prevW = curW;
        ++it;
    }
    const Vec3 endW = sampleRawGyroAt(gyro, t1);
    const double hEnd = t1 - prevT;
    if (hEnd > 0.0) {
        integral = integral + (prevW + endW) * (0.5 * hEnd);
    }
    return integral * (1.0 / (t1 - t0));
}

struct AxisCandidate {
    double m[9];
};

std::array<AxisCandidate, 8> buildAxisCandidates(bool isFrontCamera) {
    if (isFrontCamera) {
        return {{
            {{ 0,  1,  0, -1,  0,  0,  0,  0,  1}}, // Default front camera
            {{ 0, -1,  0, -1,  0,  0,  0,  0, -1}},
            {{ 0,  1,  0,  1,  0,  0,  0,  0, -1}},
            {{ 0, -1,  0,  1,  0,  0,  0,  0,  1}},
            {{ 1,  0,  0,  0, -1,  0,  0,  0, -1}},
            {{-1,  0,  0,  0,  1,  0,  0,  0, -1}},
            {{ 1,  0,  0,  0,  1,  0,  0,  0,  1}},
            {{-1,  0,  0,  0, -1,  0,  0,  0,  1}},
        }};
    }
    return {{
        {{ 0, -1,  0, -1,  0,  0,  0,  0, -1}}, // Default rear camera (.landscapeRight)
        {{ 0,  1,  0,  1,  0,  0,  0,  0, -1}},
        {{ 0, -1,  0,  1,  0,  0,  0,  0,  1}},
        {{ 0,  1,  0, -1,  0,  0,  0,  0,  1}},
        {{ 1,  0,  0,  0, -1,  0,  0,  0, -1}},
        {{-1,  0,  0,  0,  1,  0,  0,  0, -1}},
        {{ 1,  0,  0,  0,  1,  0,  0,  0,  1}},
        {{-1,  0,  0,  0, -1,  0,  0,  0,  1}},
    }};
}

} // namespace

const std::vector<AxisPreset>& OpticalAutoSync::getAxisPresets(bool isFrontCamera) {
    if (isFrontCamera) {
        static const std::vector<AxisPreset> frontPresets = {
            {"FrontDefault (+y,-x,+z)", { 0,  1,  0, -1,  0,  0,  0,  0,  1}},
            {"LandscapeLeft (-y,-x,-z)",{ 0, -1,  0, -1,  0,  0,  0,  0, -1}},
            {"LandscapeRight (+y,+x,-z)",{ 0, 1,  0,  1,  0,  0,  0,  0, -1}},
            {"FrontAlt (-y,+x,+z)",     { 0, -1,  0,  1,  0,  0,  0,  0,  1}},
            {"Portrait (+x,-y,-z)",     { 1,  0,  0,  0, -1,  0,  0,  0, -1}},
            {"PortraitUpside (-x,+y,-z)",{-1, 0,  0,  0,  1,  0,  0,  0, -1}},
            {"PortraitAlt (+x,+y,+z)",  { 1,  0,  0,  0,  1,  0,  0,  0,  1}},
            {"PortraitUpsideAlt (-x,-y,+z)",{-1,0,0,  0, -1,  0,  0,  0,  1}}
        };
        return frontPresets;
    }
    static const std::vector<AxisPreset> rearPresets = {
        {"LandscapeLeft (-y,-x,-z)",   { 0, -1,  0, -1,  0,  0,  0,  0, -1}},
        {"LandscapeRight (+y,+x,-z)",  { 0,  1,  0,  1,  0,  0,  0,  0, -1}},
        {"LandscapeLeftAlt (-y,+x,+z)",{ 0, -1,  0,  1,  0,  0,  0,  0,  1}},
        {"LandscapeRightAlt (+y,-x,+z)",{0,  1,  0, -1,  0,  0,  0,  0,  1}},
        {"Portrait (+x,-y,-z)",        { 1,  0,  0,  0, -1,  0,  0,  0, -1}},
        {"PortraitUpside (-x,+y,-z)",  {-1,  0,  0,  0,  1,  0,  0,  0, -1}},
        {"PortraitAlt (+x,+y,+z)",     { 1,  0,  0,  0,  1,  0,  0,  0,  1}},
        {"PortraitUpsideAlt (-x,-y,+z)",{-1, 0,  0,  0, -1,  0,  0,  0,  1}}
    };
    return rearPresets;
}

OpticalAutoSyncResult OpticalAutoSync::solve(
    const std::vector<LumaSyncFrame>& frames,
    const SensorFormatProfile& profile,
    const std::vector<HCImuSampleRecord>& gyroRecords
) {
    OpticalAutoSyncResult res;
    res.signedReadoutTimeMs = profile.readoutTimeSec * 1000.0;
    getDefaultAxisMatrix(profile.isFrontCamera, res.axisMatrix);

    if (frames.size() < 8 || gyroRecords.size() < 20 || profile.inWidth == 0 || profile.inHeight == 0) {
        return res;
    }

    struct VisPair {
        double t0;
        double t1;
        Vec3 omegaVis;
    };
    std::vector<VisPair> pairs;
    pairs.reserve(frames.size());

    double visEnergySq = 0.0;
    for (size_t i = 1; i < frames.size(); ++i) {
        const auto& f0 = frames[i - 1];
        const auto& f1 = frames[i];
        const double dt = f1.frameMidSec - f0.frameMidSec;
        if (dt < 0.002 || dt > 0.12) {
            continue;
        }
        const double sx = static_cast<double>(f0.width) / static_cast<double>(profile.inWidth);
        const double sy = static_cast<double>(f0.height) / static_cast<double>(profile.inHeight);
        Vec3 wVis(0.0, 0.0, 0.0);
        if (estimateVisualOmegaPair(f0, f1, profile.fx * sx, profile.fy * sy, profile.cx * sx, profile.cy * sy, wVis)) {
            pairs.push_back({f0.frameMidSec, f1.frameMidSec, wVis});
            visEnergySq += wVis.normSquared();
        }
    }

    if (pairs.size() < 6) {
        return res;
    }
    const double visRms = std::sqrt(visEnergySq / static_cast<double>(pairs.size()));
    if (visRms < 0.08) {
        return res;
    }

    Vec3 meanVis(0.0, 0.0, 0.0);
    for (const auto& p : pairs) meanVis = meanVis + p.omegaVis;
    meanVis = meanVis * (1.0 / static_cast<double>(pairs.size()));

    const auto& candidates = getAxisPresets(profile.isFrontCamera);

    auto evalOffset = [&](int presetIdx, double offsetMs, bool includeAccelTerm) -> double {
        const double offSec = offsetMs * 0.001;
        const double* M = candidates[static_cast<size_t>(presetIdx)].m;

        std::vector<Vec3> gCam(pairs.size());
        Vec3 meanG(0.0, 0.0, 0.0);
        for (size_t k = 0; k < pairs.size(); ++k) {
            const Vec3 gRaw = integrateAverageRawGyro(gyroRecords, pairs[k].t0 + offSec, pairs[k].t1 + offSec);
            gCam[k] = applyAxisMatrix(M, gRaw);
            meanG = meanG + gCam[k];
        }
        meanG = meanG * (1.0 / static_cast<double>(pairs.size()));

        double dotSum = 0.0, normVSq = 0.0, normGSq = 0.0;
        double dDot = 0.0, dvSq = 0.0, dgSq = 0.0;
        for (size_t k = 0; k < pairs.size(); ++k) {
            const Vec3 dv = pairs[k].omegaVis - meanVis;
            const Vec3 dg = gCam[k] - meanG;
            dotSum += dv.dot(dg);
            normVSq += dv.normSquared();
            normGSq += dg.normSquared();
            if (includeAccelTerm && k > 0 && std::fabs(pairs[k].t0 - pairs[k - 1].t1) < 0.04) {
                const Vec3 dVis = pairs[k].omegaVis - pairs[k - 1].omegaVis;
                const Vec3 dGyr = gCam[k] - gCam[k - 1];
                dDot += dVis.dot(dGyr);
                dvSq += dVis.normSquared();
                dgSq += dGyr.normSquared();
            }
        }
        const double denom = std::sqrt(normVSq * normGSq);
        const double velNcc = (denom > 1e-9) ? (dotSum / denom) : 0.0;
        if (!includeAccelTerm) return velNcc;
        const double dDen = std::sqrt(dvSq * dgSq);
        const double accNcc = (dDen > 1e-7) ? (dDot / dDen) : velNcc;
        return 0.70 * velNcc + 0.30 * accNcc;
    };

    int bestPreset = 0;
    double bestScore = -1.0;
    double bestRawNCC = -1.0;
    double bestCoarseOffset = 0.0;

    for (int pIdx = 0; pIdx < 8; ++pIdx) {
        for (double off = -80.0; off <= 80.001; off += 2.0) {
            const double ncc = evalOffset(pIdx, off, false);
            const double score = ncc + (pIdx == 0 ? 0.015 : 0.0);
            if (score > bestScore) {
                bestScore = score;
                bestRawNCC = ncc;
                bestPreset = pIdx;
                bestCoarseOffset = off;
            }
        }
    }

    // 14-iteration Golden-Section Search (< 0.005 ms resolution) maximizing 0.70*velNCC + 0.30*accNCC
    double a = bestCoarseOffset - 2.5;
    double b = bestCoarseOffset + 2.5;
    constexpr double kInvPhi = 0.6180339887498949;
    double c = b - kInvPhi * (b - a);
    double d = a + kInvPhi * (b - a);
    double fc = evalOffset(bestPreset, c, true);
    double fd = evalOffset(bestPreset, d, true);
    for (int iter = 0; iter < 14; ++iter) {
        if (fc < fd) {
            a = c; c = d; fc = fd;
            d = a + kInvPhi * (b - a);
            fd = evalOffset(bestPreset, d, true);
        } else {
            b = d; d = c; fd = fc;
            c = b - kInvPhi * (b - a);
            fc = evalOffset(bestPreset, c, true);
        }
    }
    const double bestFineOffset = 0.5 * (a + b);
    const double bestFineNCC = evalOffset(bestPreset, bestFineOffset, false);

    if (bestFineNCC < 0.62) {
        return res;
    }

    const double offSec = bestFineOffset * 0.001;
    const double* M = candidates[static_cast<size_t>(bestPreset)].m;
    std::vector<Vec3> gCamBest(pairs.size());
    for (size_t k = 0; k < pairs.size(); ++k) {
        gCamBest[k] = applyAxisMatrix(M, integrateAverageRawGyro(gyroRecords, pairs[k].t0 + offSec, pairs[k].t1 + offSec));
    }

    double fScale = 1.0;
    for (int iter = 0; iter < 5; ++iter) {
        double num = 0.0;
        double den = 0.0;
        for (size_t k = 0; k < pairs.size(); ++k) {
            const double gSq = gCamBest[k].normSquared();
            if (gSq < 0.01) continue;
            const double err = (pairs[k].omegaVis - gCamBest[k] * fScale).norm();
            const double w = (err <= 0.25) ? 1.0 : (0.25 / err);
            num += w * pairs[k].omegaVis.dot(gCamBest[k]);
            den += w * gSq;
        }
        if (den > 1e-6) {
            fScale = std::max(0.88, std::min(1.14, num / den));
        }
    }

    res.valid = true;
    res.bestOffsetMs = bestFineOffset;
    res.bestNCC = bestFineNCC;
    res.focalScale = fScale;
    res.axisPresetIndex = bestPreset;
    for (int i = 0; i < 9; ++i) {
        res.axisMatrix[i] = M[i];
    }
    return res;
}

} // namespace hc
