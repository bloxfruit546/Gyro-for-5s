#include "BenchmarkMetrics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace hc {

namespace {

constexpr double kPi = 3.14159265358979323846;

double computeAxisHighFreqEnergyAbove2Hz(const std::vector<double>& signal, double fs) {
    const size_t n = signal.size();
    if (n < 6 || fs <= 4.0) return 0.0;
    double meanVal = 0.0;
    for (double v : signal) meanVal += v;
    meanVal /= static_cast<double>(n);

    std::vector<double> win(n);
    double winEnergy = 0.0;
    for (size_t k = 0; k < n; ++k) {
        const double h = (n > 1) ? 0.5 * (1.0 - std::cos(2.0 * kPi * k / (n - 1))) : 1.0;
        win[k] = (signal[k] - meanVal) * h;
        winEnergy += h * h;
    }
    if (winEnergy <= 1e-12) return 0.0;

    const size_t half = n / 2;
    double powerSum = 0.0;
    for (size_t m = 1; m <= half; ++m) {
        const double freq = static_cast<double>(m) * fs / static_cast<double>(n);
        if (freq <= 2.0) continue;
        double re = 0.0, im = 0.0;
        const double step = 2.0 * kPi * static_cast<double>(m) / static_cast<double>(n);
        for (size_t k = 0; k < n; ++k) {
            re += win[k] * std::cos(step * k);
            im -= win[k] * std::sin(step * k);
        }
        const double magSq = re * re + im * im;
        const double oneSided = (2 * m < n) ? 2.0 : 1.0;
        powerSum += (oneSided * magSq) / (static_cast<double>(n) * winEnergy);
    }
    return powerSum;
}

double computeAxisLiuScore(const std::vector<double>& omegaAxis, double dt) {
    const size_t m = omegaAxis.size();
    if (m < 4) return 1.0;
    const size_t n = m + 1;
    std::vector<double> path(n, 0.0);
    for (size_t i = 0; i < m; ++i) {
        path[i + 1] = path[i] + omegaAxis[i] * dt;
    }
    const double p0 = path.front();
    const double pEnd = path.back();
    double meanVal = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(n - 1);
        path[i] -= p0 + u * (pEnd - p0);
        meanVal += path[i];
    }
    meanVal /= static_cast<double>(n);
    for (size_t i = 0; i < n; ++i) path[i] -= meanVal;

    const size_t half = n / 2;
    if (half == 0) return 1.0;
    double totalEnergy = 0.0, low6Energy = 0.0;
    const size_t lowBins = std::min<size_t>(6, half);
    for (size_t k = 1; k <= half; ++k) {
        double re = 0.0, im = 0.0;
        const double step = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(n);
        for (size_t t = 0; t < n; ++t) {
            re += path[t] * std::cos(step * t);
            im -= path[t] * std::sin(step * t);
        }
        const double weight = (2 * k < n) ? 2.0 : 1.0;
        const double bp = weight * (re * re + im * im);
        totalEnergy += bp;
        if (k <= lowBins) low6Energy += bp;
    }
    const double rmsRad = std::sqrt(totalEnergy / (static_cast<double>(n) * static_cast<double>(n)));
    const double rawScore = (totalEnergy > 1e-12) ? std::min(1.0, std::max(0.0, low6Energy / totalEnergy)) : 1.0;
    if (rmsRad <= 0.0015) return 1.0;
    if (rmsRad < 0.0045) {
        const double u = (rmsRad - 0.0015) / 0.0030;
        const double w = u * u * (3.0 - 2.0 * u);
        return (1.0 - w) + w * rawScore;
    }
    return rawScore;
}

} // namespace

QualityReport BenchmarkMetrics::evaluateTrajectory(
    const std::vector<SolvedFramePose>& poses,
    double nominalFps,
    double accelJumpThresholdRadPerSec2
) {
    QualityReport r;
    const double fps = (nominalFps > 1.0) ? nominalFps : 30.0;
    const double dt = 1.0 / fps;
    r.frameCount = poses.size();
    r.nominalFps = fps;
    if (poses.size() < 4) return r;

    double cropSum = 0.0, zoomSum = 0.0, maxZ = 1.0, minCrop = 1.0, maxHor = 0.0;
    for (const auto& p : poses) {
        const double z = std::max(1.0, p.zoomUsed);
        const double crop = 1.0 / z;
        cropSum += crop;
        zoomSum += z;
        maxZ = std::max(maxZ, z);
        minCrop = std::min(minCrop, crop);
        maxHor = std::max(maxHor, p.horizonRollErrorDeg);
    }
    const double cnt = static_cast<double>(poses.size());
    r.meanCroppingRatio = cropSum / cnt;
    r.minCroppingRatio = minCrop;
    r.avgZoom = zoomSum / cnt;
    r.maxZoom = maxZ;
    r.maxHorizonErrorDeg = maxHor;

    const size_t m = poses.size() - 1;
    std::vector<Vec3> omega(m);
    std::vector<double> wx(m), wy(m), wz(m);
    for (size_t i = 0; i < m; ++i) {
        const Quat dq = (poses[i].qSmooth.conjugate() * poses[i + 1].qSmooth).normalized();
        omega[i] = lie::logSO3(dq) * (1.0 / dt);
        wx[i] = omega[i].x;
        wy[i] = omega[i].y;
        wz[i] = omega[i].z;
    }

    r.highFreqOmegaEnergyAbove2Hz =
        computeAxisHighFreqEnergyAbove2Hz(wx, fps) +
        computeAxisHighFreqEnergyAbove2Hz(wy, fps) +
        computeAxisHighFreqEnergyAbove2Hz(wz, fps);
    r.highFreqOmegaRmsAbove2Hz = std::sqrt(std::max(0.0, r.highFreqOmegaEnergyAbove2Hz));

    const double lx = computeAxisLiuScore(wx, dt);
    const double ly = computeAxisLiuScore(wy, dt);
    const double lz = computeAxisLiuScore(wz, dt);
    r.liuStabilityScore = std::min({lx, ly, lz});
    r.liuStabilityScoreMean = (lx + ly + lz) / 3.0;

    std::vector<Vec3> accel(m - 1);
    for (size_t i = 0; i + 1 < m; ++i) {
        accel[i] = (omega[i + 1] - omega[i]) * (1.0 / dt);
    }
    double jerkSq = 0.0;
    size_t jerkCnt = 0;
    int jumps = 0;
    double maxJump = 0.0;
    for (size_t i = 1; i < accel.size(); ++i) {
        const Vec3 da = accel[i] - accel[i - 1];
        const double mag = da.norm();
        maxJump = std::max(maxJump, mag);
        if (mag > accelJumpThresholdRadPerSec2) ++jumps;
        const Vec3 j = da * (1.0 / dt);
        jerkSq += j.normSquared();
        ++jerkCnt;
    }
    r.jerkRms = (jerkCnt > 0) ? std::sqrt(jerkSq / static_cast<double>(jerkCnt)) : 0.0;
    r.accelDiscontinuityCount = jumps;
    r.maxAccelJumpRadPerSec2 = maxJump;
    return r;
}

std::string BenchmarkMetrics::toJson(const QualityReport& r, const std::string& clipName) {
    char buf[1024];
    std::snprintf(
        buf, sizeof(buf),
        "{\n"
        "  \"clipName\": \"%s\",\n"
        "  \"frameCount\": %zu,\n"
        "  \"nominalFps\": %.3f,\n"
        "  \"highFreqOmegaEnergyAbove2Hz\": %.6f,\n"
        "  \"highFreqOmegaRmsAbove2Hz\": %.6f,\n"
        "  \"jerkRms\": %.6f,\n"
        "  \"liuStabilityScore\": %.6f,\n"
        "  \"liuStabilityScoreMean\": %.6f,\n"
        "  \"meanCroppingRatio\": %.6f,\n"
        "  \"minCroppingRatio\": %.6f,\n"
        "  \"avgZoom\": %.6f,\n"
        "  \"maxZoom\": %.6f,\n"
        "  \"accelDiscontinuityCount\": %d,\n"
        "  \"maxAccelJumpRadPerSec2\": %.6f,\n"
        "  \"maxHorizonErrorDeg\": %.6f,\n"
        "  \"meshMaxGeometricErrorPx\": %.6f\n"
        "}",
        clipName.c_str(),
        r.frameCount,
        r.nominalFps,
        r.highFreqOmegaEnergyAbove2Hz,
        r.highFreqOmegaRmsAbove2Hz,
        r.jerkRms,
        r.liuStabilityScore,
        r.liuStabilityScoreMean,
        r.meanCroppingRatio,
        r.minCroppingRatio,
        r.avgZoom,
        r.maxZoom,
        r.accelDiscontinuityCount,
        r.maxAccelJumpRadPerSec2,
        r.maxHorizonErrorDeg,
        r.meshMaxGeometricErrorPx
    );
    return std::string(buf);
}

} // namespace hc
