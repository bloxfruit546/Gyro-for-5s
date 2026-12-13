#include "CalibrationRefiner.hpp"
#include "LieSO3.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace hc {

namespace {

bool extractJsonNumber(const std::string& text, const std::string& key, double& outVal) {
    const std::string token = "\"" + key + "\"";
    const size_t pos = text.find(token);
    if (pos == std::string::npos) return false;
    const size_t colon = text.find(':', pos + token.size());
    if (colon == std::string::npos) return false;
    const char* start = text.c_str() + colon + 1;
    char* endPtr = nullptr;
    const double val = std::strtod(start, &endPtr);
    if (endPtr == start || !std::isfinite(val)) return false;
    outVal = val;
    return true;
}

bool extractJsonBool(const std::string& text, const std::string& key, bool& outVal) {
    const std::string token = "\"" + key + "\"";
    const size_t pos = text.find(token);
    if (pos == std::string::npos) return false;
    const size_t colon = text.find(':', pos + token.size());
    if (colon == std::string::npos) return false;
    const size_t tPos = text.find("true", colon + 1);
    const size_t fPos = text.find("false", colon + 1);
    const size_t commaOrBrace = text.find_first_of(",}\n", colon + 1);
    if (tPos != std::string::npos && (commaOrBrace == std::string::npos || tPos < commaOrBrace)) {
        outVal = true;
        return true;
    }
    if (fPos != std::string::npos && (commaOrBrace == std::string::npos || fPos < commaOrBrace)) {
        outVal = false;
        return true;
    }
    return false;
}

bool extractJsonArray(const std::string& text, const std::string& key, double* outArr, size_t count) {
    const std::string token = "\"" + key + "\"";
    const size_t pos = text.find(token);
    if (pos == std::string::npos) return false;
    const size_t lb = text.find('[', pos + token.size());
    const size_t rb = text.find(']', lb == std::string::npos ? pos : lb);
    if (lb == std::string::npos || rb == std::string::npos || rb <= lb) return false;
    const std::string sub = text.substr(lb + 1, rb - lb - 1);
    const char* p = sub.c_str();
    for (size_t i = 0; i < count; ++i) {
        while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ',') ++p;
        char* endPtr = nullptr;
        const double v = std::strtod(p, &endPtr);
        if (endPtr == p || !std::isfinite(v)) return false;
        outArr[i] = v;
        p = endPtr;
    }
    return true;
}

Vec3 sampleRawGyroCamAt(
    const std::vector<HCImuSampleRecord>& gyro,
    const double M[9],
    double t
) {
    if (gyro.empty()) return Vec3(0.0, 0.0, 0.0);
    auto toCam = [&](const HCImuSampleRecord& g) -> Vec3 {
        return Vec3(
            M[0] * g.x + M[1] * g.y + M[2] * g.z,
            M[3] * g.x + M[4] * g.y + M[5] * g.z,
            M[6] * g.x + M[7] * g.y + M[8] * g.z
        );
    };
    if (t <= gyro.front().timestampSec) return toCam(gyro.front());
    if (t >= gyro.back().timestampSec) return toCam(gyro.back());

    auto it = std::lower_bound(
        gyro.begin(), gyro.end(), t,
        [](const HCImuSampleRecord& rec, double v) { return rec.timestampSec < v; }
    );
    if (it == gyro.begin()) return toCam(*it);
    const auto& g1 = *it;
    const auto& g0 = *(it - 1);
    const double span = g1.timestampSec - g0.timestampSec;
    if (span <= 1e-9) return toCam(g0);
    const double alpha = (t - g0.timestampSec) / span;
    const Vec3 c0 = toCam(g0);
    const Vec3 c1 = toCam(g1);
    return c0 + (c1 - c0) * alpha;
}

Vec3 integrateAverageRawGyroCam(
    const std::vector<HCImuSampleRecord>& gyro,
    const double M[9],
    double t0,
    double t1
) {
    if (gyro.empty() || t1 <= t0 + 1e-7) {
        return sampleRawGyroCamAt(gyro, M, 0.5 * (t0 + t1));
    }

    auto it = std::upper_bound(
        gyro.begin(), gyro.end(), t0,
        [](double val, const HCImuSampleRecord& rec) { return val < rec.timestampSec; }
    );

    double prevT = t0;
    Vec3 prevW = sampleRawGyroCamAt(gyro, M, t0);
    Vec3 integral(0.0, 0.0, 0.0);

    auto toCam = [&](const HCImuSampleRecord& g) -> Vec3 {
        return Vec3(
            M[0] * g.x + M[1] * g.y + M[2] * g.z,
            M[3] * g.x + M[4] * g.y + M[5] * g.z,
            M[6] * g.x + M[7] * g.y + M[8] * g.z
        );
    };

    while (it != gyro.end() && it->timestampSec < t1) {
        const double curT = it->timestampSec;
        const Vec3 curW = toCam(*it);
        const double h = curT - prevT;
        if (h > 0.0) {
            integral = integral + (prevW + curW) * (0.5 * h);
        }
        prevT = curT;
        prevW = curW;
        ++it;
    }

    const Vec3 endW = sampleRawGyroCamAt(gyro, M, t1);
    const double hEnd = t1 - prevT;
    if (hEnd > 0.0) {
        integral = integral + (prevW + endW) * (0.5 * hEnd);
    }
    return integral * (1.0 / (t1 - t0));
}

double solveHuberLocation1D(const std::vector<double>& vals, const std::vector<double>& baseWeights, double huberDelta) {
    if (vals.empty()) return 0.0;
    std::vector<double> sorted = vals;
    std::sort(sorted.begin(), sorted.end());
    double mu = sorted[sorted.size() / 2];

    for (int iter = 0; iter < 15; ++iter) {
        double sumW = 0.0;
        double sumWY = 0.0;
        for (size_t i = 0; i < vals.size(); ++i) {
            const double r = std::fabs(vals[i] - mu);
            const double hW = (r <= huberDelta) ? 1.0 : (huberDelta / (r + 1e-9));
            const double w = baseWeights[i] * hW;
            sumW += w;
            sumWY += w * vals[i];
        }
        if (sumW > 1e-12) {
            mu = sumWY / sumW;
        }
    }
    return mu;
}

void solveHuberDeming2D(
    const std::vector<double>& v,
    const std::vector<double>& g,
    const std::vector<double>& baseW,
    double deltaVarianceRatio,
    double huberDelta,
    double slopeInit,
    double interceptInit,
    double& outSlope,
    double& outIntercept
) {
    outSlope = slopeInit;
    outIntercept = interceptInit;
    const size_t n = v.size();
    if (n < 2) return;

    for (int iter = 0; iter < 18; ++iter) {
        double sumW = 0.0, meanV = 0.0, meanG = 0.0;
        std::vector<double> weights(n, 0.0);
        for (size_t i = 0; i < n; ++i) {
            const double res = g[i] - (outSlope * v[i] + outIntercept);
            const double r = std::fabs(res);
            const double hW = (r <= huberDelta) ? 1.0 : (huberDelta / (r + 1e-9));
            const double w = baseW[i] * hW;
            weights[i] = w;
            sumW += w;
            meanV += w * v[i];
            meanG += w * g[i];
        }
        if (sumW <= 1e-12) break;
        meanV /= sumW;
        meanG /= sumW;

        double svv = 0.0, sgg = 0.0, svg = 0.0;
        for (size_t i = 0; i < n; ++i) {
            const double dv = v[i] - meanV;
            const double dg = g[i] - meanG;
            svv += weights[i] * dv * dv;
            sgg += weights[i] * dg * dg;
            svg += weights[i] * dv * dg;
        }
        if (std::fabs(svg) < 1e-12 || svv < 1e-12) break;

        const double D = sgg - deltaVarianceRatio * svv;
        const double disc = std::sqrt(D * D + 4.0 * deltaVarianceRatio * svg * svg);
        const double nextSlope = (D >= 0.0)
            ? ((D + disc) / (2.0 * svg))
            : ((2.0 * deltaVarianceRatio * svg) / (disc - D));
        if (!std::isfinite(nextSlope)) break;
        const double nextIntercept = meanG - nextSlope * meanV;
        const double diff = std::fabs(nextSlope - outSlope) + std::fabs(nextIntercept - outIntercept);
        outSlope = nextSlope;
        outIntercept = nextIntercept;
        if (diff < 1e-8) break;
    }
}

Quat integrateCalibratedSegment(
    const std::vector<HCImuSampleRecord>& sortedGyro,
    const double M[9],
    const double biasCam[3],
    const double scaleCam[3],
    double offsetA,
    double offsetB,
    double tRef,
    double tCam0,
    double tCam1
) {
    if (std::fabs(tCam1 - tCam0) < 1e-7) return Quat::identity();
    const double sign = (tCam1 >= tCam0) ? 1.0 : -1.0;
    const double tStart = std::min(tCam0, tCam1);
    const double tEnd = std::max(tCam0, tCam1);
    const int subSteps = std::max(2, static_cast<int>(std::ceil((tEnd - tStart) / 0.004)));
    const double dtSub = (tEnd - tStart) / static_cast<double>(subSteps);

    Quat q = Quat::identity();
    for (int s = 0; s < subSteps; ++s) {
        const double tMidCam = tStart + (static_cast<double>(s) + 0.5) * dtSub;
        const double tGyro = tMidCam + (offsetA + offsetB * (tMidCam - tRef)) * 0.001;
        const Vec3 wRaw = sampleRawGyroCamAt(sortedGyro, M, tGyro);
        const Vec3 wCal(
            (wRaw.x - biasCam[0]) / scaleCam[0],
            (wRaw.y - biasCam[1]) / scaleCam[1],
            (wRaw.z - biasCam[2]) / scaleCam[2]
        );
        q = lie::integrateStep(q, wCal * sign, dtSub);
    }
    return q;
}

} // namespace

std::string RefinedCalibration::toJson() const {
    char buf[1024];
    std::snprintf(
        buf, sizeof(buf),
        "{\n"
        "  \"schemaVersion\": 2,\n"
        "  \"valid\": %s,\n"
        "  \"usedPriorFallback\": %s,\n"
        "  \"axisPresetIndex\": %d,\n"
        "  \"autoOffsetA_ms\": %.6f,\n"
        "  \"driftB_msPerSec\": %.6f,\n"
        "  \"referenceStartSec\": %.6f,\n"
        "  \"scale\": [%.6f, %.6f, %.6f],\n"
        "  \"bias\": [%.6f, %.6f, %.6f],\n"
        "  \"readoutMs\": %.6f,\n"
        "  \"focalScale\": %.6f,\n"
        "  \"confidence\": %.6f,\n"
        "  \"residualRmsBefore\": %.6f,\n"
        "  \"residualRmsAfter\": %.6f,\n"
        "  \"axisMatrix\": [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f, %.6f, %.6f, %.6f]\n"
        "}",
        valid ? "true" : "false",
        usedPriorFallback ? "true" : "false",
        axisPresetIndex,
        autoOffsetA_ms,
        driftB_msPerSec,
        referenceStartSec,
        scale[0], scale[1], scale[2],
        bias[0], bias[1], bias[2],
        readoutMs,
        focalScale,
        confidence,
        residualRmsBefore,
        residualRmsAfter,
        axisMatrix[0], axisMatrix[1], axisMatrix[2],
        axisMatrix[3], axisMatrix[4], axisMatrix[5],
        axisMatrix[6], axisMatrix[7], axisMatrix[8]
    );
    return std::string(buf);
}

bool RefinedCalibration::fromJson(const std::string& jsonText, RefinedCalibration& outCal) {
    RefinedCalibration c;
    double schemaVer = 0.0;
    if (!extractJsonNumber(jsonText, "schemaVersion", schemaVer) || schemaVer < 2.0) return false;
    if (!extractJsonBool(jsonText, "valid", c.valid) || !c.valid) return false;
    extractJsonBool(jsonText, "usedPriorFallback", c.usedPriorFallback);
    double preset = 0.0;
    if (extractJsonNumber(jsonText, "axisPresetIndex", preset)) {
        c.axisPresetIndex = static_cast<int>(std::llround(preset));
    }
    extractJsonNumber(jsonText, "autoOffsetA_ms", c.autoOffsetA_ms);
    extractJsonNumber(jsonText, "driftB_msPerSec", c.driftB_msPerSec);
    extractJsonNumber(jsonText, "referenceStartSec", c.referenceStartSec);
    extractJsonArray(jsonText, "scale", c.scale, 3);
    extractJsonArray(jsonText, "bias", c.bias, 3);
    extractJsonNumber(jsonText, "readoutMs", c.readoutMs);
    extractJsonNumber(jsonText, "focalScale", c.focalScale);
    extractJsonNumber(jsonText, "confidence", c.confidence);
    extractJsonNumber(jsonText, "residualRmsBefore", c.residualRmsBefore);
    extractJsonNumber(jsonText, "residualRmsAfter", c.residualRmsAfter);
    extractJsonArray(jsonText, "axisMatrix", c.axisMatrix, 9);
    outCal = c;
    return true;
}

bool RefinedCalibration::saveJsonFile(const std::string& path, const RefinedCalibration& cal) {
    std::ofstream ofs(path, std::ios::out | std::ios::trunc);
    if (!ofs.is_open()) return false;
    ofs << cal.toJson() << "\n";
    return ofs.good();
}

bool RefinedCalibration::loadJsonFile(const std::string& path, RefinedCalibration& outCal) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return false;
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return fromJson(ss.str(), outCal);
}

double CalibrationRefiner::computeMedian(std::vector<double> values) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const size_t n = values.size();
    return (n % 2 == 1) ? values[n / 2] : (0.5 * (values[n / 2 - 1] + values[n / 2]));
}

CalibrationModePrior CalibrationRefiner::computeModePriorFromHistory(
    const std::vector<double>& readoutMsHist,
    const std::vector<double>& focalScaleHist,
    const std::vector<double>& scaleXHist,
    const std::vector<double>& scaleYHist,
    const std::vector<double>& scaleZHist,
    double defaultReadoutMs
) {
    CalibrationModePrior prior;
    prior.readoutMs = defaultReadoutMs;
    if (readoutMsHist.empty()) return prior;
    prior.hasPrior = true;
    prior.readoutMs = computeMedian(readoutMsHist);
    if (!focalScaleHist.empty()) prior.focalScale = computeMedian(focalScaleHist);
    if (!scaleXHist.empty()) prior.scale[0] = computeMedian(scaleXHist);
    if (!scaleYHist.empty()) prior.scale[1] = computeMedian(scaleYHist);
    if (!scaleZHist.empty()) prior.scale[2] = computeMedian(scaleZHist);
    return prior;
}

CalibrationRefiner::CalibrationRefiner() = default;

void CalibrationRefiner::reset(
    const HCMetaHeader& header,
    const std::vector<HCImuSampleRecord>& gyroRecords,
    const std::vector<HCFrameMetaRecord>& frames,
    const CalibrationModePrior* prior,
    const OpticalAutoSyncResult* initialSync,
    bool motoActionMode
) {
    header_ = header;
    sortedGyro_ = gyroRecords;
    std::sort(sortedGyro_.begin(), sortedGyro_.end(), [](const HCImuSampleRecord& a, const HCImuSampleRecord& b) {
        return a.timestampSec < b.timestampSec;
    });
    frames_ = frames;
    prior_ = prior ? *prior : CalibrationModePrior{};
    if (!prior || !prior->hasPrior) {
        prior_.readoutMs = header.readoutTimeSec * 1000.0;
    }
    hasInitialSync_ = (initialSync != nullptr && initialSync->valid);
    if (hasInitialSync_) {
        initialSync_ = *initialSync;
    } else {
        initialSync_ = OpticalAutoSyncResult{};
    }
    motoActionMode_ = motoActionMode;
    firstFrameW_ = 0;
    firstFrameH_ = 0;
    hasPrev_ = false;
    prevCenterSec_ = 0.0;
    visPairs_.clear();
    pointFrames_.clear();
}

void CalibrationRefiner::setInitialSync(const OpticalAutoSyncResult& initialSync) {
    hasInitialSync_ = initialSync.valid;
    if (hasInitialSync_) {
        initialSync_ = initialSync;
    }
}

bool CalibrationRefiner::pushDownsampledLumaFrame(
    const uint8_t* luma,
    int width,
    int height,
    double ptsSec,
    size_t frameIndex
) {
    if (!luma || width < 64 || height < 48) return false;
    if (firstFrameW_ == 0) {
        firstFrameW_ = width;
        firstFrameH_ = height;
    }

    double tCenter = ptsSec + 0.5 * 0.005 + 0.5 * header_.readoutTimeSec;
    if (frameIndex < frames_.size()) {
        tCenter = frames_[frameIndex].ptsSec
            + 0.5 * static_cast<double>(frames_[frameIndex].exposureSec)
            + 0.5 * header_.readoutTimeSec;
    }

    if (!hasPrev_) {
        VirtualGyroEngine::buildPyramid(luma, width, height, tCenter, prevPyr_);
        prevCenterSec_ = tCenter;
        hasPrev_ = true;
        return true;
    }

    VirtualGyroEngine::buildPyramid(luma, width, height, tCenter, currPyr_);

    const double baseW = (header_.inWidth > 0) ? static_cast<double>(header_.inWidth) : 1920.0;
    const double baseH = (header_.inHeight > 0) ? static_cast<double>(header_.inHeight) : 1080.0;
    const double initFocalScale = hasInitialSync_ ? initialSync_.focalScale : prior_.focalScale;

    VirtualGyroConfig cfg{};
    cfg.videoWidth = static_cast<uint32_t>(baseW);
    cfg.videoHeight = static_cast<uint32_t>(baseH);
    cfg.nominalFps = header_.nominalFps;
    cfg.readoutTimeSec = header_.readoutTimeSec;
    cfg.lensFx = ((header_.fx > 10.0) ? header_.fx : 1815.0) * initFocalScale;
    cfg.lensFy = ((header_.fy > 10.0) ? header_.fy : 1815.0) * initFocalScale;
    cfg.lensCx = (header_.cx > 10.0) ? header_.cx : (0.5 * baseW);
    cfg.lensCy = (header_.cy > 10.0) ? header_.cy : (0.5 * baseH);

    VirtualGyroEngine::VisualOmegaSample visSample{};
    double inlierRatio = 0.0;
    int inlierCount = 0;
    std::vector<VirtualGyroEngine::TrackedPointPair> pts;
    const bool ok = VirtualGyroEngine::estimateRotationBetweenPyramids(
        prevPyr_, currPyr_, cfg, visSample, inlierRatio, &inlierCount, &pts
    );

    VisPairSample vp;
    vp.t0 = prevCenterSec_;
    vp.t1 = tCenter;
    vp.tMid = 0.5 * (prevCenterSec_ + tCenter);
    vp.dt = tCenter - prevCenterSec_;
    vp.valid = ok && (vp.dt > 1e-4 && vp.dt < 0.20);
    if (vp.valid) {
        vp.wxVis = visSample.wxCam;
        vp.wyVis = visSample.wyCam;
        vp.wzVis = visSample.wzCam;
        vp.inlierRatio = inlierRatio;
        vp.inlierCount = inlierCount;

        const bool scanAlongX = (baseW < baseH);
        if (!pts.empty()) {
            double r0Sum = 0.0, r1Sum = 0.0;
            for (const auto& pt : pts) {
                const double r0 = scanAlongX ? ((pt.u0 / std::max(1.0, baseW - 1.0)) - 0.5)
                                             : ((pt.v0 / std::max(1.0, baseH - 1.0)) - 0.5);
                const double r1 = scanAlongX ? ((pt.u1 / std::max(1.0, baseW - 1.0)) - 0.5)
                                             : ((pt.v1 / std::max(1.0, baseH - 1.0)) - 0.5);
                r0Sum += r0;
                r1Sum += r1;
            }
            vp.meanRow0 = r0Sum / static_cast<double>(pts.size());
            vp.meanRow1 = r1Sum / static_cast<double>(pts.size());
        }

        const double motionScore = std::hypot(vp.wxVis, std::hypot(vp.wyVis, vp.wzVis));
        const double minMotion = motoActionMode_ ? 0.16 : 0.12;
        if (inlierRatio >= 0.55 && pts.size() >= 12 && motionScore >= minMotion) {
            PointPairFrame pf;
            pf.t0 = vp.t0;
            pf.t1 = vp.t1;
            pf.motionScore = motionScore * inlierRatio;
            const size_t stride = std::max<size_t>(1, pts.size() / 16);
            for (size_t k = 0; k < pts.size() && pf.pts.size() < 16; k += stride) {
                pf.pts.push_back(pts[k]);
            }
            if (pointFrames_.size() < 180) {
                pointFrames_.push_back(std::move(pf));
            } else {
                auto minIt = std::min_element(
                    pointFrames_.begin(), pointFrames_.end(),
                    [](const PointPairFrame& a, const PointPairFrame& b) { return a.motionScore < b.motionScore; }
                );
                if (minIt != pointFrames_.end() && pf.motionScore > minIt->motionScore) {
                    *minIt = std::move(pf);
                }
            }
        }
    }
    visPairs_.push_back(vp);

    std::swap(prevPyr_, currPyr_);
    prevCenterSec_ = tCenter;
    return true;
}

RefinedCalibration CalibrationRefiner::finalize() {
    RefinedCalibration out;
    const bool isFront = (header_.isFrontCamera != 0);
    const auto& presets = OpticalAutoSync::getAxisPresets(isFront);
    out.axisPresetIndex = (hasInitialSync_ && initialSync_.bestOffsetMs >= -85.0 &&
                           initialSync_.axisPresetIndex >= 0 &&
                           static_cast<size_t>(initialSync_.axisPresetIndex) < presets.size())
        ? initialSync_.axisPresetIndex
        : 0;
    std::copy(std::begin(presets[static_cast<size_t>(out.axisPresetIndex)].m),
              std::end(presets[static_cast<size_t>(out.axisPresetIndex)].m),
              std::begin(out.axisMatrix));
    if (hasInitialSync_) {
        std::copy(std::begin(initialSync_.axisMatrix), std::end(initialSync_.axisMatrix), std::begin(out.axisMatrix));
    }

    double defM[9];
    getDefaultAxisMatrix(isFront, defM);
    const Vec3 iosBias(
        defM[0] * header_.biasX + defM[3] * header_.biasY + defM[6] * header_.biasZ,
        defM[1] * header_.biasX + defM[4] * header_.biasY + defM[7] * header_.biasZ,
        defM[2] * header_.biasX + defM[5] * header_.biasY + defM[8] * header_.biasZ
    );
    const Vec3 mappedInitBias = applyAxisMatrix(out.axisMatrix, iosBias);
    out.bias[0] = mappedInitBias.x;
    out.bias[1] = mappedInitBias.y;
    out.bias[2] = mappedInitBias.z;
    out.scale[0] = prior_.scale[0];
    out.scale[1] = prior_.scale[1];
    out.scale[2] = prior_.scale[2];
    out.readoutMs = (hasInitialSync_ && initialSync_.hasReadoutEstimate) ? initialSync_.signedReadoutTimeMs : prior_.readoutMs;
    out.focalScale = hasInitialSync_ ? initialSync_.focalScale : prior_.focalScale;
    out.autoOffsetA_ms = hasInitialSync_ ? initialSync_.bestOffsetMs : 0.0;
    out.driftB_msPerSec = 0.0;
    out.referenceStartSec = visPairs_.empty() ? 0.0 : visPairs_.front().t0;

    if (visPairs_.size() < 8 || sortedGyro_.size() < 20) {
        out.usedPriorFallback = true;
        out.valid = true;
        return out;
    }

    std::vector<size_t> goodIdx;
    goodIdx.reserve(visPairs_.size());
    double inlierSum = 0.0;
    double visEnergyTotal = 0.0;
    for (size_t i = 0; i < visPairs_.size(); ++i) {
        const auto& vp = visPairs_[i];
        if (vp.valid && vp.inlierRatio >= 0.45 && vp.inlierCount >= 8) {
            goodIdx.push_back(i);
            inlierSum += vp.inlierRatio;
            visEnergyTotal += (vp.wxVis * vp.wxVis + vp.wyVis * vp.wyVis + vp.wzVis * vp.wzVis) * vp.dt;
        }
    }

    const double validFrac = static_cast<double>(goodIdx.size()) / static_cast<double>(visPairs_.size());
    const double meanInlier = goodIdx.empty() ? 0.0 : (inlierSum / static_cast<double>(goodIdx.size()));

    if (!hasInitialSync_ && goodIdx.size() >= 8 && visEnergyTotal >= 0.005) {
        int bestP = 0;
        double bestOff = 0.0;
        double bestScore = -1.0;
        for (size_t pIdx = 0; pIdx < presets.size(); ++pIdx) {
            const double* M = presets[pIdx].m;
            for (int off = -80; off <= 80; off += 2) {
                const double offSec = off * 0.001;
                double dotSum = 0.0, vSq = 0.0, gSq = 0.0;
                Vec3 meanG(0, 0, 0), meanV(0, 0, 0);
                std::vector<Vec3> gList;
                gList.reserve(goodIdx.size());
                for (size_t idx : goodIdx) {
                    const auto& vp = visPairs_[idx];
                    const Vec3 gAvg = integrateAverageRawGyroCam(sortedGyro_, M, vp.t0 + offSec, vp.t1 + offSec);
                    gList.push_back(gAvg);
                    meanG = meanG + gAvg;
                    meanV = meanV + Vec3(vp.wxVis, vp.wyVis, vp.wzVis);
                }
                const double invN = 1.0 / static_cast<double>(goodIdx.size());
                meanG = meanG * invN;
                meanV = meanV * invN;
                for (size_t k = 0; k < goodIdx.size(); ++k) {
                    const auto& vp = visPairs_[goodIdx[k]];
                    const Vec3 dv = Vec3(vp.wxVis, vp.wyVis, vp.wzVis) - meanV;
                    const Vec3 dg = gList[k] - meanG;
                    dotSum += dv.dot(dg);
                    vSq += dv.normSquared();
                    gSq += dg.normSquared();
                }
                const double den = std::sqrt(vSq * gSq);
                const double ncc = (den > 1e-9) ? (dotSum / den) : 0.0;
                if (ncc > bestScore) {
                    bestScore = ncc;
                    bestP = static_cast<int>(pIdx);
                    bestOff = static_cast<double>(off);
                }
            }
        }
        out.axisPresetIndex = bestP;
        std::copy(std::begin(presets[static_cast<size_t>(bestP)].m),
                  std::end(presets[static_cast<size_t>(bestP)].m),
                  std::begin(out.axisMatrix));
        out.autoOffsetA_ms = bestOff;
        const Vec3 mappedBestBias = applyAxisMatrix(out.axisMatrix, iosBias);
        out.bias[0] = mappedBestBias.x;
        out.bias[1] = mappedBestBias.y;
        out.bias[2] = mappedBestBias.z;
    }

    const double* M = out.axisMatrix;
    const double initOffsetMs = out.autoOffsetA_ms;

    auto computeResidualRms = [&](double offA, double offB, double rsMs, const double sc[3], const double bi[3]) -> double {
        if (goodIdx.empty()) return 0.0;
        const double rsSec = rsMs * 0.001;
        double sumSq = 0.0;
        for (size_t idx : goodIdx) {
            const auto& vp = visPairs_[idx];
            const double tv0 = vp.t0 + vp.meanRow0 * rsSec;
            const double tv1 = vp.t1 + vp.meanRow1 * rsSec;
            const double dtEff = std::max(1e-4, tv1 - tv0);
            const double d0 = (offA + offB * (tv0 - out.referenceStartSec)) * 0.001;
            const double d1 = (offA + offB * (tv1 - out.referenceStartSec)) * 0.001;
            const Vec3 gAvg = integrateAverageRawGyroCam(sortedGyro_, M, tv0 + d0, tv1 + d1);
            const double scaleDt = vp.dt / dtEff;
            const double ex = gAvg.x - (sc[0] * (vp.wxVis * scaleDt) + bi[0]);
            const double ey = gAvg.y - (sc[1] * (vp.wyVis * scaleDt) + bi[1]);
            const double ez = gAvg.z - (sc[2] * (vp.wzVis * scaleDt) + bi[2]);
            sumSq += ex * ex + ey * ey + ez * ez;
        }
        return std::sqrt(sumSq / static_cast<double>(3 * goodIdx.size()));
    };

    const double unitScale[3] = {1.0, 1.0, 1.0};
    out.residualRmsBefore = computeResidualRms(initOffsetMs, 0.0, out.readoutMs, unitScale, out.bias);

    if (goodIdx.size() < 10 || validFrac < 0.35 || meanInlier < 0.50 || visEnergyTotal < 0.008) {
        out.confidence = std::min(0.40, validFrac * meanInlier);
        out.residualRmsAfter = out.residualRmsBefore;
        out.usedPriorFallback = true;
        out.valid = true;
        return out;
    }

    const double tClipStart = visPairs_[goodIdx.front()].t0;
    const double tClipEnd = visPairs_[goodIdx.back()].t1;
    const double clipSpan = std::max(0.0, tClipEnd - tClipStart);
    const double winLen = (clipSpan >= 4.0) ? 4.0 : std::max(1.0, clipSpan);
    const double winStep = 2.0;

    struct WinOffset {
        double tMid;
        double offsetMs;
        double weight;
        double peakNcc;
    };
    std::vector<WinOffset> winOffsets;

    for (double wStart = tClipStart; wStart <= tClipEnd - 0.5 * winLen + 1e-4; wStart += winStep) {
        const double wEnd = wStart + winLen;
        std::vector<size_t> winPairs;
        double winEnergy = 0.0;
        for (size_t idx : goodIdx) {
            const auto& vp = visPairs_[idx];
            if (vp.tMid >= wStart && vp.tMid <= wEnd) {
                winPairs.push_back(idx);
                winEnergy += (vp.wxVis * vp.wxVis + vp.wyVis * vp.wyVis + vp.wzVis * vp.wzVis) * vp.dt;
            }
        }
        if (winPairs.size() < 8 || winEnergy < 0.005) continue;

        auto evalWindowNcc = [&](double offMs) -> double {
            const double offSec = offMs * 0.001;
            std::vector<Vec3> gArr;
            gArr.reserve(winPairs.size());
            Vec3 meanG(0, 0, 0), meanV(0, 0, 0);
            for (size_t idx : winPairs) {
                const auto& vp = visPairs_[idx];
                const Vec3 gAvg = integrateAverageRawGyroCam(sortedGyro_, M, vp.t0 + offSec, vp.t1 + offSec);
                gArr.push_back(gAvg);
                meanG = meanG + gAvg;
                meanV = meanV + Vec3(vp.wxVis, vp.wyVis, vp.wzVis);
            }
            const double invN = 1.0 / static_cast<double>(winPairs.size());
            meanG = meanG * invN;
            meanV = meanV * invN;

            double dotSum = 0.0, vSq = 0.0, gSq = 0.0;
            double dDot = 0.0, dvSq = 0.0, dgSq = 0.0;
            for (size_t k = 0; k < winPairs.size(); ++k) {
                const auto& vp = visPairs_[winPairs[k]];
                const Vec3 v = Vec3(vp.wxVis, vp.wyVis, vp.wzVis) - meanV;
                const Vec3 g = gArr[k] - meanG;
                dotSum += v.dot(g);
                vSq += v.normSquared();
                gSq += g.normSquared();
                if (k > 0) {
                    const auto& vpPrev = visPairs_[winPairs[k - 1]];
                    const Vec3 dv = Vec3(vp.wxVis - vpPrev.wxVis, vp.wyVis - vpPrev.wyVis, vp.wzVis - vpPrev.wzVis);
                    const Vec3 dg = gArr[k] - gArr[k - 1];
                    dDot += dv.dot(dg);
                    dvSq += dv.normSquared();
                    dgSq += dg.normSquared();
                }
            }
            const double vDen = std::sqrt(vSq * gSq);
            const double velNcc = (vDen > 1e-9) ? (dotSum / vDen) : 0.0;
            const double dDen = std::sqrt(dvSq * dgSq);
            const double accNcc = (dDen > 1e-7) ? (dDot / dDen) : velNcc;
            return 0.70 * velNcc + 0.30 * accNcc;
        };

        std::array<double, 41> curve{};
        int bestK = 20;
        double bestVal = -2.0;
        for (int k = 0; k <= 40; ++k) {
            const double candMs = initOffsetMs + static_cast<double>(k - 20);
            const double val = evalWindowNcc(candMs);
            curve[static_cast<size_t>(k)] = val;
            if (val > bestVal) {
                bestVal = val;
                bestK = k;
            }
        }
        double peakOffsetMs = initOffsetMs + static_cast<double>(bestK - 20);
        if (bestK > 0 && bestK < 40) {
            const double yL = curve[static_cast<size_t>(bestK - 1)];
            const double yC = curve[static_cast<size_t>(bestK)];
            const double yR = curve[static_cast<size_t>(bestK + 1)];
            const double denom = 2.0 * (yL - 2.0 * yC + yR);
            if (std::fabs(denom) > 1e-8 && denom < 0.0) {
                peakOffsetMs += std::min(0.5, std::max(-0.5, (yL - yR) / denom));
            }
        }
        const double refinedNcc = evalWindowNcc(peakOffsetMs);
        if (refinedNcc >= 0.65) {
            const double tWinMid = 0.5 * (visPairs_[winPairs.front()].tMid + visPairs_[winPairs.back()].tMid);
            winOffsets.push_back({tWinMid, peakOffsetMs, refinedNcc * std::sqrt(winEnergy), refinedNcc});
        }
        if (wEnd >= tClipEnd - 1e-4) break;
    }

    double solvedOffsetA = initOffsetMs;
    double solvedOffsetB = 0.0;
    double avgPeakNcc = hasInitialSync_ ? initialSync_.bestNCC : 0.75;
    if (winOffsets.size() >= 2) {
        std::vector<double> wt, wy, ww;
        double nccSum = 0.0, tMinW = 1e18, tMaxW = -1e18;
        for (const auto& wo : winOffsets) {
            wt.push_back(wo.tMid - out.referenceStartSec);
            wy.push_back(wo.offsetMs);
            ww.push_back(wo.weight);
            nccSum += wo.peakNcc;
            tMinW = std::min(tMinW, wo.tMid);
            tMaxW = std::max(tMaxW, wo.tMid);
        }
        avgPeakNcc = nccSum / static_cast<double>(winOffsets.size());
        if (winOffsets.size() >= 4 && (tMaxW - tMinW) >= 8.0) {
            solveHuberDeming2D(wt, wy, ww, 1e6, 1.0, 0.0, initOffsetMs, solvedOffsetB, solvedOffsetA);
            solvedOffsetB = std::max(-0.20, std::min(0.20, solvedOffsetB));
        } else {
            solvedOffsetA = solveHuberLocation1D(wy, ww, 1.0);
            solvedOffsetB = 0.0;
        }
    } else if (winOffsets.size() == 1) {
        solvedOffsetA = winOffsets[0].offsetMs;
        solvedOffsetB = 0.0;
        avgPeakNcc = winOffsets[0].peakNcc;
    }

    auto solvePerAxisScaleAndBias = [&](double focalVisScaleFactor, double rsMs, double outScale[3], double outBias[3]) {
        const size_t nGood = goodIdx.size();
        const double rsSec = rsMs * 0.001;
        std::vector<double> gX(nGood), gY(nGood), gZ(nGood);
        std::vector<double> vX(nGood), vY(nGood), vZ(nGood), pairW(nGood);

        for (size_t k = 0; k < nGood; ++k) {
            const auto& vp = visPairs_[goodIdx[k]];
            const double tv0 = vp.t0 + vp.meanRow0 * rsSec;
            const double tv1 = vp.t1 + vp.meanRow1 * rsSec;
            const double dtEff = std::max(1e-4, tv1 - tv0);
            const double d0 = (solvedOffsetA + solvedOffsetB * (tv0 - out.referenceStartSec)) * 0.001;
            const double d1 = (solvedOffsetA + solvedOffsetB * (tv1 - out.referenceStartSec)) * 0.001;
            const Vec3 gAvg = integrateAverageRawGyroCam(sortedGyro_, M, tv0 + d0, tv1 + d1);
            gX[k] = gAvg.x; gY[k] = gAvg.y; gZ[k] = gAvg.z;
            const double scaleDt = vp.dt / dtEff;
            vX[k] = (vp.wxVis * scaleDt) / focalVisScaleFactor;
            vY[k] = (vp.wyVis * scaleDt) / focalVisScaleFactor;
            vZ[k] = (vp.wzVis * scaleDt);
            pairW[k] = vp.inlierRatio * std::min(1.0, static_cast<double>(vp.inlierCount) / 16.0);
        }

        auto solveAxis = [&](const std::vector<double>& vArr, const std::vector<double>& gArr, int axisIdx) {
            double meanV = 0.0;
            for (double v : vArr) meanV += v;
            meanV /= static_cast<double>(nGood);
            double varV = 0.0;
            for (double v : vArr) {
                const double d = v - meanV;
                varV += d * d;
            }
            const double stdV = std::sqrt(varV / static_cast<double>(nGood));
            if (stdV >= 0.08 && nGood >= 15 && meanInlier >= 0.58) {
                double s = prior_.scale[axisIdx];
                double b = out.bias[axisIdx];
                solveHuberDeming2D(vArr, gArr, pairW, 0.04, 0.012, s, b, s, b);
                outScale[axisIdx] = std::max(0.95, std::min(1.05, s));
                std::vector<double> resB(nGood);
                for (size_t k = 0; k < nGood; ++k) resB[k] = gArr[k] - outScale[axisIdx] * vArr[k];
                outBias[axisIdx] = solveHuberLocation1D(resB, pairW, 0.010);
            } else {
                outScale[axisIdx] = prior_.scale[axisIdx];
                std::vector<double> resB(nGood);
                for (size_t k = 0; k < nGood; ++k) resB[k] = gArr[k] - outScale[axisIdx] * vArr[k];
                outBias[axisIdx] = solveHuberLocation1D(resB, pairW, 0.010);
            }
        };

        solveAxis(vX, gX, 0);
        solveAxis(vY, gY, 1);
        solveAxis(vZ, gZ, 2);
    };

    double curScale[3] = {prior_.scale[0], prior_.scale[1], prior_.scale[2]};
    double curBias[3] = {out.bias[0], out.bias[1], out.bias[2]};
    solvePerAxisScaleAndBias(1.0, out.readoutMs, curScale, curBias);

    const double baseW = (header_.inWidth > 0) ? static_cast<double>(header_.inWidth) : 1920.0;
    const double baseH = (header_.inHeight > 0) ? static_cast<double>(header_.inHeight) : 1080.0;
    const double rawFx = (header_.fx > 10.0) ? header_.fx : 1815.0;
    const double rawFy = (header_.fy > 10.0) ? header_.fy : rawFx;
    const double cxFull = (header_.cx > 10.0) ? header_.cx : (0.5 * baseW);
    const double cyFull = (header_.cy > 10.0) ? header_.cy : (0.5 * baseH);
    const double initFocalScale = hasInitialSync_ ? initialSync_.focalScale : prior_.focalScale;
    const bool scanAlongX = (baseW < baseH);

    double curReadoutMs = out.readoutMs;
    double curFocalScale = initFocalScale;

    if (pointFrames_.size() >= 6) {
        const double priorRs = (prior_.readoutMs > 1.0) ? prior_.readoutMs : 12.5;
        const double rsMin = 4.0;
        const double rsMax = 24.0;

        auto evalFlowCost = [&](double rsMs, double fScale, const double sc[3], const double bi[3]) -> double {
            const double fx = rawFx * fScale;
            const double fy = rawFy * fScale;
            const double rsSec = rsMs * 0.001;
            double totalCost = 0.0;
            size_t totalPts = 0;

            for (const auto& pf : pointFrames_) {
                for (const auto& pt : pf.pts) {
                    const double r0 = scanAlongX ? ((pt.u0 / std::max(1.0, baseW - 1.0)) - 0.5)
                                                 : ((pt.v0 / std::max(1.0, baseH - 1.0)) - 0.5);
                    const double r1 = scanAlongX ? ((pt.u1 / std::max(1.0, baseW - 1.0)) - 0.5)
                                                 : ((pt.v1 / std::max(1.0, baseH - 1.0)) - 0.5);
                    const double tp0 = pf.t0 + r0 * rsSec;
                    const double tp1 = pf.t1 + r1 * rsSec;

                    const Quat dq = integrateCalibratedSegment(
                        sortedGyro_, M, bi, sc, solvedOffsetA, solvedOffsetB, out.referenceStartSec, tp0, tp1
                    );
                    const Vec3 ray0((pt.u0 - cxFull) / fx, (pt.v0 - cyFull) / fy, 1.0);
                    const Vec3 ray1 = dq.conjugate().rotateVector(ray0);
                    if (ray1.z <= 0.1) continue;
                    const double predU1 = fx * (ray1.x / ray1.z) + cxFull;
                    const double predV1 = fy * (ray1.y / ray1.z) + cyFull;
                    const double errSq = (predU1 - pt.u1) * (predU1 - pt.u1) + (predV1 - pt.v1) * (predV1 - pt.v1);
                    constexpr double kHuberCap = 36.0;
                    totalCost += (errSq <= kHuberCap) ? errSq : (2.0 * std::sqrt(kHuberCap * errSq) - kHuberCap);
                    ++totalPts;
                }
            }
            if (totalPts == 0) return 1e18;
            const double focalPriorPenalty = 1.5 * (fScale - initFocalScale) * (fScale - initFocalScale);
            const double rsPriorPenalty = 0.004 * (rsMs - priorRs) * (rsMs - priorRs);
            return (totalCost / static_cast<double>(totalPts)) + focalPriorPenalty + rsPriorPenalty;
        };

        curReadoutMs = std::max(rsMin, std::min(rsMax, curReadoutMs));
        double bestRs = curReadoutMs;
        double bestCost = evalFlowCost(bestRs, curFocalScale, curScale, curBias);
        for (double rs = rsMin; rs <= rsMax + 1e-4; rs += 1.0) {
            const double c = evalFlowCost(rs, curFocalScale, curScale, curBias);
            if (c < bestCost) {
                bestCost = c;
                bestRs = rs;
            }
        }
        double gsA = std::max(rsMin, bestRs - 1.5);
        double gsB = std::min(rsMax, bestRs + 1.5);
        constexpr double kInvPhi = 0.6180339887498949;
        double gsC = gsB - kInvPhi * (gsB - gsA);
        double gsD = gsA + kInvPhi * (gsB - gsA);
        double fC = evalFlowCost(gsC, curFocalScale, curScale, curBias);
        double fD = evalFlowCost(gsD, curFocalScale, curScale, curBias);
        for (int iter = 0; iter < 12; ++iter) {
            if (fC < fD) {
                gsB = gsD; gsD = gsC; fD = fC;
                gsC = gsB - kInvPhi * (gsB - gsA);
                fC = evalFlowCost(gsC, curFocalScale, curScale, curBias);
            } else {
                gsA = gsC; gsC = gsD; fC = fD;
                gsD = gsA + kInvPhi * (gsB - gsA);
                fD = evalFlowCost(gsD, curFocalScale, curScale, curBias);
            }
        }
        const double candRs = 0.5 * (gsA + gsB);
        if (evalFlowCost(candRs, curFocalScale, curScale, curBias) < bestCost) {
            curReadoutMs = candRs;
        }
        solvePerAxisScaleAndBias(curFocalScale / initFocalScale, curReadoutMs, curScale, curBias);

        const double fStep[11] = {-0.14, -0.10, -0.07, -0.04, -0.02, 0.0, 0.02, 0.04, 0.07, 0.10, 0.14};
        double bestF = curFocalScale;
        double baseFCost = evalFlowCost(curReadoutMs, curFocalScale, curScale, curBias);
        for (double df : fStep) {
            const double testF = std::max(0.82, std::min(1.20, curFocalScale + df));
            double testScale[3], testBias[3];
            solvePerAxisScaleAndBias(testF / initFocalScale, curReadoutMs, testScale, testBias);
            const double c = evalFlowCost(curReadoutMs, testF, testScale, testBias);
            if (c < baseFCost * 0.995) {
                baseFCost = c;
                bestF = testF;
            }
        }
        const double fFine[5] = {-0.015, -0.0075, 0.0, 0.0075, 0.015};
        const double coarseBestF = bestF;
        for (double df : fFine) {
            const double testF = std::max(0.82, std::min(1.20, coarseBestF + df));
            double testScale[3], testBias[3];
            solvePerAxisScaleAndBias(testF / initFocalScale, curReadoutMs, testScale, testBias);
            const double c = evalFlowCost(curReadoutMs, testF, testScale, testBias);
            if (c < baseFCost * 0.995) {
                baseFCost = c;
                bestF = testF;
            }
        }
        if (std::fabs(bestF - curFocalScale) > 1e-4) {
            curFocalScale = bestF;
            solvePerAxisScaleAndBias(curFocalScale / initFocalScale, curReadoutMs, curScale, curBias);
        }
    }

    const double rmsAfter = computeResidualRms(solvedOffsetA, solvedOffsetB, curReadoutMs, curScale, curBias);
    const double nccScore = std::min(1.0, std::max(0.0, (avgPeakNcc - 0.30) / 0.65));
    const double fracScore = std::min(1.0, validFrac / 0.65);
    const double inlierScore = std::min(1.0, std::max(0.0, (meanInlier - 0.40) / 0.45));
    const double confidence = std::min(1.0, std::max(0.0, 0.45 * nccScore + 0.30 * inlierScore + 0.25 * fracScore));

    out.confidence = confidence;
    if (confidence < 0.42 || (out.residualRmsBefore > 1e-4 && rmsAfter > out.residualRmsBefore * 1.02)) {
        out.residualRmsAfter = out.residualRmsBefore;
        out.usedPriorFallback = true;
        out.valid = true;
        return out;
    }

    out.autoOffsetA_ms = solvedOffsetA;
    out.driftB_msPerSec = solvedOffsetB;
    out.scale[0] = curScale[0];
    out.scale[1] = curScale[1];
    out.scale[2] = curScale[2];
    out.bias[0] = curBias[0];
    out.bias[1] = curBias[1];
    out.bias[2] = curBias[2];
    out.readoutMs = curReadoutMs;
    out.focalScale = curFocalScale;
    out.residualRmsAfter = rmsAfter;
    out.usedPriorFallback = false;
    out.valid = true;
    return out;
}

} // namespace hc
