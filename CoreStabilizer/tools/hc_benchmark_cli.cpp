#include "BenchmarkMetrics.hpp"
#include "LieSO3.hpp"
#include "LookaheadTrajectorySolver.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"
#include "WarpMeshGenerator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

enum class ClipKind {
    Walking = 0,
    Running = 1,
    Motorbike = 2,
    FastPan = 3,
    LowTexture = 4,
    LowLight = 5,
    BarrelRoll360 = 6,
    OpenGate4x3Running = 7
};

struct ClipSpec {
    std::string name;
    ClipKind kind;
    double durationSec = 6.0;
    double fps = 30.0;
    double imuHz = 120.0;
    double smoothness = 0.80;
    double maxZoomCap = 1.32;
    bool autoBoostZoom = false;
    hc::HorizonMode horizonMode = hc::HorizonMode::Level45;
    bool motoMode = false;
    bool openGate4x3 = false;
    uint32_t seed = 101;
};

hc::Vec3 evalTrueOmegaCam(ClipKind kind, double t) {
    switch (kind) {
    case ClipKind::Walking:
        return {
            0.36 * std::cos(2.0 * kPi * 1.9 * t) + 0.22 * std::sin(2.0 * kPi * 3.8 * t + 0.4) + 0.14 * std::cos(2.0 * kPi * 6.5 * t),
            0.10 * std::sin(2.0 * kPi * 0.22 * t) + 0.24 * std::sin(2.0 * kPi * 1.9 * t + 1.0) + 0.16 * std::cos(2.0 * kPi * 5.2 * t),
            0.20 * std::sin(2.0 * kPi * 2.4 * t + 0.7) + 0.11 * std::cos(2.0 * kPi * 6.2 * t)
        };
    case ClipKind::Running:
    case ClipKind::OpenGate4x3Running:
        return {
            1.15 * std::cos(2.0 * kPi * 2.8 * t) + 0.48 * std::sin(2.0 * kPi * 5.6 * t + 0.2) + 0.22 * std::cos(2.0 * kPi * 8.4 * t),
            0.14 * std::sin(2.0 * kPi * 0.25 * t) + 0.95 * std::sin(2.0 * kPi * 2.8 * t + 0.8) + 0.36 * std::cos(2.0 * kPi * 6.4 * t),
            0.55 * std::sin(2.0 * kPi * 2.8 * t + 1.5) + 0.20 * std::cos(2.0 * kPi * 7.1 * t)
        };
    case ClipKind::Motorbike: {
        const double cornerEnv = std::exp(-0.5 * std::pow((t - 3.0) / 1.1, 2.0));
        return {
            0.32 * std::cos(2.0 * kPi * 4.2 * t) + 0.28 * std::sin(2.0 * kPi * 14.0 * t),
            0.38 * cornerEnv + 0.20 * std::sin(2.0 * kPi * 7.5 * t),
            0.35 * std::sin(2.0 * kPi * 0.35 * t) + 0.25 * std::cos(2.0 * kPi * 11.0 * t)
        };
    }
    case ClipKind::FastPan: {
        double panYaw = 0.0;
        if (t > 1.3 && t < 4.2) {
            const double uR = std::min(1.0, std::max(0.0, (t - 1.3) / 0.4));
            const double uF = std::min(1.0, std::max(0.0, (4.2 - t) / 0.4));
            const double env = (uR * uR * (3.0 - 2.0 * uR)) * (uF * uF * (3.0 - 2.0 * uF));
            panYaw = (42.0 * kPi / 180.0) * env;
        }
        return {
            0.28 * std::sin(2.0 * kPi * 4.8 * t) + 0.16 * std::cos(2.0 * kPi * 7.3 * t),
            panYaw + 0.24 * std::cos(2.0 * kPi * 3.9 * t),
            0.18 * std::sin(2.0 * kPi * 5.1 * t)
        };
    }
    case ClipKind::LowTexture:
        return {
            0.24 * std::cos(2.0 * kPi * 2.2 * t) + 0.12 * std::sin(2.0 * kPi * 5.0 * t),
            0.22 * std::sin(2.0 * kPi * 1.8 * t + 0.6) + 0.10 * std::cos(2.0 * kPi * 4.5 * t),
            0.15 * std::sin(2.0 * kPi * 2.5 * t)
        };
    case ClipKind::LowLight:
        return {
            0.34 * std::cos(2.0 * kPi * 3.2 * t) + 0.18 * std::sin(2.0 * kPi * 6.0 * t),
            0.18 * std::sin(2.0 * kPi * 0.25 * t) + 0.30 * std::sin(2.0 * kPi * 2.7 * t + 0.5),
            0.20 * std::cos(2.0 * kPi * 3.5 * t)
        };
    case ClipKind::BarrelRoll360:
        return {
            0.25 * std::cos(2.0 * kPi * 2.3 * t),
            0.20 * std::sin(2.0 * kPi * 1.7 * t),
            1.40 + 0.32 * std::sin(2.0 * kPi * 3.6 * t)
        };
    }
    return {0.0, 0.0, 0.0};
}

} // namespace

int main(int argc, char** argv) {
    std::string outPath;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--out" && i + 1 < argc) {
            outPath = argv[++i];
        }
    }

    std::vector<ClipSpec> clips;
    clips.push_back({"01_walking", ClipKind::Walking, 6.0, 30.0, 120.0, 0.82, 1.32, false, hc::HorizonMode::Level45, false, false, 101});
    clips.push_back({"02_running", ClipKind::Running, 6.0, 30.0, 120.0, 0.82, 1.32, false, hc::HorizonMode::Level45, false, false, 202});
    clips.push_back({"03_motorbike", ClipKind::Motorbike, 6.0, 30.0, 120.0, 0.90, 1.65, true, hc::HorizonMode::Lock360, true, false, 303});
    clips.push_back({"04_fast_pan", ClipKind::FastPan, 6.0, 30.0, 120.0, 0.82, 1.38, false, hc::HorizonMode::Level45, false, false, 404});
    clips.push_back({"05_low_texture", ClipKind::LowTexture, 6.0, 30.0, 120.0, 0.82, 1.32, false, hc::HorizonMode::Level45, false, false, 505});
    clips.push_back({"06_low_light", ClipKind::LowLight, 6.0, 30.0, 120.0, 0.82, 1.40, true, hc::HorizonMode::Level45, false, false, 606});
    clips.push_back({"07_barrel_roll_360", ClipKind::BarrelRoll360, 6.0, 30.0, 120.0, 0.85, 1.65, true, hc::HorizonMode::Lock360, false, false, 707});
    clips.push_back({"08_opengate_4x3_running", ClipKind::OpenGate4x3Running, 6.0, 30.0, 120.0, 0.85, 1.32, true, hc::HorizonMode::Lock360, false, true, 808});

    std::ostringstream oss;
    oss << "{\n  \"version\": \"horizoncam_v3.0.0\",\n  \"clips\": [\n";

    std::printf(
        "%-24s | E(>2Hz)   | JerkRMS  | LiuScore | AvgZoom | AccelJumps | HorErr\n"
        "-------------------------+-----------+----------+----------+---------+------------+-------\n",
        "Clip"
    );

    for (size_t ci = 0; ci < clips.size(); ++ci) {
        const auto& c = clips[ci];
        const int nImu = static_cast<int>(std::ceil((c.durationSec + 0.30) * c.imuHz));
        std::vector<double> imuTs(static_cast<size_t>(nImu));
        std::vector<hc::Vec3> gyroCam(static_cast<size_t>(nImu));
        std::vector<hc::Vec3> accelCam(static_cast<size_t>(nImu));

        hc::Quat qTrue = hc::Quat::identity();
        const double t0 = 10.0;
        const double dtImu = 1.0 / c.imuHz;
        for (int i = 0; i < nImu; ++i) {
            const double t = t0 - 0.15 + i * dtImu;
            imuTs[static_cast<size_t>(i)] = t;
            const hc::Vec3 w = evalTrueOmegaCam(c.kind, t - t0);
            gyroCam[static_cast<size_t>(i)] = w;
            if (i > 0) qTrue = hc::lie::integrateStep(qTrue, w, dtImu);
            accelCam[static_cast<size_t>(i)] = qTrue.conjugate().rotateVector(hc::Vec3(0.0, 1.0, 0.0));
        }

        hc::VQFConfig vcfg;
        vcfg.corneringGuardEnabled = true;
        vcfg.tauAccSec = c.motoMode ? 8.0 : 3.0;
        const auto imuStates = hc::VQFEstimator::solveOfflineBatch(imuTs, gyroCam, imuTs, accelCam, vcfg);

        const int nFrames = static_cast<int>(std::round(c.durationSec * c.fps));
        std::vector<double> frameTs(static_cast<size_t>(nFrames));
        for (int f = 0; f < nFrames; ++f) {
            frameTs[static_cast<size_t>(f)] = t0 + f / c.fps;
        }

        const auto prof = c.openGate4x3
            ? hc::SensorFormatProfile::iPhone5sOpenGate4x3(1920, 1440)
            : hc::SensorFormatProfile::iPhone5s1080p30();

        hc::TrajectorySolveConfig tcfg;
        tcfg.smoothness = c.smoothness;
        tcfg.maxZoomCap = c.maxZoomCap;
        tcfg.autoBoostZoom = c.autoBoostZoom;
        tcfg.horizonMode = c.horizonMode;
        tcfg.motoMode = c.motoMode;

        const auto traj = hc::LookaheadTrajectorySolver::solveFullClip(imuStates, frameTs, prof, tcfg);
        auto report = hc::BenchmarkMetrics::evaluateTrajectory(traj.poses, c.fps, 3.0);

        std::printf(
            "%-24s | %9.5f | %8.3f | %8.4f | %7.3f | %10d | %6.3f\n",
            c.name.c_str(),
            report.highFreqOmegaEnergyAbove2Hz,
            report.jerkRms,
            report.liuStabilityScore,
            report.avgZoom,
            report.accelDiscontinuityCount,
            report.maxHorizonErrorDeg
        );

        oss << hc::BenchmarkMetrics::toJson(report, c.name);
        if (ci + 1 < clips.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ]\n}\n";

    if (!outPath.empty()) {
        std::ofstream ofs(outPath);
        ofs << oss.str();
    }
    return 0;
}
