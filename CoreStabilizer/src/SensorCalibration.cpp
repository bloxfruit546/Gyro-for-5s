#include "SensorCalibration.hpp"

#include <algorithm>
#include <cmath>

namespace hc {

namespace {
constexpr double kPi = 3.14159265358979323846;
} // namespace

SensorFormatProfile SensorFormatProfile::iPhone5s1080p30() {
    SensorFormatProfile p;
    p.inWidth = 1920;
    p.inHeight = 1080;
    p.outWidth = 1920;
    p.outHeight = 1080;
    p.fx = 1815.0;
    p.fy = 1815.0;
    p.cx = 960.0;
    p.cy = 540.0;
    p.k1 = 0.012;
    p.k2 = -0.022;
    p.readoutTimeSec = 0.0152;
    p.nominalFps = 30.0;
    p.isFrontCamera = false;
    p.isOpenGate4x3 = false;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5s720p60() {
    SensorFormatProfile p = iPhone5s720p120();
    p.nominalFps = 60.0;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5s720p120() {
    SensorFormatProfile p;
    p.inWidth = 1280;
    p.inHeight = 720;
    p.outWidth = 1280;
    p.outHeight = 720;
    p.fx = 1210.0;
    p.fy = 1210.0;
    p.cx = 640.0;
    p.cy = 360.0;
    p.k1 = 0.012;
    p.k2 = -0.022;
    p.readoutTimeSec = 0.0074;
    p.nominalFps = 120.0;
    p.isFrontCamera = false;
    p.isOpenGate4x3 = false;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5sOpenGate4x3(uint32_t sensorW, uint32_t sensorH, double fovDeg) {
    SensorFormatProfile p;
    p.inWidth = (sensorW >= 640) ? sensorW : 1920;
    p.inHeight = (sensorH >= 480) ? sensorH : 1440;
    p.outWidth = 1920;
    p.outHeight = 1080;

    if (fovDeg > 20.0 && fovDeg < 130.0) {
        const double halfRad = 0.5 * fovDeg * (kPi / 180.0);
        p.fx = (0.5 * static_cast<double>(p.inWidth)) / std::tan(halfRad);
        p.fy = p.fx;
    } else {
        const double scale = static_cast<double>(p.inWidth) / 1920.0;
        p.fx = 1815.0 * scale;
        p.fy = 1815.0 * scale;
    }
    p.cx = 0.5 * static_cast<double>(p.inWidth);
    p.cy = 0.5 * static_cast<double>(p.inHeight);
    p.k1 = 0.012;
    p.k2 = -0.022;
    p.readoutTimeSec = 0.0195;
    p.nominalFps = 30.0;
    p.isFrontCamera = false;
    p.isOpenGate4x3 = true;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5sFront720p30() {
    SensorFormatProfile p;
    p.inWidth = 1280;
    p.inHeight = 720;
    p.outWidth = 1280;
    p.outHeight = 720;
    p.fx = 1150.0;
    p.fy = 1150.0;
    p.cx = 640.0;
    p.cy = 360.0;
    p.k1 = 0.010;
    p.k2 = -0.018;
    p.readoutTimeSec = 0.0145;
    p.nominalFps = 30.0;
    p.isFrontCamera = true;
    p.isOpenGate4x3 = false;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5sPhoto8MPRear() {
    SensorFormatProfile p;
    p.inWidth = 3264;
    p.inHeight = 2448;
    p.outWidth = 3264;
    p.outHeight = 2448;
    p.fx = 2722.5;
    p.fy = 2722.5;
    p.cx = 1632.0;
    p.cy = 1224.0;
    p.k1 = 0.012;
    p.k2 = -0.022;
    p.p1 = 0.0;
    p.p2 = 0.0;
    p.readoutTimeSec = 0.024;
    p.nominalFps = 30.0;
    p.isFrontCamera = false;
    p.isOpenGate4x3 = true;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5sSquarePhotoRear() {
    SensorFormatProfile p = iPhone5sPhoto8MPRear();
    p.outWidth = 2448;
    p.outHeight = 2448;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5sPhotoFront() {
    SensorFormatProfile p;
    p.inWidth = 1280;
    p.inHeight = 960;
    p.outWidth = 1280;
    p.outHeight = 960;
    p.fx = 1150.0;
    p.fy = 1150.0;
    p.cx = 640.0;
    p.cy = 480.0;
    p.k1 = 0.010;
    p.k2 = -0.018;
    p.p1 = 0.0;
    p.p2 = 0.0;
    p.readoutTimeSec = 0.0145;
    p.nominalFps = 30.0;
    p.isFrontCamera = true;
    p.isOpenGate4x3 = true;
    return p;
}

SensorFormatProfile SensorFormatProfile::iPhone5sSquarePhotoFront() {
    SensorFormatProfile p = iPhone5sPhotoFront();
    p.outWidth = 960;
    p.outHeight = 960;
    return p;
}

Vec3 mapIOSImuToCameraFrame(const Vec3& iosVec, bool isFrontCamera) {
    if (isFrontCamera) {
        return Vec3(iosVec.y, -iosVec.x, iosVec.z);
    }
    return Vec3(-iosVec.y, -iosVec.x, -iosVec.z);
}

void getDefaultAxisMatrix(bool isFrontCamera, double outMatrix[9]) {
    if (!outMatrix) return;
    if (isFrontCamera) {
        const double front[9] = {0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
        for (int i = 0; i < 9; ++i) outMatrix[i] = front[i];
    } else {
        const double rear[9] = {0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0};
        for (int i = 0; i < 9; ++i) outMatrix[i] = rear[i];
    }
}

Vec3 applyAxisMatrix(const double m[9], const Vec3& iosVec) {
    return Vec3(
        m[0] * iosVec.x + m[1] * iosVec.y + m[2] * iosVec.z,
        m[3] * iosVec.x + m[4] * iosVec.y + m[5] * iosVec.z,
        m[6] * iosVec.x + m[7] * iosVec.y + m[8] * iosVec.z
    );
}

void StaticImuCalibrator::reset() {
    gyroSamples_.clear();
    accelSamples_.clear();
}

void StaticImuCalibrator::addSample(double gx, double gy, double gz, double ax, double ay, double az) {
    gyroSamples_.emplace_back(gx, gy, gz);
    accelSamples_.emplace_back(ax, ay, az);
}

StaticImuCalibrator::Result StaticImuCalibrator::finalize(double maxAllowedStdDevRadPerSec) const {
    Result res;
    res.sampleCount = static_cast<uint64_t>(gyroSamples_.size());
    if (gyroSamples_.size() < 30 || accelSamples_.empty()) {
        res.status = Status::InsufficientSamples;
        return res;
    }

    const double n = static_cast<double>(gyroSamples_.size());
    Vec3 meanG(0.0, 0.0, 0.0);
    for (const Vec3& g : gyroSamples_) {
        meanG = meanG + g;
    }
    meanG = meanG * (1.0 / n);

    Vec3 varG(0.0, 0.0, 0.0);
    for (const Vec3& g : gyroSamples_) {
        const Vec3 d = g - meanG;
        varG.x += d.x * d.x;
        varG.y += d.y * d.y;
        varG.z += d.z * d.z;
    }
    res.maxGyroStdDev = std::max({
        std::sqrt(varG.x / n),
        std::sqrt(varG.y / n),
        std::sqrt(varG.z / n)
    });

    if (res.maxGyroStdDev > maxAllowedStdDevRadPerSec) {
        res.status = Status::RejectedMotionDetected;
        return res;
    }

    Vec3 meanA(0.0, 0.0, 0.0);
    for (const Vec3& a : accelSamples_) {
        meanA = meanA + a;
    }
    meanA = (meanA * (1.0 / static_cast<double>(accelSamples_.size()))).normalized();

    res.status = Status::Ok;
    res.biasX = meanG.x;
    res.biasY = meanG.y;
    res.biasZ = meanG.z;
    res.gravityX = meanA.x;
    res.gravityY = meanA.y;
    res.gravityZ = meanA.z;
    return res;
}

} // namespace hc
