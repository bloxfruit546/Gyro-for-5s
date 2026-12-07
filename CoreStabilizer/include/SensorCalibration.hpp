#pragma once

#include "LieSO3.hpp"

#include <cstdint>
#include <vector>

namespace hc {

struct SensorFormatProfile {
    uint32_t inWidth = 1920;
    uint32_t inHeight = 1080;
    uint32_t outWidth = 1920;
    uint32_t outHeight = 1080;
    double fx = 1815.0;
    double fy = 1815.0;
    double cx = 960.0;
    double cy = 540.0;
    double k1 = 0.012;
    double k2 = -0.022;
    double p1 = 0.0;
    double p2 = 0.0;
    double readoutTimeSec = 0.0152;
    double nominalFps = 30.0;
    double userZoomFactor = 1.0;
    bool isFrontCamera = false;
    bool isOpenGate4x3 = false;

    static SensorFormatProfile iPhone5s1080p30();
    static SensorFormatProfile iPhone5s720p60();
    static SensorFormatProfile iPhone5s720p120();
    static SensorFormatProfile iPhone5sOpenGate4x3(uint32_t sensorW, uint32_t sensorH, double fovDeg = 0.0);
    static SensorFormatProfile iPhone5sFront720p30();
    static SensorFormatProfile iPhone5sPhoto8MPRear();
    static SensorFormatProfile iPhone5sSquarePhotoRear();
    static SensorFormatProfile iPhone5sPhotoFront();
    static SensorFormatProfile iPhone5sSquarePhotoFront();
};

/**
 * Maps iOS CoreMotion sensor vector (Portrait: +X right, +Y up, +Z out of screen)
 * to Camera/OpenCV frame for native .landscapeRight capture orientation:
 *   Rear camera:  +X_cam = -Y_ios, +Y_cam = -X_ios, +Z_cam = -Z_ios (det = +1)
 *   Front camera: +X_cam = +Y_ios, +Y_cam = -X_ios, +Z_cam = +Z_ios (det = +1)
 */
Vec3 mapIOSImuToCameraFrame(const Vec3& iosVec, bool isFrontCamera = false);
void getDefaultAxisMatrix(bool isFrontCamera, double outMatrix[9]);
Vec3 applyAxisMatrix(const double m[9], const Vec3& iosVec);

class StaticImuCalibrator {
public:
    enum class Status {
        Ok = 0,
        InsufficientSamples = 1,
        RejectedMotionDetected = 2
    };

    struct Result {
        Status status = Status::InsufficientSamples;
        double biasX = 0.0;
        double biasY = 0.0;
        double biasZ = 0.0;
        double gravityX = 0.0;
        double gravityY = 0.0;
        double gravityZ = 0.0;
        double maxGyroStdDev = 0.0;
        uint64_t sampleCount = 0;
    };

    void reset();
    void addSample(double gx, double gy, double gz, double ax, double ay, double az);
    Result finalize(double maxAllowedStdDevRadPerSec = 0.015) const;

private:
    std::vector<Vec3> gyroSamples_;
    std::vector<Vec3> accelSamples_;
};

} // namespace hc
