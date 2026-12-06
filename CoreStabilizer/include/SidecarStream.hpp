#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace hc {

#pragma pack(push, 1)
struct HCMetaHeader {
    char magic[4] = {'H', 'C', 'M', '1'};
    uint32_t version = 1;
    uint32_t inWidth = 1920;
    uint32_t inHeight = 1080;
    uint32_t outWidth = 1920;
    uint32_t outHeight = 1080;
    double nominalFps = 30.0;
    double readoutTimeSec = 0.0152;
    double fx = 1815.0;
    double fy = 1815.0;
    double cx = 960.0;
    double cy = 540.0;
    double k1 = 0.012;
    double k2 = -0.022;
    uint8_t isFrontCamera = 0;
    uint8_t isOpenGate4x3 = 0;
    uint8_t horizonMode = 2;
    uint8_t reserved = 0;
    double biasX = 0.0;
    double biasY = 0.0;
    double biasZ = 0.0;
};

struct HCImuSampleRecord {
    uint8_t kind = 0; // 0 = gyro, 1 = accel
    uint8_t pad[3] = {0, 0, 0};
    double timestampSec = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct HCFrameMetaRecord {
    uint32_t frameIndex = 0;
    double ptsSec = 0.0;
    float exposureSec = 0.005f;
    float iso = 100.0f;
};
#pragma pack(pop)

class SidecarStreamWriter {
public:
    ~SidecarStreamWriter();

    bool open(const std::string& path, const HCMetaHeader& header);
    bool writeGyro(double ts, double gx, double gy, double gz);
    bool writeAccel(double ts, double ax, double ay, double az);
    bool writeFrame(uint32_t frameIdx, double ptsSec, float exposureSec, float iso);
    void close();

private:
    FILE* fp_ = nullptr;
};

class SidecarStreamReader {
public:
    static bool readAll(
        const std::string& path,
        HCMetaHeader& outHeader,
        std::vector<HCImuSampleRecord>& outGyro,
        std::vector<HCImuSampleRecord>& outAccel,
        std::vector<HCFrameMetaRecord>& outFrames
    );
};

} // namespace hc
