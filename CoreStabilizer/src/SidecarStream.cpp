#include "SidecarStream.hpp"

#include <cstring>

namespace hc {

namespace {
constexpr uint8_t kTagImu = 0x01;
constexpr uint8_t kTagFrame = 0x02;
} // namespace

SidecarStreamWriter::~SidecarStreamWriter() {
    close();
}

bool SidecarStreamWriter::open(const std::string& path, const HCMetaHeader& header) {
    close();
    fp_ = std::fopen(path.c_str(), "wb");
    if (!fp_) return false;
    if (std::fwrite(&header, sizeof(HCMetaHeader), 1, fp_) != 1) {
        close();
        return false;
    }
    return true;
}

bool SidecarStreamWriter::writeGyro(double ts, double gx, double gy, double gz) {
    if (!fp_) return false;
    HCImuSampleRecord rec;
    rec.kind = 0;
    rec.timestampSec = ts;
    rec.x = gx;
    rec.y = gy;
    rec.z = gz;
    const uint8_t tag = kTagImu;
    return std::fwrite(&tag, 1, 1, fp_) == 1 &&
           std::fwrite(&rec, sizeof(HCImuSampleRecord), 1, fp_) == 1;
}

bool SidecarStreamWriter::writeAccel(double ts, double ax, double ay, double az) {
    if (!fp_) return false;
    HCImuSampleRecord rec;
    rec.kind = 1;
    rec.timestampSec = ts;
    rec.x = ax;
    rec.y = ay;
    rec.z = az;
    const uint8_t tag = kTagImu;
    return std::fwrite(&tag, 1, 1, fp_) == 1 &&
           std::fwrite(&rec, sizeof(HCImuSampleRecord), 1, fp_) == 1;
}

bool SidecarStreamWriter::writeFrame(uint32_t frameIdx, double ptsSec, float exposureSec, float iso) {
    if (!fp_) return false;
    HCFrameMetaRecord rec;
    rec.frameIndex = frameIdx;
    rec.ptsSec = ptsSec;
    rec.exposureSec = exposureSec;
    rec.iso = iso;
    const uint8_t tag = kTagFrame;
    return std::fwrite(&tag, 1, 1, fp_) == 1 &&
           std::fwrite(&rec, sizeof(HCFrameMetaRecord), 1, fp_) == 1;
}

void SidecarStreamWriter::close() {
    if (fp_) {
        std::fflush(fp_);
        std::fclose(fp_);
        fp_ = nullptr;
    }
}

bool SidecarStreamReader::readAll(
    const std::string& path,
    HCMetaHeader& outHeader,
    std::vector<HCImuSampleRecord>& outGyro,
    std::vector<HCImuSampleRecord>& outAccel,
    std::vector<HCFrameMetaRecord>& outFrames
) {
    outGyro.clear();
    outAccel.clear();
    outFrames.clear();

    FILE* fp = std::fopen(path.c_str(), "rb");
    if (!fp) return false;

    if (std::fread(&outHeader, sizeof(HCMetaHeader), 1, fp) != 1 ||
        std::memcmp(outHeader.magic, "HCM1", 4) != 0) {
        std::fclose(fp);
        return false;
    }

    uint8_t tag = 0;
    while (std::fread(&tag, 1, 1, fp) == 1) {
        if (tag == kTagImu) {
            HCImuSampleRecord rec;
            if (std::fread(&rec, sizeof(HCImuSampleRecord), 1, fp) != 1) break;
            if (rec.kind == 0) outGyro.push_back(rec);
            else outAccel.push_back(rec);
        } else if (tag == kTagFrame) {
            HCFrameMetaRecord rec;
            if (std::fread(&rec, sizeof(HCFrameMetaRecord), 1, fp) != 1) break;
            outFrames.push_back(rec);
        } else {
            break;
        }
    }
    std::fclose(fp);
    return !outGyro.empty() && !outFrames.empty();
}

} // namespace hc
