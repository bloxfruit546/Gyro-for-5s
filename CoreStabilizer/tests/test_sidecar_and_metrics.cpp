#include "BenchmarkMetrics.hpp"
#include "SidecarStream.hpp"

#include <cassert>
#include <cstdio>
#include <vector>

int main() {
    using namespace hc;

    const char* path = "test_hcmeta_tmp.hcmeta";
    HCMetaHeader hdr;
    hdr.inWidth = 1920;
    hdr.inHeight = 1440;
    hdr.outWidth = 1920;
    hdr.outHeight = 1080;
    hdr.isOpenGate4x3 = 1;

    SidecarStreamWriter writer;
    assert(writer.open(path, hdr));
    assert(writer.writeGyro(1.00, 0.1, -0.2, 0.3));
    assert(writer.writeAccel(1.00, 0.0, -1.0, 0.0));
    assert(writer.writeFrame(0, 1.00, 0.005f, 100.0f));
    writer.close();

    HCMetaHeader readHdr;
    std::vector<HCImuSampleRecord> g, a;
    std::vector<HCFrameMetaRecord> f;
    assert(SidecarStreamReader::readAll(path, readHdr, g, a, f));
    assert(readHdr.inWidth == 1920 && readHdr.inHeight == 1440 && readHdr.isOpenGate4x3 == 1);
    assert(g.size() == 1 && a.size() == 1 && f.size() == 1);
    std::remove(path);

    std::printf("PASS: test_sidecar_and_metrics\n");
    return 0;
}
