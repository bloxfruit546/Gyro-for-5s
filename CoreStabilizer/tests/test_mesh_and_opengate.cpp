#include "WarpMeshGenerator.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

int main() {
    using namespace hc;

    std::vector<uint16_t> indices;
    WarpMeshGenerator::buildStaticIndexBuffer(indices);
    assert(indices.size() == static_cast<size_t>(kMeshIndexCount));

    VQFConfig vcfg;
    VQFEstimator vqf(vcfg);
    for (int i = 0; i < 60; ++i) {
        const double t = i * 0.01;
        vqf.pushGyroIOS(t, 0.25, -0.40, 0.15);
        vqf.pushAccelIOS(t, 0.0, -1.0, 0.0);
    }

    const auto prof = SensorFormatProfile::iPhone5sOpenGate4x3(1920, 1440);
    std::vector<HCVertex> verts(static_cast<size_t>(kMeshVertexCount));
    const Quat qSmooth = vqf.sampleOrientationAt(0.30);
    WarpMeshGenerator::generateFrameMesh(vqf, 0.30, qSmooth, 1.25, prof, true, verts.data());

    for (const auto& v : verts) {
        assert(std::isfinite(v.ndcX) && std::isfinite(v.ndcY));
        assert(std::isfinite(v.srcNormU) && std::isfinite(v.srcNormV));
        assert(v.srcNormU >= 0.0f && v.srcNormU <= 1.0f);
        assert(v.srcNormV >= 0.0f && v.srcNormV <= 1.0f);
    }

    std::printf("PASS: test_mesh_and_opengate\n");
    return 0;
}
