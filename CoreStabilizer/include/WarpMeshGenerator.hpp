#pragma once

#include "LieSO3.hpp"
#include "SensorCalibration.hpp"
#include "VQFEstimator.hpp"

#include <cstdint>
#include <vector>

namespace hc {

static constexpr int kMeshCols = 32;
static constexpr int kMeshRows = 64;
static constexpr int kMeshVertexCols = kMeshCols + 1; // 33
static constexpr int kMeshVertexRows = kMeshRows + 1; // 65
static constexpr int kMeshVertexCount = kMeshVertexCols * kMeshVertexRows; // 2145
static constexpr int kMeshIndexCount = kMeshCols * kMeshRows * 6;        // 12288

struct HCVertex {
    float ndcX;
    float ndcY;
    float srcNormU;
    float srcNormV;
};

/**
 * Generates a 33x65 Metal triangle mesh solving per-vertex Rolling Shutter row-time
 * + Brown-Conrady lens distortion + 4:3 Open-Gate to 16:9 aspect projection on CPU (<0.08ms),
 * eliminating per-pixel iterative RS loops on the PowerVR G6430 GPU.
 */
class WarpMeshGenerator {
public:
    static void buildStaticIndexBuffer(std::vector<uint16_t>& outIndices);

    static void generateFrameMesh(
        const VQFEstimator& vqf,
        double frameMidSec,
        const Quat& qSmooth,
        double zoomUsed,
        const SensorFormatProfile& profile,
        bool rollingShutterCorrection,
        HCVertex* outVertices // Must point to kMeshVertexCount (2145) elements
    );

    static void generateFrameMeshFromStates(
        const std::vector<VQFImuState>& imuStates,
        double frameMidSec,
        const Quat& qSmooth,
        double zoomUsed,
        const SensorFormatProfile& profile,
        bool rollingShutterCorrection,
        HCVertex* outVertices
    );
};

} // namespace hc
