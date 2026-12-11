#import "HCStabilizerBridge.h"
#import "CalibrationRefiner.hpp"
#import "FrameWarpCalculator.hpp"
#import "LieSO3.hpp"
#import "LookaheadTrajectorySolver.hpp"
#import "OpticalAutoSync.hpp"
#import "SensorCalibration.hpp"
#import "SidecarStream.hpp"
#import "TranslationalStabilizer2D.hpp"
#import "VirtualGyroEngine.hpp"
#import "VQFEstimator.hpp"
#import "WarpMeshGenerator.hpp"

#import <AVFoundation/AVFoundation.h>
#import <ImageIO/ImageIO.h>
#import <Metal/Metal.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <simd/simd.h>
#include <vector>

namespace {

struct HCWarpUniformsMetal {
    simd_float4 texSizes;
    simd_float4 sharpAndEdge;
    simd_float4 horizonHud;
};

static_assert(sizeof(HCWarpUniformsMetal) == 48,
              "HCWarpUniformsMetal must match BicubicMeshWarp.metal HCWarpUniforms (48 bytes)");

struct HCRowSliceMetal {
    simd_float4 hRow0;
    simd_float4 hRow1;
    simd_float4 hRow2;
};

struct HCFrameSliceUniformsMetal {
    HCRowSliceMetal slices[64];
    HCRowSliceMetal histH[3];
    simd_float4 histGains;
    simd_float4 polishParams;
    simd_float4 sizeParams;
    simd_float4 lumaAndChroma;
    simd_float4 intrinsics;
    simd_float4 distortion;
};

static_assert(sizeof(HCFrameSliceUniformsMetal) == 3312,
              "HCFrameSliceUniformsMetal must match BicubicMeshWarp.metal HCFrameSliceUniforms (3312 bytes)");

hc::SensorFormatProfile toCppSensor(HCSensorConfigObjC *s) {
    hc::SensorFormatProfile p;
    p.inWidth = s.inWidth;
    p.inHeight = s.inHeight;
    p.outWidth = s.outWidth;
    p.outHeight = s.outHeight;
    p.fx = s.fx;
    p.fy = s.fy;
    p.cx = s.cx;
    p.cy = s.cy;
    p.k1 = s.k1;
    p.k2 = s.k2;
    p.p1 = s.p1;
    p.p2 = s.p2;
    p.readoutTimeSec = s.readoutTimeSec;
    p.nominalFps = s.nominalFps;
    p.userZoomFactor = std::max(1.0, s.userZoomFactor);
    p.isFrontCamera = s.isFrontCamera ? true : false;
    p.isOpenGate4x3 = s.isOpenGate4x3 ? true : false;
    return p;
}

hc::TrajectorySolveConfig toCppParams(HCStabilizeParamsObjC *cfg) {
    hc::TrajectorySolveConfig c;
    c.smoothness = cfg.smoothness;
    c.pitchSmoothness = cfg.pitchSmoothness;
    c.yawSmoothness = cfg.yawSmoothness;
    c.rollSmoothness = cfg.rollSmoothness;
    c.velocityDamping = cfg.velocityDamping;
    c.timeOffsetMs = cfg.manualTimeOffsetDeltaMs;
    c.maxZoomCap = cfg.maxZoomCap;
    c.userBaseZoom = std::max(1.0, cfg.userBaseZoom);
    c.autoBoostZoom = cfg.autoBoostZoom ? true : false;
    c.fixedCropZoom = cfg.fixedCropZoom ? true : false;
    c.rollingShutterCorrection = cfg.rollingShutterCorrection ? true : false;
    c.horizonMode = static_cast<hc::HorizonMode>(cfg.horizonMode);
    c.horizonAmount = cfg.horizonAmount;
    c.horizonTiltOffsetDeg = cfg.horizonTiltOffsetDeg;
    c.motoMode = cfg.motoMode ? true : false;
    c.screenQuadrantDeg = cfg.screenQuadrantDeg;
    c.useL1OptimalPath = cfg.useL1OptimalPath ? true : false;
    return c;
}

void detectChromaSiting(CVPixelBufferRef pb, float &outOffX, float &outOffY) {
    outOffX = 0.5f;
    outOffY = 1.0f;
    CFTypeRef loc = CVBufferGetAttachment(pb, kCVImageBufferChromaLocationTopFieldKey, nullptr);
    if (loc && CFGetTypeID(loc) == CFStringGetTypeID()) {
        CFStringRef s = static_cast<CFStringRef>(loc);
        if (CFStringCompare(s, kCVImageBufferChromaLocation_TopLeft, 0) == kCFCompareEqualTo) {
            outOffX = 0.5f; outOffY = 0.5f;
        } else if (CFStringCompare(s, kCVImageBufferChromaLocation_Center, 0) == kCFCompareEqualTo) {
            outOffX = 1.0f; outOffY = 1.0f;
        }
    }
}

void downsampleLumaBox(
    const uint8_t *src, size_t srcW, size_t srcH, size_t stride,
    int dstW, int dstH, std::vector<uint8_t> &outLuma
) {
    outLuma.resize(static_cast<size_t>(dstW * dstH));
    for (int y = 0; y < dstH; ++y) {
        const size_t sy = (static_cast<size_t>(y) * srcH) / static_cast<size_t>(dstH);
        const uint8_t *sRow = src + sy * stride;
        uint8_t *dRow = outLuma.data() + static_cast<size_t>(y * dstW);
        for (int x = 0; x < dstW; ++x) {
            const size_t sx = (static_cast<size_t>(x) * srcW) / static_cast<size_t>(dstW);
            dRow[x] = sRow[sx];
        }
    }
}

} // namespace

@implementation HCSensorConfigObjC
- (instancetype)init {
    self = [super init];
    if (self) {
        _inWidth = 1920; _inHeight = 1080;
        _outWidth = 1920; _outHeight = 1080;
        _fx = 1815.0; _fy = 1815.0;
        _cx = 960.0; _cy = 540.0;
        _k1 = 0.012; _k2 = -0.022;
        _p1 = 0.0; _p2 = 0.0;
        _readoutTimeSec = 0.0152;
        _nominalFps = 30.0;
        _userZoomFactor = 1.0;
    }
    return self;
}
@end

@implementation HCStabilizeParamsObjC
- (instancetype)init {
    self = [super init];
    if (self) {
        _smoothness = 0.84;
        _pitchSmoothness = -1.0;
        _yawSmoothness = -1.0;
        _rollSmoothness = -1.0;
        _velocityDamping = 1.0;
        _maxZoomCap = 1.45;
        _userBaseZoom = 1.0;
        _autoBoostZoom = YES;
        _fixedCropZoom = NO;
        _rollingShutterCorrection = YES;
        _horizonMode = HCHorizonLockModeLock360;
        _horizonAmount = 1.0;
        _horizonTiltOffsetDeg = 0.0;
        _casSharpenStrength = 0.45f;
        _edgeFillMode = 1;
        _enableTranslational2D = YES;
        _enableClosedLoopRefiner = YES;
        _useL1OptimalPath = YES;
        _manualTimeOffsetDeltaMs = 0.0;
    }
    return self;
}
@end

@implementation HCLiveStabilizerSessionBridge {
    id<MTLDevice> _device;
    id<MTLCommandQueue> _commandQueue;
    id<MTLRenderPipelineState> _previewPipeline;
    id<MTLRenderPipelineState> _lumaPipeline;
    id<MTLRenderPipelineState> _chromaPipeline;
    id<MTLSamplerState> _linearSampler;
    id<MTLBuffer> _indexBuffer;
    id<MTLBuffer> _vertexRing[3];
    NSUInteger _ringSlot;
    CVMetalTextureCacheRef _textureCache;

    std::mutex _imuMutex;
    hc::VQFEstimator _vqf;
    hc::SensorFormatProfile _sensor;
    hc::TrajectorySolveConfig _params;
    float _casStrength;
    int _edgeMode;

    hc::Quat _prevPreviewQuat;
    bool _hasPrevPreview;
    double _prevRecZoom;
    double _cachedHorizonRollDeg;
    double _cachedViewfinderRollDeg;
    double _cachedUiRotationRad;
    double _cachedOmegaNorm;
    double _cachedZoomUsed;
    int _detectedQuadrantDeg;
    hc::Vec3 _cachedBiasCam;
    hc::Vec3 _calibratedIosBias;
    bool _hasCalibratedIosBias;

    bool _isStaticCalibrating;
    hc::StaticImuCalibrator _staticCalib;
}

- (nullable id<MTLDevice>)metalDevice {
    return _device;
}

- (double)currentHorizonRollDeg {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedHorizonRollDeg;
}

- (double)currentViewfinderRollDeg {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedViewfinderRollDeg;
}

- (double)currentUiRotationRad {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedUiRotationRad;
}

- (double)currentOmegaNorm {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedOmegaNorm;
}

- (double)currentZoomUsed {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedZoomUsed;
}

- (int)detectedQuadrantDeg {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _detectedQuadrantDeg;
}

- (double)currentBiasX {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedBiasCam.x;
}

- (double)currentBiasY {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedBiasCam.y;
}

- (double)currentBiasZ {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedBiasCam.z;
}

- (instancetype)initWithSensorConfig:(HCSensorConfigObjC *)sensorConfig
                              params:(HCStabilizeParamsObjC *)params {
    self = [super init];
    if (self) {
        _sensor = toCppSensor(sensorConfig);
        _params = toCppParams(params);
        _casStrength = params.casSharpenStrength;
        _edgeMode = params.edgeFillMode;
        _prevPreviewQuat = hc::Quat::identity();
        _hasPrevPreview = false;
        _prevRecZoom = 1.0;
        _cachedHorizonRollDeg = 0.0;
        _cachedViewfinderRollDeg = 0.0;
        _cachedUiRotationRad = 0.0;
        _cachedOmegaNorm = 0.0;
        _cachedZoomUsed = 1.0;
        _detectedQuadrantDeg = _sensor.isFrontCamera ? 270 : 90;
        _cachedBiasCam = hc::Vec3(0.0, 0.0, 0.0);
        _calibratedIosBias = hc::Vec3(0.0, 0.0, 0.0);
        _hasCalibratedIosBias = false;
        _isStaticCalibrating = false;

        hc::VQFConfig vcfg;
        vcfg.isFrontCamera = _sensor.isFrontCamera;
        vcfg.corneringGuardEnabled = _params.motoMode ? true : false;
        vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
        _vqf.reset(vcfg);
        // Lazy Metal init: saves ~18 MB RAM during native AVCaptureVideoPreviewLayer live capture
    }
    return self;
}

- (void)dealloc {
    if (_textureCache) {
        CVMetalTextureCacheFlush(_textureCache, 0);
        CFRelease(_textureCache);
        _textureCache = nullptr;
    }
}

- (void)setupMetalIfNeeded {
    if (_device && _lumaPipeline && _chromaPipeline) return;
    _device = MTLCreateSystemDefaultDevice();
    if (!_device) return;
    _commandQueue = [_device newCommandQueue];
    CVMetalTextureCacheCreate(kCFAllocatorDefault, nullptr, _device, nullptr, &_textureCache);

    id<MTLLibrary> lib = [_device newDefaultLibrary];
    if (!lib) return;

    id<MTLFunction> vertFn = [lib newFunctionWithName:@"vertex_warp_mesh"];
    id<MTLFunction> previewVertFn = [lib newFunctionWithName:@"vertex_warp_preview"];
    id<MTLFunction> previewFrag = [lib newFunctionWithName:@"fragment_viewfinder_yuv_rgb"];
    id<MTLFunction> lumaFrag = [lib newFunctionWithName:@"fragment_bicubic5tap_luma"];
    id<MTLFunction> chromaFrag = [lib newFunctionWithName:@"fragment_bicubic4tap_chroma"];

    NSError *err = nil;
    if (previewVertFn && previewFrag) {
        MTLRenderPipelineDescriptor *desc = [[MTLRenderPipelineDescriptor alloc] init];
        desc.vertexFunction = previewVertFn;
        desc.fragmentFunction = previewFrag;
        desc.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
        _previewPipeline = [_device newRenderPipelineStateWithDescriptor:desc error:&err];
    }
    if (vertFn && lumaFrag) {
        MTLRenderPipelineDescriptor *desc = [[MTLRenderPipelineDescriptor alloc] init];
        desc.vertexFunction = vertFn;
        desc.fragmentFunction = lumaFrag;
        desc.colorAttachments[0].pixelFormat = MTLPixelFormatR8Unorm;
        _lumaPipeline = [_device newRenderPipelineStateWithDescriptor:desc error:&err];
    }
    if (vertFn && chromaFrag) {
        MTLRenderPipelineDescriptor *desc = [[MTLRenderPipelineDescriptor alloc] init];
        desc.vertexFunction = vertFn;
        desc.fragmentFunction = chromaFrag;
        desc.colorAttachments[0].pixelFormat = MTLPixelFormatRG8Unorm;
        _chromaPipeline = [_device newRenderPipelineStateWithDescriptor:desc error:&err];
    }

    MTLSamplerDescriptor *sDesc = [[MTLSamplerDescriptor alloc] init];
    sDesc.minFilter = MTLSamplerMinMagFilterLinear;
    sDesc.magFilter = MTLSamplerMinMagFilterLinear;
    sDesc.sAddressMode = MTLSamplerAddressModeClampToEdge;
    sDesc.tAddressMode = MTLSamplerAddressModeClampToEdge;
    _linearSampler = [_device newSamplerStateWithDescriptor:sDesc];

    std::vector<uint16_t> indices;
    hc::WarpMeshGenerator::buildStaticIndexBuffer(indices);
    _indexBuffer = [_device newBufferWithBytes:indices.data()
                                        length:indices.size() * sizeof(uint16_t)
                                       options:MTLResourceStorageModeShared];

    const NSUInteger vtxBytes = hc::kMeshVertexCount * sizeof(hc::HCVertex);
    for (int i = 0; i < 3; ++i) {
        _vertexRing[i] = [_device newBufferWithLength:vtxBytes options:MTLResourceStorageModeShared];
    }
}

- (void)updateSensorConfig:(HCSensorConfigObjC *)sensorConfig {
    std::lock_guard<std::mutex> lock(_imuMutex);
    const bool frontChanged = (_sensor.isFrontCamera != (sensorConfig.isFrontCamera ? true : false));
    _sensor = toCppSensor(sensorConfig);
    if (frontChanged) {
        hc::VQFConfig vcfg;
        vcfg.isFrontCamera = _sensor.isFrontCamera;
        vcfg.corneringGuardEnabled = _params.motoMode ? true : false;
        vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
        if (_hasCalibratedIosBias) {
            vcfg.initialBiasCam = hc::mapIOSImuToCameraFrame(_calibratedIosBias, _sensor.isFrontCamera);
            _cachedBiasCam = vcfg.initialBiasCam;
        }
        _vqf.reset(vcfg);
        _hasPrevPreview = false;
        _detectedQuadrantDeg = _sensor.isFrontCamera ? 270 : 90;
        _cachedUiRotationRad = hc::lie::uiIconRotationRadForQuadrant(_detectedQuadrantDeg, _sensor.isFrontCamera);
    }
}

- (void)updateParams:(HCStabilizeParamsObjC *)params {
    std::lock_guard<std::mutex> lock(_imuMutex);
    const bool motoChanged = (_params.motoMode != (params.motoMode ? true : false));
    _params = toCppParams(params);
    _casStrength = params.casSharpenStrength;
    _edgeMode = params.edgeFillMode;
    if (motoChanged) {
        hc::VQFConfig vcfg;
        vcfg.isFrontCamera = _sensor.isFrontCamera;
        vcfg.corneringGuardEnabled = _params.motoMode ? true : false;
        vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
        if (_hasCalibratedIosBias) {
            vcfg.initialBiasCam = hc::mapIOSImuToCameraFrame(_calibratedIosBias, _sensor.isFrontCamera);
            _cachedBiasCam = vcfg.initialBiasCam;
        }
        _vqf.reset(vcfg);
        _hasPrevPreview = false;
    }
}

- (void)resetEstimator {
    std::lock_guard<std::mutex> lock(_imuMutex);
    hc::VQFConfig vcfg;
    vcfg.isFrontCamera = _sensor.isFrontCamera;
    vcfg.corneringGuardEnabled = _params.motoMode ? true : false;
    vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
    if (_hasCalibratedIosBias) {
        vcfg.initialBiasCam = hc::mapIOSImuToCameraFrame(_calibratedIosBias, _sensor.isFrontCamera);
        _cachedBiasCam = vcfg.initialBiasCam;
    }
    _vqf.reset(vcfg);
    _hasPrevPreview = false;
    _prevRecZoom = 1.0;
}

- (void)setCalibratedIosBiasX:(double)bx y:(double)by z:(double)bz {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _calibratedIosBias = hc::Vec3(bx, by, bz);
    _hasCalibratedIosBias = true;
    const hc::Vec3 biasCam = hc::mapIOSImuToCameraFrame(_calibratedIosBias, _sensor.isFrontCamera);
    _vqf.setStaticBiasCam(biasCam);
    _cachedBiasCam = biasCam;
}

- (void)pushGyroTimestamp:(double)timestampSec gx:(double)gx gy:(double)gy gz:(double)gz {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _vqf.pushGyroIOS(timestampSec, gx, gy, gz);
    _cachedOmegaNorm = _vqf.latestOmegaNorm();
    if (_isStaticCalibrating) {
        const hc::Vec3 gCam = hc::mapIOSImuToCameraFrame(hc::Vec3(gx, gy, gz), _sensor.isFrontCamera);
        _staticCalib.addSample(gCam.x, gCam.y, gCam.z, 0.0, 0.0, 0.0);
    }
}

- (void)pushAccelTimestamp:(double)timestampSec ax:(double)ax ay:(double)ay az:(double)az {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _vqf.pushAccelIOS(timestampSec, ax, ay, az);
    const hc::Vec3 aCam = hc::mapIOSImuToCameraFrame(hc::Vec3(ax, ay, az), _sensor.isFrontCamera);
    if (aCam.norm() > 0.5 && std::fabs(std::fabs(aCam.x) - std::fabs(aCam.y)) > 0.15) {
        _detectedQuadrantDeg = hc::lie::detectGravityQuadrantDeg(aCam);
    }
    _cachedUiRotationRad = hc::lie::uiIconRotationRadForQuadrant(_detectedQuadrantDeg, _sensor.isFrontCamera);
    _cachedBiasCam = _vqf.latestState().gyroBiasCam;
}

- (void)refreshTelemetryForTimestamp:(double)timestampSec {
    std::lock_guard<std::mutex> lock(_imuMutex);
    if (_vqf.stateCount() == 0) return;
    hc::TrajectorySolveConfig previewParams = _params;
    previewParams.screenQuadrantDeg = _detectedQuadrantDeg;
    const hc::Quat qRaw = _vqf.sampleOrientationAt(timestampSec);
    _cachedHorizonRollDeg = hc::lie::computeRollErrorDeg(qRaw, hc::VQFEstimator::worldGravityDown(), _detectedQuadrantDeg);
    _cachedViewfinderRollDeg = hc::lie::computeViewfinderRollDeg(
        qRaw, hc::VQFEstimator::worldGravityDown(), _detectedQuadrantDeg, _sensor.isFrontCamera
    );
    _cachedUiRotationRad = hc::lie::uiIconRotationRadForQuadrant(_detectedQuadrantDeg, _sensor.isFrontCamera);
    _cachedOmegaNorm = _vqf.latestOmegaNorm();
    const hc::Quat qPreview = hc::LookaheadTrajectorySolver::solveLivePreviewPose(
        _vqf, timestampSec, previewParams, _prevPreviewQuat, _hasPrevPreview
    );
    const double zNeeded = hc::LookaheadTrajectorySolver::computeRequiredZoom(
        (qRaw.conjugate() * qPreview).normalized(), _sensor, 4.0
    );
    _cachedZoomUsed = (previewParams.maxZoomCap > 1.0)
        ? std::min(previewParams.maxZoomCap, std::max(1.06, zNeeded))
        : std::max(1.06, zNeeded);
    _cachedBiasCam = _vqf.latestState().gyroBiasCam;
}

- (void)sampleOrientationAtTimestamp:(double)timestampSec
                                outW:(double *)outW
                                outX:(double *)outX
                                outY:(double *)outY
                                outZ:(double *)outZ {
    std::lock_guard<std::mutex> lock(_imuMutex);
    const hc::Quat q = _vqf.sampleOrientationAt(timestampSec);
    if (outW) *outW = q.w;
    if (outX) *outX = q.x;
    if (outY) *outY = q.y;
    if (outZ) *outZ = q.z;
}

- (void)beginStaticCalibration {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _staticCalib.reset();
    _isStaticCalibrating = true;
}

- (BOOL)finalizeStaticCalibrationWithBiasX:(double *)outBX
                                     biasY:(double *)outBY
                                     biasZ:(double *)outBZ
                                 maxStdDev:(double *)outStdDev {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _isStaticCalibrating = false;
    const auto res = _staticCalib.finalize(0.015);
    if (outStdDev) *outStdDev = res.maxGyroStdDev;
    if (res.status != hc::StaticImuCalibrator::Status::Ok) {
        return NO;
    }
    const hc::Vec3 bias(res.biasX, res.biasY, res.biasZ);
    _vqf.setStaticBiasCam(bias);
    _cachedBiasCam = bias;
    if (outBX) *outBX = res.biasX;
    if (outBY) *outBY = res.biasY;
    if (outBZ) *outBZ = res.biasZ;
    return YES;
}

- (BOOL)renderLivePreviewPixelBuffer:(CVPixelBufferRef)srcPB
                        frameMidTime:(double)frameMidSec
                              inView:(MTKView *)mtkView {
    [self setupMetalIfNeeded];
    if (!srcPB || !mtkView || !_previewPipeline || !_textureCache || !_commandQueue) {
        return NO;
    }
    id<CAMetalDrawable> drawable = mtkView.currentDrawable;
    MTLRenderPassDescriptor *rpd = mtkView.currentRenderPassDescriptor;
    if (!drawable || !rpd) return NO;

    const size_t yW = CVPixelBufferGetWidthOfPlane(srcPB, 0);
    const size_t yH = CVPixelBufferGetHeightOfPlane(srcPB, 0);
    const size_t uvW = CVPixelBufferGetWidthOfPlane(srcPB, 1);
    const size_t uvH = CVPixelBufferGetHeightOfPlane(srcPB, 1);

    CVMetalTextureRef yRef = nullptr, uvRef = nullptr;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatR8Unorm, yW, yH, 0, &yRef) != kCVReturnSuccess) {
        return NO;
    }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatRG8Unorm, uvW, uvH, 1, &uvRef) != kCVReturnSuccess) {
        CFRelease(yRef);
        return NO;
    }

    const NSUInteger slot = _ringSlot % 3;
    ++_ringSlot;
    hc::HCVertex *vtxPtr = static_cast<hc::HCVertex *>([_vertexRing[slot] contents]);

    HCWarpUniformsMetal uni{};
    {
        std::lock_guard<std::mutex> lock(_imuMutex);
        hc::TrajectorySolveConfig previewParams = _params;
        previewParams.screenQuadrantDeg = _detectedQuadrantDeg;
        const hc::Quat qRaw = _vqf.sampleOrientationAt(frameMidSec);
        const hc::Quat qPreview = hc::LookaheadTrajectorySolver::solveLivePreviewPose(
            _vqf, frameMidSec, previewParams, _prevPreviewQuat, _hasPrevPreview
        );
        const double zNeeded = hc::LookaheadTrajectorySolver::computeRequiredZoom(
            (qRaw.conjugate() * qPreview).normalized(), _sensor, 4.0
        );
        const double zoomUsed = (previewParams.maxZoomCap > 1.0)
            ? std::min(previewParams.maxZoomCap, std::max(1.06, zNeeded))
            : std::max(1.06, zNeeded);

        _cachedHorizonRollDeg = hc::lie::computeRollErrorDeg(qRaw, hc::VQFEstimator::worldGravityDown(), _detectedQuadrantDeg);
        _cachedViewfinderRollDeg = hc::lie::computeViewfinderRollDeg(
            qRaw, hc::VQFEstimator::worldGravityDown(), _detectedQuadrantDeg, _sensor.isFrontCamera
        );
        _cachedZoomUsed = zoomUsed;
        _cachedBiasCam = _vqf.latestState().gyroBiasCam;

        hc::WarpMeshGenerator::generateFrameMesh(
            _vqf, frameMidSec, qPreview, zoomUsed, _sensor, _params.rollingShutterCorrection, vtxPtr
        );
        uni.texSizes = simd_make_float4((float)yW, (float)yH, (float)uvW, (float)uvH);
        uni.sharpAndEdge = simd_make_float4(_casStrength, (float)_edgeMode, 1.0f, _sensor.isFrontCamera ? 1.0f : 0.0f);
        uni.horizonHud = simd_make_float4((float)_cachedHorizonRollDeg, 1.0f, (_params.horizonMode == hc::HorizonMode::Lock360) ? 1.0f : 0.0f, (float)yW / std::max(1.0f, (float)yH));
    }

    id<MTLCommandBuffer> cmd = [_commandQueue commandBuffer];
    id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:rpd];
    [enc setRenderPipelineState:_previewPipeline];
    [enc setVertexBuffer:_vertexRing[slot] offset:0 atIndex:0];
    [enc setVertexBytes:&uni length:sizeof(uni) atIndex:1];
    [enc setFragmentTexture:CVMetalTextureGetTexture(yRef) atIndex:0];
    [enc setFragmentTexture:CVMetalTextureGetTexture(uvRef) atIndex:1];
    [enc setFragmentSamplerState:_linearSampler atIndex:0];
    [enc setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:hc::kMeshIndexCount indexType:MTLIndexTypeUInt16 indexBuffer:_indexBuffer indexBufferOffset:0];
    [enc endEncoding];
    [cmd presentDrawable:drawable];
    [cmd commit];

    CFRelease(yRef);
    CFRelease(uvRef);
    return YES;
}

- (BOOL)renderLookaheadPixelBuffer:(CVPixelBufferRef)srcPB
                              into:(CVPixelBufferRef)dstPB
                    windowFrameMid:(NSArray<NSNumber *> *)windowMidTimestampsSec
                       targetIndex:(NSUInteger)targetIndex {
    [self setupMetalIfNeeded];
    if (!srcPB || !dstPB || !_lumaPipeline || !_chromaPipeline || !_textureCache || !_commandQueue) {
        return NO;
    }

    const size_t inW = CVPixelBufferGetWidthOfPlane(srcPB, 0);
    const size_t inH = CVPixelBufferGetHeightOfPlane(srcPB, 0);
    const size_t inCW = CVPixelBufferGetWidthOfPlane(srcPB, 1);
    const size_t inCH = CVPixelBufferGetHeightOfPlane(srcPB, 1);
    const size_t outW = CVPixelBufferGetWidthOfPlane(dstPB, 0);
    const size_t outH = CVPixelBufferGetHeightOfPlane(dstPB, 0);
    const size_t outCW = CVPixelBufferGetWidthOfPlane(dstPB, 1);
    const size_t outCH = CVPixelBufferGetHeightOfPlane(dstPB, 1);

    CVMetalTextureRef inYRef = nullptr, inUVRef = nullptr, outYRef = nullptr, outUVRef = nullptr;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatR8Unorm, inW, inH, 0, &inYRef) != kCVReturnSuccess) return NO;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatRG8Unorm, inCW, inCH, 1, &inUVRef) != kCVReturnSuccess) { CFRelease(inYRef); return NO; }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, dstPB, nullptr, MTLPixelFormatR8Unorm, outW, outH, 0, &outYRef) != kCVReturnSuccess) { CFRelease(inYRef); CFRelease(inUVRef); return NO; }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, dstPB, nullptr, MTLPixelFormatRG8Unorm, outCW, outCH, 1, &outUVRef) != kCVReturnSuccess) { CFRelease(inYRef); CFRelease(inUVRef); CFRelease(outYRef); return NO; }

    std::vector<double> winTs;
    winTs.reserve(windowMidTimestampsSec.count);
    for (NSNumber *n in windowMidTimestampsSec) winTs.push_back(n.doubleValue);

    const NSUInteger slot = _ringSlot % 3;
    ++_ringSlot;
    hc::HCVertex *vtxPtr = static_cast<hc::HCVertex *>([_vertexRing[slot] contents]);

    HCWarpUniformsMetal uni{};
    {
        std::lock_guard<std::mutex> lock(_imuMutex);
        const hc::SolvedFramePose pose = hc::LookaheadTrajectorySolver::solveLookaheadWindowFrame(
            _vqf, winTs, (size_t)targetIndex, _sensor, _params, _prevRecZoom
        );
        _prevRecZoom = pose.zoomUsed;
        hc::WarpMeshGenerator::generateFrameMesh(
            _vqf, pose.timestampMidSec, pose.qSmooth, pose.zoomUsed, _sensor, _params.rollingShutterCorrection, vtxPtr
        );
        uni.texSizes = simd_make_float4((float)inW, (float)inH, (float)inCW, (float)inCH);
        uni.sharpAndEdge = simd_make_float4(_casStrength, (float)_edgeMode, 1.0f, 0.0f);
    }

    id<MTLCommandBuffer> cmd = [_commandQueue commandBuffer];
    MTLRenderPassDescriptor *rpdY = [MTLRenderPassDescriptor renderPassDescriptor];
    rpdY.colorAttachments[0].texture = CVMetalTextureGetTexture(outYRef);
    rpdY.colorAttachments[0].loadAction = MTLLoadActionDontCare;
    rpdY.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> encY = [cmd renderCommandEncoderWithDescriptor:rpdY];
    [encY setRenderPipelineState:_lumaPipeline];
    [encY setVertexBuffer:_vertexRing[slot] offset:0 atIndex:0];
    [encY setFragmentTexture:CVMetalTextureGetTexture(inYRef) atIndex:0];
    [encY setFragmentSamplerState:_linearSampler atIndex:0];
    [encY setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [encY drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:hc::kMeshIndexCount indexType:MTLIndexTypeUInt16 indexBuffer:_indexBuffer indexBufferOffset:0];
    [encY endEncoding];

    MTLRenderPassDescriptor *rpdUV = [MTLRenderPassDescriptor renderPassDescriptor];
    rpdUV.colorAttachments[0].texture = CVMetalTextureGetTexture(outUVRef);
    rpdUV.colorAttachments[0].loadAction = MTLLoadActionDontCare;
    rpdUV.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> encUV = [cmd renderCommandEncoderWithDescriptor:rpdUV];
    [encUV setRenderPipelineState:_chromaPipeline];
    [encUV setVertexBuffer:_vertexRing[slot] offset:0 atIndex:0];
    [encUV setFragmentTexture:CVMetalTextureGetTexture(inUVRef) atIndex:0];
    [encUV setFragmentSamplerState:_linearSampler atIndex:0];
    [encUV setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [encUV drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:hc::kMeshIndexCount indexType:MTLIndexTypeUInt16 indexBuffer:_indexBuffer indexBufferOffset:0];
    [encUV endEncoding];

    [cmd commit];
    [cmd waitUntilCompleted];
    CFRelease(inYRef); CFRelease(inUVRef); CFRelease(outYRef); CFRelease(outUVRef);
    return (cmd.status == MTLCommandBufferStatusCompleted);
}

- (void)flushTextureCache {
    if (_textureCache) CVMetalTextureCacheFlush(_textureCache, 0);
}

@end

@implementation HCSidecarWriterObjC {
    hc::SidecarStreamWriter _writer;
}

- (BOOL)openAtPath:(NSString *)path sensorConfig:(HCSensorConfigObjC *)sensorConfig horizonMode:(HCHorizonLockModeObjC)horizonMode {
    return [self openAtPath:path
               sensorConfig:sensorConfig
                horizonMode:horizonMode
                quadrantDeg:(sensorConfig.isFrontCamera ? 270 : 90)
                      biasX:0.0 biasY:0.0 biasZ:0.0];
}

- (BOOL)openAtPath:(NSString *)path
      sensorConfig:(HCSensorConfigObjC *)sensorConfig
       horizonMode:(HCHorizonLockModeObjC)horizonMode
       quadrantDeg:(int)quadrantDeg
             biasX:(double)biasX
             biasY:(double)biasY
             biasZ:(double)biasZ {
    if (!path) return NO;
    hc::HCMetaHeader hdr;
    hdr.inWidth = sensorConfig.inWidth;
    hdr.inHeight = sensorConfig.inHeight;
    hdr.outWidth = sensorConfig.outWidth;
    hdr.outHeight = sensorConfig.outHeight;
    hdr.nominalFps = sensorConfig.nominalFps;
    hdr.readoutTimeSec = sensorConfig.readoutTimeSec;
    hdr.fx = sensorConfig.fx;
    hdr.fy = sensorConfig.fy;
    hdr.cx = sensorConfig.cx;
    hdr.cy = sensorConfig.cy;
    hdr.k1 = sensorConfig.k1;
    hdr.k2 = sensorConfig.k2;
    hdr.isFrontCamera = sensorConfig.isFrontCamera ? 1 : 0;
    hdr.isOpenGate4x3 = sensorConfig.isOpenGate4x3 ? 1 : 0;
    hdr.horizonMode = static_cast<uint8_t>(horizonMode);
    hdr.reserved = static_cast<uint8_t>(((quadrantDeg / 90) % 4 + 4) % 4);
    hdr.biasX = biasX;
    hdr.biasY = biasY;
    hdr.biasZ = biasZ;
    return _writer.open([path UTF8String], hdr) ? YES : NO;
}

- (BOOL)writeGyroTimestamp:(double)ts gx:(double)gx gy:(double)gy gz:(double)gz {
    return _writer.writeGyro(ts, gx, gy, gz) ? YES : NO;
}

- (BOOL)writeAccelTimestamp:(double)ts ax:(double)ax ay:(double)ay az:(double)az {
    return _writer.writeAccel(ts, ax, ay, az) ? YES : NO;
}

- (BOOL)writeFrameIndex:(uint32_t)idx ptsSec:(double)pts exposureSec:(float)expSec iso:(float)iso {
    return _writer.writeFrame(idx, pts, expSec, iso) ? YES : NO;
}

- (void)close {
    _writer.close();
}

@end

@implementation HCUltraOfflineBridge {
    id<MTLDevice> _device;
    id<MTLCommandQueue> _commandQueue;
    id<MTLRenderPipelineState> _lumaPipeline;
    id<MTLRenderPipelineState> _chromaPipeline;
    CVMetalTextureCacheRef _textureCache;

    hc::SensorFormatProfile _sensor;
    hc::TrajectorySolveConfig _params;
    std::vector<hc::VQFImuState> _imuStates;
    hc::FullClipTrajectoryResult _traj;
    hc::WarpComputationResult _warpResult;

    hc::HCMetaHeader _hdr;
    std::vector<hc::HCImuSampleRecord> _gRecs;
    std::vector<hc::HCImuSampleRecord> _aRecs;
    std::vector<hc::HCFrameMetaRecord> _fRecs;
    bool _hasLoadedSidecar;

    struct SyncBufferedFrame {
        NSUInteger frameIndex;
        hc::LumaSyncFrame frame;
    };
    std::vector<SyncBufferedFrame> _syncFrames;
    hc::CalibrationRefiner _refiner;
    bool _hasRefinerActive;
    NSString *_calibCachePath;
    NSString *_modePriorKey;
    bool _enable2D;
    hc::TranslationalStabilizer2D _trans2D;
    std::vector<std::vector<uint8_t>> _pending2DFrames;
    int _pending2DW;
    int _pending2DH;

    struct HistEntry {
        CVPixelBufferRef pb = nullptr;
        size_t poseIndex = 0;
        double evGain = 1.0;
    };
    std::vector<HistEntry> _histRing;

    float _casStrength;
    int _edgeMode;
    bool _hasRenderPtsAnchor;
    double _renderPtsOffsetSec;
}

@synthesize frameCount = _frameCount;
@synthesize avgZoom = _avgZoom;
@synthesize maxHorizonErrorDeg = _maxHorizonErrorDeg;
@synthesize solvedOffsetMs = _solvedOffsetMs;
@synthesize solvedDriftMsPerSec = _solvedDriftMsPerSec;
@synthesize solvedFocalScale = _solvedFocalScale;
@synthesize solvedSyncNCC = _solvedSyncNCC;
@synthesize solvedRefinerConfidence = _solvedRefinerConfidence;
@synthesize footstep2DRmsPx = _footstep2DRmsPx;
@synthesize autoSyncApplied = _autoSyncApplied;
@synthesize refinerApplied = _refinerApplied;
@synthesize outWidth = _outWidth;
@synthesize outHeight = _outHeight;
@synthesize nominalFps = _nominalFps;
@synthesize recordedQuadrantDeg = _recordedQuadrantDeg;
@synthesize recordedHorizonMode = _recordedHorizonMode;
@synthesize valid = _valid;

- (void)dealloc {
    [self clearHistoryRing];
    if (_textureCache) {
        CVMetalTextureCacheFlush(_textureCache, 0);
        CFRelease(_textureCache);
        _textureCache = nullptr;
    }
}

- (void)clearHistoryRing {
    for (auto &h : _histRing) {
        if (h.pb) CVPixelBufferRelease(h.pb);
    }
    _histRing.clear();
}

- (void)resetAutoSyncFrames {
    _syncFrames.clear();
    _hasLoadedSidecar = false;
    _hasRefinerActive = false;
    _hasRenderPtsAnchor = false;
    _renderPtsOffsetSec = 0.0;
    _pending2DFrames.clear();
    [self clearHistoryRing];
}

- (void)pushAutoSyncPixelBuffer:(CVPixelBufferRef)srcPB frameIndex:(NSUInteger)frameIndex {
    if (!srcPB) return;
    CVPixelBufferLockBaseAddress(srcPB, kCVPixelBufferLock_ReadOnly);
    const size_t srcW = CVPixelBufferGetWidthOfPlane(srcPB, 0);
    const size_t srcH = CVPixelBufferGetHeightOfPlane(srcPB, 0);
    const size_t stride = CVPixelBufferGetBytesPerRowOfPlane(srcPB, 0);
    const uint8_t *base = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(srcPB, 0));
    if (base && srcW >= 320 && srcH >= 240) {
        const int ds = 8;
        const int dstW = static_cast<int>(srcW / ds);
        const int dstH = static_cast<int>(srcH / ds);
        SyncBufferedFrame item;
        item.frameIndex = frameIndex;
        item.frame.width = dstW;
        item.frame.height = dstH;
        item.frame.frameMidSec = 0.0;
        downsampleLumaBox(base, srcW, srcH, stride, dstW, dstH, item.frame.luma);
        _syncFrames.push_back(std::move(item));
    }
    CVPixelBufferUnlockBaseAddress(srcPB, kCVPixelBufferLock_ReadOnly);
}

- (BOOL)beginAnalysisWithSidecarPath:(NSString *)sidecarPath
                              params:(HCStabilizeParamsObjC *)params
                      calibCachePath:(nullable NSString *)calibCachePath
                        modePriorKey:(nullable NSString *)modePriorKey {
    [self resetAutoSyncFrames];
    if (!sidecarPath) return NO;
    if (!hc::SidecarStreamReader::readAll([sidecarPath UTF8String], _hdr, _gRecs, _aRecs, _fRecs)) {
        return NO;
    }
    _hasLoadedSidecar = true;
    _calibCachePath = calibCachePath;
    _modePriorKey = modePriorKey;
    _enable2D = params.enableTranslational2D ? YES : NO;
    if (params.enableClosedLoopRefiner) {
        hc::CalibrationModePrior prior;
        prior.readoutMs = _hdr.readoutTimeSec * 1000.0;
        _refiner.reset(_hdr, _gRecs, _fRecs, &prior, nullptr, params.motoMode ? true : false);
        _hasRefinerActive = true;
    }
    return YES;
}

- (void)pushAnalysisPixelBuffer:(CVPixelBufferRef)srcPB
                         ptsSec:(double)ptsSec
                     frameIndex:(NSUInteger)frameIndex {
    if (!srcPB || !_hasLoadedSidecar) return;
    CVPixelBufferLockBaseAddress(srcPB, kCVPixelBufferLock_ReadOnly);
    const size_t srcW = CVPixelBufferGetWidthOfPlane(srcPB, 0);
    const size_t srcH = CVPixelBufferGetHeightOfPlane(srcPB, 0);
    const size_t stride = CVPixelBufferGetBytesPerRowOfPlane(srcPB, 0);
    const uint8_t *base = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(srcPB, 0));

    if (base && srcW >= 320 && srcH >= 240) {
        // Keep <= 160 consecutive frame pairs across the whole clip for OpticalAutoSync
        const size_t totalEst = std::max<size_t>(_fRecs.size(), 1);
        const size_t pairStride = std::max<size_t>(2, totalEst / 65);
        if ((frameIndex < 60 || (frameIndex % pairStride) <= 1) && _syncFrames.size() < 160) {
            const int dstW = std::max(160, static_cast<int>(srcW / 8));
            const int dstH = std::max(90, static_cast<int>(srcH / 8));
            SyncBufferedFrame item;
            item.frameIndex = frameIndex;
            item.frame.width = dstW;
            item.frame.height = dstH;
            item.frame.frameMidSec = ptsSec;
            downsampleLumaBox(base, srcW, srcH, stride, dstW, dstH, item.frame.luma);
            _syncFrames.push_back(std::move(item));
        }

        if (_hasRefinerActive) {
            const int refW = std::max(240, static_cast<int>(srcW / 4));
            const int refH = std::max(135, static_cast<int>(srcH / 4));
            std::vector<uint8_t> refBuf;
            downsampleLumaBox(base, srcW, srcH, stride, refW, refH, refBuf);
            _refiner.pushDownsampledLumaFrame(refBuf.data(), refW, refH, ptsSec, (size_t)frameIndex);
        }

        // Store compact 160x90 luma for 2D footstep bounce polish (14.4 KB/frame -> ~25 MB for 1800 frames)
        if (_enable2D && _pending2DFrames.size() < 2400) {
            const int w2 = (srcH > srcW) ? 90 : 160;
            const int h2 = (srcH > srcW) ? 160 : 90;
            std::vector<uint8_t> smallBuf;
            downsampleLumaBox(base, srcW, srcH, stride, w2, h2, smallBuf);
            _pending2DFrames.push_back(std::move(smallBuf));
            _pending2DW = w2;
            _pending2DH = h2;
        }
    }
    CVPixelBufferUnlockBaseAddress(srcPB, kCVPixelBufferLock_ReadOnly);
}

- (BOOL)prepareWithSidecarPath:(NSString *)sidecarPath params:(HCStabilizeParamsObjC *)params {
    _valid = NO;
    _hasRenderPtsAnchor = false;
    _renderPtsOffsetSec = 0.0;
    [self clearHistoryRing];
    if (!sidecarPath) return NO;

    if (!_hasLoadedSidecar) {
        if (!hc::SidecarStreamReader::readAll([sidecarPath UTF8String], _hdr, _gRecs, _aRecs, _fRecs)) {
            return NO;
        }
        _hasLoadedSidecar = true;
    }

    _sensor.inWidth = _hdr.inWidth;
    _sensor.inHeight = _hdr.inHeight;
    _sensor.outWidth = _hdr.outWidth;
    _sensor.outHeight = _hdr.outHeight;
    _sensor.nominalFps = _hdr.nominalFps;
    _sensor.readoutTimeSec = _hdr.readoutTimeSec;
    _sensor.fx = _hdr.fx;
    _sensor.fy = _hdr.fy;
    _sensor.cx = _hdr.cx;
    _sensor.cy = _hdr.cy;
    _sensor.k1 = _hdr.k1;
    _sensor.k2 = _hdr.k2;
    _sensor.isFrontCamera = (_hdr.isFrontCamera != 0);
    _sensor.isOpenGate4x3 = (_hdr.isOpenGate4x3 != 0);
    _outWidth = _hdr.outWidth;
    _outHeight = _hdr.outHeight;
    _nominalFps = _hdr.nominalFps;
    _recordedQuadrantDeg = static_cast<int>(_hdr.reserved & 0x03) * 90;
    _recordedHorizonMode = static_cast<HCHorizonLockModeObjC>(_hdr.horizonMode);
    _params = toCppParams(params);
    _params.screenQuadrantDeg = _recordedQuadrantDeg;
    _casStrength = params.casSharpenStrength;
    _edgeMode = params.edgeFillMode;

    // 1. OpticalAutoSync
    _solvedOffsetMs = 0.0;
    _solvedDriftMsPerSec = 0.0;
    _solvedFocalScale = 1.0;
    _solvedSyncNCC = 0.0;
    _solvedRefinerConfidence = 0.0;
    _footstep2DRmsPx = 0.0;
    _autoSyncApplied = NO;
    _refinerApplied = NO;

    double axisM[9];
    hc::getDefaultAxisMatrix(_sensor.isFrontCamera, axisM);
    hc::OpticalAutoSyncResult syncRes;

    if (!_syncFrames.empty() && !_fRecs.empty()) {
        std::vector<hc::LumaSyncFrame> pairedFrames;
        pairedFrames.reserve(_syncFrames.size());
        for (const auto &sf : _syncFrames) {
            if (sf.frameIndex < _fRecs.size()) {
                hc::LumaSyncFrame lf = sf.frame;
                const auto &fr = _fRecs[sf.frameIndex];
                lf.frameMidSec = fr.ptsSec + 0.5 * fr.exposureSec + 0.5 * _sensor.readoutTimeSec;
                pairedFrames.push_back(std::move(lf));
            }
        }
        syncRes = hc::OpticalAutoSync::solve(pairedFrames, _sensor, _gRecs);
        _solvedSyncNCC = syncRes.bestNCC;
        if (syncRes.valid) {
            _autoSyncApplied = YES;
            _solvedOffsetMs = syncRes.bestOffsetMs;
            _solvedFocalScale = syncRes.focalScale;
            for (int i = 0; i < 9; ++i) axisM[i] = syncRes.axisMatrix[i];
            if (_hasRefinerActive) {
                _refiner.setInitialSync(syncRes);
            }
        }
    }
    _syncFrames.clear();

    // 2. Closed-Loop CalibrationRefiner (or cached .calib.json) — preserving OpticalAutoSync if fallback
    double gyroScale[3] = {1.0, 1.0, 1.0};
    double clockOffsetA_ms = _solvedOffsetMs;
    double clockDriftB_msPerSec = 0.0;
    double clockRefSec = 0.0;
    bool useRefBias = false;
    hc::Vec3 refBiasCam(0.0, 0.0, 0.0);
    hc::RefinedCalibration refCal;
    bool loadedCache = false;
    if (_calibCachePath && params.enableClosedLoopRefiner) {
        if (hc::RefinedCalibration::loadJsonFile([_calibCachePath UTF8String], refCal) && refCal.valid && !refCal.usedPriorFallback) {
            loadedCache = true;
        }
    }
    if (!loadedCache && _hasRefinerActive && params.enableClosedLoopRefiner) {
        refCal = _refiner.finalize();
        if (_calibCachePath && refCal.valid) {
            hc::RefinedCalibration::saveJsonFile([_calibCachePath UTF8String], refCal);
        }
    }
    _hasRefinerActive = false;

    if (refCal.valid && !refCal.usedPriorFallback) {
        _refinerApplied = YES;
        _solvedRefinerConfidence = refCal.confidence;
        clockOffsetA_ms = refCal.autoOffsetA_ms;
        clockDriftB_msPerSec = refCal.driftB_msPerSec;
        clockRefSec = refCal.referenceStartSec;
        useRefBias = true;
        refBiasCam = hc::Vec3(refCal.bias[0], refCal.bias[1], refCal.bias[2]);
        _solvedOffsetMs = clockOffsetA_ms;
        _solvedDriftMsPerSec = clockDriftB_msPerSec;
        _solvedFocalScale = refCal.focalScale;
        _sensor.fx = _hdr.fx * refCal.focalScale;
        _sensor.fy = _hdr.fy * refCal.focalScale;
        _sensor.readoutTimeSec = refCal.readoutMs * 0.001;
        for (int i = 0; i < 3; ++i) gyroScale[i] = refCal.scale[i];
        for (int i = 0; i < 9; ++i) axisM[i] = refCal.axisMatrix[i];
    } else if (_autoSyncApplied) {
        _sensor.fx = _hdr.fx * _solvedFocalScale;
        _sensor.fy = _hdr.fy * _solvedFocalScale;
    }

    // 3. Transform raw IMU into synced camera frame & run Zero-Phase 6D VQF
    std::vector<double> gTs(_gRecs.size()), aTs(_aRecs.size());
    std::vector<hc::Vec3> gCam(_gRecs.size()), aCam(_aRecs.size());
    for (size_t i = 0; i < _gRecs.size(); ++i) {
        gTs[i] = _gRecs[i].timestampSec;
        gCam[i] = hc::applyAxisMatrix(axisM, hc::Vec3(_gRecs[i].x, _gRecs[i].y, _gRecs[i].z));
    }
    for (size_t i = 0; i < _aRecs.size(); ++i) {
        aTs[i] = _aRecs[i].timestampSec;
        aCam[i] = hc::applyAxisMatrix(axisM, hc::Vec3(_aRecs[i].x, _aRecs[i].y, _aRecs[i].z));
    }

    // Re-check robust clip quadrant in case phone started flat on table
    _recordedQuadrantDeg = hc::VQFEstimator::detectRobustClipQuadrantDeg(aCam, _recordedQuadrantDeg);
    _params.screenQuadrantDeg = _recordedQuadrantDeg;

    hc::VQFConfig vcfg;
    vcfg.isFrontCamera = _sensor.isFrontCamera;
    vcfg.corneringGuardEnabled = _params.motoMode ? true : false;
    vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
    vcfg.mahonyKp = _params.motoMode ? 0.25 : 0.35;
    vcfg.enableGatedMahony = true;
    // _hdr.biasX/Y/Z was stored in default camera frame; map back to iOS frame then apply synced axisM
    double defM[9];
    hc::getDefaultAxisMatrix(_sensor.isFrontCamera, defM);
    const hc::Vec3 iosBias(
        defM[0] * _hdr.biasX + defM[3] * _hdr.biasY + defM[6] * _hdr.biasZ,
        defM[1] * _hdr.biasX + defM[4] * _hdr.biasY + defM[7] * _hdr.biasZ,
        defM[2] * _hdr.biasX + defM[5] * _hdr.biasY + defM[8] * _hdr.biasZ
    );
    if (useRefBias) {
        vcfg.initialBiasCam = refBiasCam;
        vcfg.biasAlreadyRefined = true;
    } else {
        vcfg.initialBiasCam = hc::applyAxisMatrix(axisM, iosBias);
        vcfg.biasAlreadyRefined = false;
    }
    for (int i = 0; i < 3; ++i) vcfg.scaleCam[i] = gyroScale[i];
    // IMPORTANT: Apply clockOffsetA_ms + manualTimeOffsetDeltaMs ONCE here (zero cancellation!)
    vcfg.clockOffsetA_sec = (clockOffsetA_ms + params.manualTimeOffsetDeltaMs) * 0.001;
    vcfg.clockDriftB_secPerSec = clockDriftB_msPerSec * 0.001;
    vcfg.clockRefSec = clockRefSec;
    vcfg.hasClockRefSec = (clockRefSec > 0.0);

    _imuStates = hc::VQFEstimator::solveOfflineBatch(gTs, gCam, aTs, aCam, vcfg);

    // 4. Solve L1 Optimal Camera Path (ConstrainedPathOptimizer)
    // Keep frameTs anchored to _hdr.readoutTimeSec (matching CalibrationRefiner)
    std::vector<double> frameTs(_fRecs.size());
    for (size_t i = 0; i < _fRecs.size(); ++i) {
        frameTs[i] = _fRecs[i].ptsSec + 0.5 * _fRecs[i].exposureSec + 0.5 * _hdr.readoutTimeSec;
    }
    hc::TrajectorySolveConfig trajCfg = _params;
    trajCfg.timeOffsetMs = 0.0; // Already applied in VQFEstimator clockOffsetA_sec
    _traj = hc::LookaheadTrajectorySolver::solveFullClip(_imuStates, frameTs, _sensor, trajCfg);
    if (!_traj.valid) return NO;

    // 5. 6-Axis Visual Residual Engine (RS-aware 160x90 X/Y + Z-scale + micro-roll)
    hc::Translational2DResult t2dRes;
    if (_enable2D && !_params.motoMode && _pending2DFrames.size() >= 3) {
        double eis6Strength = 0.80;
        if (_params.maxZoomCap >= 1.80) {
            eis6Strength = 1.00;
        } else if (_params.maxZoomCap >= 1.50 || _params.smoothness >= 0.87) {
            eis6Strength = 0.95;
        }
        _trans2D.reset(_sensor, _traj, eis6Strength, &_imuStates, _params.maxZoomCap);
        for (size_t i = 0; i < _pending2DFrames.size(); ++i) {
            _trans2D.feedLumaFrame(i, _pending2DFrames[i].data(), _pending2DW, _pending2DH, _pending2DW);
        }
        t2dRes = _trans2D.finalize(_sensor.nominalFps);
        _footstep2DRmsPx = t2dRes.rmsShiftPx;
    }
    _pending2DFrames.clear();

    // 6. Build 64-slice Rolling Shutter LUTs + Cinema Anti-Spike / Fixed Crop Zoom + sub-1Hz CAS curve
    const hc::EdgeFillMode fillMode = static_cast<hc::EdgeFillMode>(_edgeMode);
    _warpResult = hc::FrameWarpCalculator::computeAllFramesWithRollingShutter(
        _imuStates,
        _traj,
        _sensor,
        _sensor.nominalFps,
        _params.maxZoomCap,
        _params.rollingShutterCorrection,
        !_params.fixedCropZoom && _params.autoBoostZoom,
        t2dRes.valid ? &t2dRes.shiftXBase : nullptr,
        t2dRes.valid ? &t2dRes.shiftYBase : nullptr,
        fillMode,
        _params.userBaseZoom,
        _params.horizonMode,
        t2dRes.valid ? &t2dRes.scaleMult : nullptr,
        t2dRes.valid ? &t2dRes.resRollRad : nullptr
    );

    _frameCount = _traj.poses.size();
    _avgZoom = _warpResult.avgZoom;
    double maxAdjHorErr = 0.0;
    for (const auto &qAdj : _warpResult.adjustedSmoothQuats) {
        maxAdjHorErr = std::max(
            maxAdjHorErr,
            std::fabs(hc::lie::computeRollErrorDeg(qAdj, hc::VQFEstimator::worldGravityDown(), _params.screenQuadrantDeg))
        );
    }
    _maxHorizonErrorDeg = _warpResult.adjustedSmoothQuats.empty() ? _traj.maxHorizonErrorDeg : maxAdjHorErr;
    _valid = YES;

    if (!_device) {
        _device = MTLCreateSystemDefaultDevice();
        if (_device) {
            _commandQueue = [_device newCommandQueue];
            CVMetalTextureCacheCreate(kCFAllocatorDefault, nullptr, _device, nullptr, &_textureCache);
            id<MTLLibrary> lib = [_device newDefaultLibrary];
            id<MTLFunction> vFn = [lib newFunctionWithName:@"vertex_fullscreen_triangle"];
            id<MTLFunction> lFn = [lib newFunctionWithName:@"fragment_lanczos4_warp_luma"];
            id<MTLFunction> cFn = [lib newFunctionWithName:@"fragment_lanczos4_warp_chroma"];
            NSError *err = nil;
            MTLRenderPipelineDescriptor *d1 = [[MTLRenderPipelineDescriptor alloc] init];
            d1.vertexFunction = vFn; d1.fragmentFunction = lFn; d1.colorAttachments[0].pixelFormat = MTLPixelFormatR8Unorm;
            _lumaPipeline = [_device newRenderPipelineStateWithDescriptor:d1 error:&err];
            MTLRenderPipelineDescriptor *d2 = [[MTLRenderPipelineDescriptor alloc] init];
            d2.vertexFunction = vFn; d2.fragmentFunction = cFn; d2.colorAttachments[0].pixelFormat = MTLPixelFormatRG8Unorm;
            _chromaPipeline = [_device newRenderPipelineStateWithDescriptor:d2 error:&err];
        }
    }
    return YES;
}

- (BOOL)warpPixelBuffer:(CVPixelBufferRef)srcPB into:(CVPixelBufferRef)dstPB frameIndex:(NSUInteger)frameIndex {
    double pts = (frameIndex < _fRecs.size()) ? _fRecs[(size_t)frameIndex].ptsSec : -1.0;
    return [self warpPixelBuffer:srcPB into:dstPB ptsSec:pts frameIndex:frameIndex];
}

- (BOOL)warpPixelBuffer:(CVPixelBufferRef)srcPB into:(CVPixelBufferRef)dstPB ptsSec:(double)ptsSec frameIndex:(NSUInteger)frameIndex {
    if (!_valid || !srcPB || !dstPB || _warpResult.frameLUTs.empty() || !_lumaPipeline || !_chromaPipeline) {
        return NO;
    }

    // Rebase 0-based AVAssetReader PTS onto mach_absolute_time sidecar PTS (prevents safeIdx = 0 freeze)
    size_t safeIdx = std::min<size_t>((size_t)frameIndex, _warpResult.frameLUTs.size() - 1);
    if (ptsSec >= 0.0 && !_fRecs.empty()) {
        if (!_hasRenderPtsAnchor || frameIndex == 0) {
            _renderPtsOffsetSec = _fRecs[0].ptsSec - ptsSec;
            _hasRenderPtsAnchor = true;
        }
        const double mappedPtsSec = ptsSec + _renderPtsOffsetSec;
        if (_fRecs.size() > 1 && frameIndex < _fRecs.size() &&
            std::fabs(_fRecs[(size_t)frameIndex].ptsSec - mappedPtsSec) < 0.008) {
            safeIdx = static_cast<size_t>(frameIndex);
        } else {
            auto it = std::lower_bound(
                _fRecs.begin(), _fRecs.end(), mappedPtsSec,
                [](const hc::HCFrameMetaRecord &r, double t) { return r.ptsSec < t; }
            );
            if (it == _fRecs.end()) {
                safeIdx = _fRecs.size() - 1;
            } else if (it == _fRecs.begin()) {
                safeIdx = 0;
            } else {
                auto prevIt = it - 1;
                safeIdx = (std::fabs(it->ptsSec - mappedPtsSec) < std::fabs(prevIt->ptsSec - mappedPtsSec))
                    ? static_cast<size_t>(it - _fRecs.begin())
                    : static_cast<size_t>(prevIt - _fRecs.begin());
            }
        }
        safeIdx = std::min(safeIdx, _warpResult.frameLUTs.size() - 1);
    }

    const size_t inW = CVPixelBufferGetWidthOfPlane(srcPB, 0);
    const size_t inH = CVPixelBufferGetHeightOfPlane(srcPB, 0);
    const size_t inCW = CVPixelBufferGetWidthOfPlane(srcPB, 1);
    const size_t inCH = CVPixelBufferGetHeightOfPlane(srcPB, 1);
    const size_t outW = CVPixelBufferGetWidthOfPlane(dstPB, 0);
    const size_t outH = CVPixelBufferGetHeightOfPlane(dstPB, 0);
    const size_t outCW = CVPixelBufferGetWidthOfPlane(dstPB, 1);
    const size_t outCH = CVPixelBufferGetHeightOfPlane(dstPB, 1);

    CVMetalTextureRef inY = nullptr, inUV = nullptr, outY = nullptr, outUV = nullptr;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatR8Unorm, inW, inH, 0, &inY) != kCVReturnSuccess) return NO;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatRG8Unorm, inCW, inCH, 1, &inUV) != kCVReturnSuccess) { CFRelease(inY); return NO; }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, dstPB, nullptr, MTLPixelFormatR8Unorm, outW, outH, 0, &outY) != kCVReturnSuccess) { CFRelease(inY); CFRelease(inUV); return NO; }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, dstPB, nullptr, MTLPixelFormatRG8Unorm, outCW, outCH, 1, &outUV) != kCVReturnSuccess) { CFRelease(inY); CFRelease(inUV); CFRelease(outY); return NO; }

    HCFrameSliceUniformsMetal uni{};
    const auto &lut = _warpResult.frameLUTs[safeIdx];
    for (int s = 0; s < hc::kWarpRollingShutterSlices; ++s) {
        const float *m = lut.sliceH[s];
        uni.slices[s].hRow0 = simd_make_float4(m[0], m[1], m[2], 0.0f);
        uni.slices[s].hRow1 = simd_make_float4(m[3], m[4], m[5], 0.0f);
        uni.slices[s].hRow2 = simd_make_float4(m[6], m[7], m[8], 0.0f);
    }

    const double curEv = (safeIdx < _fRecs.size())
        ? std::max(1e-5, static_cast<double>(_fRecs[safeIdx].exposureSec) * static_cast<double>(_fRecs[safeIdx].iso))
        : 1.0;

    float gains[3] = {1.0f, 1.0f, 1.0f};
    double curOmega = 0.0;
    if (safeIdx > 0 && safeIdx < _traj.poses.size()) {
        const double dtF = std::max(1e-4, _traj.poses[safeIdx].timestampMidSec - _traj.poses[safeIdx - 1].timestampMidSec);
        curOmega = hc::lie::geodesicAngle(_traj.poses[safeIdx - 1].qRawMid, _traj.poses[safeIdx].qRawMid) / dtF;
    }
    const int histCandidateCount = (_edgeMode == 1 && curOmega < 1.2) ? static_cast<int>(std::min<size_t>(3, _histRing.size())) : 0;
    int activeHistCount = 0;
    std::vector<CVMetalTextureRef> histYRefs(3, nullptr);
    std::vector<CVMetalTextureRef> histUVRefs(3, nullptr);

    for (int h = 0; h < histCandidateCount; ++h) {
        const auto &he = _histRing[_histRing.size() - 1 - static_cast<size_t>(h)];
        if (hc::lie::geodesicAngle(_traj.poses[he.poseIndex].qRawMid, _traj.poses[safeIdx].qRawMid) > 0.105) {
            continue; // Skip history frame > 6.0 deg away to prevent un-deskewed ghosting
        }
        const double ax = (safeIdx < _warpResult.appliedShiftX.size()) ? _warpResult.appliedShiftX[safeIdx] : 0.0;
        const double ay = (safeIdx < _warpResult.appliedShiftY.size()) ? _warpResult.appliedShiftY[safeIdx] : 0.0;
        const double ar = (safeIdx < _warpResult.appliedResRollRad.size()) ? _warpResult.appliedResRollRad[safeIdx] : 0.0;
        const hc::Quat qVisRollHist = (std::fabs(ar) > 1e-6) ? hc::lie::expSO3(hc::Vec3(0.0, 0.0, ar)) : hc::Quat::identity();
        const hc::Quat qCorrHist = (qVisRollHist * (_traj.poses[he.poseIndex].qRawMid.conjugate() * _warpResult.adjustedSmoothQuats[safeIdx])).normalized();
        float hMat[9];
        hc::FrameWarpCalculator::computeInverseHomography(
            qCorrHist, _sensor.fx, _sensor.fy, _sensor.cx, _sensor.cy,
            static_cast<double>(lut.zoomUsed), hMat, ax, ay,
            static_cast<double>(outW), static_cast<double>(outH)
        );
        uni.histH[activeHistCount].hRow0 = simd_make_float4(hMat[0], hMat[1], hMat[2], 0.0f);
        uni.histH[activeHistCount].hRow1 = simd_make_float4(hMat[3], hMat[4], hMat[5], 0.0f);
        uni.histH[activeHistCount].hRow2 = simd_make_float4(hMat[6], hMat[7], hMat[8], 0.0f);
        gains[activeHistCount] = static_cast<float>(std::min(1.5, std::max(0.65, curEv / std::max(1e-5, he.evGain))));

        CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, he.pb, nullptr, MTLPixelFormatR8Unorm, inW, inH, 0, &histYRefs[activeHistCount]);
        CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, he.pb, nullptr, MTLPixelFormatRG8Unorm, inCW, inCH, 1, &histUVRefs[activeHistCount]);
        ++activeHistCount;
    }

    float chromaOffX = 0.5f, chromaOffY = 1.0f;
    detectChromaSiting(srcPB, chromaOffX, chromaOffY);
    const float sub1HzZ = (safeIdx < _warpResult.sub1HzZoomCurve.size())
        ? static_cast<float>(_warpResult.sub1HzZoomCurve[safeIdx])
        : lut.zoomUsed;

    uni.histGains = simd_make_float4(gains[0], gains[1], gains[2], (inW < inH) ? 1.0f : 0.0f);
    uni.polishParams = simd_make_float4((float)_edgeMode, _casStrength, sub1HzZ, (float)activeHistCount);
    uni.sizeParams = simd_make_float4((float)outW, (float)outH, (float)inCW, (float)inCH);
    uni.lumaAndChroma = simd_make_float4((float)inW, (float)inH, chromaOffX, chromaOffY);
    uni.intrinsics = simd_make_float4((float)_sensor.fx, (float)_sensor.fy, (float)_sensor.cx, (float)_sensor.cy);
    uni.distortion = simd_make_float4((float)_sensor.k1, (float)_sensor.k2, (float)_sensor.p1, (float)_sensor.p2);

    id<MTLTexture> fallbackY = CVMetalTextureGetTexture(inY);
    id<MTLTexture> fallbackUV = CVMetalTextureGetTexture(inUV);

    id<MTLCommandBuffer> cmd = [_commandQueue commandBuffer];

    MTLRenderPassDescriptor *rpdY = [MTLRenderPassDescriptor renderPassDescriptor];
    rpdY.colorAttachments[0].texture = CVMetalTextureGetTexture(outY);
    rpdY.colorAttachments[0].loadAction = MTLLoadActionDontCare;
    rpdY.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> encY = [cmd renderCommandEncoderWithDescriptor:rpdY];
    [encY setRenderPipelineState:_lumaPipeline];
    [encY setFragmentTexture:fallbackY atIndex:0];
    for (int h = 0; h < 3; ++h) {
        id<MTLTexture> ht = (h < activeHistCount && histYRefs[h]) ? CVMetalTextureGetTexture(histYRefs[h]) : fallbackY;
        [encY setFragmentTexture:ht atIndex:(1 + h)];
    }
    [encY setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [encY drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [encY endEncoding];

    MTLRenderPassDescriptor *rpdUV = [MTLRenderPassDescriptor renderPassDescriptor];
    rpdUV.colorAttachments[0].texture = CVMetalTextureGetTexture(outUV);
    rpdUV.colorAttachments[0].loadAction = MTLLoadActionDontCare;
    rpdUV.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> encUV = [cmd renderCommandEncoderWithDescriptor:rpdUV];
    [encUV setRenderPipelineState:_chromaPipeline];
    [encUV setFragmentTexture:fallbackUV atIndex:0];
    for (int h = 0; h < 3; ++h) {
        id<MTLTexture> ht = (h < activeHistCount && histUVRefs[h]) ? CVMetalTextureGetTexture(histUVRefs[h]) : fallbackUV;
        [encUV setFragmentTexture:ht atIndex:(1 + h)];
    }
    [encUV setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [encUV drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
    [encUV endEncoding];

    [cmd commit];
    [cmd waitUntilCompleted];

    CFRelease(inY); CFRelease(inUV); CFRelease(outY); CFRelease(outUV);
    for (int h = 0; h < activeHistCount; ++h) {
        if (histYRefs[h]) CFRelease(histYRefs[h]);
        if (histUVRefs[h]) CFRelease(histUVRefs[h]);
    }

    if (_edgeMode == 1) {
        if (_histRing.size() >= 3) {
            CVPixelBufferRelease(_histRing.front().pb);
            _histRing.erase(_histRing.begin());
        }
        HistEntry he;
        he.pb = CVPixelBufferRetain(srcPB);
        he.poseIndex = safeIdx;
        he.evGain = curEv;
        _histRing.push_back(he);
    }

    return (cmd.status == MTLCommandBufferStatusCompleted);
}

- (void)flushTextureCache {
    if (_textureCache) CVMetalTextureCacheFlush(_textureCache, 0);
}

@end

@implementation HCPhotoHorizonLevelerBridge {
    id<MTLDevice> _device;
    id<MTLCommandQueue> _queue;
    id<MTLRenderPipelineState> _rgbaPipeline;
}

- (nullable UIImage *)levelPhotoData:(NSData *)photoData
                 captureTimestampSec:(double)tsSec
                 exposureDurationSec:(double)expSec
                       isFrontCamera:(BOOL)isFront
                          squareCrop:(BOOL)squareCrop
                         horizonMode:(HCHorizonLockModeObjC)hMode
                       tiltOffsetDeg:(double)tiltDeg
                            userZoom:(double)userZoom
                         liveSession:(HCLiveStabilizerSessionBridge *)liveSession {
    if (!photoData || !liveSession) return nil;

    @autoreleasepool {
        CGImageSourceRef srcRef = CGImageSourceCreateWithData((__bridge CFDataRef)photoData, nullptr);
        if (!srcRef) return nil;
        CGImageRef cgImg = CGImageSourceCreateImageAtIndex(srcRef, 0, nullptr);
        CFRelease(srcRef);
        if (!cgImg) return nil;

        const size_t rawW = CGImageGetWidth(cgImg);
        const size_t rawH = CGImageGetHeight(cgImg);
        if (rawW < 100 || rawH < 100) {
            CGImageRelease(cgImg);
            return nil;
        }

        // Decode raw sensor pixels directly into unrotated landscape BGRA8 buffer
        std::vector<uint8_t> bgraBytes(rawW * rawH * 4, 0);
        CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
        CGContextRef ctx = CGBitmapContextCreate(
            bgraBytes.data(), rawW, rawH, 8, rawW * 4, cs,
            kCGImageAlphaPremultipliedFirst | kCGBitmapByteOrder32Little
        );
        CGContextDrawImage(ctx, CGRectMake(0, 0, (CGFloat)rawW, (CGFloat)rawH), cgImg);
        CGContextRelease(ctx);
        CGImageRelease(cgImg);

        if (!_device) {
            _device = MTLCreateSystemDefaultDevice();
            if (_device) {
                _queue = [_device newCommandQueue];
                id<MTLLibrary> lib = [_device newDefaultLibrary];
                id<MTLFunction> vFn = [lib newFunctionWithName:@"vertex_fullscreen_triangle"];
                id<MTLFunction> fFn = [lib newFunctionWithName:@"fragment_lanczos4_warp_rgba"];
                if (vFn && fFn) {
                    MTLRenderPipelineDescriptor *desc = [[MTLRenderPipelineDescriptor alloc] init];
                    desc.vertexFunction = vFn;
                    desc.fragmentFunction = fFn;
                    desc.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
                    NSError *err = nil;
                    _rgbaPipeline = [_device newRenderPipelineStateWithDescriptor:desc error:&err];
                }
            }
        }
        if (!_device || !_queue || !_rgbaPipeline) {
            CGColorSpaceRelease(cs);
            return nil;
        }

        hc::SensorFormatProfile prof = isFront
            ? (squareCrop ? hc::SensorFormatProfile::iPhone5sSquarePhotoFront() : hc::SensorFormatProfile::iPhone5sPhotoFront())
            : (squareCrop ? hc::SensorFormatProfile::iPhone5sSquarePhotoRear() : hc::SensorFormatProfile::iPhone5sPhoto8MPRear());
        prof.inWidth = static_cast<uint32_t>(rawW);
        prof.inHeight = static_cast<uint32_t>(rawH);
        const double scaleRatio = static_cast<double>(rawW) / (isFront ? 1280.0 : 3264.0);
        prof.fx *= scaleRatio;
        prof.fy *= scaleRatio;
        prof.cx = 0.5 * static_cast<double>(rawW);
        prof.cy = 0.5 * static_cast<double>(rawH);
        if (squareCrop) {
            const uint32_t sq = static_cast<uint32_t>(std::min(rawW, rawH));
            prof.outWidth = sq;
            prof.outHeight = sq;
        } else {
            prof.outWidth = static_cast<uint32_t>(rawW);
            prof.outHeight = static_cast<uint32_t>(rawH);
        }

        double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0;
        const double tMid = tsSec + 0.5 * std::max(0.0, expSec);
        [liveSession sampleOrientationAtTimestamp:tMid outW:&qw outX:&qx outY:&qy outZ:&qz];
        const hc::Quat qExposure(qw, qx, qy, qz);

        const auto warp = hc::FrameWarpCalculator::computeStillPhotoWarp(
            prof, qExposure, hc::VQFEstimator::worldGravityDown(),
            liveSession.detectedQuadrantDeg,
            static_cast<hc::HorizonMode>(hMode),
            tiltDeg, userZoom
        );

        MTLTextureDescriptor *inDesc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:rawW height:rawH mipmapped:NO];
        inDesc.usage = MTLTextureUsageShaderRead;
        id<MTLTexture> inTex = [_device newTextureWithDescriptor:inDesc];
        [inTex replaceRegion:MTLRegionMake2D(0, 0, rawW, rawH) mipmapLevel:0 withBytes:bgraBytes.data() bytesPerRow:rawW * 4];
        std::vector<uint8_t>().swap(bgraBytes); // Free input RGBA before allocating output

        MTLTextureDescriptor *outDesc = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:warp.targetOutWidth height:warp.targetOutHeight mipmapped:NO];
        outDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        id<MTLTexture> outTex = [_device newTextureWithDescriptor:outDesc];

        HCFrameSliceUniformsMetal uni{};
        for (int s = 0; s < hc::kWarpRollingShutterSlices; ++s) {
            const float *m = warp.sliceH[s];
            uni.slices[s].hRow0 = simd_make_float4(m[0], m[1], m[2], 0.0f);
            uni.slices[s].hRow1 = simd_make_float4(m[3], m[4], m[5], 0.0f);
            uni.slices[s].hRow2 = simd_make_float4(m[6], m[7], m[8], 0.0f);
        }
        uni.polishParams = simd_make_float4(0.0f, 0.35f, (float)warp.zoomUsed, 0.0f);
        uni.sizeParams = simd_make_float4((float)prof.outWidth, (float)prof.outHeight, (float)rawW, (float)rawH);
        uni.lumaAndChroma = simd_make_float4((float)rawW, (float)rawH, (float)warp.targetOutputQuadrantDeg, warp.mirrorOutputHoriz ? 1.0f : 0.0f);
        uni.intrinsics = simd_make_float4((float)prof.fx, (float)prof.fy, (float)prof.cx, (float)prof.cy);
        uni.distortion = simd_make_float4((float)prof.k1, (float)prof.k2, (float)prof.p1, (float)prof.p2);

        id<MTLCommandBuffer> cmd = [_queue commandBuffer];
        MTLRenderPassDescriptor *rpd = [MTLRenderPassDescriptor renderPassDescriptor];
        rpd.colorAttachments[0].texture = outTex;
        rpd.colorAttachments[0].loadAction = MTLLoadActionDontCare;
        rpd.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:rpd];
        [enc setRenderPipelineState:_rgbaPipeline];
        [enc setFragmentTexture:inTex atIndex:0];
        [enc setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
        [enc drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [enc endEncoding];
        [cmd commit];
        [cmd waitUntilCompleted];

        const size_t oW = warp.targetOutWidth;
        const size_t oH = warp.targetOutHeight;
        std::vector<uint8_t> outBytes(oW * oH * 4, 0);
        [outTex getBytes:outBytes.data() bytesPerRow:oW * 4 fromRegion:MTLRegionMake2D(0, 0, oW, oH) mipmapLevel:0];

        CGContextRef outCtx = CGBitmapContextCreate(
            outBytes.data(), oW, oH, 8, oW * 4, cs,
            kCGImageAlphaPremultipliedFirst | kCGBitmapByteOrder32Little
        );
        CGImageRef outCG = CGBitmapContextCreateImage(outCtx);
        UIImage *result = outCG ? [UIImage imageWithCGImage:outCG scale:1.0 orientation:UIImageOrientationUp] : nil;
        if (outCG) CGImageRelease(outCG);
        CGContextRelease(outCtx);
        CGColorSpaceRelease(cs);
        return result;
    }
}

@end

@implementation HCVirtualGyroImporterBridge

- (BOOL)buildSidecarForVideoPath:(NSString *)videoPath
                 outputSidecarAt:(NSString *)sidecarPath
                        progress:(void (^ _Nullable)(double frac))progressBlock {
    if (!videoPath || !sidecarPath) return NO;
    NSURL *url = [NSURL fileURLWithPath:videoPath];
    AVURLAsset *asset = [AVURLAsset URLAssetWithURL:url options:nil];
    AVAssetTrack *vTrack = [[asset tracksWithMediaType:AVMediaTypeVideo] firstObject];
    if (!vTrack) return NO;

    const CGSize nat = vTrack.naturalSize;
    const uint32_t vidW = static_cast<uint32_t>(std::max(1.0, (double)nat.width));
    const uint32_t vidH = static_cast<uint32_t>(std::max(1.0, (double)nat.height));
    const double fps = (vTrack.nominalFrameRate > 1.0f) ? (double)vTrack.nominalFrameRate : 30.0;
    const double durationSec = std::max(0.1, CMTimeGetSeconds(asset.duration));

    const CGAffineTransform t = vTrack.preferredTransform;
    const double angleDeg = std::atan2(t.b, t.a) * (180.0 / 3.14159265358979323846);
    const int quadDeg = (static_cast<int>(std::llround(angleDeg)) % 360 + 360) % 360;

    hc::VirtualGyroConfig vcfg;
    vcfg.videoWidth = vidW;
    vcfg.videoHeight = vidH;
    vcfg.nominalFps = fps;
    vcfg.readoutTimeSec = (fps > 55.0) ? 0.0074 : 0.0152;
    const double scale = static_cast<double>(std::max(vidW, vidH)) / 1920.0;
    vcfg.lensFx = 1815.0 * scale;
    vcfg.lensFy = 1815.0 * scale;
    vcfg.lensCx = 0.5 * vidW;
    vcfg.lensCy = 0.5 * vidH;
    vcfg.quadrantDeg = quadDeg;

    NSError *err = nil;
    AVAssetReader *reader = [AVAssetReader assetReaderWithAsset:asset error:&err];
    if (!reader || err) return NO;
    NSDictionary *settings = @{
        (id)kCVPixelBufferPixelFormatTypeKey: @(kCVPixelFormatType_420YpCbCr8BiPlanarFullRange)
    };
    AVAssetReaderTrackOutput *out = [AVAssetReaderTrackOutput assetReaderTrackOutputWithTrack:vTrack outputSettings:settings];
    out.alwaysCopiesSampleData = NO;
    if (![reader canAddOutput:out]) return NO;
    [reader addOutput:out];
    if (![reader startReading]) return NO;

    hc::VirtualGyroEngine engine(vcfg);
    std::vector<uint8_t> smallLuma;
    while (reader.status == AVAssetReaderStatusReading) {
        @autoreleasepool {
            CMSampleBufferRef sb = [out copyNextSampleBuffer];
            if (!sb) break;
            const double pts = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sb));
            CVImageBufferRef img = CMSampleBufferGetImageBuffer(sb);
            if (img) {
                CVPixelBufferLockBaseAddress(img, kCVPixelBufferLock_ReadOnly);
                const size_t w = CVPixelBufferGetWidthOfPlane(img, 0);
                const size_t h = CVPixelBufferGetHeightOfPlane(img, 0);
                const size_t stride = CVPixelBufferGetBytesPerRowOfPlane(img, 0);
                const uint8_t *base = static_cast<const uint8_t *>(CVPixelBufferGetBaseAddressOfPlane(img, 0));
                if (base && w >= 64 && h >= 64) {
                    const int maxDim = 480;
                    const double ds = (std::max(w, h) > (size_t)maxDim) ? ((double)maxDim / (double)std::max(w, h)) : 1.0;
                    const int dw = std::max(64, static_cast<int>(std::llround(w * ds)));
                    const int dh = std::max(64, static_cast<int>(std::llround(h * ds)));
                    downsampleLumaBox(base, w, h, stride, dw, dh, smallLuma);
                    engine.pushLumaFrame(smallLuma.data(), dw, dh, pts);
                }
                CVPixelBufferUnlockBaseAddress(img, kCVPixelBufferLock_ReadOnly);
            }
            CFRelease(sb);
            if (progressBlock) {
                progressBlock(std::min(0.95, std::max(0.0, pts / durationSec)));
            }
        }
    }

    const auto res = engine.finalizeAndWrite([sidecarPath UTF8String]);
    if (progressBlock) progressBlock(1.0);
    return res.success ? YES : NO;
}

@end
