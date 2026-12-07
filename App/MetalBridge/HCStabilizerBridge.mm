#import "HCStabilizerBridge.h"
#import "LieSO3.hpp"
#import "LookaheadTrajectorySolver.hpp"
#import "SensorCalibration.hpp"
#import "SidecarStream.hpp"
#import "VQFEstimator.hpp"
#import "WarpMeshGenerator.hpp"

#import <Metal/Metal.h>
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
    p.readoutTimeSec = s.readoutTimeSec;
    p.nominalFps = s.nominalFps;
    p.isFrontCamera = s.isFrontCamera ? true : false;
    p.isOpenGate4x3 = s.isOpenGate4x3 ? true : false;
    return p;
}

hc::TrajectorySolveConfig toCppParams(HCStabilizeParamsObjC *cfg) {
    hc::TrajectorySolveConfig c;
    c.smoothness = cfg.smoothness;
    c.velocityDamping = cfg.velocityDamping;
    c.maxZoomCap = cfg.maxZoomCap;
    c.autoBoostZoom = cfg.autoBoostZoom ? true : false;
    c.rollingShutterCorrection = cfg.rollingShutterCorrection ? true : false;
    c.horizonMode = static_cast<hc::HorizonMode>(cfg.horizonMode);
    c.horizonAmount = cfg.horizonAmount;
    c.motoMode = cfg.motoMode ? true : false;
    c.screenQuadrantDeg = cfg.screenQuadrantDeg;
    return c;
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
        _readoutTimeSec = 0.0152;
        _nominalFps = 30.0;
    }
    return self;
}
@end

@implementation HCStabilizeParamsObjC
- (instancetype)init {
    self = [super init];
    if (self) {
        _smoothness = 0.82;
        _velocityDamping = 1.0;
        _maxZoomCap = 1.45;
        _autoBoostZoom = YES;
        _rollingShutterCorrection = YES;
        _horizonMode = HCHorizonLockModeLock360;
        _horizonAmount = 1.0;
        _casSharpenStrength = 0.45f;
        _edgeFillMode = 1;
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
    double _cachedZoomUsed;
    int _detectedQuadrantDeg;
    hc::Vec3 _cachedBiasCam;
}

- (nullable id<MTLDevice>)metalDevice {
    return _device;
}

- (double)currentHorizonRollDeg {
    std::lock_guard<std::mutex> lock(_imuMutex);
    return _cachedHorizonRollDeg;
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
        _cachedZoomUsed = 1.0;
        _detectedQuadrantDeg = 90;
        _cachedBiasCam = hc::Vec3(0.0, 0.0, 0.0);

        hc::VQFConfig vcfg;
        vcfg.isFrontCamera = _sensor.isFrontCamera;
        vcfg.corneringGuardEnabled = true;
        vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
        _vqf.reset(vcfg);

        [self setupMetal];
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

- (void)setupMetal {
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
        vcfg.corneringGuardEnabled = true;
        vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
        _vqf.reset(vcfg);
        _hasPrevPreview = false;
    }
}

- (void)updateParams:(HCStabilizeParamsObjC *)params {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _params = toCppParams(params);
    _casStrength = params.casSharpenStrength;
    _edgeMode = params.edgeFillMode;
}

- (void)resetEstimator {
    std::lock_guard<std::mutex> lock(_imuMutex);
    hc::VQFConfig vcfg;
    vcfg.isFrontCamera = _sensor.isFrontCamera;
    vcfg.corneringGuardEnabled = true;
    vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
    _vqf.reset(vcfg);
    _hasPrevPreview = false;
    _prevRecZoom = 1.0;
}

- (void)pushGyroTimestamp:(double)timestampSec gx:(double)gx gy:(double)gy gz:(double)gz {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _vqf.pushGyroIOS(timestampSec, gx, gy, gz);
}

- (void)pushAccelTimestamp:(double)timestampSec ax:(double)ax ay:(double)ay az:(double)az {
    std::lock_guard<std::mutex> lock(_imuMutex);
    _vqf.pushAccelIOS(timestampSec, ax, ay, az);
    const hc::Vec3 aCam = hc::mapIOSImuToCameraFrame(hc::Vec3(ax, ay, az), _sensor.isFrontCamera);
    if (aCam.norm() > 0.5 && std::fabs(std::fabs(aCam.x) - std::fabs(aCam.y)) > 0.15) {
        _detectedQuadrantDeg = hc::lie::detectGravityQuadrantDeg(aCam);
    }
    _cachedBiasCam = _vqf.latestState().gyroBiasCam;
}

- (void)refreshTelemetryForTimestamp:(double)timestampSec {
    std::lock_guard<std::mutex> lock(_imuMutex);
    if (_vqf.stateCount() == 0) return;
    hc::TrajectorySolveConfig previewParams = _params;
    previewParams.screenQuadrantDeg = _detectedQuadrantDeg;
    const hc::Quat qRaw = _vqf.sampleOrientationAt(timestampSec);
    _cachedHorizonRollDeg = hc::lie::computeRollErrorDeg(qRaw, hc::VQFEstimator::worldGravityDown(), _detectedQuadrantDeg);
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

- (BOOL)renderLivePreviewPixelBuffer:(CVPixelBufferRef)srcPB
                        frameMidTime:(double)frameMidSec
                              inView:(MTKView *)mtkView {
    if (!srcPB || !mtkView || !_previewPipeline || !_textureCache || !_commandQueue) {
        return NO;
    }
    id<CAMetalDrawable> drawable = mtkView.currentDrawable;
    MTLRenderPassDescriptor *rpd = mtkView.currentRenderPassDescriptor;
    if (!drawable || !rpd) return NO;

    const size_t w = CVPixelBufferGetWidthOfPlane(srcPB, 0);
    const size_t h = CVPixelBufferGetHeightOfPlane(srcPB, 0);
    const size_t cw = CVPixelBufferGetWidthOfPlane(srcPB, 1);
    const size_t ch = CVPixelBufferGetHeightOfPlane(srcPB, 1);

    CVMetalTextureRef yRef = nullptr, uvRef = nullptr;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr,
                                                  MTLPixelFormatR8Unorm, w, h, 0, &yRef) != kCVReturnSuccess) {
        return NO;
    }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr,
                                                  MTLPixelFormatRG8Unorm, cw, ch, 1, &uvRef) != kCVReturnSuccess) {
        CFRelease(yRef);
        return NO;
    }
    id<MTLTexture> yTex = CVMetalTextureGetTexture(yRef);
    id<MTLTexture> uvTex = CVMetalTextureGetTexture(uvRef);

    const NSUInteger slot = _ringSlot % 3;
    ++_ringSlot;
    hc::HCVertex *vtxPtr = static_cast<hc::HCVertex *>([_vertexRing[slot] contents]);

    HCWarpUniformsMetal uni{};
    {
        std::lock_guard<std::mutex> lock(_imuMutex);
        hc::TrajectorySolveConfig previewParams = _params;
        if (previewParams.horizonMode == hc::HorizonMode::Lock360) {
            previewParams.screenQuadrantDeg = 90;
        }
        const hc::Quat qRaw = _vqf.sampleOrientationAt(frameMidSec);
        _cachedHorizonRollDeg = hc::lie::computeRollErrorDeg(qRaw, hc::VQFEstimator::worldGravityDown(), previewParams.screenQuadrantDeg);
        const hc::Quat qPreview = hc::LookaheadTrajectorySolver::solveLivePreviewPose(
            _vqf, frameMidSec, previewParams, _prevPreviewQuat, _hasPrevPreview
        );
        const double zNeeded = hc::LookaheadTrajectorySolver::computeRequiredZoom(
            (qRaw.conjugate() * qPreview).normalized(), _sensor, 4.0
        );
        const double previewZoom = (previewParams.maxZoomCap > 1.0) ? std::min(previewParams.maxZoomCap, std::max(1.08, zNeeded)) : std::max(1.08, zNeeded);
        _cachedZoomUsed = previewZoom;
        hc::WarpMeshGenerator::generateFrameMesh(
            _vqf, frameMidSec, qPreview, previewZoom, _sensor, previewParams.rollingShutterCorrection, vtxPtr
        );
        uni.texSizes = simd_make_float4((float)w, (float)h, (float)cw, (float)ch);
        uni.sharpAndEdge = simd_make_float4(_casStrength, (float)_edgeMode, 1.0f, _sensor.isFrontCamera ? 1.0f : 0.0f);
        uni.horizonHud = simd_make_float4((float)_cachedHorizonRollDeg, 1.0f,
                                          (previewParams.horizonMode == hc::HorizonMode::Lock360) ? 1.0f : 0.0f,
                                          (float)_sensor.outWidth / (float)std::max(1u, _sensor.outHeight));
    }

    id<MTLCommandBuffer> cmd = [_commandQueue commandBuffer];
    id<MTLRenderCommandEncoder> enc = [cmd renderCommandEncoderWithDescriptor:rpd];
    [enc setRenderPipelineState:_previewPipeline];
    [enc setVertexBuffer:_vertexRing[slot] offset:0 atIndex:0];
    [enc setVertexBytes:&uni length:sizeof(uni) atIndex:1];
    [enc setFragmentTexture:yTex atIndex:0];
    [enc setFragmentTexture:uvTex atIndex:1];
    [enc setFragmentSamplerState:_linearSampler atIndex:0];
    [enc setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [enc drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                    indexCount:hc::kMeshIndexCount
                     indexType:MTLIndexTypeUInt16
                   indexBuffer:_indexBuffer
             indexBufferOffset:0];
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
    for (NSNumber *n in windowMidTimestampsSec) {
        winTs.push_back(n.doubleValue);
    }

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

    // Pass 1: Luma 5-Tap B-Spline + CAS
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
    [encY drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                     indexCount:hc::kMeshIndexCount
                      indexType:MTLIndexTypeUInt16
                    indexBuffer:_indexBuffer
              indexBufferOffset:0];
    [encY endEncoding];

    // Pass 2: Chroma 4-Tap B-Spline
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
    [encUV drawIndexedPrimitives:MTLPrimitiveTypeTriangle
                      indexCount:hc::kMeshIndexCount
                       indexType:MTLIndexTypeUInt16
                     indexBuffer:_indexBuffer
               indexBufferOffset:0];
    [encUV endEncoding];

    [cmd commit];
    [cmd waitUntilCompleted];

    CFRelease(inYRef);
    CFRelease(inUVRef);
    CFRelease(outYRef);
    CFRelease(outUVRef);
    return (cmd.status == MTLCommandBufferStatusCompleted);
}

- (void)flushTextureCache {
    if (_textureCache) {
        CVMetalTextureCacheFlush(_textureCache, 0);
    }
}

@end

@implementation HCSidecarWriterObjC {
    hc::SidecarStreamWriter _writer;
}

- (BOOL)openAtPath:(NSString *)path sensorConfig:(HCSensorConfigObjC *)sensorConfig horizonMode:(HCHorizonLockModeObjC)horizonMode {
    return [self openAtPath:path
               sensorConfig:sensorConfig
                horizonMode:horizonMode
                quadrantDeg:90
                      biasX:0.0
                      biasY:0.0
                      biasZ:0.0];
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
    id<MTLSamplerState> _linearSampler;
    id<MTLBuffer> _indexBuffer;
    id<MTLBuffer> _vertexBuffer;
    CVMetalTextureCacheRef _textureCache;

    hc::SensorFormatProfile _sensor;
    hc::TrajectorySolveConfig _params;
    std::vector<hc::VQFImuState> _imuStates;
    hc::FullClipTrajectoryResult _traj;
    float _casStrength;
    int _edgeMode;
}

@synthesize frameCount = _frameCount;
@synthesize avgZoom = _avgZoom;
@synthesize maxHorizonErrorDeg = _maxHorizonErrorDeg;
@synthesize outWidth = _outWidth;
@synthesize outHeight = _outHeight;
@synthesize nominalFps = _nominalFps;
@synthesize recordedQuadrantDeg = _recordedQuadrantDeg;
@synthesize recordedHorizonMode = _recordedHorizonMode;
@synthesize valid = _valid;

- (void)dealloc {
    if (_textureCache) {
        CVMetalTextureCacheFlush(_textureCache, 0);
        CFRelease(_textureCache);
        _textureCache = nullptr;
    }
}

- (BOOL)prepareWithSidecarPath:(NSString *)sidecarPath params:(HCStabilizeParamsObjC *)params {
    _valid = NO;
    if (!sidecarPath) return NO;

    hc::HCMetaHeader hdr;
    std::vector<hc::HCImuSampleRecord> gRecs, aRecs;
    std::vector<hc::HCFrameMetaRecord> fRecs;
    if (!hc::SidecarStreamReader::readAll([sidecarPath UTF8String], hdr, gRecs, aRecs, fRecs)) {
        return NO;
    }

    _sensor.inWidth = hdr.inWidth;
    _sensor.inHeight = hdr.inHeight;
    _sensor.outWidth = hdr.outWidth;
    _sensor.outHeight = hdr.outHeight;
    _sensor.nominalFps = hdr.nominalFps;
    _sensor.readoutTimeSec = hdr.readoutTimeSec;
    _sensor.fx = hdr.fx;
    _sensor.fy = hdr.fy;
    _sensor.cx = hdr.cx;
    _sensor.cy = hdr.cy;
    _sensor.k1 = hdr.k1;
    _sensor.k2 = hdr.k2;
    _sensor.isFrontCamera = (hdr.isFrontCamera != 0);
    _sensor.isOpenGate4x3 = (hdr.isOpenGate4x3 != 0);
    _outWidth = hdr.outWidth;
    _outHeight = hdr.outHeight;
    _nominalFps = hdr.nominalFps;
    _recordedQuadrantDeg = static_cast<int>(hdr.reserved & 0x03) * 90;
    _recordedHorizonMode = static_cast<HCHorizonLockModeObjC>(hdr.horizonMode);
    _params = toCppParams(params);
    _params.screenQuadrantDeg = _recordedQuadrantDeg;
    _casStrength = params.casSharpenStrength;
    _edgeMode = params.edgeFillMode;

    std::vector<double> gTs(gRecs.size()), aTs(aRecs.size());
    std::vector<hc::Vec3> gCam(gRecs.size()), aCam(aRecs.size());
    for (size_t i = 0; i < gRecs.size(); ++i) {
        gTs[i] = gRecs[i].timestampSec;
        gCam[i] = hc::mapIOSImuToCameraFrame(hc::Vec3(gRecs[i].x, gRecs[i].y, gRecs[i].z), _sensor.isFrontCamera);
    }
    for (size_t i = 0; i < aRecs.size(); ++i) {
        aTs[i] = aRecs[i].timestampSec;
        aCam[i] = hc::mapIOSImuToCameraFrame(hc::Vec3(aRecs[i].x, aRecs[i].y, aRecs[i].z), _sensor.isFrontCamera);
    }

    hc::VQFConfig vcfg;
    vcfg.isFrontCamera = _sensor.isFrontCamera;
    vcfg.corneringGuardEnabled = true;
    vcfg.tauAccSec = _params.motoMode ? 8.0 : 3.0;
    vcfg.initialBiasCam = hc::Vec3(hdr.biasX, hdr.biasY, hdr.biasZ);
    _imuStates = hc::VQFEstimator::solveOfflineBatch(gTs, gCam, aTs, aCam, vcfg);

    std::vector<double> frameTs(fRecs.size());
    for (size_t i = 0; i < fRecs.size(); ++i) {
        frameTs[i] = fRecs[i].ptsSec + 0.5 * fRecs[i].exposureSec + 0.5 * _sensor.readoutTimeSec;
    }
    _traj = hc::LookaheadTrajectorySolver::solveFullClip(_imuStates, frameTs, _sensor, _params);
    if (!_traj.valid) return NO;

    _frameCount = _traj.poses.size();
    _avgZoom = _traj.avgZoom;
    _maxHorizonErrorDeg = _traj.maxHorizonErrorDeg;
    _valid = YES;

    if (!_device) {
        _device = MTLCreateSystemDefaultDevice();
        if (_device) {
            _commandQueue = [_device newCommandQueue];
            CVMetalTextureCacheCreate(kCFAllocatorDefault, nullptr, _device, nullptr, &_textureCache);
            id<MTLLibrary> lib = [_device newDefaultLibrary];
            id<MTLFunction> vFn = [lib newFunctionWithName:@"vertex_warp_mesh"];
            id<MTLFunction> lFn = [lib newFunctionWithName:@"fragment_bicubic5tap_luma"];
            id<MTLFunction> cFn = [lib newFunctionWithName:@"fragment_bicubic4tap_chroma"];
            NSError *err = nil;
            MTLRenderPipelineDescriptor *d1 = [[MTLRenderPipelineDescriptor alloc] init];
            d1.vertexFunction = vFn; d1.fragmentFunction = lFn; d1.colorAttachments[0].pixelFormat = MTLPixelFormatR8Unorm;
            _lumaPipeline = [_device newRenderPipelineStateWithDescriptor:d1 error:&err];
            MTLRenderPipelineDescriptor *d2 = [[MTLRenderPipelineDescriptor alloc] init];
            d2.vertexFunction = vFn; d2.fragmentFunction = cFn; d2.colorAttachments[0].pixelFormat = MTLPixelFormatRG8Unorm;
            _chromaPipeline = [_device newRenderPipelineStateWithDescriptor:d2 error:&err];
            MTLSamplerDescriptor *sd = [[MTLSamplerDescriptor alloc] init];
            sd.minFilter = MTLSamplerMinMagFilterLinear; sd.magFilter = MTLSamplerMinMagFilterLinear;
            _linearSampler = [_device newSamplerStateWithDescriptor:sd];
            std::vector<uint16_t> idx;
            hc::WarpMeshGenerator::buildStaticIndexBuffer(idx);
            _indexBuffer = [_device newBufferWithBytes:idx.data() length:idx.size() * sizeof(uint16_t) options:MTLResourceStorageModeShared];
            _vertexBuffer = [_device newBufferWithLength:hc::kMeshVertexCount * sizeof(hc::HCVertex) options:MTLResourceStorageModeShared];
        }
    }
    return YES;
}

- (BOOL)warpPixelBuffer:(CVPixelBufferRef)srcPB into:(CVPixelBufferRef)dstPB frameIndex:(NSUInteger)frameIndex {
    if (!_valid || !srcPB || !dstPB || _traj.poses.empty() || !_lumaPipeline || !_chromaPipeline) {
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

    CVMetalTextureRef inY = nullptr, inUV = nullptr, outY = nullptr, outUV = nullptr;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatR8Unorm, inW, inH, 0, &inY) != kCVReturnSuccess) return NO;
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, srcPB, nullptr, MTLPixelFormatRG8Unorm, inCW, inCH, 1, &inUV) != kCVReturnSuccess) { CFRelease(inY); return NO; }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, dstPB, nullptr, MTLPixelFormatR8Unorm, outW, outH, 0, &outY) != kCVReturnSuccess) { CFRelease(inY); CFRelease(inUV); return NO; }
    if (CVMetalTextureCacheCreateTextureFromImage(kCFAllocatorDefault, _textureCache, dstPB, nullptr, MTLPixelFormatRG8Unorm, outCW, outCH, 1, &outUV) != kCVReturnSuccess) { CFRelease(inY); CFRelease(inUV); CFRelease(outY); return NO; }

    const size_t safeIdx = std::min<size_t>((size_t)frameIndex, _traj.poses.size() - 1);
    const auto &pose = _traj.poses[safeIdx];
    hc::HCVertex *vtxPtr = static_cast<hc::HCVertex *>([_vertexBuffer contents]);
    hc::WarpMeshGenerator::generateFrameMeshFromStates(
        _imuStates, pose.timestampMidSec, pose.qSmooth, pose.zoomUsed, _sensor, _params.rollingShutterCorrection, vtxPtr
    );

    HCWarpUniformsMetal uni{};
    uni.texSizes = simd_make_float4((float)inW, (float)inH, (float)inCW, (float)inCH);
    uni.sharpAndEdge = simd_make_float4(_casStrength, (float)_edgeMode, 1.0f, 0.0f);

    id<MTLCommandBuffer> cmd = [_commandQueue commandBuffer];
    MTLRenderPassDescriptor *rpdY = [MTLRenderPassDescriptor renderPassDescriptor];
    rpdY.colorAttachments[0].texture = CVMetalTextureGetTexture(outY);
    rpdY.colorAttachments[0].loadAction = MTLLoadActionDontCare;
    rpdY.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> encY = [cmd renderCommandEncoderWithDescriptor:rpdY];
    [encY setRenderPipelineState:_lumaPipeline];
    [encY setVertexBuffer:_vertexBuffer offset:0 atIndex:0];
    [encY setFragmentTexture:CVMetalTextureGetTexture(inY) atIndex:0];
    [encY setFragmentSamplerState:_linearSampler atIndex:0];
    [encY setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [encY drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:hc::kMeshIndexCount indexType:MTLIndexTypeUInt16 indexBuffer:_indexBuffer indexBufferOffset:0];
    [encY endEncoding];

    MTLRenderPassDescriptor *rpdUV = [MTLRenderPassDescriptor renderPassDescriptor];
    rpdUV.colorAttachments[0].texture = CVMetalTextureGetTexture(outUV);
    rpdUV.colorAttachments[0].loadAction = MTLLoadActionDontCare;
    rpdUV.colorAttachments[0].storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> encUV = [cmd renderCommandEncoderWithDescriptor:rpdUV];
    [encUV setRenderPipelineState:_chromaPipeline];
    [encUV setVertexBuffer:_vertexBuffer offset:0 atIndex:0];
    [encUV setFragmentTexture:CVMetalTextureGetTexture(inUV) atIndex:0];
    [encUV setFragmentSamplerState:_linearSampler atIndex:0];
    [encUV setFragmentBytes:&uni length:sizeof(uni) atIndex:0];
    [encUV drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:hc::kMeshIndexCount indexType:MTLIndexTypeUInt16 indexBuffer:_indexBuffer indexBufferOffset:0];
    [encUV endEncoding];

    [cmd commit];
    [cmd waitUntilCompleted];

    CFRelease(inY); CFRelease(inUV); CFRelease(outY); CFRelease(outUV);
    return (cmd.status == MTLCommandBufferStatusCompleted);
}

- (void)flushTextureCache {
    if (_textureCache) CVMetalTextureCacheFlush(_textureCache, 0);
}

@end
