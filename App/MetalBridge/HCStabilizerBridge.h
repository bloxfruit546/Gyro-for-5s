#import <Foundation/Foundation.h>
#import <CoreVideo/CoreVideo.h>
#import <MetalKit/MetalKit.h>

NS_ASSUME_NONNULL_BEGIN

typedef NS_ENUM(NSInteger, HCHorizonLockModeObjC) {
    HCHorizonLockModeOff = 0,
    HCHorizonLockModeLevel45 = 1,
    HCHorizonLockModeLock360 = 2
};

@interface HCSensorConfigObjC : NSObject
@property (nonatomic, assign) uint32_t inWidth;
@property (nonatomic, assign) uint32_t inHeight;
@property (nonatomic, assign) uint32_t outWidth;
@property (nonatomic, assign) uint32_t outHeight;
@property (nonatomic, assign) double fx;
@property (nonatomic, assign) double fy;
@property (nonatomic, assign) double cx;
@property (nonatomic, assign) double cy;
@property (nonatomic, assign) double k1;
@property (nonatomic, assign) double k2;
@property (nonatomic, assign) double readoutTimeSec;
@property (nonatomic, assign) double nominalFps;
@property (nonatomic, assign) BOOL isFrontCamera;
@property (nonatomic, assign) BOOL isOpenGate4x3;
@end

@interface HCStabilizeParamsObjC : NSObject
@property (nonatomic, assign) double smoothness;
@property (nonatomic, assign) double velocityDamping;
@property (nonatomic, assign) double maxZoomCap;
@property (nonatomic, assign) BOOL autoBoostZoom;
@property (nonatomic, assign) BOOL rollingShutterCorrection;
@property (nonatomic, assign) HCHorizonLockModeObjC horizonMode;
@property (nonatomic, assign) double horizonAmount;
@property (nonatomic, assign) BOOL motoMode;
@property (nonatomic, assign) int screenQuadrantDeg;
@property (nonatomic, assign) float casSharpenStrength;
@property (nonatomic, assign) int edgeFillMode; // 0 = black, 1 = mirror
@end

@interface HCLiveStabilizerSessionBridge : NSObject

@property (nonatomic, readonly, nullable) id<MTLDevice> metalDevice;
@property (nonatomic, readonly) double currentHorizonRollDeg;
@property (nonatomic, readonly) double currentZoomUsed;
@property (nonatomic, readonly) int detectedQuadrantDeg;
@property (nonatomic, readonly) double currentBiasX;
@property (nonatomic, readonly) double currentBiasY;
@property (nonatomic, readonly) double currentBiasZ;

- (instancetype)initWithSensorConfig:(HCSensorConfigObjC *)sensorConfig
                              params:(HCStabilizeParamsObjC *)params;

- (void)updateSensorConfig:(HCSensorConfigObjC *)sensorConfig;
- (void)updateParams:(HCStabilizeParamsObjC *)params;
- (void)resetEstimator;

- (void)pushGyroTimestamp:(double)timestampSec gx:(double)gx gy:(double)gy gz:(double)gz;
- (void)pushAccelTimestamp:(double)timestampSec ax:(double)ax ay:(double)ay az:(double)az;

/// Lightweight IMU-only telemetry refresh (zero Metal/GPU work)
- (void)refreshTelemetryForTimestamp:(double)timestampSec
    NS_SWIFT_NAME(refreshTelemetry(forTimestamp:));

/// Render live stabilized + horizon-locked preview into MTKView drawable
- (BOOL)renderLivePreviewPixelBuffer:(CVPixelBufferRef)srcPB
                        frameMidTime:(double)frameMidSec
                              inView:(MTKView *)mtkView
    NS_SWIFT_NAME(renderLivePreviewPixelBuffer(_:frameMidTime:in:));

/// Solve 400ms lookahead mesh and render stabilized NV12 frame into dstPB for AVAssetWriter
- (BOOL)renderLookaheadPixelBuffer:(CVPixelBufferRef)srcPB
                              into:(CVPixelBufferRef)dstPB
                    windowFrameMid:(NSArray<NSNumber *> *)windowMidTimestampsSec
                       targetIndex:(NSUInteger)targetIndex;

- (void)flushTextureCache;

@end

@interface HCSidecarWriterObjC : NSObject
- (BOOL)openAtPath:(NSString *)path sensorConfig:(HCSensorConfigObjC *)sensorConfig horizonMode:(HCHorizonLockModeObjC)horizonMode;
- (BOOL)openAtPath:(NSString *)path
      sensorConfig:(HCSensorConfigObjC *)sensorConfig
       horizonMode:(HCHorizonLockModeObjC)horizonMode
       quadrantDeg:(int)quadrantDeg
             biasX:(double)biasX
             biasY:(double)biasY
             biasZ:(double)biasZ
    NS_SWIFT_NAME(open(atPath:sensorConfig:horizonMode:quadrantDeg:biasX:biasY:biasZ:));
- (BOOL)writeGyroTimestamp:(double)ts gx:(double)gx gy:(double)gy gz:(double)gz;
- (BOOL)writeAccelTimestamp:(double)ts ax:(double)ax ay:(double)ay az:(double)az;
- (BOOL)writeFrameIndex:(uint32_t)idx ptsSec:(double)pts exposureSec:(float)expSec iso:(float)iso;
- (void)close;
@end

@interface HCUltraOfflineBridge : NSObject
@property (nonatomic, readonly) NSUInteger frameCount;
@property (nonatomic, readonly) double avgZoom;
@property (nonatomic, readonly) double maxHorizonErrorDeg;
@property (nonatomic, readonly) uint32_t outWidth;
@property (nonatomic, readonly) uint32_t outHeight;
@property (nonatomic, readonly) double nominalFps;
@property (nonatomic, readonly) int recordedQuadrantDeg;
@property (nonatomic, readonly) HCHorizonLockModeObjC recordedHorizonMode;
@property (nonatomic, readonly) BOOL valid;

- (BOOL)prepareWithSidecarPath:(NSString *)sidecarPath params:(HCStabilizeParamsObjC *)params
    NS_SWIFT_NAME(prepare(withSidecarPath:params:));
- (BOOL)warpPixelBuffer:(CVPixelBufferRef)srcPB into:(CVPixelBufferRef)dstPB frameIndex:(NSUInteger)frameIndex
    NS_SWIFT_NAME(warpPixelBuffer(_:into:frameIndex:));
- (void)flushTextureCache;
@end

NS_ASSUME_NONNULL_END
