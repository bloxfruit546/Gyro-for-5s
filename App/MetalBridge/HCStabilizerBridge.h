#import <Foundation/Foundation.h>
#import <CoreVideo/CoreVideo.h>
#import <MetalKit/MetalKit.h>
#import <UIKit/UIKit.h>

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
@property (nonatomic, assign) double p1;
@property (nonatomic, assign) double p2;
@property (nonatomic, assign) double readoutTimeSec;
@property (nonatomic, assign) double nominalFps;
@property (nonatomic, assign) double userZoomFactor;
@property (nonatomic, assign) BOOL isFrontCamera;
@property (nonatomic, assign) BOOL isOpenGate4x3;
@end

@interface HCStabilizeParamsObjC : NSObject
@property (nonatomic, assign) double smoothness;
@property (nonatomic, assign) double pitchSmoothness;
@property (nonatomic, assign) double yawSmoothness;
@property (nonatomic, assign) double rollSmoothness;
@property (nonatomic, assign) double velocityDamping;
@property (nonatomic, assign) double maxZoomCap;
@property (nonatomic, assign) double userBaseZoom;
@property (nonatomic, assign) BOOL autoBoostZoom;
@property (nonatomic, assign) BOOL fixedCropZoom;
@property (nonatomic, assign) BOOL rollingShutterCorrection;
@property (nonatomic, assign) HCHorizonLockModeObjC horizonMode;
@property (nonatomic, assign) double horizonAmount;
@property (nonatomic, assign) double horizonTiltOffsetDeg;
@property (nonatomic, assign) BOOL motoMode;
@property (nonatomic, assign) int screenQuadrantDeg;
@property (nonatomic, assign) float casSharpenStrength;
@property (nonatomic, assign) int edgeFillMode; // 0 = black, 1 = temporal 3-frame, 2 = mirror
@property (nonatomic, assign) BOOL enableTranslational2D;
@property (nonatomic, assign) BOOL enableClosedLoopRefiner;
@property (nonatomic, assign) BOOL useL1OptimalPath;
@property (nonatomic, assign) double manualTimeOffsetDeltaMs;
@end

@interface HCLiveStabilizerSessionBridge : NSObject

@property (nonatomic, readonly, nullable) id<MTLDevice> metalDevice;
@property (nonatomic, readonly) double currentHorizonRollDeg;
@property (nonatomic, readonly) double currentViewfinderRollDeg;
@property (nonatomic, readonly) double currentUiRotationRad;
@property (nonatomic, readonly) double currentOmegaNorm;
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
- (void)setCalibratedIosBiasX:(double)bx y:(double)by z:(double)bz;

- (void)pushGyroTimestamp:(double)timestampSec gx:(double)gx gy:(double)gy gz:(double)gz;
- (void)pushAccelTimestamp:(double)timestampSec ax:(double)ax ay:(double)ay az:(double)az;

/// Lightweight IMU-only telemetry refresh (zero Metal/GPU work)
- (void)refreshTelemetryForTimestamp:(double)timestampSec
    NS_SWIFT_NAME(refreshTelemetry(forTimestamp:));

/// Sample Camera-to-World quaternion (4-element array: w, x, y, z) at an arbitrary timestamp
- (void)sampleOrientationAtTimestamp:(double)timestampSec
                                outW:(double *)outW
                                outX:(double *)outX
                                outY:(double *)outY
                                outZ:(double *)outZ;

/// 8-second flat-table Static IMU Calibrator
- (void)beginStaticCalibration;
- (BOOL)finalizeStaticCalibrationWithBiasX:(double *)outBX
                                     biasY:(double *)outBY
                                     biasZ:(double *)outBZ
                                 maxStdDev:(double *)outStdDev;

/// Render live stabilized + horizon-locked preview into MTKView drawable (lazy Metal init)
- (BOOL)renderLivePreviewPixelBuffer:(CVPixelBufferRef)srcPB
                        frameMidTime:(double)frameMidSec
                              inView:(MTKView *)mtkView
    NS_SWIFT_NAME(renderLivePreviewPixelBuffer(_:frameMidTime:in:));

/// Solve 400ms lookahead mesh and render stabilized NV12 frame into dstPB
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
@property (nonatomic, readonly) double solvedOffsetMs;
@property (nonatomic, readonly) double solvedDriftMsPerSec;
@property (nonatomic, readonly) double solvedFocalScale;
@property (nonatomic, readonly) double solvedSyncNCC;
@property (nonatomic, readonly) double solvedRefinerConfidence;
@property (nonatomic, readonly) double footstep2DRmsPx;
@property (nonatomic, readonly) BOOL autoSyncApplied;
@property (nonatomic, readonly) BOOL refinerApplied;
@property (nonatomic, readonly) uint32_t outWidth;
@property (nonatomic, readonly) uint32_t outHeight;
@property (nonatomic, readonly) double nominalFps;
@property (nonatomic, readonly) int recordedQuadrantDeg;
@property (nonatomic, readonly) HCHorizonLockModeObjC recordedHorizonMode;
@property (nonatomic, readonly) BOOL valid;

- (void)resetAutoSyncFrames NS_SWIFT_NAME(resetAutoSyncFrames());
- (void)pushAutoSyncPixelBuffer:(CVPixelBufferRef)srcPB frameIndex:(NSUInteger)frameIndex
    NS_SWIFT_NAME(pushAutoSyncPixelBuffer(_:frameIndex:));

/// Full v3.0 streaming pre-analysis (supports CalibrationRefiner + 160x90 TranslationalStabilizer2D)
- (BOOL)beginAnalysisWithSidecarPath:(NSString *)sidecarPath
                              params:(HCStabilizeParamsObjC *)params
                      calibCachePath:(nullable NSString *)calibCachePath
                        modePriorKey:(nullable NSString *)modePriorKey
    NS_SWIFT_NAME(beginAnalysis(withSidecarPath:params:calibCachePath:modePriorKey:));
- (void)pushAnalysisPixelBuffer:(CVPixelBufferRef)srcPB
                         ptsSec:(double)ptsSec
                     frameIndex:(NSUInteger)frameIndex
    NS_SWIFT_NAME(pushAnalysisPixelBuffer(_:ptsSec:frameIndex:));

- (BOOL)prepareWithSidecarPath:(NSString *)sidecarPath params:(HCStabilizeParamsObjC *)params
    NS_SWIFT_NAME(prepare(withSidecarPath:params:));
- (BOOL)warpPixelBuffer:(CVPixelBufferRef)srcPB into:(CVPixelBufferRef)dstPB frameIndex:(NSUInteger)frameIndex
    NS_SWIFT_NAME(warpPixelBuffer(_:into:frameIndex:));
- (BOOL)warpPixelBuffer:(CVPixelBufferRef)srcPB into:(CVPixelBufferRef)dstPB ptsSec:(double)ptsSec frameIndex:(NSUInteger)frameIndex
    NS_SWIFT_NAME(warpPixelBuffer(_:into:ptsSec:frameIndex:));
- (void)flushTextureCache;
@end

@interface HCPhotoHorizonLevelerBridge : NSObject
- (nullable UIImage *)levelPhotoData:(NSData *)photoData
                 captureTimestampSec:(double)tsSec
                 exposureDurationSec:(double)expSec
                       isFrontCamera:(BOOL)isFront
                          squareCrop:(BOOL)squareCrop
                         horizonMode:(HCHorizonLockModeObjC)hMode
                       tiltOffsetDeg:(double)tiltDeg
                            userZoom:(double)userZoom
                         liveSession:(HCLiveStabilizerSessionBridge *)liveSession
    NS_SWIFT_NAME(levelPhotoData(_:captureTimestampSec:exposureDurationSec:isFrontCamera:squareCrop:horizonMode:tiltOffsetDeg:userZoom:liveSession:));
@end

@interface HCVirtualGyroImporterBridge : NSObject
- (BOOL)buildSidecarForVideoPath:(NSString *)videoPath
                 outputSidecarAt:(NSString *)sidecarPath
                        progress:(void (^ _Nullable)(double frac))progressBlock
    NS_SWIFT_NAME(buildSidecar(forVideoPath:outputSidecarAt:progress:));
@end

NS_ASSUME_NONNULL_END
