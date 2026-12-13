import AVFoundation
import CoreMedia
import CoreMotion
import CoreVideo
import Foundation
import UIKit

protocol HCCameraControllerDelegate: AnyObject {
    func cameraControllerDidUpdateTelemetry(
        iso: Float,
        exposureDenom: Int,
        horizonRollDeg: Double,
        viewfinderRollDeg: Double,
        uiRotationRad: Double,
        zoomUsed: Double,
        ramMB: Double,
        isRecording: Bool,
        recordingDurationSec: Double,
        openGateActive: Bool,
        screenQuadrantDeg: Int32
    )
    func cameraControllerDidBeginPostRender(totalDurationSec: Double)
    func cameraControllerDidUpdatePostRender(progress: Double, doneFrames: Int, totalFrames: Int)
    func cameraControllerDidFinishTake(_ take: HCRecordedTake?, savedToPhotos: Bool, avgZoom: Double, maxHorErrDeg: Double)
    func cameraControllerDidDeferTakeToQueue(_ take: HCRecordedTake)
    func cameraControllerDidCapturePhoto(_ image: UIImage?, savedToPhotos: Bool)
}

final class HCCameraController: NSObject {
    weak var delegate: HCCameraControllerDelegate?

    let session = AVCaptureSession()
    let stabilizerBridge: HCLiveStabilizerSessionBridge
    private let recorder: HCLookaheadRecorder
    private let postProcessor = HCUltraPostProcessor()
    private let photoLeveler = HCPhotoHorizonLevelerBridge()

    private let sessionQueue = DispatchQueue(label: "com.horizoncam5s.camera.session")
    private let videoQueue = DispatchQueue(label: "com.horizoncam5s.camera.video", qos: .userInteractive)
    private let audioQueue = DispatchQueue(label: "com.horizoncam5s.camera.audio", qos: .userInitiated)
    private let motionQueue: OperationQueue = {
        let q = OperationQueue()
        q.name = "com.horizoncam5s.camera.motion"
        q.maxConcurrentOperationCount = 1
        return q
    }()

    private var videoDevice: AVCaptureDevice?
    private var videoInput: AVCaptureDeviceInput?
    private var audioInput: AVCaptureDeviceInput?
    private let videoOutput = AVCaptureVideoDataOutput()
    private let audioOutput = AVCaptureAudioDataOutput()
    private let photoOutput = AVCapturePhotoOutput()
    private let motionManager = CMMotionManager()
    private let stateLock = NSLock()

    private(set) var currentMode: HCCameraMode = .action
    private(set) var currentFormatOption: HCVideoFormatOption = .openGate4x3
    private(set) var currentPreset: HCActionPreset = .actionPro
    private(set) var currentHorizonMode: HCHorizonLockModeObjC = .lock360
    private(set) var currentShutterCap: HCShutterCapOption = .auto
    private(set) var isTorchOn = false
    private(set) var isUsingFrontCamera = false
    private(set) var isAeAfLocked = false
    private(set) var autoRenderAfterStop = true
    private(set) var openGateActive = false
    private(set) var userZoomFactor: Double = 1.0

    private var activeSensorConfig = HCSensorConfigObjC()
    private var activeStabilizeParams = HCStabilizeParamsObjC()
    private var baseSensorFx: Double = 1815.0
    private var baseSensorFy: Double = 1815.0
    private var lastAutoShutterTierDenom: Int = -1
    private var autoShutterTick: Int = 0
    private var activePostRenderTake: HCRecordedTake?
    private var deferringActiveRender = false

    private let latestFrameLock = NSLock()
    private var latestPixelBuffer: CVPixelBuffer?
    private var pendingPhotoSquareCrop = false
    private var pendingPhotoHorizonMode: HCHorizonLockModeObjC = .lock360
    private var pendingPhotoIsFront = false
    private var pendingPhotoZoom: Double = 1.0
    private var isPhotoCaptureInFlight = false
    private var recordingStartWallTime: CFAbsoluteTime = 0
    private var telemetryTimer: DispatchSourceTimer?
    private var isImuRunning = false
    private var isPostRendering = false
    private var isCapturingVideoFrames = false
    private var screenQuadrantDeg: Int32 = 90

    private var preRecordFocusWasAuto = false
    private var preRecordWbWasAuto = false

    private struct PreRollSample {
        let timestamp: Double
        let x: Double
        let y: Double
        let z: Double
    }
    private let imuPreRollLock = NSLock()
    private var gyroPreRoll: [PreRollSample] = []
    private var accelPreRoll: [PreRollSample] = []

    private let clockSyncLock = NSLock()
    private var hostMinusImuOffsetSec: Double = 0.0
    private var hasMeasuredClockDelta: Bool = false

    override init() {
        let sc = HCSensorConfigObjC()
        let sp = HCStabilizeParamsObjC()
        self.currentPreset.apply(to: sp)
        sp.horizonMode = self.currentHorizonMode
        self.activeSensorConfig = sc
        self.activeStabilizeParams = sp
        self.stabilizerBridge = HCLiveStabilizerSessionBridge(sensorConfig: sc, params: sp)
        self.recorder = HCLookaheadRecorder(bridge: self.stabilizerBridge)
        super.init()
        reloadSavedImuCalibration()
    }

    func reloadSavedImuCalibration() {
        if let b = UserDefaults.standard.array(forKey: "hc_calibrated_ios_bias") as? [Double], b.count == 3 {
            stabilizerBridge.setCalibratedIosBiasX(b[0], y: b[1], z: b[2])
        }
    }

    func start() {
        reloadSavedImuCalibration()
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            self.configureSessionIfNeeded()
            if !self.isPostRendering && !self.session.isRunning {
                self.session.startRunning()
            }
            self.startImu()
            self.startTelemetry()
        }
    }

    func stop() {
        sessionQueue.async { [weak self] in
            self?.stopTelemetry()
            self?.stopImu()
            if self?.session.isRunning == true {
                self?.session.stopRunning()
            }
        }
    }

    func setCameraMode(_ mode: HCCameraMode) {
        guard !recorder.isRecording, !isPostRendering else { return }
        stateLock.lock()
        currentMode = mode
        switch mode {
        case .action:
            currentHorizonMode = .lock360
            currentFormatOption = .openGate4x3
            currentShutterCap = .auto
        case .video:
            currentHorizonMode = .lock360
            currentFormatOption = .hd1080p30
            currentShutterCap = .auto
        case .sloMo:
            currentHorizonMode = .level45
            currentShutterCap = .cap400
        case .timeLapse:
            currentHorizonMode = .lock360
            currentFormatOption = .hd1080p30
        case .photo, .square:
            currentHorizonMode = .lock360
        }
        stateLock.unlock()

        sessionQueue.async { [weak self] in
            guard let self = self, !self.recorder.isRecording, !self.isPostRendering else { return }
            switch mode {
            case .action:
                self.activeStabilizeParams.horizonMode = .lock360
                self.activeStabilizeParams.autoBoostZoom = true
                self.currentPreset.apply(to: self.activeStabilizeParams)
            case .video:
                self.activeStabilizeParams.horizonMode = .lock360
                self.activeStabilizeParams.autoBoostZoom = true
                self.activeStabilizeParams.smoothness = 0.84
                self.activeStabilizeParams.maxZoomCap = 1.36
            case .sloMo:
                self.activeStabilizeParams.horizonMode = .level45
            case .timeLapse:
                self.activeStabilizeParams.horizonMode = .lock360
                self.activeStabilizeParams.smoothness = 0.94
            case .photo, .square:
                self.activeStabilizeParams.horizonMode = .lock360
            }
            self.lastAutoShutterTierDenom = -1
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
            self.applyActiveCameraFormat()
        }
    }

    func cycleHorizonMode() -> HCHorizonLockModeObjC {
        stateLock.lock()
        let next: HCHorizonLockModeObjC
        switch currentHorizonMode {
        case .off: next = .level45
        case .level45: next = .lock360
        case .lock360: next = .off
        @unknown default: next = .lock360
        }
        currentHorizonMode = next
        stateLock.unlock()
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            self.activeStabilizeParams.horizonMode = next
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
        }
        return next
    }

    func cycleVideoFormatOption() -> HCVideoFormatOption {
        stateLock.lock()
        let next: HCVideoFormatOption
        switch currentFormatOption {
        case .hd1080p30: next = .hd720p60
        case .hd720p60: next = (currentMode == .action) ? .openGate4x3 : .hd1080p30
        case .openGate4x3: next = .hd1080p30
        }
        currentFormatOption = next
        stateLock.unlock()
        sessionQueue.async { [weak self] in
            self?.applyActiveCameraFormat()
        }
        return next
    }

    func setActionPreset(_ preset: HCActionPreset) {
        currentPreset = preset
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            preset.apply(to: self.activeStabilizeParams)
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
        }
    }

    func setShutterCap(_ cap: HCShutterCapOption) {
        currentShutterCap = cap
        lastAutoShutterTierDenom = -1
        sessionQueue.async { [weak self] in
            self?.applyShutterCap()
        }
    }

    func setUserZoom(_ factor: Double) {
        let clamped = max(1.0, min(2.0, factor))
        userZoomFactor = clamped
        sessionQueue.async { [weak self] in
            guard let self = self, let dev = self.videoDevice else { return }
            let hwZoom = min(Double(dev.activeFormat.videoMaxZoomFactor), clamped)
            do {
                try dev.lockForConfiguration()
                dev.videoZoomFactor = CGFloat(hwZoom)
                dev.unlockForConfiguration()
            } catch {}
            // Update sensor intrinsics proportionally without double-zooming in Metal
            self.activeSensorConfig.fx = self.baseSensorFx * hwZoom
            self.activeSensorConfig.fy = self.baseSensorFy * hwZoom
            self.activeSensorConfig.userZoomFactor = hwZoom
            self.stabilizerBridge.updateSensorConfig(self.activeSensorConfig)
        }
    }

    func setExposureTargetBias(_ ev: Float) {
        sessionQueue.async { [weak self] in
            guard let self = self, let dev = self.videoDevice else { return }
            let clamped = max(dev.minExposureTargetBias, min(dev.maxExposureTargetBias, ev))
            do {
                try dev.lockForConfiguration()
                dev.setExposureTargetBias(clamped, completionHandler: nil)
                dev.unlockForConfiguration()
            } catch {}
        }
    }

    func setAutoRenderAfterStop(_ enabled: Bool) {
        autoRenderAfterStop = enabled
    }

    func cancelActivePostRender() {
        deferringActiveRender = false
        postProcessor.cancelCurrentRender()
    }

    func deferActivePostRenderToQueue() {
        guard isPostRendering, let take = activePostRenderTake else { return }
        deferringActiveRender = true
        HCRenderQueueManager.shared.enqueue(take: take, params: makeParamsSnapshot())
        postProcessor.cancelCurrentRender()
    }

    func toggleTorch() -> Bool {
        guard !isUsingFrontCamera, let dev = videoDevice, dev.hasTorch else {
            isTorchOn = false
            return false
        }
        isTorchOn.toggle()
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            do {
                try dev.lockForConfiguration()
                dev.torchMode = self.isTorchOn ? .on : .off
                dev.unlockForConfiguration()
            } catch {}
        }
        return isTorchOn
    }

    func flipCamera() {
        sessionQueue.async { [weak self] in
            guard let self = self, !self.recorder.isRecording, !self.isPostRendering else { return }
            self.isUsingFrontCamera.toggle()
            self.isTorchOn = false
            self.reconfigureCameraInput()
        }
    }

    func focusAndExpose(atNormalizedPoint pt: CGPoint, lockAeAf: Bool) {
        isAeAfLocked = lockAeAf
        sessionQueue.async { [weak self] in
            guard let self = self, let dev = self.videoDevice else { return }
            do {
                try dev.lockForConfiguration()
                if dev.isFocusPointOfInterestSupported {
                    dev.focusPointOfInterest = pt
                    dev.focusMode = lockAeAf ? .locked : (dev.isFocusModeSupported(.continuousAutoFocus) ? .continuousAutoFocus : .autoFocus)
                }
                if dev.isExposurePointOfInterestSupported {
                    dev.exposurePointOfInterest = pt
                    dev.exposureMode = lockAeAf ? .locked : .continuousAutoExposure
                }
                dev.unlockForConfiguration()
            } catch {}
            if !lockAeAf {
                self.lastAutoShutterTierDenom = -1
                self.applyShutterCap()
            }
        }
    }

    func toggleRecordOrCapturePhoto() {
        if currentMode.isPhotoLike {
            captureCurrentStillPhoto()
            return
        }
        sessionQueue.async { [weak self] in
            guard let self = self, !self.isPostRendering else { return }
            if self.recorder.isRecording {
                self.isCapturingVideoFrames = false
                self.restoreFocusAndWbAfterRecording()

                // 120ms IMU post-roll so final video frames always have future gyro coverage
                self.sessionQueue.asyncAfter(deadline: .now() + 0.12) { [weak self] in
                    guard let self = self else { return }
                    self.recorder.stopRecording { [weak self] takeOpt in
                        guard let self = self else { return }
                        guard var take = takeOpt else {
                            self.delegate?.cameraControllerDidFinishTake(nil, savedToPhotos: false, avgZoom: 1.0, maxHorErrDeg: 0.0)
                            return
                        }

                        if !self.autoRenderAfterStop {
                            HCLookaheadRecorder.pruneOldTakes(keepLatest: 3)
                            HCPhotosManager.saveVideoToPhotos(url: take.rawMovURL) { saved in
                                self.delegate?.cameraControllerDidFinishTake(take, savedToPhotos: saved, avgZoom: 1.0, maxHorErrDeg: 0.0)
                            }
                            return
                        }

                        // Pause live camera preview while dedicating 100% of Apple A7 + Metal to Cinema Render
                        self.isPostRendering = true
                        self.activePostRenderTake = take
                        self.deferringActiveRender = false
                        self.sessionQueue.async { [weak self] in
                            if self?.session.isRunning == true {
                                self?.session.stopRunning()
                            }
                        }

                        let renderParams = self.makeParamsSnapshot()
                        DispatchQueue.main.async {
                            self.delegate?.cameraControllerDidBeginPostRender(totalDurationSec: take.durationSec)
                        }

                        self.postProcessor.renderStabilizedTake(
                            take,
                            params: renderParams,
                            saveToPhotos: true,
                            progress: { [weak self] frac, done, total in
                                self?.delegate?.cameraControllerDidUpdatePostRender(progress: frac, doneFrames: done, totalFrames: total)
                            },
                            completion: { [weak self] stabURL, saved, avgZoom, maxHorErr in
                                guard let self = self else { return }
                                let wasDeferred = self.deferringActiveRender
                                self.deferringActiveRender = false
                                self.activePostRenderTake = nil

                                let finishTake = { (finalTake: HCRecordedTake, didSave: Bool, z: Double, hErr: Double) in
                                    self.sessionQueue.async {
                                        self.isPostRendering = false
                                        if !self.session.isRunning {
                                            self.session.startRunning()
                                        }
                                        DispatchQueue.main.async {
                                            if wasDeferred {
                                                self.delegate?.cameraControllerDidDeferTakeToQueue(finalTake)
                                            } else {
                                                self.delegate?.cameraControllerDidFinishTake(finalTake, savedToPhotos: didSave, avgZoom: z, maxHorErrDeg: hErr)
                                            }
                                        }
                                    }
                                }

                                if let outURL = stabURL {
                                    take.stabilizedMovURL = outURL
                                    HCLookaheadRecorder.registerTake(take)
                                    finishTake(take, saved, avgZoom, maxHorErr)
                                } else if wasDeferred {
                                    finishTake(take, false, 1.0, 0.0)
                                } else {
                                    HCPhotosManager.saveVideoToPhotos(url: take.rawMovURL) { rawSaved in
                                        finishTake(take, rawSaved, 1.0, 0.0)
                                    }
                                }
                            }
                        )
                    }
                }
            } else {
                self.lockFocusAndWbForRecording()
                self.recordingStartWallTime = CFAbsoluteTimeGetCurrent()
                let quad = self.stabilizerBridge.detectedQuadrantDeg
                self.screenQuadrantDeg = quad
                self.activeStabilizeParams.screenQuadrantDeg = quad
                self.stabilizerBridge.updateParams(self.activeStabilizeParams)
                let started = self.recorder.startRecording(
                    sensorConfig: self.activeSensorConfig,
                    horizonMode: self.currentHorizonMode,
                    mode: self.currentMode,
                    quadrantDeg: quad,
                    hasAudio: (self.audioInput != nil)
                )
                if started {
                    // Flush 650ms IMU pre-roll BEFORE admitting first video frame
                    self.imuPreRollLock.lock()
                    let gRoll = self.gyroPreRoll
                    let aRoll = self.accelPreRoll
                    self.imuPreRollLock.unlock()
                    for g in gRoll {
                        self.recorder.pushImuGyro(timestampSec: g.timestamp, gx: g.x, gy: g.y, gz: g.z)
                    }
                    for a in aRoll {
                        self.recorder.pushImuAccel(timestampSec: a.timestamp, ax: a.x, ay: a.y, az: a.z)
                    }
                    self.isCapturingVideoFrames = true
                } else {
                    self.restoreFocusAndWbAfterRecording()
                }
            }
        }
    }

    func captureCurrentStillPhoto() {
        sessionQueue.async { [weak self] in
            guard let self = self, !self.isPhotoCaptureInFlight else { return }
            self.isPhotoCaptureInFlight = true
            self.pendingPhotoSquareCrop = (self.currentMode == .square)
            self.pendingPhotoHorizonMode = self.currentHorizonMode
            self.pendingPhotoIsFront = self.isUsingFrontCamera
            self.pendingPhotoZoom = 1.0 // Hardware videoZoomFactor already cropped ISP sensor output

            // Smart Gyro Anti-Shake Shutter: wait up to 140ms for local minimum hand omega (<= 0.045 rad/s)
            self.waitForLowestShakeAndFirePhoto(attempt: 0, bestOmega: self.stabilizerBridge.currentOmegaNorm)
        }
    }

    private func waitForLowestShakeAndFirePhoto(attempt: Int, bestOmega: Double) {
        let curOmega = stabilizerBridge.currentOmegaNorm
        let nextBest = min(bestOmega, curOmega)
        let shouldFireNow = (curOmega <= 0.045)
            || (attempt >= 3 && curOmega <= 0.12 && curOmega > bestOmega + 0.01)
            || (attempt >= 14)

        if shouldFireNow {
            fireCapturePhotoOutput()
            return
        }
        sessionQueue.asyncAfter(deadline: .now() + 0.010) { [weak self] in
            self?.waitForLowestShakeAndFirePhoto(attempt: attempt + 1, bestOmega: nextBest)
        }
    }

    private func fireCapturePhotoOutput() {
        let settings = AVCapturePhotoSettings(format: [AVVideoCodecKey: AVVideoCodecType.jpeg])
        if #available(iOS 16.0, *) {
            // High-res controlled via photoOutput.maxPhotoDimensions
        } else {
            if !recorder.isRecording && photoOutput.isHighResolutionCaptureEnabled {
                settings.isHighResolutionPhotoEnabled = true
            }
        }
        photoOutput.capturePhoto(with: settings, delegate: self)
    }

    private func makeParamsSnapshot() -> HCStabilizeParamsObjC {
        let p = HCStabilizeParamsObjC()
        p.smoothness = activeStabilizeParams.smoothness
        p.pitchSmoothness = activeStabilizeParams.pitchSmoothness
        p.yawSmoothness = activeStabilizeParams.yawSmoothness
        p.rollSmoothness = activeStabilizeParams.rollSmoothness
        p.velocityDamping = activeStabilizeParams.velocityDamping
        p.maxZoomCap = activeStabilizeParams.maxZoomCap
        p.userBaseZoom = 1.0
        p.autoBoostZoom = activeStabilizeParams.autoBoostZoom
        p.fixedCropZoom = activeStabilizeParams.fixedCropZoom
        p.rollingShutterCorrection = activeStabilizeParams.rollingShutterCorrection
        p.horizonMode = currentHorizonMode
        p.horizonAmount = activeStabilizeParams.horizonAmount
        p.horizonTiltOffsetDeg = activeStabilizeParams.horizonTiltOffsetDeg
        p.motoMode = activeStabilizeParams.motoMode
        p.screenQuadrantDeg = screenQuadrantDeg
        p.casSharpenStrength = activeStabilizeParams.casSharpenStrength
        p.edgeFillMode = activeStabilizeParams.edgeFillMode
        p.enableTranslational2D = activeStabilizeParams.enableTranslational2D
        p.enableClosedLoopRefiner = activeStabilizeParams.enableClosedLoopRefiner
        p.useL1OptimalPath = activeStabilizeParams.useL1OptimalPath
        p.manualTimeOffsetDeltaMs = activeStabilizeParams.manualTimeOffsetDeltaMs
        return p
    }

    // MARK: - Session Configuration
    private func configureSessionIfNeeded() {
        guard videoInput == nil else { return }
        session.beginConfiguration()
        defer { session.commitConfiguration() }

        let pos: AVCaptureDevice.Position = isUsingFrontCamera ? .front : .back
        let dev = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: pos)
            ?? AVCaptureDevice.default(for: .video)
        guard let device = dev else { return }
        self.videoDevice = device

        if let vIn = try? AVCaptureDeviceInput(device: device), session.canAddInput(vIn) {
            session.addInput(vIn)
            self.videoInput = vIn
        }
        if let aDev = AVCaptureDevice.default(for: .audio),
           let aIn = try? AVCaptureDeviceInput(device: aDev),
           session.canAddInput(aIn) {
            session.addInput(aIn)
            self.audioInput = aIn
        }

        videoOutput.videoSettings = [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_420YpCbCr8BiPlanarFullRange
        ]
        videoOutput.alwaysDiscardsLateVideoFrames = true
        videoOutput.setSampleBufferDelegate(self, queue: videoQueue)
        if session.canAddOutput(videoOutput) { session.addOutput(videoOutput) }

        audioOutput.setSampleBufferDelegate(self, queue: audioQueue)
        if session.canAddOutput(audioOutput) { session.addOutput(audioOutput) }

        if #available(iOS 16.0, *) {
            // Configured per active format
        } else {
            photoOutput.isHighResolutionCaptureEnabled = true
        }
        if session.canAddOutput(photoOutput) { session.addOutput(photoOutput) }

        applyActiveCameraFormat()
    }

    private func reconfigureCameraInput() {
        session.beginConfiguration()
        if let old = videoInput { session.removeInput(old) }
        videoInput = nil
        let pos: AVCaptureDevice.Position = isUsingFrontCamera ? .front : .back
        if let dev = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: pos),
           let vIn = try? AVCaptureDeviceInput(device: dev),
           session.canAddInput(vIn) {
            session.addInput(vIn)
            videoDevice = dev
            videoInput = vIn
        }
        session.commitConfiguration()
        applyActiveCameraFormat()
    }

    private func applyActiveCameraFormat() {
        guard let dev = videoDevice else { return }

        let targetFps: Double = (currentMode == .sloMo) ? 120.0 : currentFormatOption.nominalFps
        let wantPhoto = currentMode.isPhotoLike
        let wantOpenGate = (currentMode == .action && currentFormatOption == .openGate4x3 && !isUsingFrontCamera)

        var chosenFormat: AVCaptureDevice.Format?
        var chosenW: Int32 = 1920
        var chosenH: Int32 = 1080
        var usedOpenGate = false
        var usedFastReadout120 = false

        if wantPhoto {
            // Pick highest-res 4:3 format for 8MP AVCapturePhotoOutput (video dimensions capped <= 1920x1440)
            for fmt in dev.formats {
                let dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription)
                let is4x3 = (dims.width * 3 == dims.height * 4) && dims.width >= 1280 && dims.width <= 1920 && dims.height <= 1440
                let sub = CMFormatDescriptionGetMediaSubType(fmt.formatDescription)
                if is4x3 && sub == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange {
                    if chosenFormat == nil || dims.width > chosenW {
                        chosenFormat = fmt
                        chosenW = dims.width
                        chosenH = dims.height
                    }
                }
            }
        }

        // Safe 4:3 Open-Gate probe: strictly cap width <= 1920 and height <= 1440 (never select 5MP 2592x1936 still format on A7)
        if chosenFormat == nil && wantOpenGate {
            for fmt in dev.formats {
                let dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription)
                let is4x3 = (dims.width * 3 == dims.height * 4) && dims.width >= 1280 && dims.width <= 1920 && dims.height <= 1440
                let supports30 = fmt.videoSupportedFrameRateRanges.contains { $0.maxFrameRate >= 30.0 && $0.minFrameRate <= 30.0 }
                let sub = CMFormatDescriptionGetMediaSubType(fmt.formatDescription)
                if is4x3 && supports30 && sub == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange {
                    if chosenFormat == nil || dims.width > chosenW {
                        chosenFormat = fmt
                        chosenW = dims.width
                        chosenH = dims.height
                        usedOpenGate = true
                    }
                }
            }
        }

        if chosenFormat == nil {
            let reqW: Int32 = (targetFps >= 59.0 || isUsingFrontCamera) ? 1280 : 1920
            let reqH: Int32 = (targetFps >= 59.0 || isUsingFrontCamera) ? 720 : 1080
            // Prefer 120fps-capable sensor format when 720p60/120 is requested so Sony IMX145 uses 7.4ms fast readout
            if targetFps >= 59.0 && !isUsingFrontCamera {
                for fmt in dev.formats {
                    let dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription)
                    let supports120 = fmt.videoSupportedFrameRateRanges.contains { $0.maxFrameRate >= 120.0 }
                    if dims.width == reqW && dims.height == reqH && supports120 {
                        chosenFormat = fmt
                        chosenW = reqW
                        chosenH = reqH
                        usedFastReadout120 = true
                        break
                    }
                }
            }
            if chosenFormat == nil {
                for fmt in dev.formats {
                    let dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription)
                    let supportsFps = fmt.videoSupportedFrameRateRanges.contains { $0.maxFrameRate >= targetFps && $0.minFrameRate <= targetFps }
                    if dims.width == reqW && dims.height == reqH && supportsFps {
                        chosenFormat = fmt
                        chosenW = reqW
                        chosenH = reqH
                        break
                    }
                }
            }
        }

        openGateActive = usedOpenGate
        let clampFps = wantPhoto ? 30.0 : targetFps
        let hwZoom = min(Double(chosenFormat?.videoMaxZoomFactor ?? 1.0), userZoomFactor)
        do {
            try dev.lockForConfiguration()
            if let fmt = chosenFormat {
                dev.activeFormat = fmt
            }
            let dur = CMTime(value: 1, timescale: CMTimeScale(clampFps))
            dev.activeVideoMinFrameDuration = dur
            dev.activeVideoMaxFrameDuration = dur
            dev.videoZoomFactor = CGFloat(hwZoom)
            dev.unlockForConfiguration()
        } catch {}

        if let conn = videoOutput.connection(with: .video) {
            if conn.isVideoStabilizationSupported {
                conn.preferredVideoStabilizationMode = .off
            }
            if conn.isVideoOrientationSupported {
                conn.videoOrientation = .landscapeRight
            }
        }
        if let pConn = photoOutput.connection(with: .video) {
            if pConn.isVideoOrientationSupported {
                pConn.videoOrientation = .landscapeRight
            }
            if pConn.isVideoMirroringSupported {
                pConn.automaticallyAdjustsVideoMirroring = false
                pConn.isVideoMirrored = false
            }
        }

        let sc = HCSensorConfigObjC()
        sc.inWidth = UInt32(chosenW)
        sc.inHeight = UInt32(chosenH)
        sc.outWidth = (clampFps >= 59.0 || isUsingFrontCamera) ? 1280 : 1920
        sc.outHeight = (clampFps >= 59.0 || isUsingFrontCamera) ? 720 : 1080
        sc.nominalFps = clampFps
        sc.isFrontCamera = isUsingFrontCamera
        sc.isOpenGate4x3 = usedOpenGate
        sc.k1 = 0.0
        sc.k2 = 0.0
        sc.userZoomFactor = hwZoom

        let hwFovDeg = Double(chosenFormat?.videoFieldOfView ?? 0)
        if hwFovDeg >= 35.0 && hwFovDeg <= 85.0 {
            let f = (0.5 * Double(chosenW)) / tan(hwFovDeg * Double.pi / 360.0)
            baseSensorFx = f
            baseSensorFy = f
        } else if usedOpenGate {
            let f = Double(chosenW) * (2722.5 / 3264.0)
            baseSensorFx = f
            baseSensorFy = f
        } else if isUsingFrontCamera {
            let f = 1150.0 * (Double(chosenW) / 1280.0)
            baseSensorFx = f
            baseSensorFy = f
        } else if chosenW <= 1280 {
            baseSensorFx = 1210.0
            baseSensorFy = 1210.0
        } else {
            baseSensorFx = 1815.0
            baseSensorFy = 1815.0
        }
        sc.fx = baseSensorFx * hwZoom
        sc.fy = baseSensorFy * hwZoom
        sc.cx = 0.5 * Double(chosenW)
        sc.cy = 0.5 * Double(chosenH)
        if usedOpenGate {
            sc.readoutTimeSec = 0.0125
        } else if sc.outWidth == 1280 {
            sc.readoutTimeSec = (usedFastReadout120 || clampFps >= 59.0) ? 0.0074 : 0.0145
        } else {
            sc.readoutTimeSec = 0.0152
        }

        activeSensorConfig = sc
        stabilizerBridge.updateSensorConfig(sc)
        lastAutoShutterTierDenom = -1
        applyShutterCap()
    }

    // MARK: - Hardware-Native Adaptive Anti-Blur Shutter Cap (zero ISP stalls)
    private func applyShutterCap() {
        guard !isAeAfLocked, let dev = videoDevice else { return }
        let capDenom = currentShutterCap.rawValue
        let targetDenom: Int
        if capDenom > 0 && currentMode.isVideoLike {
            targetDenom = capDenom
        } else if currentShutterCap == .auto && currentMode.isVideoLike {
            let iso = dev.iso
            if iso < 180 {
                targetDenom = (currentMode == .action) ? 320 : 180
            } else if iso < 500 {
                targetDenom = (currentMode == .action) ? 180 : 120
            } else if iso < 900 {
                targetDenom = (currentMode == .action) ? 100 : 60
            } else {
                targetDenom = 0 // Night/low-light: allow full 1/30s light gathering
            }
        } else {
            targetDenom = 0
        }
        if targetDenom == lastAutoShutterTierDenom { return }
        lastAutoShutterTierDenom = targetDenom

        do {
            try dev.lockForConfiguration()
            if dev.isExposureModeSupported(.continuousAutoExposure) {
                dev.exposureMode = .continuousAutoExposure
            }
            if targetDenom > 0 {
                dev.activeMaxExposureDuration = CMTime(value: 1, timescale: CMTimeScale(targetDenom))
            } else {
                dev.activeMaxExposureDuration = .invalid
            }
            dev.unlockForConfiguration()
        } catch {}
    }

    // MARK: - Focus & White Balance Lock during Recording (prevents fx breathing)
    private func lockFocusAndWbForRecording() {
        guard !isAeAfLocked, let dev = videoDevice else { return }
        do {
            try dev.lockForConfiguration()
            preRecordFocusWasAuto = (dev.focusMode == .continuousAutoFocus || dev.focusMode == .autoFocus)
            if preRecordFocusWasAuto {
                if dev.isLockingFocusWithCustomLensPositionSupported {
                    let targetLens: Float = (currentPreset == .motoPOV) ? 0.88 : dev.lensPosition
                    dev.setFocusModeLocked(lensPosition: targetLens, completionHandler: nil)
                } else if dev.isFocusModeSupported(.locked) {
                    dev.focusMode = .locked
                }
            }
            preRecordWbWasAuto = (dev.whiteBalanceMode == .continuousAutoWhiteBalance)
            if preRecordWbWasAuto && dev.isWhiteBalanceModeSupported(.locked) {
                dev.whiteBalanceMode = .locked
            }
            dev.unlockForConfiguration()
        } catch {}
    }

    private func restoreFocusAndWbAfterRecording() {
        guard let dev = videoDevice else { return }
        if !preRecordFocusWasAuto && !preRecordWbWasAuto { return }
        do {
            try dev.lockForConfiguration()
            if preRecordFocusWasAuto && !isAeAfLocked && dev.isFocusModeSupported(.continuousAutoFocus) {
                dev.focusMode = .continuousAutoFocus
            }
            if preRecordWbWasAuto && dev.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) {
                dev.whiteBalanceMode = .continuousAutoWhiteBalance
            }
            dev.unlockForConfiguration()
        } catch {}
        preRecordFocusWasAuto = false
        preRecordWbWasAuto = false
    }

    // MARK: - CoreMotion 200Hz IMU & Exact mach_absolute_time() Clock Sync
    private func normalizeImuTimestamp(_ rawImuTs: Double) -> Double {
        let hostNow = CMTimeGetSeconds(CMClockGetTime(CMClockGetHostTimeClock()))
        let delta = hostNow - rawImuTs
        if abs(delta) < 0.25 {
            // CMGyroData.timestamp and CMSampleBuffer PTS share mach_absolute_time() on iOS 12
            return rawImuTs
        }
        clockSyncLock.lock()
        if !recorder.isRecording {
            if !hasMeasuredClockDelta || abs(delta - hostMinusImuOffsetSec) > 0.50 {
                hostMinusImuOffsetSec = delta
                hasMeasuredClockDelta = true
            } else if delta < hostMinusImuOffsetSec {
                hostMinusImuOffsetSec = delta
            } else {
                hostMinusImuOffsetSec = 0.995 * hostMinusImuOffsetSec + 0.005 * delta
            }
        }
        let off = hostMinusImuOffsetSec
        clockSyncLock.unlock()
        return rawImuTs + off
    }

    private func startImu() {
        guard !isImuRunning else { return }
        isImuRunning = true
        motionManager.gyroUpdateInterval = 1.0 / 200.0
        motionManager.accelerometerUpdateInterval = 1.0 / 200.0

        if motionManager.isGyroAvailable {
            motionManager.startGyroUpdates(to: motionQueue) { [weak self] data, err in
                guard let self = self, let d = data, err == nil else { return }
                let ts = self.normalizeImuTimestamp(d.timestamp)
                self.stabilizerBridge.pushGyroTimestamp(ts, gx: d.rotationRate.x, gy: d.rotationRate.y, gz: d.rotationRate.z)
                self.imuPreRollLock.lock()
                self.gyroPreRoll.append(PreRollSample(timestamp: ts, x: d.rotationRate.x, y: d.rotationRate.y, z: d.rotationRate.z))
                let cutoff = ts - 0.65
                while let first = self.gyroPreRoll.first, first.timestamp < cutoff {
                    self.gyroPreRoll.removeFirst()
                }
                self.imuPreRollLock.unlock()
                if self.recorder.isRecording {
                    self.recorder.pushImuGyro(timestampSec: ts, gx: d.rotationRate.x, gy: d.rotationRate.y, gz: d.rotationRate.z)
                }
            }
        }
        if motionManager.isAccelerometerAvailable {
            motionManager.startAccelerometerUpdates(to: motionQueue) { [weak self] data, err in
                guard let self = self, let d = data, err == nil else { return }
                let ts = self.normalizeImuTimestamp(d.timestamp)
                self.stabilizerBridge.pushAccelTimestamp(ts, ax: d.acceleration.x, ay: d.acceleration.y, az: d.acceleration.z)
                self.screenQuadrantDeg = self.stabilizerBridge.detectedQuadrantDeg
                self.imuPreRollLock.lock()
                self.accelPreRoll.append(PreRollSample(timestamp: ts, x: d.acceleration.x, y: d.acceleration.y, z: d.acceleration.z))
                let cutoff = ts - 0.65
                while let first = self.accelPreRoll.first, first.timestamp < cutoff {
                    self.accelPreRoll.removeFirst()
                }
                self.imuPreRollLock.unlock()
                if self.recorder.isRecording {
                    self.recorder.pushImuAccel(timestampSec: ts, ax: d.acceleration.x, ay: d.acceleration.y, az: d.acceleration.z)
                }
            }
        }
    }

    private func stopImu() {
        guard isImuRunning else { return }
        isImuRunning = false
        motionManager.stopGyroUpdates()
        motionManager.stopAccelerometerUpdates()
        motionQueue.waitUntilAllOperationsAreFinished()
    }

    private func startTelemetry() {
        stopTelemetry()
        let t = DispatchSource.makeTimerSource(queue: sessionQueue)
        t.schedule(deadline: .now() + 0.12, repeating: 0.12)
        t.setEventHandler { [weak self] in
            guard let self = self else { return }
            let hostNow = CMTimeGetSeconds(CMClockGetTime(CMClockGetHostTimeClock()))
            self.stabilizerBridge.refreshTelemetry(forTimestamp: hostNow)
            self.autoShutterTick += 1
            if self.currentShutterCap == .auto && (self.autoShutterTick % 4 == 0) {
                self.applyShutterCap()
            }

            let iso = self.videoDevice?.iso ?? 100
            let expSec = self.videoDevice.map { CMTimeGetSeconds($0.exposureDuration) } ?? (1.0 / 60.0)
            let denom = max(1, Int(round(1.0 / max(1e-4, expSec))))
            let roll = self.stabilizerBridge.currentHorizonRollDeg
            let vfRoll = self.stabilizerBridge.currentViewfinderRollDeg
            let uiRot = self.stabilizerBridge.currentUiRotationRad
            let zoom = self.stabilizerBridge.currentZoomUsed
            let ram = HCSystemProbe.currentPhysFootprintMB()
            let rec = self.recorder.isRecording
            let dur = rec ? max(0.0, CFAbsoluteTimeGetCurrent() - self.recordingStartWallTime) : 0.0
            let og = self.openGateActive
            let quad = self.stabilizerBridge.detectedQuadrantDeg
            self.screenQuadrantDeg = quad

            DispatchQueue.main.async {
                self.delegate?.cameraControllerDidUpdateTelemetry(
                    iso: iso, exposureDenom: denom, horizonRollDeg: roll,
                    viewfinderRollDeg: vfRoll, uiRotationRad: uiRot,
                    zoomUsed: zoom, ramMB: ram, isRecording: rec,
                    recordingDurationSec: dur, openGateActive: og,
                    screenQuadrantDeg: quad
                )
            }
        }
        t.resume()
        telemetryTimer = t
    }

    private func stopTelemetry() {
        telemetryTimer?.cancel()
        telemetryTimer = nil
    }
}

extension HCCameraController: AVCaptureVideoDataOutputSampleBufferDelegate, AVCaptureAudioDataOutputSampleBufferDelegate, AVCapturePhotoCaptureDelegate {
    func photoOutput(_ output: AVCapturePhotoOutput, didFinishProcessingPhoto photo: AVCapturePhoto, error: Error?) {
        defer {
            sessionQueue.async { [weak self] in
                self?.isPhotoCaptureInFlight = false
            }
        }
        guard error == nil, let data = photo.fileDataRepresentation() else {
            DispatchQueue.main.async { [weak self] in
                self?.delegate?.cameraControllerDidCapturePhoto(nil, savedToPhotos: false)
            }
            return
        }

        let tsSec = photo.timestamp.isValid
            ? CMTimeGetSeconds(photo.timestamp)
            : CMTimeGetSeconds(CMClockGetTime(CMClockGetHostTimeClock()))
        var expSec = 0.008
        if let exif = photo.metadata["{Exif}"] as? [String: Any],
           let et = exif["ExposureTime"] as? NSNumber {
            expSec = max(1e-5, et.doubleValue)
        }

        let leveled = photoLeveler.levelPhotoData(
            data,
            captureTimestampSec: tsSec,
            exposureDurationSec: expSec,
            isFrontCamera: pendingPhotoIsFront,
            squareCrop: pendingPhotoSquareCrop,
            horizonMode: pendingPhotoHorizonMode,
            tiltOffsetDeg: Double(activeStabilizeParams.horizonTiltOffsetDeg),
            userZoom: pendingPhotoZoom,
            liveSession: stabilizerBridge
        ) ?? UIImage(data: data)

        guard let finalImg = leveled else {
            DispatchQueue.main.async { [weak self] in
                self?.delegate?.cameraControllerDidCapturePhoto(nil, savedToPhotos: false)
            }
            return
        }

        HCPhotosManager.saveImageToPhotos(finalImg) { [weak self] saved in
            DispatchQueue.main.async {
                self?.delegate?.cameraControllerDidCapturePhoto(finalImg, savedToPhotos: saved)
            }
        }
    }

    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        if output === audioOutput {
            if recorder.isRecording {
                recorder.enqueueAudioSample(sampleBuffer)
            }
            return
        }

        if currentMode.isPhotoLike, let pb = CMSampleBufferGetImageBuffer(sampleBuffer) {
            latestFrameLock.lock()
            latestPixelBuffer = pb
            latestFrameLock.unlock()
            return
        }

        guard recorder.isRecording && isCapturingVideoFrames else { return }

        if let pb = CMSampleBufferGetImageBuffer(sampleBuffer) {
            latestFrameLock.lock()
            latestPixelBuffer = pb
            latestFrameLock.unlock()
        }

        let ptsSec = CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sampleBuffer))
        let (expSec, iso) = Self.extractExifExposureAndIso(from: sampleBuffer, fallbackDevice: videoDevice)
        recorder.enqueueVideoSample(sampleBuffer, ptsSec: ptsSec, exposureSec: expSec, iso: iso)
    }

    private static func extractExifExposureAndIso(
        from sampleBuffer: CMSampleBuffer,
        fallbackDevice: AVCaptureDevice?
    ) -> (Float, Float) {
        var expSec: Float = fallbackDevice.map { Float(CMTimeGetSeconds($0.exposureDuration)) } ?? 0.005
        var iso: Float = fallbackDevice?.iso ?? 100.0
        if let exif = CMGetAttachment(sampleBuffer, key: "{Exif}" as CFString, attachmentModeOut: nil) as? [String: Any] {
            if let et = exif["ExposureTime"] as? NSNumber {
                expSec = max(1e-5, et.floatValue)
            }
            if let isos = exif["ISOSpeedRatings"] as? [NSNumber], let first = isos.first {
                iso = max(25.0, first.floatValue)
            }
        }
        return (expSec, iso)
    }
}
