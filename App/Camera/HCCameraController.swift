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
    func cameraControllerDidCapturePhoto(_ image: UIImage?, savedToPhotos: Bool)
}

final class HCCameraController: NSObject {
    weak var delegate: HCCameraControllerDelegate?

    let session = AVCaptureSession()
    let stabilizerBridge: HCLiveStabilizerSessionBridge
    private let recorder: HCLookaheadRecorder
    private let postProcessor = HCUltraPostProcessor()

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
    private let motionManager = CMMotionManager()

    private(set) var currentMode: HCCameraMode = .action
    private(set) var currentFormatOption: HCVideoFormatOption = .openGate4x3
    private(set) var currentPreset: HCActionPreset = .smoothDaily
    private(set) var currentHorizonMode: HCHorizonLockModeObjC = .lock360
    private(set) var currentShutterCap: HCShutterCapOption = .cap200
    private(set) var isTorchOn = false
    private(set) var isUsingFrontCamera = false
    private(set) var isAeAfLocked = false
    private(set) var autoRenderAfterStop = true
    private(set) var openGateActive = false
    private(set) var userZoomFactor: Double = 1.0

    private var activeSensorConfig = HCSensorConfigObjC()
    private var activeStabilizeParams = HCStabilizeParamsObjC()
    private let latestFrameLock = NSLock()
    private var latestPixelBuffer: CVPixelBuffer?
    private var recordingStartWallTime: CFAbsoluteTime = 0
    private var telemetryTimer: DispatchSourceTimer?
    private var isImuRunning = false
    private var isPostRendering = false
    private var screenQuadrantDeg: Int32 = 90

    private let clockSyncLock = NSLock()
    private var hostMinusUptimeOffsetSec: Double = 0.0
    private var clockOffsetSampleCount: Int = 0

    override init() {
        let sc = HCSensorConfigObjC()
        let sp = HCStabilizeParamsObjC()
        self.activeSensorConfig = sc
        self.activeStabilizeParams = sp
        self.stabilizerBridge = HCLiveStabilizerSessionBridge(sensorConfig: sc, params: sp)
        self.recorder = HCLookaheadRecorder(bridge: self.stabilizerBridge)
        super.init()
        refreshHostClockOffset()
    }

    func start() {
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
        sessionQueue.async { [weak self] in
            guard let self = self, !self.recorder.isRecording, !self.isPostRendering else { return }
            self.currentMode = mode
            switch mode {
            case .action:
                self.currentHorizonMode = .lock360
                self.currentFormatOption = .openGate4x3
                self.currentShutterCap = .cap200
                self.activeStabilizeParams.horizonMode = .lock360
                self.activeStabilizeParams.autoBoostZoom = true
                self.currentPreset.apply(to: self.activeStabilizeParams)
            case .video:
                self.currentHorizonMode = .level45
                self.currentFormatOption = .hd1080p30
                self.currentShutterCap = .auto
                self.activeStabilizeParams.horizonMode = .level45
                self.activeStabilizeParams.smoothness = 0.72
                self.activeStabilizeParams.maxZoomCap = 1.24
            case .sloMo:
                self.currentHorizonMode = .level45
                self.currentShutterCap = .cap400
                self.activeStabilizeParams.horizonMode = .level45
            case .timeLapse:
                self.currentHorizonMode = .lock360
                self.currentFormatOption = .hd1080p30
                self.activeStabilizeParams.horizonMode = .lock360
                self.activeStabilizeParams.smoothness = 0.94
            case .photo:
                self.currentHorizonMode = .off
                self.activeStabilizeParams.horizonMode = .off
            }
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
            self.applyActiveCameraFormat()
        }
    }

    func cycleHorizonMode() -> HCHorizonLockModeObjC {
        let next: HCHorizonLockModeObjC
        switch currentHorizonMode {
        case .off: next = .level45
        case .level45: next = .lock360
        case .lock360: next = .off
        @unknown default: next = .lock360
        }
        currentHorizonMode = next
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            self.activeStabilizeParams.horizonMode = next
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
        }
        return next
    }

    func cycleVideoFormatOption() -> HCVideoFormatOption {
        let next: HCVideoFormatOption
        switch currentFormatOption {
        case .hd1080p30: next = .hd720p60
        case .hd720p60: next = (currentMode == .action) ? .openGate4x3 : .hd1080p30
        case .openGate4x3: next = .hd1080p30
        }
        currentFormatOption = next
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
            self.activeStabilizeParams.maxZoomCap = max(self.activeStabilizeParams.maxZoomCap, 1.38 * self.userZoomFactor)
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
        }
    }

    func setShutterCap(_ cap: HCShutterCapOption) {
        currentShutterCap = cap
        sessionQueue.async { [weak self] in
            self?.applyShutterCap()
        }
    }

    func setUserZoom(_ factor: Double) {
        userZoomFactor = max(1.0, min(2.0, factor))
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            self.activeStabilizeParams.maxZoomCap = max(1.38, 1.38 * self.userZoomFactor)
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
        }
    }

    func setAutoRenderAfterStop(_ enabled: Bool) {
        autoRenderAfterStop = enabled
    }

    func cancelActivePostRender() {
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
        }
    }

    func toggleRecordOrCapturePhoto() {
        if currentMode == .photo {
            captureCurrentStillPhoto()
            return
        }
        sessionQueue.async { [weak self] in
            guard let self = self, !self.isPostRendering else { return }
            if self.recorder.isRecording {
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
                            let finishTake = { (finalTake: HCRecordedTake, didSave: Bool, z: Double, hErr: Double) in
                                self.sessionQueue.async {
                                    self.isPostRendering = false
                                    if !self.session.isRunning {
                                        self.session.startRunning()
                                    }
                                    DispatchQueue.main.async {
                                        self.delegate?.cameraControllerDidFinishTake(finalTake, savedToPhotos: didSave, avgZoom: z, maxHorErrDeg: hErr)
                                    }
                                }
                            }

                            if let outURL = stabURL {
                                take.stabilizedMovURL = outURL
                                finishTake(take, saved, avgZoom, maxHorErr)
                            } else {
                                // Cancelled or fallback: preserve raw video to Photos so user never loses a shot
                                HCPhotosManager.saveVideoToPhotos(url: take.rawMovURL) { rawSaved in
                                    finishTake(take, rawSaved, 1.0, 0.0)
                                }
                            }
                        }
                    )
                }
            } else {
                self.refreshHostClockOffset()
                self.recordingStartWallTime = CFAbsoluteTimeGetCurrent()
                let quad = self.stabilizerBridge.detectedQuadrantDeg
                self.screenQuadrantDeg = quad
                self.activeStabilizeParams.screenQuadrantDeg = quad
                self.stabilizerBridge.updateParams(self.activeStabilizeParams)
                _ = self.recorder.startRecording(
                    sensorConfig: self.activeSensorConfig,
                    horizonMode: self.currentHorizonMode,
                    mode: self.currentMode,
                    quadrantDeg: quad,
                    hasAudio: (self.audioInput != nil)
                )
            }
        }
    }

    func captureCurrentStillPhoto() {
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            self.latestFrameLock.lock()
            let pbOpt = self.latestPixelBuffer
            self.latestFrameLock.unlock()
            guard let pb = pbOpt else { return }
            let ci = CIImage(cvPixelBuffer: pb)
            let ctx = CIContext(options: nil)
            let rect = CGRect(x: 0, y: 0, width: CVPixelBufferGetWidth(pb), height: CVPixelBufferGetHeight(pb))
            guard let cg = ctx.createCGImage(ci, from: rect) else { return }
            let img = UIImage(cgImage: cg, scale: 1.0, orientation: .right)
            HCPhotosManager.saveImageToPhotos(img) { saved in
                DispatchQueue.main.async {
                    self.delegate?.cameraControllerDidCapturePhoto(img, savedToPhotos: saved)
                }
            }
        }
    }

    private func makeParamsSnapshot() -> HCStabilizeParamsObjC {
        let p = HCStabilizeParamsObjC()
        p.smoothness = activeStabilizeParams.smoothness
        p.velocityDamping = activeStabilizeParams.velocityDamping
        p.maxZoomCap = activeStabilizeParams.maxZoomCap
        p.autoBoostZoom = activeStabilizeParams.autoBoostZoom
        p.rollingShutterCorrection = activeStabilizeParams.rollingShutterCorrection
        p.horizonMode = currentHorizonMode
        p.horizonAmount = activeStabilizeParams.horizonAmount
        p.motoMode = activeStabilizeParams.motoMode
        p.screenQuadrantDeg = screenQuadrantDeg
        p.casSharpenStrength = activeStabilizeParams.casSharpenStrength
        p.edgeFillMode = activeStabilizeParams.edgeFillMode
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
        let wantOpenGate = (currentMode == .action && currentFormatOption == .openGate4x3 && !isUsingFrontCamera)

        var chosenFormat: AVCaptureDevice.Format?
        var chosenW: Int32 = 1920
        var chosenH: Int32 = 1080
        var usedOpenGate = false

        // Safe 4:3 Open-Gate probe: strictly cap width <= 1920 and height <= 1440 (never select 5MP 2592x1936 still format on A7)
        if wantOpenGate {
            for fmt in dev.formats {
                let dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription)
                let is4x3 = (dims.width * 3 == dims.height * 4) && dims.width >= 1440 && dims.width <= 1920 && dims.height <= 1440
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

        openGateActive = usedOpenGate
        do {
            try dev.lockForConfiguration()
            if let fmt = chosenFormat {
                dev.activeFormat = fmt
            }
            let dur = CMTime(value: 1, timescale: CMTimeScale(targetFps))
            dev.activeVideoMinFrameDuration = dur
            dev.activeVideoMaxFrameDuration = dur
            dev.unlockForConfiguration()
        } catch {}

        if let conn = videoOutput.connection(with: .video) {
            if conn.isVideoStabilizationSupported {
                conn.preferredVideoStabilizationMode = .off // Always disable Apple built-in EIS so gyro math is 100% pure
            }
            if conn.isVideoOrientationSupported {
                conn.videoOrientation = .landscapeRight
            }
        }

        let sc = HCSensorConfigObjC()
        sc.inWidth = UInt32(chosenW)
        sc.inHeight = UInt32(chosenH)
        sc.outWidth = (targetFps >= 59.0 || isUsingFrontCamera) ? 1280 : 1920
        sc.outHeight = (targetFps >= 59.0 || isUsingFrontCamera) ? 720 : 1080
        sc.nominalFps = targetFps
        sc.isFrontCamera = isUsingFrontCamera
        sc.isOpenGate4x3 = usedOpenGate
        if usedOpenGate {
            let fov = Double(chosenFormat?.videoFieldOfView ?? 58.0)
            let halfRad = 0.5 * fov * Double.pi / 180.0
            let f = (fov > 20.0 && fov < 120.0) ? (0.5 * Double(chosenW) / tan(halfRad)) : (1815.0 * Double(chosenW) / 1920.0)
            sc.fx = f; sc.fy = f
            sc.cx = 0.5 * Double(chosenW); sc.cy = 0.5 * Double(chosenH)
            sc.readoutTimeSec = 0.0195
        } else if sc.outWidth == 1280 {
            sc.fx = isUsingFrontCamera ? 1150.0 : 1210.0
            sc.fy = sc.fx; sc.cx = 640.0; sc.cy = 360.0
            sc.readoutTimeSec = (targetFps >= 59.0) ? 0.0074 : 0.0145
        } else {
            sc.fx = 1815.0; sc.fy = 1815.0; sc.cx = 960.0; sc.cy = 540.0
            sc.readoutTimeSec = 0.0152
        }
        activeSensorConfig = sc
        stabilizerBridge.updateSensorConfig(sc)
        applyShutterCap()
    }

    // MARK: - Hardware-Native Shutter Cap (zero ISP stalls)
    private func applyShutterCap() {
        guard !isAeAfLocked, let dev = videoDevice else { return }
        let capDenom = currentShutterCap.rawValue
        do {
            try dev.lockForConfiguration()
            if dev.isExposureModeSupported(.continuousAutoExposure) {
                dev.exposureMode = .continuousAutoExposure
            }
            if capDenom > 0 && currentMode.isVideoLike {
                dev.activeMaxExposureDuration = CMTime(value: 1, timescale: CMTimeScale(capDenom))
            } else {
                dev.activeMaxExposureDuration = .invalid
            }
            dev.unlockForConfiguration()
        } catch {}
    }

    // MARK: - CoreMotion 200Hz IMU & Host Clock Sync
    private func refreshHostClockOffset() {
        let hostNow = CMTimeGetSeconds(CMClockGetTime(CMClockGetHostTimeClock()))
        let uptimeNow = ProcessInfo.processInfo.systemUptime
        let sample = hostNow - uptimeNow
        clockSyncLock.lock()
        if clockOffsetSampleCount == 0 || abs(sample - hostMinusUptimeOffsetSec) > 0.05 {
            hostMinusUptimeOffsetSec = sample
        } else {
            hostMinusUptimeOffsetSec = 0.85 * hostMinusUptimeOffsetSec + 0.15 * sample
        }
        clockOffsetSampleCount += 1
        clockSyncLock.unlock()
    }

    private func alignImuTimestampToHost(_ rawUptimeTs: Double) -> Double {
        clockSyncLock.lock()
        let off = hostMinusUptimeOffsetSec
        clockSyncLock.unlock()
        return rawUptimeTs + off
    }

    private func startImu() {
        guard !isImuRunning else { return }
        isImuRunning = true
        refreshHostClockOffset()
        motionManager.gyroUpdateInterval = 1.0 / 200.0
        motionManager.accelerometerUpdateInterval = 1.0 / 200.0

        if motionManager.isGyroAvailable {
            motionManager.startGyroUpdates(to: motionQueue) { [weak self] data, err in
                guard let self = self, let d = data, err == nil else { return }
                let ts = self.alignImuTimestampToHost(d.timestamp)
                self.stabilizerBridge.pushGyroTimestamp(ts, gx: d.rotationRate.x, gy: d.rotationRate.y, gz: d.rotationRate.z)
                if self.recorder.isRecording {
                    self.recorder.pushImuGyro(timestampSec: ts, gx: d.rotationRate.x, gy: d.rotationRate.y, gz: d.rotationRate.z)
                }
            }
        }
        if motionManager.isAccelerometerAvailable {
            motionManager.startAccelerometerUpdates(to: motionQueue) { [weak self] data, err in
                guard let self = self, let d = data, err == nil else { return }
                let ts = self.alignImuTimestampToHost(d.timestamp)
                self.stabilizerBridge.pushAccelTimestamp(ts, ax: d.acceleration.x, ay: d.acceleration.y, az: d.acceleration.z)
                self.screenQuadrantDeg = self.stabilizerBridge.detectedQuadrantDeg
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

            let iso = self.videoDevice?.iso ?? 100
            let expSec = self.videoDevice.map { CMTimeGetSeconds($0.exposureDuration) } ?? (1.0 / 60.0)
            let denom = max(1, Int(round(1.0 / max(1e-4, expSec))))
            let roll = self.stabilizerBridge.currentHorizonRollDeg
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

extension HCCameraController: AVCaptureVideoDataOutputSampleBufferDelegate, AVCaptureAudioDataOutputSampleBufferDelegate {
    func captureOutput(_ output: AVCaptureOutput, didOutput sampleBuffer: CMSampleBuffer, from connection: AVCaptureConnection) {
        if output === audioOutput {
            if recorder.isRecording {
                recorder.enqueueAudioSample(sampleBuffer)
            }
            return
        }

        if currentMode == .photo, let pb = CMSampleBufferGetImageBuffer(sampleBuffer) {
            latestFrameLock.lock()
            latestPixelBuffer = pb
            latestFrameLock.unlock()
            return
        }

        guard recorder.isRecording else { return }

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
