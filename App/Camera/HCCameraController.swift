import AVFoundation
import CoreMotion
import CoreVideo
import Foundation
import MetalKit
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
    func cameraControllerDidFinishTake(_ take: HCRecordedTake?, savedToPhotos: Bool)
    func cameraControllerDidCapturePhoto(_ image: UIImage?, savedToPhotos: Bool)
}

final class HCCameraController: NSObject {
    weak var delegate: HCCameraControllerDelegate?

    let session = AVCaptureSession()
    let stabilizerBridge: HCLiveStabilizerSessionBridge
    private let recorder: HCLookaheadRecorder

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

    weak var previewView: MTKView?

    private(set) var currentMode: HCCameraMode = .action
    private(set) var currentFormatOption: HCVideoFormatOption = .openGate4x3
    private(set) var currentPreset: HCActionPreset = .smoothDaily
    private(set) var currentHorizonMode: HCHorizonLockModeObjC = .lock360
    private(set) var currentShutterCap: HCShutterCapOption = .cap200
    private(set) var isTorchOn = false
    private(set) var isUsingFrontCamera = false
    private(set) var isAeAfLocked = false
    private(set) var saveUltraSidecar = false
    private(set) var openGateActive = false
    private(set) var userZoomFactor: Double = 1.0

    private var activeSensorConfig = HCSensorConfigObjC()
    private var activeStabilizeParams = HCStabilizeParamsObjC()
    private let latestFrameLock = NSLock()
    private var latestPixelBuffer: CVPixelBuffer?
    private var latestLumaAvg: Double = 0.45
    private var shutterFrameCount = 0
    private var recordingStartWallTime: CFAbsoluteTime = 0
    private var telemetryTimer: DispatchSourceTimer?
    private var isImuRunning = false
    private var screenQuadrantDeg: Int32 = 0

    override init() {
        let sc = HCSensorConfigObjC()
        let sp = HCStabilizeParamsObjC()
        self.activeSensorConfig = sc
        self.activeStabilizeParams = sp
        self.stabilizerBridge = HCLiveStabilizerSessionBridge(sensorConfig: sc, params: sp)
        self.recorder = HCLookaheadRecorder(bridge: self.stabilizerBridge)
        super.init()
    }

    func start() {
        sessionQueue.async { [weak self] in
            self?.configureSessionIfNeeded()
            if self?.session.isRunning == false {
                self?.session.startRunning()
            }
            self?.startImu()
            self?.startTelemetry()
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
            guard let self = self, !self.recorder.isRecording else { return }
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
            self.stabilizerBridge.updateParams(self.activeStabilizeParams)
        }
    }

    func setShutterCap(_ cap: HCShutterCapOption) {
        currentShutterCap = cap
        sessionQueue.async { [weak self] in
            self?.applyAdaptiveShutter(forceImmediate: true)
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

    func setSaveUltraSidecar(_ enabled: Bool) {
        saveUltraSidecar = enabled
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
            guard let self = self, !self.recorder.isRecording else { return }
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

    func setExposureBias(_ biasEv: Float) {
        sessionQueue.async { [weak self] in
            guard let dev = self?.videoDevice else { return }
            let clamped = max(dev.minExposureTargetBias, min(dev.maxExposureTargetBias, biasEv))
            do {
                try dev.lockForConfiguration()
                dev.setExposureTargetBias(clamped, completionHandler: nil)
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
            guard let self = self else { return }
            if self.recorder.isRecording {
                self.recorder.stopRecording { [weak self] take in
                    guard let self = self, let take = take else {
                        self?.delegate?.cameraControllerDidFinishTake(nil, savedToPhotos: false)
                        return
                    }
                    HCPhotosManager.saveVideoToPhotos(url: take.movURL) { saved in
                        self.delegate?.cameraControllerDidFinishTake(take, savedToPhotos: saved)
                    }
                }
            } else {
                self.recordingStartWallTime = CFAbsoluteTimeGetCurrent()
                self.activeStabilizeParams.screenQuadrantDeg = self.screenQuadrantDeg
                self.stabilizerBridge.updateParams(self.activeStabilizeParams)
                let xform = self.computeVideoTransform()
                _ = self.recorder.startRecording(
                    sensorConfig: self.activeSensorConfig,
                    horizonMode: self.currentHorizonMode,
                    mode: self.currentMode,
                    videoTransform: xform,
                    saveUltraSidecar: self.saveUltraSidecar,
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

        // Safe 4:3 Open-Gate probe: only accept 4:3 video format >= 1280x960 supporting 30fps
        if wantOpenGate {
            for fmt in dev.formats {
                let dims = CMVideoFormatDescriptionGetDimensions(fmt.formatDescription)
                let is4x3 = (dims.width * 3 == dims.height * 4) && dims.width >= 1280 && dims.width <= 2592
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
        applyAdaptiveShutter(forceImmediate: true)
    }

    // MARK: - Adaptive Anti-Ghosting Shutter Priority
    private func applyAdaptiveShutter(forceImmediate: Bool) {
        guard !isAeAfLocked, let dev = videoDevice else { return }
        let capDenom = currentShutterCap.rawValue
        guard capDenom > 0, currentMode.isVideoLike, dev.isExposureModeSupported(.custom) else {
            do {
                try dev.lockForConfiguration()
                if dev.isExposureModeSupported(.continuousAutoExposure) { dev.exposureMode = .continuousAutoExposure }
                dev.activeMaxExposureDuration = .invalid
                dev.unlockForConfiguration()
            } catch {}
            return
        }

        // Smoothly relax shutter ceiling in dim light so video never turns dark
        let maxIso = dev.activeFormat.maxISO
        let minIso = dev.activeFormat.minISO
        let curIso = max(minIso, min(maxIso, dev.iso))
        let darkFactor = (latestLumaAvg < 0.22 && curIso > maxIso * 0.80) ? 0.25 : 1.0
        let effCapSec = (1.0 / Double(capDenom)) / darkFactor
        let ceilingSec = min(1.0 / max(24.0, currentFormatOption.nominalFps), effCapSec)

        let curDur = max(1.0 / 4000.0, CMTimeGetSeconds(dev.exposureDuration))
        let lumaErrEv = log2(0.45 / max(0.03, min(0.95, latestLumaAvg)))
        if !forceImmediate && abs(lumaErrEv) < 0.12 && dev.exposureMode == .custom && curDur <= ceilingSec {
            return
        }
        let gain = pow(2.0, lumaErrEv * 0.35)
        let evTotal = curDur * Double(curIso) * gain
        let newDur: Double
        let newIso: Float
        if evTotal <= ceilingSec * Double(minIso) {
            newIso = minIso
            newDur = max(1.0 / 4000.0, min(ceilingSec, evTotal / Double(minIso)))
        } else {
            newDur = ceilingSec
            newIso = min(maxIso, max(minIso, Float(evTotal / ceilingSec)))
        }

        do {
            try dev.lockForConfiguration()
            dev.setExposureModeCustom(duration: CMTimeMakeWithSeconds(newDur, preferredTimescale: 1_000_000), iso: newIso, completionHandler: nil)
            dev.unlockForConfiguration()
        } catch {}
    }

    private func computeVideoTransform() -> CGAffineTransform {
        switch screenQuadrantDeg {
        case 90: return CGAffineTransform(rotationAngle: .pi / 2.0)
        case 270: return CGAffineTransform(rotationAngle: -.pi / 2.0)
        case 180: return CGAffineTransform(rotationAngle: .pi)
        default: return .identity
        }
    }

    // MARK: - CoreMotion IMU & Telemetry
    private func startImu() {
        guard !isImuRunning else { return }
        isImuRunning = true
        motionManager.gyroUpdateInterval = 1.0 / 120.0
        motionManager.accelerometerUpdateInterval = 1.0 / 120.0

        if motionManager.isGyroAvailable {
            motionManager.startGyroUpdates(to: motionQueue) { [weak self] data, err in
                guard let self = self, let d = data, err == nil else { return }
                self.stabilizerBridge.pushGyroTimestamp(d.timestamp, gx: d.rotationRate.x, gy: d.rotationRate.y, gz: d.rotationRate.z)
                if self.recorder.isRecording {
                    self.recorder.pushImuGyro(timestampSec: d.timestamp, gx: d.rotationRate.x, gy: d.rotationRate.y, gz: d.rotationRate.z)
                }
            }
        }
        if motionManager.isAccelerometerAvailable {
            motionManager.startAccelerometerUpdates(to: motionQueue) { [weak self] data, err in
                guard let self = self, let d = data, err == nil else { return }
                self.stabilizerBridge.pushAccelTimestamp(d.timestamp, ax: d.acceleration.x, ay: d.acceleration.y, az: d.acceleration.z)
                if abs(d.acceleration.y) >= abs(d.acceleration.x) {
                    self.screenQuadrantDeg = (d.acceleration.y < 0.0) ? 90 : 270
                } else {
                    self.screenQuadrantDeg = (d.acceleration.x < 0.0) ? 0 : 180
                }
                if self.recorder.isRecording {
                    self.recorder.pushImuAccel(timestampSec: d.timestamp, ax: d.acceleration.x, ay: d.acceleration.y, az: d.acceleration.z)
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
        t.schedule(deadline: .now() + 0.2, repeating: 0.20)
        t.setEventHandler { [weak self] in
            guard let self = self else { return }
            self.applyAdaptiveShutter(forceImmediate: false)
            let iso = self.videoDevice?.iso ?? 100
            let expSec = self.videoDevice.map { CMTimeGetSeconds($0.exposureDuration) } ?? (1.0 / 60.0)
            let denom = max(1, Int(round(1.0 / max(1e-4, expSec))))
            let roll = self.stabilizerBridge.currentHorizonRollDeg
            let zoom = self.stabilizerBridge.currentZoomUsed
            let ram = HCSystemProbe.currentPhysFootprintMB()
            let rec = self.recorder.isRecording
            let dur = rec ? max(0.0, CFAbsoluteTimeGetCurrent() - self.recordingStartWallTime) : 0.0
            let og = self.openGateActive
            let quad = self.screenQuadrantDeg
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
            recorder.enqueueAudioSample(sampleBuffer)
            return
        }
        guard let pb = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        latestFrameLock.lock()
        latestPixelBuffer = pb
        latestFrameLock.unlock()
        let pts = CMSampleBufferGetPresentationTimeStamp(sampleBuffer)
        let ptsSec = CMTimeGetSeconds(pts)
        let expSec = videoDevice.map { Float(CMTimeGetSeconds($0.exposureDuration)) } ?? 0.005
        let iso = videoDevice?.iso ?? 100.0
        let frameMidSec = ptsSec + 0.5 * Double(expSec) + 0.5 * activeSensorConfig.readoutTimeSec

        shutterFrameCount += 1
        if shutterFrameCount % 6 == 0 {
            latestLumaAvg = Self.estimateCenterLuma(pb)
        }

        if let mtkView = previewView {
            _ = stabilizerBridge.renderLivePreviewPixelBuffer(pb, frameMidTime: frameMidSec, inView: mtkView)
        }

        if recorder.isRecording {
            recorder.enqueueVideoFrame(pixelBuffer: pb, pts: pts, frameMidSec: frameMidSec, exposureSec: expSec, iso: iso)
        }
    }

    private static func estimateCenterLuma(_ pb: CVPixelBuffer) -> Double {
        CVPixelBufferLockBaseAddress(pb, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(pb, .readOnly) }
        guard let base = CVPixelBufferGetBaseAddressOfPlane(pb, 0) else { return 0.45 }
        let w = CVPixelBufferGetWidthOfPlane(pb, 0)
        let h = CVPixelBufferGetHeightOfPlane(pb, 0)
        let stride = CVPixelBufferGetBytesPerRowOfPlane(pb, 0)
        let ptr = base.assumingMemoryBound(to: UInt8.self)
        var sum = 0.0
        var cnt = 0.0
        var y = h / 4
        while y < (h * 3) / 4 {
            let row = ptr + y * stride
            var x = w / 4
            while x < (w * 3) / 4 {
                sum += Double(row[x])
                cnt += 1.0
                x += 24
            }
            y += 24
        }
        return cnt > 0 ? (sum / (cnt * 255.0)) : 0.45
    }
}
